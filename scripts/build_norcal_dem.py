#!/usr/bin/env python3
"""Real SRTM/USGS 3DEP DEM Builder for LeftSeat Phase 8 (36.2-39.8N, 123.3-119.5W).

Pure-Python (`urllib` + stdlib `zlib`/`struct` PNG decoder + `numpy`, zero extra deps):
1. Fetches open AWS/Mapzen Terrarium SRTM + USGS 3DEP zoom-9 elevation tiles.
2. Resamples via exact Web-Mercator-to-WGS84 bilinear projection onto a 901 x 951
   (0.004 deg ~ 400 m) grid covering Monterey/Pacific through Lake Tahoe & Reno.
3. Builds an explicit `uint8` `water_mask` separating:
   - Pacific Ocean, Monterey/Half Moon/Bodega Bays, SF/San Pablo/Suisun Bays
   - High-elevation inland lakes (Lake Tahoe at ~6,225 ft MSL, Folsom Lake,
     Lake Berryessa, San Luis Reservoir)
   - Sub-sea-level Sacramento-San Joaquin Delta agricultural islands (kept DRY!)
4. Applies tight runway-aligned cosine flattening pads (~1.4 km) for all 23 NorCal
   airports and 16 surveyed forced-landing fields while preserving surrounding hills.
5. Saves compact quantized `int16` DEM + `uint8` water_mask (< 900 KB) to
   `data/terrain/norcal_srtm.npz` and `data/terrain/emergency_fields.json`, with
   deterministic offline fallback if `--offline` or network is unavailable.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import math
import os
import struct
import sys
import urllib.request
import zlib
from collections import deque
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = REPO_ROOT / "src"
SCRIPTS_DIR = REPO_ROOT / "scripts"
for _p in (SRC_DIR, SCRIPTS_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from import_apt_dat import build_norcal_airports  # noqa: E402
from leftseat.core.airport import Airport  # noqa: E402
from leftseat.core.geo import FT_PER_M, M_PER_FT, enu_to_latlon, heading_to_unit_en  # noqa: E402
from leftseat.core.terrain import (  # noqa: E402
    DEFAULT_EMERGENCY_FIELDS,
    EmergencyField,
    TerrainGrid,
    build_norcal_terrain_grid,
)

LAT_MIN = 36.2
LAT_MAX = 39.8
LON_MIN = -123.3
LON_MAX = -119.5
N_LAT = 901  # 0.004 deg
N_LON = 951  # 0.004 deg
TILE_ZOOM = 9
TERRARIUM_URL = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"


def _paeth_predictor(a: int, b: int, c: int) -> int:
    p = a + b - c
    pa = abs(p - a)
    pb = abs(p - b)
    pc = abs(p - c)
    if pa <= pb and pa <= pc:
        return a
    if pb <= pc:
        return b
    return c


def decode_png_rgb(png_bytes: bytes) -> np.ndarray:
    """Pure-Python stdlib PNG decoder returning `(height, width, 3)` uint8 RGB array."""
    if png_bytes[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("Invalid PNG signature")

    pos = 8
    width = height = bit_depth = color_type = 0
    idat_parts: list[bytes] = []

    while pos + 8 <= len(png_bytes):
        length, ctype = struct.unpack(">I4s", png_bytes[pos : pos + 8])
        pos += 8
        chunk = png_bytes[pos : pos + length]
        pos += length + 4  # skip CRC32
        if ctype == b"IHDR":
            width, height, bit_depth, color_type, comp, filt, interlace = struct.unpack(
                ">IIBBBBB", chunk
            )
            if bit_depth != 8 or comp != 0 or filt != 0 or interlace != 0:
                raise ValueError(
                    f"Unsupported PNG format: bit_depth={bit_depth} comp={comp} interlace={interlace}"
                )
        elif ctype == b"IDAT":
            idat_parts.append(chunk)
        elif ctype == b"IEND":
            break

    if color_type == 2:
        bpp = 3
    elif color_type == 6:
        bpp = 4
    else:
        raise ValueError(f"Unsupported PNG color_type={color_type} (expected 2 RGB or 6 RGBA)")

    raw = zlib.decompress(b"".join(idat_parts))
    stride = width * bpp
    expected_len = height * (stride + 1)
    if len(raw) != expected_len:
        raise ValueError(f"Unexpected decompressed PNG size {len(raw)} != {expected_len}")

    out = bytearray(height * stride)
    mv = memoryview(raw)

    for y in range(height):
        row_in_off = y * (stride + 1)
        ftype = mv[row_in_off]
        row_in = mv[row_in_off + 1 : row_in_off + 1 + stride]
        row_out_off = y * stride
        prev_off = (y - 1) * stride

        if ftype == 0:  # None
            out[row_out_off : row_out_off + stride] = row_in
        elif ftype == 1:  # Sub
            for x in range(stride):
                left = out[row_out_off + x - bpp] if x >= bpp else 0
                out[row_out_off + x] = (row_in[x] + left) & 0xFF
        elif ftype == 2:  # Up
            if y == 0:
                out[row_out_off : row_out_off + stride] = row_in
            else:
                for x in range(stride):
                    out[row_out_off + x] = (row_in[x] + out[prev_off + x]) & 0xFF
        elif ftype == 3:  # Average
            for x in range(stride):
                left = out[row_out_off + x - bpp] if x >= bpp else 0
                up = out[prev_off + x] if y > 0 else 0
                out[row_out_off + x] = (row_in[x] + ((left + up) >> 1)) & 0xFF
        elif ftype == 4:  # Paeth
            for x in range(stride):
                a = out[row_out_off + x - bpp] if x >= bpp else 0
                b = out[prev_off + x] if y > 0 else 0
                c = out[prev_off + x - bpp] if (y > 0 and x >= bpp) else 0
                out[row_out_off + x] = (row_in[x] + _paeth_predictor(a, b, c)) & 0xFF
        else:
            raise ValueError(f"Invalid PNG filter type {ftype}")

    arr = np.frombuffer(out, dtype=np.uint8).reshape((height, width, bpp))
    return arr[:, :, :3].copy()


def _latlon_to_tile_xy(lat_deg: float, lon_deg: float, zoom: int) -> tuple[float, float]:
    """Convert WGS84 `(lat, lon)` to continuous Web-Mercator tile `(tx, ty)` at `zoom`."""
    n = float(1 << zoom)
    tx = (lon_deg + 180.0) / 360.0 * n
    lat_rad = math.radians(lat_deg)
    ty = (1.0 - math.asinh(math.tan(lat_rad)) / math.pi) * 0.5 * n
    return tx, ty


def _fetch_tile(z: int, x: int, y: int, cache_dir: Path | None) -> tuple[int, int, np.ndarray]:
    cache_file = (cache_dir / f"{z}_{x}_{y}.png") if cache_dir is not None else None
    if cache_file is not None and cache_file.is_file():
        png_bytes = cache_file.read_bytes()
    else:
        url = TERRARIUM_URL.format(z=z, x=x, y=y)
        req = urllib.request.Request(url, headers={"User-Agent": "LeftSeat-DEM-Builder/1.0"})
        with urllib.request.urlopen(req, timeout=20.0) as resp:
            png_bytes = resp.read()
        if cache_file is not None:
            cache_file.parent.mkdir(parents=True, exist_ok=True)
            cache_file.write_bytes(png_bytes)

    rgb = decode_png_rgb(png_bytes).astype(np.float64)
    elev_m = (rgb[:, :, 0] * 256.0 + rgb[:, :, 1] + rgb[:, :, 2] / 256.0) - 32768.0
    elev_ft = (elev_m * FT_PER_M).astype(np.float32)
    return x, y, elev_ft


def fetch_terrarium_dem_grid(
    zoom: int = TILE_ZOOM,
    cache_dir: Path | None = None,
) -> np.ndarray:
    """Download AWS/Mapzen Terrarium tiles and bilinearly resample onto the 901 x 951 WGS84 grid."""
    tx0_f, ty0_f = _latlon_to_tile_xy(LAT_MAX, LON_MIN, zoom)
    tx1_f, ty1_f = _latlon_to_tile_xy(LAT_MIN, LON_MAX, zoom)

    x_min = int(math.floor(tx0_f))
    x_max = int(math.floor(tx1_f))
    y_min = int(math.floor(ty0_f))
    y_max = int(math.floor(ty1_f))

    nx_tiles = x_max - x_min + 1
    ny_tiles = y_max - y_min + 1
    mosaic = np.zeros((ny_tiles * 256, nx_tiles * 256), dtype=np.float32)

    tile_coords = [(x, y) for y in range(y_min, y_max + 1) for x in range(x_min, x_max + 1)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        futures = [pool.submit(_fetch_tile, zoom, x, y, cache_dir) for x, y in tile_coords]
        for fut in concurrent.futures.as_completed(futures):
            tx, ty, tile_ft = fut.result()
            oy = (ty - y_min) * 256
            ox = (tx - x_min) * 256
            mosaic[oy : oy + 256, ox : ox + 256] = tile_ft

    # Vectorized exact Web-Mercator pixel coordinates for every WGS84 output cell
    lats = np.linspace(LAT_MIN, LAT_MAX, N_LAT, dtype=np.float64)
    lons = np.linspace(LON_MIN, LON_MAX, N_LON, dtype=np.float64)
    n_world = float(1 << zoom)
    px_1d = ((lons + 180.0) / 360.0 * n_world - x_min) * 256.0 - 0.5
    lat_rad = np.radians(lats)
    py_1d = ((1.0 - np.arcsinh(np.tan(lat_rad)) / math.pi) * 0.5 * n_world - y_min) * 256.0 - 0.5

    px_1d = np.clip(px_1d, 0.0, float(mosaic.shape[1] - 1))
    py_1d = np.clip(py_1d, 0.0, float(mosaic.shape[0] - 1))

    PX, PY = np.meshgrid(px_1d, py_1d)
    x0 = np.floor(PX).astype(np.int32)
    y0 = np.floor(PY).astype(np.int32)
    x1 = np.minimum(mosaic.shape[1] - 1, x0 + 1)
    y1 = np.minimum(mosaic.shape[0] - 1, y0 + 1)
    fx = (PX - x0).astype(np.float32)
    fy = (PY - y0).astype(np.float32)

    elev_ft = (
        mosaic[y0, x0] * (1.0 - fx) * (1.0 - fy)
        + mosaic[y0, x1] * fx * (1.0 - fy)
        + mosaic[y1, x0] * (1.0 - fx) * fy
        + mosaic[y1, x1] * fx * fy
    )
    return elev_ft.astype(np.float32)


def build_water_mask(elev_ft: np.ndarray, lats: np.ndarray, lons: np.ndarray) -> np.ndarray:
    """Build explicit `uint8` water mask for Pacific/Bay + alpine lakes while keeping Delta dry."""
    n_lat, n_lon = elev_ft.shape
    LON, LAT = np.meshgrid(lons, lats)
    water = np.zeros((n_lat, n_lon), dtype=np.uint8)

    # 1. Connected saltwater flood-fill (Pacific Ocean, Monterey/Half Moon/Bodega Bays,
    #    San Francisco, San Pablo, and Suisun Bays).
    #    Restrict strictly to `LON <= -121.88` so flood-fill halts at Carquinez/Suisun
    #    and keeps sub-sea-level Sacramento-San Joaquin Delta agricultural islands DRY!
    eligible_sea = (elev_ft <= 2.5) & (LON <= -121.88)
    visited = np.zeros((n_lat, n_lon), dtype=np.bool_)
    queue: deque[tuple[int, int]] = deque()

    # Seed along entire western Pacific boundary (col == 0) + south-west ocean corner
    for i in range(n_lat):
        if eligible_sea[i, 0]:
            visited[i, 0] = True
            queue.append((i, 0))
    # Explicit SF Bay, San Pablo Bay, and Monterey Bay interior seeds in case Golden Gate
    # narrows pinch across a 400 m cell
    for seed_lat, seed_lon in (
        (37.68, -122.28),  # Central SF Bay
        (37.54, -122.18),  # South SF Bay
        (38.05, -122.40),  # San Pablo Bay
        (38.08, -122.02),  # Suisun Bay
        (36.75, -121.95),  # Monterey Bay
    ):
        si = int(round((seed_lat - LAT_MIN) / (LAT_MAX - LAT_MIN) * (n_lat - 1)))
        sj = int(round((seed_lon - LON_MIN) / (LON_MAX - LON_MIN) * (n_lon - 1)))
        for di in (-2, -1, 0, 1, 2):
            for dj in (-2, -1, 0, 1, 2):
                ni, nj = si + di, sj + dj
                if 0 <= ni < n_lat and 0 <= nj < n_lon and eligible_sea[ni, nj] and not visited[ni, nj]:
                    visited[ni, nj] = True
                    queue.append((ni, nj))

    while queue:
        ci, cj = queue.popleft()
        water[ci, cj] = 1
        if ci > 0 and eligible_sea[ci - 1, cj] and not visited[ci - 1, cj]:
            visited[ci - 1, cj] = True
            queue.append((ci - 1, cj))
        if ci + 1 < n_lat and eligible_sea[ci + 1, cj] and not visited[ci + 1, cj]:
            visited[ci + 1, cj] = True
            queue.append((ci + 1, cj))
        if cj > 0 and eligible_sea[ci, cj - 1] and not visited[ci, cj - 1]:
            visited[ci, cj - 1] = True
            queue.append((ci, cj - 1))
        if cj + 1 < n_lon and eligible_sea[ci, cj + 1] and not visited[ci, cj + 1]:
            visited[ci, cj + 1] = True
            queue.append((ci, cj + 1))

    # 2. High-elevation & inland lakes via geodetic bounding box + flat surface elevation match
    inland_lakes = (
        # Lake Tahoe (~6,225 ft MSL)
        (38.930, 39.255, -120.175, -119.930, 6212.0, 6242.0),
        # Folsom Lake (~430-466 ft MSL)
        (38.700, 38.800, -121.185, -121.050, 380.0, 475.0),
        # Lake Berryessa (~430-445 ft MSL)
        (38.495, 38.675, -122.305, -122.155, 415.0, 460.0),
        # San Luis Reservoir (~480-544 ft MSL)
        (37.020, 37.120, -121.185, -121.055, 460.0, 560.0),
    )
    for la0, la1, lo0, lo1, zmin, zmax in inland_lakes:
        box = (LAT >= la0) & (LAT <= la1) & (LON >= lo0) & (LON <= lo1)
        flat_lake = box & (elev_ft >= zmin) & (elev_ft <= zmax)
        water[flat_lake] = 1

    return water


def _apply_segment_pad(
    elev: np.ndarray,
    water: np.ndarray,
    lats: np.ndarray,
    lons: np.ndarray,
    lat1: float,
    lon1: float,
    lat2: float,
    lon2: float,
    target_elev_ft: float,
    core_m: float,
    outer_m: float,
) -> None:
    """Apply a tight runway/strip-aligned cosine flattening pad and clear water_mask inside core."""
    mid_lat = 0.5 * (lat1 + lat2)
    m_per_deg_lat = 110992.0
    m_per_deg_lon = 111320.0 * max(0.2, math.cos(math.radians(mid_lat)))

    pad_lat = (outer_m + 500.0) / m_per_deg_lat
    pad_lon = (outer_m + 500.0) / m_per_deg_lon
    i0 = max(0, int(np.searchsorted(lats, min(lat1, lat2) - pad_lat, side="left")))
    i1 = min(len(lats), int(np.searchsorted(lats, max(lat1, lat2) + pad_lat, side="right")))
    j0 = max(0, int(np.searchsorted(lons, min(lon1, lon2) - pad_lon, side="left")))
    j1 = min(len(lons), int(np.searchsorted(lons, max(lon1, lon2) + pad_lon, side="right")))
    if i0 >= i1 or j0 >= j1:
        return

    sub_lon, sub_lat = np.meshgrid(lons[j0:j1], lats[i0:i1])
    pe = (sub_lon - lon1) * m_per_deg_lon
    pn = (sub_lat - lat1) * m_per_deg_lat
    de = (lon2 - lon1) * m_per_deg_lon
    dn = (lat2 - lat1) * m_per_deg_lat
    seg2 = de * de + dn * dn
    if seg2 > 1e-6:
        t = np.clip((pe * de + pn * dn) / seg2, 0.0, 1.0)
        dist_m = np.hypot(pe - t * de, pn - t * dn)
    else:
        dist_m = np.hypot(pe, pn)

    blend = np.where(
        dist_m <= core_m,
        1.0,
        np.where(
            dist_m >= outer_m,
            0.0,
            0.5 * (1.0 + np.cos(math.pi * (dist_m - core_m) / max(1.0, outer_m - core_m))),
        ),
    )
    sub_elev = elev[i0:i1, j0:j1]
    elev[i0:i1, j0:j1] = (sub_elev * (1.0 - blend) + target_elev_ft * blend).astype(np.float32)
    water[i0:i1, j0:j1] = np.where(dist_m <= core_m, 0, water[i0:i1, j0:j1])


def apply_airport_and_field_pads(
    elev: np.ndarray,
    water: np.ndarray,
    airports: dict[str, Airport],
    emergency_fields: tuple[EmergencyField, ...],
) -> tuple[EmergencyField, ...]:
    """Flatten tight runway-aligned pads for all 23 airports & 16 emergency fields."""
    lats = np.linspace(LAT_MIN, LAT_MAX, elev.shape[0], dtype=np.float64)
    lons = np.linspace(LON_MIN, LON_MAX, elev.shape[1], dtype=np.float64)

    # 1. Emergency fields first (airports take precedence if adjacent, e.g. EF_PAO_BAYLANDS near KPAO)
    for ef in emergency_fields:
        half_m = 0.5 * ef.length_ft * M_PER_FT
        ue, un = heading_to_unit_en(ef.heading_true_deg)
        lat1, lon1 = enu_to_latlon(-half_m * ue, -half_m * un, ef.lat_deg, ef.lon_deg)
        lat2, lon2 = enu_to_latlon(half_m * ue, half_m * un, ef.lat_deg, ef.lon_deg)
        _apply_segment_pad(
            elev, water, lats, lons, lat1, lon1, lat2, lon2,
            target_elev_ft=ef.elevation_ft, core_m=550.0, outer_m=1250.0,
        )

    # 2. All 23 airports (every runway segment + ramp PARK_1 node, tight 1.4 km taper)
    for ap in airports.values():
        for rwy in ap.runways.values():
            _apply_segment_pad(
                elev, water, lats, lons,
                rwy.end_a.lat_deg, rwy.end_a.lon_deg,
                rwy.end_b.lat_deg, rwy.end_b.lon_deg,
                target_elev_ft=ap.elevation_ft, core_m=550.0, outer_m=1400.0,
            )
        park = ap.nodes.get("PARK_1")
        if park is not None:
            _apply_segment_pad(
                elev, water, lats, lons,
                park.lat_deg, park.lon_deg,
                ap.ref_lat_deg, ap.ref_lon_deg,
                target_elev_ft=ap.elevation_ft, core_m=450.0, outer_m=1150.0,
            )

    # Sync each emergency field's declared elevation_ft to exact grid value
    tmp_grid = TerrainGrid(LAT_MIN, LAT_MAX, LON_MIN, LON_MAX, elev, emergency_fields, water)
    return tuple(
        EmergencyField(
            id=ef.id,
            name=ef.name,
            lat_deg=ef.lat_deg,
            lon_deg=ef.lon_deg,
            elevation_ft=round(tmp_grid.elevation_ft(ef.lat_deg, ef.lon_deg), 1),
            heading_true_deg=ef.heading_true_deg,
            length_ft=ef.length_ft,
            width_ft=ef.width_ft,
            surface=ef.surface,
        )
        for ef in emergency_fields
    )


def build_and_save_norcal_dem(
    out_dir: Path | None = None,
    offline: bool = False,
    cache_dir: Path | None = None,
) -> TerrainGrid:
    """Build real SRTM/USGS DEM (or deterministic offline fallback) and save `.npz` + `.json`."""
    terrain_dir = out_dir or (REPO_ROOT / "data" / "terrain")
    airports = build_norcal_airports()

    if cache_dir is None:
        env_cache = os.environ.get("LEFTSEAT_DEM_CACHE_DIR")
        if env_cache:
            cache_dir = Path(env_cache)
        else:
            cache_dir = Path.home() / ".cache" / "leftseat-dem-tiles"

    elev_ft: np.ndarray | None = None
    if not offline:
        try:
            elev_ft = fetch_terrarium_dem_grid(zoom=TILE_ZOOM, cache_dir=cache_dir)
        except Exception as exc:
            print(f"[build_norcal_dem] Terrarium fetch unavailable ({exc}); using offline fallback.", file=sys.stderr)

    if elev_ft is not None:
        lats = np.linspace(LAT_MIN, LAT_MAX, N_LAT, dtype=np.float64)
        lons = np.linspace(LON_MIN, LON_MAX, N_LON, dtype=np.float64)
        water = build_water_mask(elev_ft, lats, lons)
        # Flatten ocean/bay bathymetry (Terrarium stores negative seabed depth) to 0.0 ft MSL sea level
        sea_water = (water != 0) & (elev_ft < 100.0)
        elev_ft[sea_water] = 0.0
        # Clamp inland dry land above -25 ft (real Sacramento Delta lowlands sit around -15..+5 ft)
        dry = water == 0
        elev_ft[dry] = np.maximum(elev_ft[dry], -25.0)
        # Keep Lake Tahoe water surface crisp at 6,225 ft MSL
        tahoe_water = (water != 0) & (elev_ft >= 6200.0) & (elev_ft <= 6260.0)
        elev_ft[tahoe_water] = 6225.0
        synced_fields = apply_airport_and_field_pads(elev_ft, water, airports, DEFAULT_EMERGENCY_FIELDS)
        grid = TerrainGrid(
            lat_min_deg=LAT_MIN,
            lat_max_deg=LAT_MAX,
            lon_min_deg=LON_MIN,
            lon_max_deg=LON_MAX,
            elev_ft_grid=elev_ft,
            emergency_fields=synced_fields,
            water_mask=water,
        )
    else:
        pads = [(ap.ref_lat_deg, ap.ref_lon_deg, ap.elevation_ft) for ap in airports.values()]
        grid = build_norcal_terrain_grid(airport_flattening=pads)

    npz_path = terrain_dir / "norcal_srtm.npz"
    fields_path = terrain_dir / "emergency_fields.json"
    grid.save(npz_path, fields_path, quantize_int16=True)
    return grid


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build LeftSeat Phase 8 real SRTM/USGS DEM")
    parser.add_argument("--offline", action="store_true", help="Skip network tile fetch and build offline fallback")
    parser.add_argument("--out-dir", type=Path, help="Output terrain directory (default: data/terrain)")
    parser.add_argument("--cache-dir", type=Path, help="Local tile cache directory")
    args = parser.parse_args(argv)

    grid = build_and_save_norcal_dem(out_dir=args.out_dir, offline=args.offline, cache_dir=args.cache_dir)
    out_dir = args.out_dir or (REPO_ROOT / "data" / "terrain")
    npz_size = (out_dir / "norcal_srtm.npz").stat().st_size

    print(
        f"Built NorCal DEM: shape={grid.elev_ft_grid.shape}, "
        f"bounds=[{grid.lat_min_deg}..{grid.lat_max_deg}N, {grid.lon_min_deg}..{grid.lon_max_deg}W], "
        f"elev=[{float(grid.elev_ft_grid.min()):.0f}..{float(grid.elev_ft_grid.max()):.0f}] ft, "
        f"water_cells={int(grid.water_mask.sum()) if grid.water_mask is not None else 0}, "
        f"emergency_fields={len(grid.emergency_fields)}, "
        f"file_size={npz_size / 1024.0:.1f} KB"
    )
    spot_checks = [
        ("Pacific Ocean", 37.50, -122.80),
        ("SF Bay", 37.68, -122.28),
        ("Sacramento Delta", 38.05, -121.55),
        ("Santa Cruz Mtns (Loma Prieta)", 37.1108, -121.8442),
        ("Mt. Diablo", 37.8816, -121.9142),
        ("Lake Tahoe", 39.09, -120.04),
        ("Sierra Crest (Desolation)", 38.86, -120.14),
    ]
    for label, lat, lon in spot_checks:
        print(
            f"  {label:30s}: {grid.elevation_ft(lat, lon):7.1f} ft | "
            f"is_water={grid.is_water(lat, lon)} | slope={grid.slope_deg(lat, lon):.1f} deg"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
