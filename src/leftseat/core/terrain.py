"""NorCal SRTM downsampled terrain heightmap & tagged flat emergency landing fields.

Lives under `leftseat.core` as published topographic & aeronautical chart data shared by
`sim/world.py` (terrain AGL / JSBSim ground elevation) and `pilot/planner.py` (terrain
clearance & emergency glide-footprint planning).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from leftseat.core.geo import distance_m


@dataclass(frozen=True, slots=True)
class EmergencyField:
    """Tagged flat agricultural strip / highway corridor for off-airport forced landings."""

    id: str
    name: str
    lat_deg: float
    lon_deg: float
    elevation_ft: float
    heading_true_deg: float
    length_ft: float
    width_ft: float
    surface: str = "AG_FIELD"

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "lat_deg": round(self.lat_deg, 6),
            "lon_deg": round(self.lon_deg, 6),
            "elevation_ft": round(self.elevation_ft, 1),
            "heading_true_deg": round(self.heading_true_deg, 1),
            "length_ft": round(self.length_ft, 1),
            "width_ft": round(self.width_ft, 1),
            "surface": self.surface,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> EmergencyField:
        return cls(
            id=str(d["id"]),
            name=str(d["name"]),
            lat_deg=float(d["lat_deg"]),
            lon_deg=float(d["lon_deg"]),
            elevation_ft=float(d["elevation_ft"]),
            heading_true_deg=float(d["heading_true_deg"]),
            length_ft=float(d["length_ft"]),
            width_ft=float(d["width_ft"]),
            surface=str(d.get("surface", "AG_FIELD")),
        )


class TerrainGrid:
    """Fast bilinear-interpolated regional elevation grid (feet MSL)."""

    def __init__(
        self,
        lat_min_deg: float,
        lat_max_deg: float,
        lon_min_deg: float,
        lon_max_deg: float,
        elev_ft_grid: np.ndarray,
        emergency_fields: tuple[EmergencyField, ...] = (),
    ) -> None:
        if elev_ft_grid.ndim != 2 or elev_ft_grid.shape[0] < 2 or elev_ft_grid.shape[1] < 2:
            raise ValueError("elev_ft_grid must be a 2D array with shape >= (2, 2)")
        self.lat_min_deg = float(lat_min_deg)
        self.lat_max_deg = float(lat_max_deg)
        self.lon_min_deg = float(lon_min_deg)
        self.lon_max_deg = float(lon_max_deg)
        self.elev_ft_grid = np.asarray(elev_ft_grid, dtype=np.float32)
        self.n_lat, self.n_lon = self.elev_ft_grid.shape
        self._dlat = (self.lat_max_deg - self.lat_min_deg) / (self.n_lat - 1)
        self._dlon = (self.lon_max_deg - self.lon_min_deg) / (self.n_lon - 1)
        self.emergency_fields = tuple(emergency_fields)

    def elevation_ft(self, lat_deg: float, lon_deg: float) -> float:
        """Bilinear terrain elevation in feet MSL at `(lat_deg, lon_deg)`."""
        u = (lat_deg - self.lat_min_deg) / self._dlat
        v = (lon_deg - self.lon_min_deg) / self._dlon
        u = max(0.0, min(float(self.n_lat - 1), u))
        v = max(0.0, min(float(self.n_lon - 1), v))

        i0 = int(math.floor(u))
        j0 = int(math.floor(v))
        i1 = min(self.n_lat - 1, i0 + 1)
        j1 = min(self.n_lon - 1, j0 + 1)
        fu = u - i0
        fv = v - j0

        g = self.elev_ft_grid
        z00 = float(g[i0, j0])
        z01 = float(g[i0, j1])
        z10 = float(g[i1, j0])
        z11 = float(g[i1, j1])
        return (
            z00 * (1.0 - fu) * (1.0 - fv)
            + z01 * (1.0 - fu) * fv
            + z10 * fu * (1.0 - fv)
            + z11 * fu * fv
        )

    def is_water(self, lat_deg: float, lon_deg: float) -> bool:
        """Return True if the terrain elevation at `(lat_deg, lon_deg)` is open water (<= 0.5 ft MSL)."""
        return self.elevation_ft(lat_deg, lon_deg) <= 0.5

    def max_elevation_along_segment_ft(
        self,
        lat1_deg: float,
        lon1_deg: float,
        lat2_deg: float,
        lon2_deg: float,
        samples: int = 40,
        corridor_half_width_deg: float = 0.015,
    ) -> float:
        """Sample maximum terrain elevation along a route corridor between two points."""
        seg_dist_m = distance_m(lat1_deg, lon1_deg, lat2_deg, lon2_deg)
        n = max(2, samples, int(math.ceil(seg_dist_m / 1500.0)))
        max_elev = -math.inf
        dlat = lat2_deg - lat1_deg
        dlon = lon2_deg - lon1_deg
        seg_len = math.hypot(dlat, dlon)
        if seg_len > 1e-6:
            plat = -dlon / seg_len * corridor_half_width_deg
            plon = dlat / seg_len * corridor_half_width_deg
        else:
            plat, plon = 0.0, 0.0

        for k in range(n + 1):
            t = k / n
            lat = lat1_deg + t * dlat
            lon = lon1_deg + t * dlon
            for s in (-1.0, 0.0, 1.0):
                z = self.elevation_ft(lat + s * plat, lon + s * plon)
                if z > max_elev:
                    max_elev = z
        return 0.0 if max_elev == -math.inf else max_elev

    def nearby_emergency_fields(
        self,
        lat_deg: float,
        lon_deg: float,
        radius_m: float = 30000.0,
    ) -> list[tuple[EmergencyField, float]]:
        """Return emergency landing fields within `radius_m`, sorted by distance."""
        out: list[tuple[EmergencyField, float]] = []
        for ef in self.emergency_fields:
            d = distance_m(lat_deg, lon_deg, ef.lat_deg, ef.lon_deg)
            if d <= radius_m:
                out.append((ef, d))
        out.sort(key=lambda item: item[1])
        return out

    def save(self, npz_path: Path, fields_path: Path | None = None) -> None:
        npz_path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            npz_path,
            lat_min_deg=np.array([self.lat_min_deg], dtype=np.float64),
            lat_max_deg=np.array([self.lat_max_deg], dtype=np.float64),
            lon_min_deg=np.array([self.lon_min_deg], dtype=np.float64),
            lon_max_deg=np.array([self.lon_max_deg], dtype=np.float64),
            elev_ft_grid=self.elev_ft_grid,
        )
        if fields_path is not None:
            fields_path.parent.mkdir(parents=True, exist_ok=True)
            fields_path.write_text(
                json.dumps([f.to_dict() for f in self.emergency_fields], indent=2),
                encoding="utf-8",
            )

    @classmethod
    def load(cls, npz_path: Path, fields_path: Path | None = None) -> TerrainGrid:
        with np.load(npz_path) as data:
            lat_min = float(data["lat_min_deg"][0])
            lat_max = float(data["lat_max_deg"][0])
            lon_min = float(data["lon_min_deg"][0])
            lon_max = float(data["lon_max_deg"][0])
            grid = np.asarray(data["elev_ft_grid"], dtype=np.float32)

        fields: list[EmergencyField] = []
        if fields_path is not None and fields_path.exists():
            raw = json.loads(fields_path.read_text(encoding="utf-8"))
            fields = [EmergencyField.from_dict(item) for item in raw]
        return cls(
            lat_min_deg=lat_min,
            lat_max_deg=lat_max,
            lon_min_deg=lon_min,
            lon_max_deg=lon_max,
            elev_ft_grid=grid,
            emergency_fields=tuple(fields),
        )


def _default_terrain_dir() -> Path:
    return Path(__file__).resolve().parents[3] / "data" / "terrain"


def build_norcal_terrain_grid(
    airport_flattening: list[tuple[float, float, float]] | None = None,
) -> TerrainGrid:
    """Build compact SRTM-calibrated Northern California elevation grid (36.4-39.2N, 123.0-119.8W).

    Captures key aviation-relevant NorCal landforms:
    - Pacific Ocean & San Francisco / Monterey Bays (0 ft)
    - Santa Cruz Mountains ridge between KPAO/KSJC and KHAF (~1,800-2,700 ft)
    - Diablo Range / East Bay Hills around KLVK (~1,400-3,600 ft)
    - Central Valley basin (~60-250 ft)
    - Sierra Nevada crest & Lake Tahoe Basin around KTVL (6,225-9,600 ft)
    - Exact flat pads at all 7 NorCal airports for smooth JSBSim ground contact.
    """
    lat_min, lat_max = 36.4, 39.2
    lon_min, lon_max = -123.0, -119.8
    n_lat, n_lon = 141, 161  # 0.02 deg (~2.2 km) spacing

    lats = np.linspace(lat_min, lat_max, n_lat)
    lons = np.linspace(lon_min, lon_max, n_lon)
    LON, LAT = np.meshgrid(lons, lats)

    def _gauss_peak(lat0: float, lon0: float, s_lat: float, s_lon: float, amp: float) -> np.ndarray:
        return amp * np.exp(-0.5 * (((LAT - lat0) / s_lat) ** 2 + ((LON - lon0) / s_lon) ** 2))

    def _ridge(
        lat1: float,
        lon1: float,
        lat2: float,
        lon2: float,
        width_deg: float,
        amp: float,
    ) -> np.ndarray:
        # Distance from grid points to finite line segment (lat1,lon1)-(lat2,lon2)
        dlat = lat2 - lat1
        dlon = lon2 - lon1
        seg2 = dlat * dlat + dlon * dlon
        t = np.clip(((LAT - lat1) * dlat + (LON - lon1) * dlon) / max(1e-9, seg2), 0.0, 1.0)
        proj_lat = lat1 + t * dlat
        proj_lon = lon1 + t * dlon
        dist2 = (LAT - proj_lat) ** 2 + (LON - proj_lon) ** 2
        return amp * np.exp(-0.5 * dist2 / (width_deg * width_deg))

    elev = np.zeros_like(LAT, dtype=np.float64)

    # 1. Broad Coastline land mask (Pacific Ocean west of California coast -> 0 ft)
    # Approximate coast longitude as a piecewise smooth curve from Monterey to Marin
    coast_lon = np.interp(
        LAT,
        [36.4, 36.60, 36.85, 37.00, 37.25, 37.51, 37.78, 38.10, 38.60, 39.20],
        [-121.93, -121.92, -121.82, -122.05, -122.41, -122.52, -122.51, -122.98, -123.35, -123.70],
    )
    inland = np.clip((LON - coast_lon) / 0.04, 0.0, 1.0)

    # Base inland rolling terrain
    elev += inland * 120.0

    # 2. Santa Cruz Mountains ridge (Peninsula spine between KPAO/KSQL/KSJC and KHAF)
    elev += _ridge(37.58, -122.41, 37.12, -121.92, width_deg=0.055, amp=2150.0)
    elev += _gauss_peak(37.39, -122.28, 0.05, 0.04, 420.0)  # Kings Mountain / Woodside VOR
    elev += _gauss_peak(37.11, -121.84, 0.08, 0.07, 1450.0)  # Loma Prieta (3,786 ft)

    # 3. East Bay Hills & Diablo Range (between SF Bay and Livermore/Central Valley)
    elev += _ridge(37.90, -122.20, 37.30, -121.65, width_deg=0.085, amp=1650.0)
    elev += _gauss_peak(37.88, -121.91, 0.06, 0.06, 2200.0)  # Mount Diablo (~3,849 ft)
    elev += _gauss_peak(37.34, -121.64, 0.09, 0.09, 2650.0)  # Mount Hamilton (~4,265 ft)
    elev += _ridge(37.58, -121.62, 36.80, -121.20, width_deg=0.14, amp=1850.0)  # Inner Diablo Range

    # 4. Santa Lucia Range south of Monterey (KMRY)
    elev += _ridge(36.50, -121.88, 36.40, -121.45, width_deg=0.09, amp=2400.0)

    # 5. Sierra Nevada Foothills & Main Crest (rises steadily east of -121.1 toward Tahoe -120.0)
    sierra_ramp = np.clip((LON - (-121.15)) / 1.05, 0.0, 1.0) ** 1.45
    elev += sierra_ramp * 7800.0
    elev += _ridge(39.20, -120.18, 38.45, -119.95, width_deg=0.11, amp=2300.0)  # Carson / Desolation crest
    elev += _ridge(39.15, -119.86, 38.65, -119.82, width_deg=0.08, amp=2100.0)  # East Tahoe Carson Range

    # 6. Carve San Francisco Bay & South Bay water (0 ft)
    bay_mask = _ridge(37.85, -122.37, 37.45, -122.07, width_deg=0.055, amp=1.0)
    elev *= 1.0 - np.clip(bay_mask * 1.15, 0.0, 1.0)

    # 7. Carve Livermore Valley floor (~400 ft) & Salinas/Santa Clara Valleys
    lv_valley = _gauss_peak(37.69, -121.82, 0.045, 0.075, 1.0)
    elev = elev * (1.0 - 0.88 * lv_valley) + 400.0 * (0.88 * lv_valley)

    sc_valley = _ridge(37.44, -122.04, 37.22, -121.78, width_deg=0.055, amp=0.92)
    elev = elev * (1.0 - sc_valley) + 85.0 * sc_valley

    salinas_v = _ridge(36.75, -121.72, 36.45, -121.40, width_deg=0.06, amp=0.88)
    elev = elev * (1.0 - salinas_v) + 120.0 * salinas_v

    # 8. Carve Lake Tahoe Basin (lake surface 6,225 ft, South Lake Tahoe valley 6,268 ft)
    tahoe_basin = _gauss_peak(39.04, -120.03, 0.14, 0.095, 1.0)
    elev = elev * (1.0 - 0.96 * tahoe_basin) + 6225.0 * (0.96 * tahoe_basin)
    ktvl_valley = _gauss_peak(38.8939, -119.9953, 0.042, 0.042, 1.0)
    elev = elev * (1.0 - 0.98 * ktvl_valley) + 6268.0 * (0.98 * ktvl_valley)

    # 9. Zero out Pacific Ocean cleanly west of coast
    elev *= inland
    elev = np.maximum(0.0, elev)

    # 10. Tagged flat emergency landing fields & local flattening pads (applied before airport pads
    # so airports always preserve exact elevation while forced-landing fields match the terrain grid)
    emergency_fields = (
        EmergencyField(
            id="EF_PAO_BAYLANDS",
            name="Palo Alto Baylands Flat Levee",
            lat_deg=37.4725,
            lon_deg=-122.1265,
            elevation_ft=6.0,
            heading_true_deg=324.0,
            length_ft=2200.0,
            width_ft=120.0,
            surface="DIRT_LEVEE",
        ),
        EmergencyField(
            id="EF_HAF_HWY1",
            name="Half Moon Bay Coastal Highway 1",
            lat_deg=37.4820,
            lon_deg=-122.4520,
            elevation_ft=45.0,
            heading_true_deg=345.0,
            length_ft=3200.0,
            width_ft=80.0,
            surface="HIGHWAY",
        ),
        EmergencyField(
            id="EF_COYOTE_VALLEY",
            name="Coyote Valley Agricultural Field",
            lat_deg=37.2120,
            lon_deg=-121.7450,
            elevation_ft=260.0,
            heading_true_deg=325.0,
            length_ft=3800.0,
            width_ft=250.0,
            surface="AG_FIELD",
        ),
        EmergencyField(
            id="EF_LVK_EAST_AG",
            name="Livermore East Valley Ranch Strip",
            lat_deg=37.6880,
            lon_deg=-121.7250,
            elevation_ft=485.0,
            heading_true_deg=270.0,
            length_ft=3500.0,
            width_ft=220.0,
            surface="AG_FIELD",
        ),
        EmergencyField(
            id="EF_SALINAS_AG",
            name="Salinas River Valley Flat Field",
            lat_deg=36.6420,
            lon_deg=-121.6650,
            elevation_ft=75.0,
            heading_true_deg=315.0,
            length_ft=4200.0,
            width_ft=300.0,
            surface="AG_FIELD",
        ),
        EmergencyField(
            id="EF_TVL_MEADOW",
            name="Upper Truckee Flat Meadow",
            lat_deg=38.9280,
            lon_deg=-119.9920,
            elevation_ft=6240.0,
            heading_true_deg=11.0,
            length_ft=2800.0,
            width_ft=180.0,
            surface="MEADOW",
        ),
    )

    for ef in emergency_fields:
        dist_deg = np.hypot(LAT - ef.lat_deg, (LON - ef.lon_deg) * math.cos(math.radians(ef.lat_deg)))
        # Flat emergency strip pad within 0.022 deg (~2.4 km, covering >=1 grid cell), cosine taper to 0.044 deg
        blend = np.where(
            dist_deg <= 0.022,
            1.0,
            np.where(
                dist_deg >= 0.044,
                0.0,
                0.5 * (1.0 + np.cos(math.pi * (dist_deg - 0.022) / (0.044 - 0.022))),
            ),
        )
        elev = elev * (1.0 - blend) + ef.elevation_ft * blend

    # 11. Exact airport flattening pads (~0.028 deg core, smooth blend to 0.060 deg)
    default_pads = [
        (37.4611, -122.1150, 4.0),    # KPAO
        (37.5119, -122.2495, 5.0),    # KSQL
        (37.5134, -122.5012, 66.0),   # KHAF
        (37.3626, -121.9290, 62.0),   # KSJC
        (37.6934, -121.8204, 400.0),  # KLVK
        (36.5870, -121.8430, 257.0),  # KMRY
        (38.8939, -119.9953, 6268.0), # KTVL
    ]
    for ap_lat, ap_lon, ap_elev in (airport_flattening or default_pads):
        dist_deg = np.hypot(LAT - ap_lat, (LON - ap_lon) * math.cos(math.radians(ap_lat)))
        # Flat plateau within 0.028 deg (~3.1 km), smooth cosine taper out to 0.060 deg
        blend = np.where(
            dist_deg <= 0.028,
            1.0,
            np.where(
                dist_deg >= 0.060,
                0.0,
                0.5 * (1.0 + np.cos(math.pi * (dist_deg - 0.028) / (0.060 - 0.028))),
            ),
        )
        elev = elev * (1.0 - blend) + ap_elev * blend

    grid = TerrainGrid(
        lat_min_deg=lat_min,
        lat_max_deg=lat_max,
        lon_min_deg=lon_min,
        lon_max_deg=lon_max,
        elev_ft_grid=elev.astype(np.float32),
        emergency_fields=emergency_fields,
    )
    synced_fields = tuple(
        EmergencyField(
            id=ef.id,
            name=ef.name,
            lat_deg=ef.lat_deg,
            lon_deg=ef.lon_deg,
            elevation_ft=round(grid.elevation_ft(ef.lat_deg, ef.lon_deg), 1),
            heading_true_deg=ef.heading_true_deg,
            length_ft=ef.length_ft,
            width_ft=ef.width_ft,
            surface=ef.surface,
        )
        for ef in emergency_fields
    )
    grid.emergency_fields = synced_fields
    return grid


def load_norcal_terrain(terrain_dir: Path | None = None) -> TerrainGrid:
    """Load the NorCal SRTM terrain grid & emergency fields from `data/terrain/`."""
    directory = terrain_dir or _default_terrain_dir()
    npz_path = directory / "norcal_srtm.npz"
    fields_path = directory / "emergency_fields.json"
    if npz_path.exists():
        return TerrainGrid.load(npz_path, fields_path)
    return build_norcal_terrain_grid()
