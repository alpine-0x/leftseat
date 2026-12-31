"""Charted 3D Class B, Class C, and Restricted Airspace volumes (Zero-Cheat shared chart data).

Lives under `leftseat.core` so both `sim/` (WorldModel, CheckrideExaminer, AtcEngine),
`pilot/` (3D A* XC planner, dynamic airspace rerouting), `server/`, and `web/` share
the exact same published FAA sectional/terminal airspace shelves.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Any

import numpy as np

from leftseat.core.airport import Airport
from leftseat.core.geo import (
    _wgs84_radii,
    distance_m,
    latlon_to_enu_m,
    point_to_segment_distance_m,
    wgs84_deg_to_m_scales,
    wrap_360,
)
from leftseat.core.nav import M_PER_NM


class AirspaceClass(str, Enum):
    """FAA regulatory airspace classification."""

    B = "B"
    C = "C"
    D = "D"
    RESTRICTED = "RESTRICTED"


def _azimuth_in_arc(az_deg: float, start_deg: float, end_deg: float) -> bool:
    """Return True if true bearing `az_deg` lies in clockwise arc `[start_deg, end_deg]`."""
    span = (end_deg - start_deg) % 360.0
    if span < 1e-6:
        return True
    rel = (az_deg - start_deg) % 360.0
    return rel <= span + 1e-6


def _point_in_polygon_2d(
    e_m: float,
    n_m: float,
    poly_en: tuple[tuple[float, float], ...],
    lateral_pad_m: float = 0.0,
) -> bool:
    """Ray-casting point-in-polygon with optional outward lateral padding (meters)."""
    n_pts = len(poly_en)
    if n_pts < 3:
        return False
    inside = False
    j = n_pts - 1
    for i in range(n_pts):
        ei, ni = poly_en[i]
        ej, nj = poly_en[j]
        if ((ni > n_m) != (nj > n_m)) and (
            e_m < (ej - ei) * (n_m - ni) / (nj - ni + 1e-12) + ei
        ):
            inside = not inside
        j = i
    if inside:
        return True
    if lateral_pad_m <= 0.0:
        return False
    for i in range(n_pts):
        e1, n1 = poly_en[i]
        e2, n2 = poly_en[(i + 1) % n_pts]
        if point_to_segment_distance_m(e_m, n_m, e1, n1, e2, n2) <= lateral_pad_m:
            return True
    return False


@dataclass(frozen=True, slots=True)
class AirspaceShelf:
    """Single 3D airspace volume (annular sector or geodetic polygon with floor & ceiling)."""

    id: str
    name: str
    airspace_class: AirspaceClass
    primary_icao: str | None = None
    floor_msl_ft: float = 0.0
    ceiling_msl_ft: float = 10000.0
    floor_is_surface: bool = False
    center_lat_deg: float = 0.0
    center_lon_deg: float = 0.0
    inner_radius_nm: float = 0.0
    outer_radius_nm: float = 0.0
    azimuth_start_deg: float | None = None
    azimuth_end_deg: float | None = None
    polygon_latlon: tuple[tuple[float, float], ...] = ()

    def contains_2d(self, lat_deg: float, lon_deg: float, lateral_pad_m: float = 0.0) -> bool:
        """Return True if `(lat_deg, lon_deg)` lies inside this shelf's 2D footprint."""
        if self.polygon_latlon:
            c_lat = self.center_lat_deg or self.polygon_latlon[0][0]
            c_lon = self.center_lon_deg or self.polygon_latlon[0][1]
            e_pt, n_pt = latlon_to_enu_m(lat_deg, lon_deg, c_lat, c_lon)
            poly_en = tuple(
                latlon_to_enu_m(plat, plon, c_lat, c_lon)
                for plat, plon in self.polygon_latlon
            )
            return _point_in_polygon_2d(e_pt, n_pt, poly_en, lateral_pad_m=lateral_pad_m)

        e_m, n_m = latlon_to_enu_m(lat_deg, lon_deg, self.center_lat_deg, self.center_lon_deg)
        r_m = math.hypot(e_m, n_m)
        inner_m = max(0.0, self.inner_radius_nm * M_PER_NM - lateral_pad_m)
        outer_m = self.outer_radius_nm * M_PER_NM + lateral_pad_m
        if r_m < inner_m - 1e-6 or r_m > outer_m + 1e-6:
            return False
        if self.azimuth_start_deg is None or self.azimuth_end_deg is None or r_m < 1e-3:
            return True
        az = wrap_360(math.degrees(math.atan2(e_m, n_m)))
        if lateral_pad_m <= 0.0:
            return _azimuth_in_arc(az, self.azimuth_start_deg, self.azimuth_end_deg)
        span = (self.azimuth_end_deg - self.azimuth_start_deg) % 360.0
        ang_pad_deg = math.degrees(lateral_pad_m / max(400.0, r_m))
        if span + 2.0 * ang_pad_deg >= 359.5:
            return True
        return _azimuth_in_arc(
            az,
            wrap_360(self.azimuth_start_deg - ang_pad_deg),
            wrap_360(self.azimuth_end_deg + ang_pad_deg),
        )

    def contains_alt(self, alt_msl_ft: float, vertical_pad_ft: float = 0.0) -> bool:
        """Return True if `alt_msl_ft` falls inside this shelf's vertical bounds."""
        if alt_msl_ft > self.ceiling_msl_ft + vertical_pad_ft:
            return False
        if self.floor_is_surface:
            return True
        return alt_msl_ft >= (self.floor_msl_ft - vertical_pad_ft)

    def contains_3d(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_msl_ft: float,
        lateral_pad_m: float = 0.0,
        vertical_pad_ft: float = 0.0,
    ) -> bool:
        """Return True if 3D point `(lat, lon, alt_msl_ft)` penetrates this shelf."""
        if not self.contains_alt(alt_msl_ft, vertical_pad_ft=vertical_pad_ft):
            return False
        return self.contains_2d(lat_deg, lon_deg, lateral_pad_m=lateral_pad_m)

    def horizontal_distance_m(self, lat_deg: float, lon_deg: float) -> float:
        """Approximate horizontal distance (m) from `(lat, lon)` to shelf boundary (0 if inside)."""
        if self.contains_2d(lat_deg, lon_deg, lateral_pad_m=0.0):
            return 0.0
        if self.polygon_latlon:
            c_lat = self.center_lat_deg or self.polygon_latlon[0][0]
            c_lon = self.center_lon_deg or self.polygon_latlon[0][1]
            e_pt, n_pt = latlon_to_enu_m(lat_deg, lon_deg, c_lat, c_lon)
            poly_en = tuple(
                latlon_to_enu_m(plat, plon, c_lat, c_lon)
                for plat, plon in self.polygon_latlon
            )
            best = float("inf")
            for i in range(len(poly_en)):
                e1, n1 = poly_en[i]
                e2, n2 = poly_en[(i + 1) % len(poly_en)]
                d = point_to_segment_distance_m(e_pt, n_pt, e1, n1, e2, n2)
                if d < best:
                    best = d
            return best

        e_m, n_m = latlon_to_enu_m(lat_deg, lon_deg, self.center_lat_deg, self.center_lon_deg)
        r_m = math.hypot(e_m, n_m)
        inner_m = self.inner_radius_nm * M_PER_NM
        outer_m = self.outer_radius_nm * M_PER_NM
        if self.azimuth_start_deg is None or self.azimuth_end_deg is None:
            if r_m < inner_m:
                return inner_m - r_m
            return max(0.0, r_m - outer_m)
        # Sector distance: check radial gap if within arc, else distance to radial boundary segments
        az = wrap_360(math.degrees(math.atan2(e_m, n_m)))
        if _azimuth_in_arc(az, self.azimuth_start_deg, self.azimuth_end_deg):
            if r_m < inner_m:
                return inner_m - r_m
            return max(0.0, r_m - outer_m)
        best = float("inf")
        for edge_az in (self.azimuth_start_deg, self.azimuth_end_deg):
            rad = math.radians(edge_az)
            ue, un = math.sin(rad), math.cos(rad)
            d = point_to_segment_distance_m(
                e_m, n_m, inner_m * ue, inner_m * un, outer_m * ue, outer_m * un
            )
            if d < best:
                best = d
        return best

    def segment_penetrates_3d(
        self,
        lat1_deg: float,
        lon1_deg: float,
        alt1_msl_ft: float,
        lat2_deg: float,
        lon2_deg: float,
        alt2_msl_ft: float,
        samples: int = 24,
        lateral_pad_m: float = 0.0,
        vertical_pad_ft: float = 0.0,
    ) -> bool:
        """Return True if 3D line segment penetrates this shelf."""
        min_alt = min(alt1_msl_ft, alt2_msl_ft)
        max_alt = max(alt1_msl_ft, alt2_msl_ft)
        if min_alt > self.ceiling_msl_ft + vertical_pad_ft:
            return False
        if (not self.floor_is_surface) and max_alt < (self.floor_msl_ft - vertical_pad_ft):
            return False
        seg_len_m = distance_m(lat1_deg, lon1_deg, lat2_deg, lon2_deg)
        # Ensure sampling step <= ~1.2 km so long segments cannot skip across 2.6 nm Restricted zones
        n = max(2, int(samples), min(250, int(math.ceil(seg_len_m / 1200.0))))
        for k in range(n + 1):
            f = k / n
            la = lat1_deg + f * (lat2_deg - lat1_deg)
            lo = lon1_deg + f * (lon2_deg - lon1_deg)
            al = alt1_msl_ft + f * (alt2_msl_ft - alt1_msl_ft)
            if self.contains_3d(
                la, lo, al, lateral_pad_m=lateral_pad_m, vertical_pad_ft=vertical_pad_ft
            ):
                return True
        return False

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "airspace_class": self.airspace_class.value,
            "primary_icao": self.primary_icao,
            "floor_msl_ft": round(self.floor_msl_ft, 1),
            "ceiling_msl_ft": round(self.ceiling_msl_ft, 1),
            "floor_is_surface": self.floor_is_surface,
            "center_lat_deg": round(self.center_lat_deg, 6),
            "center_lon_deg": round(self.center_lon_deg, 6),
            "inner_radius_nm": round(self.inner_radius_nm, 3),
            "outer_radius_nm": round(self.outer_radius_nm, 3),
            "azimuth_start_deg": self.azimuth_start_deg,
            "azimuth_end_deg": self.azimuth_end_deg,
            "polygon_latlon": [[round(p[0], 6), round(p[1], 6)] for p in self.polygon_latlon],
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> AirspaceShelf:
        poly_raw = d.get("polygon_latlon") or ()
        poly = tuple((float(p[0]), float(p[1])) for p in poly_raw)
        return cls(
            id=str(d["id"]),
            name=str(d["name"]),
            airspace_class=AirspaceClass(str(d["airspace_class"]).upper()),
            primary_icao=d.get("primary_icao"),
            floor_msl_ft=float(d.get("floor_msl_ft", 0.0)),
            ceiling_msl_ft=float(d.get("ceiling_msl_ft", 10000.0)),
            floor_is_surface=bool(d.get("floor_is_surface", False)),
            center_lat_deg=float(d.get("center_lat_deg", 0.0)),
            center_lon_deg=float(d.get("center_lon_deg", 0.0)),
            inner_radius_nm=float(d.get("inner_radius_nm", 0.0)),
            outer_radius_nm=float(d.get("outer_radius_nm", 0.0)),
            azimuth_start_deg=(
                None if d.get("azimuth_start_deg") is None else float(d["azimuth_start_deg"])
            ),
            azimuth_end_deg=(
                None if d.get("azimuth_end_deg") is None else float(d["azimuth_end_deg"])
            ),
            polygon_latlon=poly,
        )


_CLASS_PRIORITY: dict[AirspaceClass, int] = {
    AirspaceClass.RESTRICTED: 4,
    AirspaceClass.B: 3,
    AirspaceClass.C: 2,
    AirspaceClass.D: 1,
}


class AirspaceCatalog:
    """Indexed collection of 3D charted airspace shelves with fast vectorized grid queries."""

    def __init__(self, shelves: tuple[AirspaceShelf, ...] | list[AirspaceShelf] = ()) -> None:
        self.shelves: tuple[AirspaceShelf, ...] = tuple(shelves)
        self._by_id: dict[str, AirspaceShelf] = {s.id: s for s in self.shelves}

        # Precompute per-shelf WGS84 scales, lat/lon bounding boxes, and local polygons
        # to eliminate redundant trig/projection work in 60 Hz examiner & pilot queries.
        entries: list[
            tuple[
                AirspaceShelf,
                float,
                float,
                bool,
                float,
                float,
                float,
                float,
                float,
                float,
                float,
                float,
                float,
                float,
                float | None,
                float | None,
                tuple[tuple[float, float], ...] | None,
            ]
        ] = []
        by_class_lists: dict[AirspaceClass, list[tuple]] = {}
        for shelf in self.shelves:
            if shelf.polygon_latlon:
                c_lat = shelf.center_lat_deg or shelf.polygon_latlon[0][0]
                c_lon = shelf.center_lon_deg or shelf.polygon_latlon[0][1]
                m_lat, m_lon = wgs84_deg_to_m_scales(c_lat)
                poly_en: tuple[tuple[float, float], ...] | None = tuple(
                    latlon_to_enu_m(plat, plon, c_lat, c_lon)
                    for plat, plon in shelf.polygon_latlon
                )
                min_lat = min(p[0] for p in shelf.polygon_latlon)
                max_lat = max(p[0] for p in shelf.polygon_latlon)
                min_lon = min(p[1] for p in shelf.polygon_latlon)
                max_lon = max(p[1] for p in shelf.polygon_latlon)
                inner_m = 0.0
                outer_m = 0.0
            else:
                c_lat = shelf.center_lat_deg
                c_lon = shelf.center_lon_deg
                m_lat, m_lon = wgs84_deg_to_m_scales(c_lat)
                poly_en = None
                inner_m = shelf.inner_radius_nm * M_PER_NM
                outer_m = shelf.outer_radius_nm * M_PER_NM
                dlat_b = (outer_m / m_lat) + 1e-5
                dlon_b = (outer_m / max(1.0, m_lon)) + 1e-5
                min_lat = c_lat - dlat_b
                max_lat = c_lat + dlat_b
                min_lon = c_lon - dlon_b
                max_lon = c_lon + dlon_b

            entry = (
                shelf,
                shelf.floor_msl_ft,
                shelf.ceiling_msl_ft,
                shelf.floor_is_surface,
                min_lat,
                max_lat,
                min_lon,
                max_lon,
                c_lat,
                c_lon,
                m_lat,
                m_lon,
                inner_m,
                outer_m,
                shelf.azimuth_start_deg,
                shelf.azimuth_end_deg,
                poly_en,
            )
            entries.append(entry)
            by_class_lists.setdefault(shelf.airspace_class, []).append(entry)

        self._entries = tuple(entries)
        self._by_class: dict[AirspaceClass, tuple[tuple, ...]] = {
            cls_k: tuple(lst) for cls_k, lst in by_class_lists.items()
        }

    def __len__(self) -> int:
        return len(self.shelves)

    def get(self, shelf_id: str) -> AirspaceShelf | None:
        return self._by_id.get(shelf_id)

    def shelves_at(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_msl_ft: float,
        lateral_pad_m: float = 0.0,
        vertical_pad_ft: float = 0.0,
    ) -> list[AirspaceShelf]:
        """Return all airspace shelves containing `(lat, lon, alt_msl_ft)`."""
        hits: list[AirspaceShelf] = []
        if lateral_pad_m > 0.0:
            dlat_pad = (lateral_pad_m / 110500.0) + 1e-5
            cos_lat = math.cos(lat_deg * (math.pi / 180.0))
            if cos_lat < 0.2:
                cos_lat = 0.2
            dlon_pad = (lateral_pad_m / (111320.0 * cos_lat)) + 1e-5
        else:
            dlat_pad = 0.0
            dlon_pad = 0.0
        rad_to_deg = 180.0 / math.pi

        for (
            shelf,
            floor_ft,
            ceil_ft,
            floor_is_surface,
            min_lat,
            max_lat,
            min_lon,
            max_lon,
            c_lat,
            c_lon,
            m_lat,
            m_lon,
            inner_m,
            outer_m,
            az_start,
            az_end,
            poly_en,
        ) in self._entries:
            if alt_msl_ft > ceil_ft + vertical_pad_ft:
                continue
            if (not floor_is_surface) and alt_msl_ft < floor_ft - vertical_pad_ft:
                continue
            if (
                lat_deg < min_lat - dlat_pad
                or lat_deg > max_lat + dlat_pad
                or lon_deg < min_lon - dlon_pad
                or lon_deg > max_lon + dlon_pad
            ):
                continue

            dlon = lon_deg - c_lon
            if dlon >= 180.0 or dlon < -180.0:
                dlon = ((dlon + 180.0) % 360.0) - 180.0
            e_m = dlon * m_lon
            n_m = (lat_deg - c_lat) * m_lat

            if poly_en is not None:
                if _point_in_polygon_2d(e_m, n_m, poly_en, lateral_pad_m=lateral_pad_m):
                    hits.append(shelf)
                continue

            r2 = e_m * e_m + n_m * n_m
            outer_lim = outer_m + lateral_pad_m + 1e-6
            if r2 > outer_lim * outer_lim:
                continue
            inner_lim = (inner_m - lateral_pad_m) - 1e-6
            if inner_lim > 0.0 and r2 < inner_lim * inner_lim:
                continue
            if az_start is None or az_end is None or r2 < 1e-6:
                hits.append(shelf)
                continue
            az = (math.atan2(e_m, n_m) * rad_to_deg) % 360.0
            if lateral_pad_m <= 0.0:
                if _azimuth_in_arc(az, az_start, az_end):
                    hits.append(shelf)
            else:
                span = (az_end - az_start) % 360.0
                r_m = math.sqrt(r2)
                ang_pad_deg = (lateral_pad_m / (400.0 if r_m < 400.0 else r_m)) * rad_to_deg
                if span + 2.0 * ang_pad_deg >= 359.5 or _azimuth_in_arc(
                    az,
                    (az_start - ang_pad_deg) % 360.0,
                    (az_end + ang_pad_deg) % 360.0,
                ):
                    hits.append(shelf)
        return hits

    def highest_class_at(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_msl_ft: float,
    ) -> AirspaceShelf | None:
        """Return the highest-priority airspace shelf at `(lat, lon, alt_msl_ft)` (if any)."""
        hits = self.shelves_at(lat_deg, lon_deg, alt_msl_ft)
        if not hits:
            return None
        return max(hits, key=lambda s: _CLASS_PRIORITY.get(s.airspace_class, 0))

    def segment_penetrations(
        self,
        lat1_deg: float,
        lon1_deg: float,
        alt1_msl_ft: float,
        lat2_deg: float,
        lon2_deg: float,
        alt2_msl_ft: float,
        *,
        avoid_class_b: bool = False,
        avoid_class_c: bool = False,
        cleared_icaos: set[str] | frozenset[str] | tuple[str, ...] = (),
        samples: int = 28,
        lateral_pad_m: float = 0.0,
        vertical_pad_ft: float = 0.0,
    ) -> list[AirspaceShelf]:
        """Return forbidden shelves penetrated by a 3D line segment."""
        cleared = {c.upper() for c in cleared_icaos}
        hits: list[AirspaceShelf] = []
        for shelf in self.shelves:
            if not self._is_shelf_forbidden(shelf, avoid_class_b, avoid_class_c, cleared):
                continue
            if shelf.segment_penetrates_3d(
                lat1_deg,
                lon1_deg,
                alt1_msl_ft,
                lat2_deg,
                lon2_deg,
                alt2_msl_ft,
                samples=samples,
                lateral_pad_m=lateral_pad_m,
                vertical_pad_ft=vertical_pad_ft,
            ):
                hits.append(shelf)
        return hits

    def min_distance_to_class_m(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_msl_ft: float,
        airspace_class: AirspaceClass,
    ) -> float:
        """Return minimum horizontal distance (m) to any vertically overlapping shelf of `airspace_class`."""
        entries = self._by_class.get(airspace_class)
        if not entries:
            return float("inf")
        best = float("inf")
        for (
            shelf,
            floor_ft,
            ceil_ft,
            floor_is_surface,
            _min_lat,
            _max_lat,
            _min_lon,
            _max_lon,
            c_lat,
            c_lon,
            m_lat,
            m_lon,
            inner_m,
            outer_m,
            az_start,
            az_end,
            poly_en,
        ) in entries:
            if alt_msl_ft > ceil_ft:
                continue
            if (not floor_is_surface) and alt_msl_ft < floor_ft:
                continue
            if poly_en is None and (az_start is None or az_end is None):
                dlon = lon_deg - c_lon
                if dlon >= 180.0 or dlon < -180.0:
                    dlon = ((dlon + 180.0) % 360.0) - 180.0
                r_m = math.hypot(dlon * m_lon, (lat_deg - c_lat) * m_lat)
                if r_m < inner_m:
                    d = inner_m - r_m
                elif r_m > outer_m:
                    d = r_m - outer_m
                else:
                    return 0.0
            else:
                d = shelf.horizontal_distance_m(lat_deg, lon_deg)
                if d <= 0.0:
                    return 0.0
            if d < best:
                best = d
        return best

    @staticmethod
    def _is_shelf_forbidden(
        shelf: AirspaceShelf,
        avoid_class_b: bool,
        avoid_class_c: bool,
        cleared_upper: set[str],
    ) -> bool:
        if shelf.airspace_class == AirspaceClass.RESTRICTED:
            return True
        if shelf.airspace_class == AirspaceClass.B:
            if not avoid_class_b:
                return False
            return (shelf.primary_icao or "").upper() not in cleared_upper
        if shelf.airspace_class == AirspaceClass.C:
            if not avoid_class_c:
                return False
            return (shelf.primary_icao or "").upper() not in cleared_upper
        return False

    def mask_forbidden_grid(
        self,
        lats_2d: np.ndarray,
        lons_2d: np.ndarray,
        alt_msl_ft: float,
        avoid_class_b: bool = False,
        avoid_class_c: bool = False,
        cleared_icaos: set[str] | frozenset[str] | tuple[str, ...] = (),
        lateral_pad_m: float = 450.0,
        vertical_pad_ft: float = 100.0,
    ) -> np.ndarray:
        """Vectorized 2D boolean mask of forbidden airspace cells at `alt_msl_ft` (< 1 ms)."""
        lats = np.asarray(lats_2d, dtype=np.float64)
        lons = np.asarray(lons_2d, dtype=np.float64)
        mask = np.zeros(lats.shape, dtype=bool)
        cleared = {c.upper() for c in cleared_icaos}

        for shelf in self.shelves:
            if not self._is_shelf_forbidden(shelf, avoid_class_b, avoid_class_c, cleared):
                continue
            if not shelf.contains_alt(alt_msl_ft, vertical_pad_ft=vertical_pad_ft):
                continue

            if shelf.polygon_latlon:
                c_lat = shelf.center_lat_deg or shelf.polygon_latlon[0][0]
                c_lon = shelf.center_lon_deg or shelf.polygon_latlon[0][1]
                m_rad, n_rad = _wgs84_radii(c_lat)
                m_per_lat = math.radians(1.0) * m_rad
                m_per_lon = math.radians(1.0) * n_rad * math.cos(math.radians(c_lat))
                e_arr = (lons - c_lon) * m_per_lon
                n_arr = (lats - c_lat) * m_per_lat
                poly_en = tuple(
                    ((plon - c_lon) * m_per_lon, (plat - c_lat) * m_per_lat)
                    for plat, plon in shelf.polygon_latlon
                )
                inside = np.zeros(lats.shape, dtype=bool)
                n_pts = len(poly_en)
                j = n_pts - 1
                for i in range(n_pts):
                    ei, ni = poly_en[i]
                    ej, nj = poly_en[j]
                    cond = (ni > n_arr) != (nj > n_arr)
                    x_int = (ej - ei) * (n_arr - ni) / (nj - ni + 1e-12) + ei
                    inside ^= cond & (e_arr < x_int)
                    j = i
                if lateral_pad_m > 0.0:
                    pad2 = lateral_pad_m * lateral_pad_m
                    for i in range(n_pts):
                        e1, n1 = poly_en[i]
                        e2, n2 = poly_en[(i + 1) % n_pts]
                        de, dn = e2 - e1, n2 - n1
                        seg_len2 = de * de + dn * dn
                        if seg_len2 < 1e-9:
                            d2 = (e_arr - e1) ** 2 + (n_arr - n1) ** 2
                        else:
                            t = np.clip(((e_arr - e1) * de + (n_arr - n1) * dn) / seg_len2, 0.0, 1.0)
                            d2 = (e_arr - (e1 + t * de)) ** 2 + (n_arr - (n1 + t * dn)) ** 2
                        inside |= d2 <= pad2
                mask |= inside
                continue

            m_rad, n_rad = _wgs84_radii(shelf.center_lat_deg)
            m_per_lat = math.radians(1.0) * m_rad
            m_per_lon = math.radians(1.0) * n_rad * math.cos(math.radians(shelf.center_lat_deg))
            e_arr = (lons - shelf.center_lon_deg) * m_per_lon
            n_arr = (lats - shelf.center_lat_deg) * m_per_lat
            r_arr = np.hypot(e_arr, n_arr)

            inner_m = max(0.0, shelf.inner_radius_nm * M_PER_NM - lateral_pad_m)
            outer_m = shelf.outer_radius_nm * M_PER_NM + lateral_pad_m
            hit = (r_arr >= inner_m) & (r_arr <= outer_m)

            if shelf.azimuth_start_deg is not None and shelf.azimuth_end_deg is not None:
                az_arr = np.mod(np.degrees(np.arctan2(e_arr, n_arr)), 360.0)
                span = (shelf.azimuth_end_deg - shelf.azimuth_start_deg) % 360.0
                ang_pad = np.degrees(lateral_pad_m / np.maximum(400.0, r_arr))
                start_eff = np.mod(shelf.azimuth_start_deg - ang_pad, 360.0)
                span_eff = np.minimum(360.0, span + 2.0 * ang_pad)
                rel = np.mod(az_arr - start_eff, 360.0)
                hit &= (span_eff >= 359.5) | (rel <= span_eff + 1e-6)

            mask |= hit

        return mask

    def to_list(self) -> list[dict[str, Any]]:
        return [s.to_dict() for s in self.shelves]

    @classmethod
    def from_list(cls, items: list[dict[str, Any]]) -> AirspaceCatalog:
        return cls(tuple(AirspaceShelf.from_dict(d) for d in items))


def build_norcal_airspace(airports: dict[str, Airport]) -> AirspaceCatalog:
    """Build charted NorCal–Sierra 3D Class B, Class C, and Restricted airspace shelves."""
    shelves: list[AirspaceShelf] = []

    # 1. KSFO Class B Multi-Tier Wedding Cake (SFC - 10,000 ft MSL)
    sfo = airports.get("KSFO")
    if sfo is not None:
        slat, slon = sfo.ref_lat_deg, sfo.ref_lon_deg
        shelves.extend(
            [
                AirspaceShelf(
                    id="SFO_B_SFC",
                    name="San Francisco Class B Surface Core",
                    airspace_class=AirspaceClass.B,
                    primary_icao="KSFO",
                    floor_msl_ft=0.0,
                    ceiling_msl_ft=10000.0,
                    floor_is_surface=True,
                    center_lat_deg=slat,
                    center_lon_deg=slon,
                    inner_radius_nm=0.0,
                    outer_radius_nm=7.0,
                ),
                AirspaceShelf(
                    id="SFO_B_1500_BAY_N",
                    name="San Francisco Class B 1500 Bay/North",
                    airspace_class=AirspaceClass.B,
                    primary_icao="KSFO",
                    floor_msl_ft=1500.0,
                    ceiling_msl_ft=10000.0,
                    center_lat_deg=slat,
                    center_lon_deg=slon,
                    inner_radius_nm=7.0,
                    outer_radius_nm=10.0,
                    azimuth_start_deg=270.0,
                    azimuth_end_deg=115.0,
                ),
                AirspaceShelf(
                    id="SFO_B_2500_SQL",
                    name="San Francisco Class B 2500 San Carlos Cutout",
                    airspace_class=AirspaceClass.B,
                    primary_icao="KSFO",
                    floor_msl_ft=2500.0,
                    ceiling_msl_ft=10000.0,
                    center_lat_deg=slat,
                    center_lon_deg=slon,
                    inner_radius_nm=7.0,
                    outer_radius_nm=10.0,
                    azimuth_start_deg=115.0,
                    azimuth_end_deg=165.0,
                ),
                AirspaceShelf(
                    id="SFO_B_4000_COAST",
                    name="San Francisco Class B 4000 Santa Cruz Mtns / Pacific Coast",
                    airspace_class=AirspaceClass.B,
                    primary_icao="KSFO",
                    floor_msl_ft=4000.0,
                    ceiling_msl_ft=10000.0,
                    center_lat_deg=slat,
                    center_lon_deg=slon,
                    inner_radius_nm=7.0,
                    outer_radius_nm=15.0,
                    azimuth_start_deg=165.0,
                    azimuth_end_deg=270.0,
                ),
                AirspaceShelf(
                    id="SFO_B_3000",
                    name="San Francisco Class B 3000 Bay/Inland",
                    airspace_class=AirspaceClass.B,
                    primary_icao="KSFO",
                    floor_msl_ft=3000.0,
                    ceiling_msl_ft=10000.0,
                    center_lat_deg=slat,
                    center_lon_deg=slon,
                    inner_radius_nm=10.0,
                    outer_radius_nm=15.0,
                    azimuth_start_deg=270.0,
                    azimuth_end_deg=165.0,
                ),
                AirspaceShelf(
                    id="SFO_B_4000_OUTER",
                    name="San Francisco Class B 4000 Outer Ring",
                    airspace_class=AirspaceClass.B,
                    primary_icao="KSFO",
                    floor_msl_ft=4000.0,
                    ceiling_msl_ft=10000.0,
                    center_lat_deg=slat,
                    center_lon_deg=slon,
                    inner_radius_nm=15.0,
                    outer_radius_nm=20.0,
                ),
                AirspaceShelf(
                    id="SFO_B_6000_OUTER",
                    name="San Francisco Class B 6000 Outer Ring",
                    airspace_class=AirspaceClass.B,
                    primary_icao="KSFO",
                    floor_msl_ft=6000.0,
                    ceiling_msl_ft=10000.0,
                    center_lat_deg=slat,
                    center_lon_deg=slon,
                    inner_radius_nm=20.0,
                    outer_radius_nm=25.0,
                ),
            ]
        )

    # 2. Four Class C Two-Tier Shelves: KOAK, KSJC, KMRY, KRNO
    class_c_specs = (
        ("KOAK", "Oakland", 4000.0, 1500.0),
        ("KSJC", "San Jose", 4000.0, 1500.0),
        ("KMRY", "Monterey", 4300.0, 1500.0),
        ("KRNO", "Reno-Tahoe", 8400.0, 5700.0),
    )
    for icao, label, ceil_ft, outer_floor_ft in class_c_specs:
        ap = airports.get(icao)
        if ap is None:
            continue
        shelves.append(
            AirspaceShelf(
                id=f"{icao}_C_SFC",
                name=f"{label} Class C Inner Core",
                airspace_class=AirspaceClass.C,
                primary_icao=icao,
                floor_msl_ft=0.0,
                ceiling_msl_ft=ceil_ft,
                floor_is_surface=True,
                center_lat_deg=ap.ref_lat_deg,
                center_lon_deg=ap.ref_lon_deg,
                inner_radius_nm=0.0,
                outer_radius_nm=5.0,
            )
        )
        shelves.append(
            AirspaceShelf(
                id=f"{icao}_C_OUTER",
                name=f"{label} Class C Outer Shelf",
                airspace_class=AirspaceClass.C,
                primary_icao=icao,
                floor_msl_ft=outer_floor_ft,
                ceiling_msl_ft=ceil_ft,
                floor_is_surface=False,
                center_lat_deg=ap.ref_lat_deg,
                center_lon_deg=ap.ref_lon_deg,
                inner_radius_nm=5.0,
                outer_radius_nm=10.0,
            )
        )

    # 3. Three Active Restricted Areas (Hard 3D Exclusion Zones)
    shelves.extend(
        [
            AirspaceShelf(
                id="R-2531",
                name="R-2531 Lawrence Livermore Site 300",
                airspace_class=AirspaceClass.RESTRICTED,
                primary_icao=None,
                floor_msl_ft=0.0,
                ceiling_msl_ft=6000.0,
                floor_is_surface=True,
                center_lat_deg=37.6380,
                center_lon_deg=-121.5030,
                inner_radius_nm=0.0,
                outer_radius_nm=2.6,
            ),
            AirspaceShelf(
                id="R-2513",
                name="R-2513 Fort Hunter Liggett North",
                airspace_class=AirspaceClass.RESTRICTED,
                primary_icao=None,
                floor_msl_ft=0.0,
                ceiling_msl_ft=14000.0,
                floor_is_surface=True,
                center_lat_deg=36.2600,
                center_lon_deg=-121.2400,
                inner_radius_nm=0.0,
                outer_radius_nm=5.0,
            ),
            AirspaceShelf(
                id="R-4803N",
                name="R-4803N Washoe / Nevada Range West",
                airspace_class=AirspaceClass.RESTRICTED,
                primary_icao=None,
                floor_msl_ft=0.0,
                ceiling_msl_ft=15000.0,
                floor_is_surface=True,
                center_lat_deg=39.6800,
                center_lon_deg=-119.5800,
                inner_radius_nm=0.0,
                outer_radius_nm=4.0,
            ),
        ]
    )

    return AirspaceCatalog(tuple(shelves))
