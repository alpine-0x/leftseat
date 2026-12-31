"""Charted 3D vertical obstacles, airport infrastructure, skylines, bridges & FAA DOF towers.

Lives under `leftseat.core` as published FAA Digital Obstacle File (DOF) & airport chart
scenery data shared across:
- `sim/world.py` & `sim/examiner.py` (ground-truth 3D obstacle collision & proximity audit)
- `pilot/planner.py` & `pilot/control/takeoff.py` (zero-cheat ray-marched glide occlusion,
  obstacle-cleared route altitudes, and departure Vx obstacle-clearance height)
- `server/session.py` & `web/src/scene3d/` (GPU-instanced 3D buildings, towers, bridges, trees)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from leftseat.core.geo import (
    distance_m,
    enu_to_latlon,
    heading_to_unit_en,
    latlon_to_enu_m,
    wgs84_deg_to_m_scales,
)

if TYPE_CHECKING:
    from leftseat.core.airport import Airport
    from leftseat.core.terrain import TerrainGrid


@dataclass(frozen=True, slots=True)
class VerticalObstacle:
    """Charted 3D building, control tower, hangar, bridge tower, radio mast, or tree cluster."""

    id: str
    kind: str  # "TOWER" | "HANGAR" | "TERMINAL" | "SKYSCRAPER" | "BRIDGE" | "MAST" | "TREES"
    name: str
    lat_deg: float
    lon_deg: float
    base_elev_ft: float
    height_agl_ft: float
    width_m: float
    depth_m: float
    heading_true_deg: float = 0.0
    lit_beacon: bool = False
    airport_icao: str | None = None

    @property
    def top_msl_ft(self) -> float:
        return self.base_elev_ft + self.height_agl_ft

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "kind": self.kind,
            "name": self.name,
            "lat_deg": round(self.lat_deg, 6),
            "lon_deg": round(self.lon_deg, 6),
            "base_elev_ft": round(self.base_elev_ft, 1),
            "height_agl_ft": round(self.height_agl_ft, 1),
            "width_m": round(self.width_m, 1),
            "depth_m": round(self.depth_m, 1),
            "heading_true_deg": round(self.heading_true_deg, 1),
            "lit_beacon": self.lit_beacon,
            "airport_icao": self.airport_icao,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> VerticalObstacle:
        return cls(
            id=str(d["id"]),
            kind=str(d["kind"]),
            name=str(d["name"]),
            lat_deg=float(d["lat_deg"]),
            lon_deg=float(d["lon_deg"]),
            base_elev_ft=float(d["base_elev_ft"]),
            height_agl_ft=float(d["height_agl_ft"]),
            width_m=float(d["width_m"]),
            depth_m=float(d["depth_m"]),
            heading_true_deg=float(d.get("heading_true_deg", 0.0)),
            lit_beacon=bool(d.get("lit_beacon", False)),
            airport_icao=d.get("airport_icao"),
        )


class ObstacleCatalog:
    """Spatially indexed catalog of charted `VerticalObstacle` objects for O(1) 60/120 Hz queries."""

    def __init__(
        self,
        obstacles: tuple[VerticalObstacle, ...] = (),
        cell_deg: float = 0.05,
    ) -> None:
        self.obstacles: tuple[VerticalObstacle, ...] = tuple(obstacles)
        self._cell_deg = max(0.005, float(cell_deg))
        self._inv_cell_deg = 1.0 / self._cell_deg
        # Precomputed OBB projection tuples per bucket entry:
        # (obs, obs_id, lat, lon, m_lat, m_lon, ue, un, re, rn, hw, hd, top_msl_ft)
        self._buckets: dict[
            tuple[int, int],
            list[tuple[VerticalObstacle, str, float, float, float, float, float, float, float, float, float, float, float]],
        ] = {}
        self._by_airport: dict[str, list[VerticalObstacle]] = {}
        for obs in self.obstacles:
            ue, un = heading_to_unit_en(obs.heading_true_deg)
            re, rn = un, -ue
            hw = 0.5 * obs.width_m
            hd = 0.5 * obs.depth_m
            m_lat, m_lon = wgs84_deg_to_m_scales(obs.lat_deg)
            half_e_m = abs(hw * re) + abs(hd * ue)
            half_n_m = abs(hw * rn) + abs(hd * un)
            pad_lat = half_n_m / 110500.0
            cos_lat = max(0.2, math.cos(math.radians(obs.lat_deg)))
            pad_lon = half_e_m / (111320.0 * cos_lat)
            ci0 = int(math.floor((obs.lat_deg - pad_lat) * self._inv_cell_deg))
            ci1 = int(math.floor((obs.lat_deg + pad_lat) * self._inv_cell_deg))
            cj0 = int(math.floor((obs.lon_deg - pad_lon) * self._inv_cell_deg))
            cj1 = int(math.floor((obs.lon_deg + pad_lon) * self._inv_cell_deg))
            entry = (
                obs,
                obs.id,
                obs.lat_deg,
                obs.lon_deg,
                m_lat,
                m_lon,
                ue,
                un,
                re,
                rn,
                hw,
                hd,
                obs.top_msl_ft,
            )
            for ci in range(ci0, ci1 + 1):
                for cj in range(cj0, cj1 + 1):
                    self._buckets.setdefault((ci, cj), []).append(entry)
            if obs.airport_icao:
                self._by_airport.setdefault(obs.airport_icao.upper(), []).append(obs)

    def _cell_key(self, lat_deg: float, lon_deg: float) -> tuple[int, int]:
        return (
            int(math.floor(lat_deg / self._cell_deg)),
            int(math.floor(lon_deg / self._cell_deg)),
        )

    def __len__(self) -> int:
        return len(self.obstacles)

    def obstacles_near_with_gap(
        self,
        lat_deg: float,
        lon_deg: float,
        radius_m: float = 250.0,
        pad_obb_m: float = 0.0,
    ) -> list[tuple[VerticalObstacle, float]]:
        """Return `(obstacle, horiz_gap_m)` for all obstacles within `radius_m` of OBB inflated by `pad_obb_m`."""
        if not self.obstacles:
            return []
        inv = self._inv_cell_deg
        eff_r = radius_m + pad_obb_m
        pad_lat = eff_r / 110500.0
        cos_lat = math.cos(lat_deg * (math.pi / 180.0))
        if cos_lat < 0.2:
            cos_lat = 0.2
        pad_lon = eff_r / (111320.0 * cos_lat)
        ci0 = int(math.floor((lat_deg - pad_lat) * inv))
        ci1 = int(math.floor((lat_deg + pad_lat) * inv))
        cj0 = int(math.floor((lon_deg - pad_lon) * inv))
        cj1 = int(math.floor((lon_deg + pad_lon) * inv))

        buckets = self._buckets
        single_cell = (ci0 == ci1) and (cj0 == cj1)
        if single_cell:
            bucket = buckets.get((ci0, cj0))
            if not bucket:
                return []
            out: list[tuple[VerticalObstacle, float]] = []
            r2 = radius_m * radius_m
            for obs, _oid, olat, olon, m_lat, m_lon, ue, un, re, rn, hw, hd, _top in bucket:
                e_o = (lon_deg - olon) * m_lon
                n_o = (lat_deg - olat) * m_lat
                dx = abs(e_o * re + n_o * rn) - (hw + pad_obb_m)
                dy = abs(e_o * ue + n_o * un) - (hd + pad_obb_m)
                if dx < 0.0:
                    dx = 0.0
                if dy < 0.0:
                    dy = 0.0
                d2 = dx * dx + dy * dy
                if d2 <= r2:
                    out.append((obs, math.sqrt(d2)))
            return out

        out = []
        seen: set[str] = set()
        r2 = radius_m * radius_m
        for ci in range(ci0, ci1 + 1):
            for cj in range(cj0, cj1 + 1):
                bucket = buckets.get((ci, cj))
                if not bucket:
                    continue
                for obs, oid, olat, olon, m_lat, m_lon, ue, un, re, rn, hw, hd, _top in bucket:
                    if oid in seen:
                        continue
                    seen.add(oid)
                    e_o = (lon_deg - olon) * m_lon
                    n_o = (lat_deg - olat) * m_lat
                    dx = abs(e_o * re + n_o * rn) - (hw + pad_obb_m)
                    dy = abs(e_o * ue + n_o * un) - (hd + pad_obb_m)
                    if dx < 0.0:
                        dx = 0.0
                    if dy < 0.0:
                        dy = 0.0
                    d2 = dx * dx + dy * dy
                    if d2 <= r2:
                        out.append((obs, math.sqrt(d2)))
        return out

    def obstacles_near(
        self,
        lat_deg: float,
        lon_deg: float,
        radius_m: float = 250.0,
    ) -> list[VerticalObstacle]:
        """Return all obstacles whose oriented 2D bounding box lies within `radius_m` of `(lat_deg, lon_deg)`."""
        return [obs for obs, _ in self.obstacles_near_with_gap(lat_deg, lon_deg, radius_m=radius_m)]

    def obstacles_along_segment(
        self,
        lat1_deg: float,
        lon1_deg: float,
        lat2_deg: float,
        lon2_deg: float,
        corridor_half_width_m: float = 120.0,
    ) -> list[tuple[VerticalObstacle, float]]:
        """Return `(obstacle, along_m)` for all obstacles whose OBB intersects the segment corridor."""
        if not self.obstacles:
            return []
        seg_dist_m = distance_m(lat1_deg, lon1_deg, lat2_deg, lon2_deg)
        if seg_dist_m < 1.0:
            return [(o, 0.0) for o in self.obstacles_near(lat1_deg, lon1_deg, corridor_half_width_m)]

        inv = self._inv_cell_deg
        pad_lat = (corridor_half_width_m + 50.0) / 110500.0
        mid_lat = 0.5 * (lat1_deg + lat2_deg)
        cos_lat = math.cos(mid_lat * (math.pi / 180.0))
        if cos_lat < 0.2:
            cos_lat = 0.2
        pad_lon = (corridor_half_width_m + 50.0) / (111320.0 * cos_lat)

        min_lat = lat1_deg if lat1_deg < lat2_deg else lat2_deg
        max_lat = lat2_deg if lat1_deg < lat2_deg else lat1_deg
        min_lon = lon1_deg if lon1_deg < lon2_deg else lon2_deg
        max_lon = lon2_deg if lon1_deg < lon2_deg else lon1_deg
        ci0 = int(math.floor((min_lat - pad_lat) * inv))
        ci1 = int(math.floor((max_lat + pad_lat) * inv))
        cj0 = int(math.floor((min_lon - pad_lon) * inv))
        cj1 = int(math.floor((max_lon + pad_lon) * inv))

        buckets = self._buckets
        out: list[tuple[VerticalObstacle, float]] = []
        seen: set[str] | None = None if (ci0 == ci1 and cj0 == cj1) else set()
        for ci in range(ci0, ci1 + 1):
            for cj in range(cj0, cj1 + 1):
                bucket = buckets.get((ci, cj))
                if not bucket:
                    continue
                for obs, oid, olat, olon, m_lat, m_lon, ue_o, un_o, re_o, rn_o, hw, hd, _top in bucket:
                    if seen is not None:
                        if oid in seen:
                            continue
                        seen.add(oid)
                    p1_e = (lon1_deg - olon) * m_lon
                    p1_n = (lat1_deg - olat) * m_lat
                    p2_e = (lon2_deg - olon) * m_lon
                    p2_n = (lat2_deg - olat) * m_lat
                    x1 = p1_e * re_o + p1_n * rn_o
                    x2 = p2_e * re_o + p2_n * rn_o
                    hx = hw + corridor_half_width_m
                    dx = x2 - x1
                    t0 = 0.0
                    t1 = 1.0
                    if -1e-9 < dx < 1e-9:
                        if x1 < -hx or x1 > hx:
                            continue
                    else:
                        inv_dx = 1.0 / dx
                        ta = (-hx - x1) * inv_dx
                        tb = (hx - x1) * inv_dx
                        if ta > tb:
                            ta, tb = tb, ta
                        if ta > t0:
                            t0 = ta
                        if tb < t1:
                            t1 = tb
                        if t0 > t1:
                            continue

                    y1 = p1_e * ue_o + p1_n * un_o
                    y2 = p2_e * ue_o + p2_n * un_o
                    hy = hd + corridor_half_width_m
                    dy = y2 - y1
                    if -1e-9 < dy < 1e-9:
                        if y1 < -hy or y1 > hy:
                            continue
                    else:
                        inv_dy = 1.0 / dy
                        ta = (-hy - y1) * inv_dy
                        tb = (hy - y1) * inv_dy
                        if ta > tb:
                            ta, tb = tb, ta
                        if ta > t0:
                            t0 = ta
                        if tb < t1:
                            t1 = tb
                        if t0 > t1:
                            continue

                    along = t0 * seg_dist_m
                    if along < 0.0:
                        along = 0.0
                    elif along > seg_dist_m:
                        along = seg_dist_m
                    out.append((obs, along))
        return out

    def max_departure_obstacle_agl_ft(
        self,
        airport: Airport,
        runway_end_id: str,
        corridor_len_m: float = 1500.0,
        corridor_half_width_m: float = 180.0,
    ) -> float:
        """Return highest charted obstacle AGL (ft above runway elevation) in departure corridor."""
        if not self.obstacles:
            return 0.0
        rwy, thr, opp = airport.get_runway_by_end(runway_end_id)
        ue, un = heading_to_unit_en(thr.heading_true_deg)
        end_lat, end_lon = enu_to_latlon(
            corridor_len_m * ue,
            corridor_len_m * un,
            opp.lat_deg,
            opp.lon_deg,
        )
        hits = self.obstacles_along_segment(
            opp.lat_deg,
            opp.lon_deg,
            end_lat,
            end_lon,
            corridor_half_width_m=corridor_half_width_m,
        )
        max_agl = 0.0
        for obs, _ in hits:
            agl = obs.top_msl_ft - thr.elevation_ft
            if agl > max_agl:
                max_agl = agl
        return max_agl

    def tower_for_airport(self, icao: str) -> VerticalObstacle | None:
        """Return the Control Tower obstacle for `icao`, if towered."""
        for obs in self._by_airport.get(icao.upper(), ()):
            if obs.kind == "TOWER":
                return obs
        return None


_TREE_RUNWAY_AIRPORTS: frozenset[str] = frozenset(
    {"KPAO", "KTVL", "KTRK", "KPVF", "KGOO", "KDVO", "KWVI", "O22", "1C9"}
)


def _elev_at(terrain: TerrainGrid | None, lat_deg: float, lon_deg: float, fallback_ft: float) -> float:
    if terrain is not None:
        return float(terrain.elevation_ft(lat_deg, lon_deg))
    return float(fallback_ft)


def build_norcal_obstacles(
    airports: dict[str, Airport],
    terrain: TerrainGrid | None = None,
) -> ObstacleCatalog:
    """Build procedural airport infrastructure + charted NorCal skylines, bridges & DOF towers."""
    obs_list: list[VerticalObstacle] = []

    # 1. Procedural Airport Infrastructure for every airport in the catalog
    for icao, ap in sorted(airports.items()):
        primary_rwy = max(ap.runways.values(), key=lambda r: r.length_ft)
        thr_a = primary_rwy.end_a
        hdg_a = thr_a.heading_true_deg
        ue, un = heading_to_unit_en(hdg_a)
        re, rn = un, -ue  # +cross is right of end_a heading

        # Determine ramp side & location from PARK_1 node
        park = ap.nodes.get("PARK_1")
        if park is not None:
            pe, pn = latlon_to_enu_m(park.lat_deg, park.lon_deg, thr_a.lat_deg, thr_a.lon_deg)
            ramp_along = pe * ue + pn * un
            ramp_cross = pe * re + pn * rn
        else:
            ramp_along = 0.4 * primary_rwy.length_m
            ramp_cross = -155.0

        s = -1.0 if ramp_cross < 0.0 else 1.0
        base_ft = ap.elevation_ft

        def _ap_pt(along_m: float, cross_m: float) -> tuple[float, float]:
            e = along_m * ue + cross_m * re
            n = along_m * un + cross_m * rn
            return enu_to_latlon(e, n, thr_a.lat_deg, thr_a.lon_deg)

        # Control Tower at towered airports (placed safely abeam ramp, >= 45 m clear of PARK_1)
        if ap.frequencies.towered:
            cls_code = ap.frequencies.airspace_class.upper()
            twr_h = 190.0 if cls_code == "B" else (140.0 if cls_code == "C" else 82.0)
            twr_lat, twr_lon = _ap_pt(ramp_along + 68.0, ramp_cross + s * 48.0)
            obs_list.append(
                VerticalObstacle(
                    id=f"{icao}_TOWER",
                    kind="TOWER",
                    name=f"{icao} Control Tower",
                    lat_deg=twr_lat,
                    lon_deg=twr_lon,
                    base_elev_ft=base_ft,
                    height_agl_ft=twr_h,
                    width_m=14.0,
                    depth_m=14.0,
                    heading_true_deg=hdg_a,
                    lit_beacon=True,
                    airport_icao=icao,
                )
            )

        # FBO / Passenger Terminal behind PARK_1 apron (long axis parallel to runway/apron)
        term_h = 42.0 if ap.frequencies.airspace_class.upper() in ("B", "C") else 28.0
        term_w = 26.0 if ap.frequencies.airspace_class.upper() in ("B", "C") else 20.0
        term_d = 54.0 if ap.frequencies.airspace_class.upper() in ("B", "C") else 34.0
        term_lat, term_lon = _ap_pt(ramp_along, ramp_cross + s * 56.0)
        obs_list.append(
            VerticalObstacle(
                id=f"{icao}_TERMINAL",
                kind="TERMINAL",
                name=f"{icao} Terminal / FBO",
                lat_deg=term_lat,
                lon_deg=term_lon,
                base_elev_ft=base_ft,
                height_agl_ft=term_h,
                width_m=term_w,
                depth_m=term_d,
                heading_true_deg=hdg_a,
                lit_beacon=False,
                airport_icao=icao,
            )
        )

        # Hangar rows flanking the terminal behind the ramp apron
        for h_idx, da in enumerate((-75.0, 125.0, -140.0)):
            h_lat, h_lon = _ap_pt(ramp_along + da, ramp_cross + s * 62.0)
            obs_list.append(
                VerticalObstacle(
                    id=f"{icao}_HANGAR_{h_idx + 1}",
                    kind="HANGAR",
                    name=f"{icao} Hangar Row {h_idx + 1}",
                    lat_deg=h_lat,
                    lon_deg=h_lon,
                    base_elev_ft=base_ft,
                    height_agl_ft=26.0 + 4.0 * (h_idx % 2),
                    width_m=22.0,
                    depth_m=32.0,
                    heading_true_deg=hdg_a,
                    lit_beacon=False,
                    airport_icao=icao,
                )
            )

        # Charted approach/departure threshold trees at short-field & mountain strips.
        # Placed flanking the extended centerline at FAA standoff distance (580-760 m beyond
        # runway end, +-68 m lateral offset) so stabilized 3 deg approaches stay clear while
        # departure corridors trigger Vx=60 KIAS obstacle-clearance climb.
        if icao in _TREE_RUNWAY_AIRPORTS:
            tree_h = 62.0 if ap.elevation_ft > 2000.0 else 44.0
            for end_idx, (thr, opp) in enumerate(
                ((primary_rwy.end_a, primary_rwy.end_b), (primary_rwy.end_b, primary_rwy.end_a))
            ):
                e_ue, e_un = heading_to_unit_en(thr.heading_true_deg)
                e_re, e_rn = e_un, -e_ue
                for side_tag, lat_off in (("L", -72.0), ("R", 72.0)):
                    along_beyond = 620.0 + 60.0 * end_idx
                    t_lat, t_lon = enu_to_latlon(
                        along_beyond * e_ue + lat_off * e_re,
                        along_beyond * e_un + lat_off * e_rn,
                        opp.lat_deg,
                        opp.lon_deg,
                    )
                    t_base = _elev_at(terrain, t_lat, t_lon, base_ft)
                    obs_list.append(
                        VerticalObstacle(
                            id=f"{icao}_TREES_{thr.id}_{side_tag}",
                            kind="TREES",
                            name=f"{icao} RWY {thr.id} Departure Trees ({side_tag})",
                            lat_deg=t_lat,
                            lon_deg=t_lon,
                            base_elev_ft=t_base,
                            height_agl_ft=tree_h,
                            width_m=36.0,
                            depth_m=36.0,
                            heading_true_deg=thr.heading_true_deg,
                            lit_beacon=False,
                            airport_icao=icao,
                        )
                    )

    # 2. Regional Downtown Skylines (SF, San Jose, Oakland, Sacramento, Reno)
    skylines: list[tuple[str, str, float, float, float, float, float, float, bool]] = [
        # San Francisco Financial District
        ("SF_SALESFORCE", "Salesforce Tower", 37.7897, -122.3969, 1070.0, 56.0, 56.0, 0.0, True),
        ("SF_TRANSAMERICA", "Transamerica Pyramid", 37.7952, -122.4028, 853.0, 48.0, 48.0, 0.0, True),
        ("SF_181FREMONT", "181 Fremont Tower", 37.7896, -122.3953, 802.0, 42.0, 42.0, 15.0, True),
        ("SF_555CAL", "555 California St", 37.7923, -122.4038, 779.0, 52.0, 46.0, 0.0, True),
        ("SF_MILLENNIUM", "Millennium Tower", 37.7905, -122.3961, 645.0, 40.0, 40.0, 0.0, False),
        ("SF_ONE_RINCON", "One Rincon Hill", 37.7859, -122.3922, 641.0, 40.0, 40.0, 0.0, False),
        ("SF_EMBARCADERO_4", "Four Embarcadero Center", 37.7953, -122.3962, 570.0, 48.0, 38.0, 0.0, False),
        ("SF_OCEANWIDE", "First & Mission High-Rise", 37.7909, -122.3982, 605.0, 44.0, 40.0, 0.0, False),
        # Downtown San Jose (beneath KSJC 30L/30R ~2.5-3.5 nm final corridor; FAA height limit ~300 ft)
        ("SJ_TOWER_1", "Downtown San Jose Tower 1", 37.3358, -121.8902, 295.0, 46.0, 42.0, 319.0, True),
        ("SJ_TOWER_2", "Downtown San Jose Tower 2", 37.3340, -121.8886, 285.0, 44.0, 38.0, 319.0, True),
        ("SJ_TOWER_3", "Downtown San Jose Tower 3", 37.3372, -121.8918, 275.0, 42.0, 40.0, 319.0, False),
        ("SJ_CITY_HALL", "San Jose City Hall", 37.3379, -121.8858, 285.0, 44.0, 44.0, 319.0, False),
        ("SJ_ADOBE", "Adobe Headquarters Towers", 37.3309, -121.8942, 265.0, 50.0, 36.0, 319.0, False),
        ("SJ_FAIRMONT", "San Jose Plaza Tower", 37.3327, -121.8891, 255.0, 46.0, 36.0, 319.0, False),
        # Downtown Oakland
        ("OAK_ORDWAY", "Ordway Building", 37.8087, -122.2662, 404.0, 46.0, 42.0, 15.0, True),
        ("OAK_KAISER", "Kaiser Center", 37.8094, -122.2647, 390.0, 54.0, 36.0, 15.0, True),
        ("OAK_1111BWAY", "1111 Broadway", 37.8030, -122.2727, 360.0, 44.0, 44.0, 0.0, False),
        ("OAK_TRIBUNE", "Oakland Tribune Tower", 37.8037, -122.2704, 305.0, 32.0, 32.0, 0.0, False),
        ("OAK_CITY_CTR", "Oakland City Center", 37.8049, -122.2738, 340.0, 42.0, 42.0, 0.0, False),
        # Downtown Sacramento
        ("SAC_WELLS", "Wells Fargo Center Sacramento", 38.5789, -121.5015, 423.0, 48.0, 48.0, 0.0, True),
        ("SAC_US_BANK", "US Bank Tower Sacramento", 38.5781, -121.4981, 404.0, 46.0, 42.0, 0.0, True),
        ("SAC_RENAISSANCE", "Renaissance Tower", 38.5798, -121.4963, 372.0, 44.0, 40.0, 0.0, False),
        ("SAC_CAPITOL", "Bank of the West Tower", 38.5772, -121.4950, 396.0, 44.0, 40.0, 0.0, False),
        # Downtown Reno
        ("RNO_SILVER_LEGACY", "Silver Legacy Resort Tower", 39.5305, -119.8152, 409.0, 56.0, 44.0, 0.0, True),
        ("RNO_ELDORADO", "Eldorado Resort Tower", 39.5293, -119.8147, 310.0, 52.0, 40.0, 0.0, False),
        ("RNO_PEPPERMILL", "Peppermill Tower", 39.4968, -119.8012, 265.0, 54.0, 38.0, 0.0, False),
        ("RNO_GSR", "Grand Sierra Resort Tower", 39.5233, -119.7782, 290.0, 62.0, 42.0, 0.0, True),
    ]
    for oid, name, lat, lon, h_ft, w_m, d_m, hdg, lit in skylines:
        base_ft = _elev_at(terrain, lat, lon, 30.0)
        obs_list.append(
            VerticalObstacle(
                id=oid,
                kind="SKYSCRAPER",
                name=name,
                lat_deg=lat,
                lon_deg=lon,
                base_elev_ft=base_ft,
                height_agl_ft=h_ft,
                width_m=w_m,
                depth_m=d_m,
                heading_true_deg=hdg,
                lit_beacon=lit,
            )
        )

    # 3. Major Bay Bridges (towers + elevated spans)
    bridges: list[tuple[str, str, float, float, float, float, float, float, bool]] = [
        # Golden Gate Bridge (two 746 ft iconic towers + central suspension deck)
        ("BRG_GG_SOUTH", "Golden Gate Bridge South Tower", 37.8113, -122.4783, 746.0, 32.0, 18.0, 355.0, True),
        ("BRG_GG_NORTH", "Golden Gate Bridge North Tower", 37.8267, -122.4787, 746.0, 32.0, 18.0, 355.0, True),
        ("BRG_GG_DECK", "Golden Gate Bridge Span", 37.8190, -122.4785, 220.0, 28.0, 1900.0, 355.0, False),
        # SF-Oakland Bay Bridge
        ("BRG_BAY_W1", "Bay Bridge West Tower 1", 37.7930, -122.3820, 526.0, 30.0, 18.0, 47.0, True),
        ("BRG_BAY_W2", "Bay Bridge West Tower 2", 37.8035, -122.3735, 526.0, 30.0, 18.0, 47.0, True),
        ("BRG_BAY_SAS", "Bay Bridge East SAS Tower", 37.8155, -122.3465, 525.0, 30.0, 20.0, 72.0, True),
        # San Mateo-Hayward Bridge (high-rise navigation span north of KSQL)
        ("BRG_SMH_SPAN", "San Mateo-Hayward Bridge Span", 37.5855, -122.2485, 135.0, 26.0, 1200.0, 62.0, True),
        # Dumbarton Bridge (visible off KPAO RWY 31 climbout)
        ("BRG_DUMBARTON", "Dumbarton Bridge Main Span", 37.5045, -122.1195, 95.0, 26.0, 900.0, 54.0, True),
        # Carquinez Bridge
        ("BRG_CARQUINEZ", "Carquinez Bridge Towers", 38.0608, -122.2265, 420.0, 32.0, 420.0, 20.0, True),
    ]
    for oid, name, lat, lon, h_ft, w_m, d_m, hdg, lit in bridges:
        obs_list.append(
            VerticalObstacle(
                id=oid,
                kind="BRIDGE",
                name=name,
                lat_deg=lat,
                lon_deg=lon,
                base_elev_ft=0.0,
                height_agl_ft=h_ft,
                width_m=w_m,
                depth_m=d_m,
                heading_true_deg=hdg,
                lit_beacon=lit,
            )
        )

    # 4. Mountain & Ridge FAA DOF Radio Masts
    masts: list[tuple[str, str, float, float, float]] = [
        ("MAST_SUTRO", "Sutro Tower", 37.7552, -122.4528, 977.0),
        ("MAST_SAN_BRUNO", "San Bruno Mountain Radio Mast", 37.6885, -122.4342, 360.0),
        ("MAST_MONUMENT_PK", "Monument Peak Radio Mast", 37.4848, -121.8725, 280.0),
        ("MAST_MT_DIABLO", "Mount Diablo Broadcast Tower", 37.8816, -121.9142, 240.0),
        ("MAST_LOMA_PRIETA", "Loma Prieta Radio Tower", 37.1108, -121.8442, 260.0),
    ]
    for oid, name, lat, lon, h_ft in masts:
        base_ft = _elev_at(terrain, lat, lon, 1200.0)
        obs_list.append(
            VerticalObstacle(
                id=oid,
                kind="MAST",
                name=name,
                lat_deg=lat,
                lon_deg=lon,
                base_elev_ft=base_ft,
                height_agl_ft=h_ft,
                width_m=18.0,
                depth_m=18.0,
                heading_true_deg=0.0,
                lit_beacon=True,
            )
        )

    return ObstacleCatalog(tuple(obs_list))
