"""Published FAA Instrument Approach Procedures (RNAV GPS LPV/LNAV & VOR/DME) & Holding Fixes.

Lives under `leftseat.core` as immutable published aeronautical chart data shared cleanly
across `sim/` (WorldModel), `pilot/` (IFR & holding controllers), `server/`, and `web/`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Any

from leftseat.core.airport import Airport
from leftseat.core.geo import (
    FT_PER_M,
    M_PER_FT,
    bearing_deg,
    distance_m,
    enu_to_latlon,
    heading_diff_deg,
    heading_to_unit_en,
    latlon_to_enu_m,
    wrap_360,
)
from leftseat.core.nav import M_PER_NM, NORCAL_VORS, VorBeacon
from leftseat.core.obstacles import ObstacleCatalog
from leftseat.core.terrain import TerrainGrid


class ApproachType(str, Enum):
    """Published FAA instrument approach category."""

    ILS = "ILS"
    RNAV_LPV = "RNAV_LPV"
    RNAV_LNAV = "RNAV_LNAV"
    VOR_DME = "VOR_DME"


@dataclass(frozen=True, slots=True)
class ApproachFix:
    """Single published fix on an instrument approach procedure."""

    name: str
    lat_deg: float
    lon_deg: float
    role: str  # "IAF" | "IF" | "FAF" | "STEPDOWN" | "MAP" | "MAHP"
    min_alt_msl_ft: float
    dme_nm: float | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "lat_deg": round(self.lat_deg, 6),
            "lon_deg": round(self.lon_deg, 6),
            "role": self.role,
            "min_alt_msl_ft": round(self.min_alt_msl_ft, 1),
            "dme_nm": None if self.dme_nm is None else round(self.dme_nm, 2),
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> ApproachFix:
        return cls(
            name=str(d["name"]),
            lat_deg=float(d["lat_deg"]),
            lon_deg=float(d["lon_deg"]),
            role=str(d["role"]),
            min_alt_msl_ft=float(d["min_alt_msl_ft"]),
            dme_nm=None if d.get("dme_nm") is None else float(d["dme_nm"]),
        )


@dataclass(frozen=True, slots=True)
class HoldingPattern:
    """Published FAA AIM 5-3-8 holding pattern racetrack geometry."""

    fix_name: str
    fix_lat_deg: float
    fix_lon_deg: float
    inbound_course_true_deg: float
    inbound_course_mag_deg: float
    turn_direction: str = "RIGHT"  # "RIGHT" (standard) or "LEFT" (non-standard)
    leg_time_s: float = 60.0
    leg_length_nm: float | None = None
    min_alt_msl_ft: float = 3000.0
    nav_source: str = "GPS"  # "GPS" or "VOR"
    vor_ident: str | None = None
    vor_freq_mhz: float | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "fix_name": self.fix_name,
            "fix_lat_deg": round(self.fix_lat_deg, 6),
            "fix_lon_deg": round(self.fix_lon_deg, 6),
            "inbound_course_true_deg": round(self.inbound_course_true_deg, 2),
            "inbound_course_mag_deg": round(self.inbound_course_mag_deg, 2),
            "turn_direction": self.turn_direction,
            "leg_time_s": round(self.leg_time_s, 1),
            "leg_length_nm": None if self.leg_length_nm is None else round(self.leg_length_nm, 2),
            "min_alt_msl_ft": round(self.min_alt_msl_ft, 1),
            "nav_source": self.nav_source,
            "vor_ident": self.vor_ident,
            "vor_freq_mhz": self.vor_freq_mhz,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> HoldingPattern:
        return cls(
            fix_name=str(d["fix_name"]),
            fix_lat_deg=float(d["fix_lat_deg"]),
            fix_lon_deg=float(d["fix_lon_deg"]),
            inbound_course_true_deg=float(d["inbound_course_true_deg"]),
            inbound_course_mag_deg=float(d["inbound_course_mag_deg"]),
            turn_direction=str(d.get("turn_direction", "RIGHT")).upper(),
            leg_time_s=float(d.get("leg_time_s", 60.0)),
            leg_length_nm=None if d.get("leg_length_nm") is None else float(d["leg_length_nm"]),
            min_alt_msl_ft=float(d.get("min_alt_msl_ft", 3000.0)),
            nav_source=str(d.get("nav_source", "GPS")).upper(),
            vor_ident=d.get("vor_ident"),
            vor_freq_mhz=None if d.get("vor_freq_mhz") is None else float(d["vor_freq_mhz"]),
        )


@dataclass(frozen=True, slots=True)
class InstrumentApproachProcedure:
    """Published FAA Instrument Approach Plate (RNAV GPS LPV/LNAV or VOR/DME)."""

    id: str
    airport_icao: str
    runway_end_id: str
    approach_type: ApproachType
    title: str
    iaf_fixes: tuple[ApproachFix, ...]
    final_legs: tuple[ApproachFix, ...]  # Ordered: IF -> FAF -> [STEPDOWN...] -> MAP
    final_course_true_deg: float
    final_course_mag_deg: float
    glidepath_deg: float
    da_msl_ft: float | None
    mda_msl_ft: float | None
    min_vis_sm: float
    missed_hold: HoldingPattern
    vor_ident: str | None = None
    vor_freq_mhz: float | None = None
    vor_to_from_final: str = "FROM"  # "TO" or "FROM" on final segment
    iaf_hold: HoldingPattern | None = None

    def fix_by_role(self, role: str) -> ApproachFix | None:
        role_u = role.upper()
        for fx in self.final_legs:
            if fx.role.upper() == role_u:
                return fx
        for fx in self.iaf_fixes:
            if fx.role.upper() == role_u:
                return fx
        return None

    def stepdown_fixes(self) -> tuple[ApproachFix, ...]:
        return tuple(fx for fx in self.final_legs if fx.role.upper() == "STEPDOWN")

    def select_best_iaf(self, lat_deg: float, lon_deg: float) -> ApproachFix:
        """Select the nearest T-transition IAF to `(lat_deg, lon_deg)`."""
        if not self.iaf_fixes:
            return self.final_legs[0]
        return min(
            self.iaf_fixes,
            key=lambda fx: distance_m(lat_deg, lon_deg, fx.lat_deg, fx.lon_deg),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "airport_icao": self.airport_icao,
            "runway_end_id": self.runway_end_id,
            "approach_type": self.approach_type.value,
            "title": self.title,
            "iaf_fixes": [fx.to_dict() for fx in self.iaf_fixes],
            "final_legs": [fx.to_dict() for fx in self.final_legs],
            "final_course_true_deg": round(self.final_course_true_deg, 2),
            "final_course_mag_deg": round(self.final_course_mag_deg, 2),
            "glidepath_deg": round(self.glidepath_deg, 2),
            "da_msl_ft": None if self.da_msl_ft is None else round(self.da_msl_ft, 1),
            "mda_msl_ft": None if self.mda_msl_ft is None else round(self.mda_msl_ft, 1),
            "min_vis_sm": round(self.min_vis_sm, 2),
            "vor_ident": self.vor_ident,
            "vor_freq_mhz": self.vor_freq_mhz,
            "vor_to_from_final": self.vor_to_from_final,
            "iaf_hold": None if self.iaf_hold is None else self.iaf_hold.to_dict(),
            "missed_hold": self.missed_hold.to_dict(),
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> InstrumentApproachProcedure:
        return cls(
            id=str(d["id"]),
            airport_icao=str(d["airport_icao"]),
            runway_end_id=str(d["runway_end_id"]),
            approach_type=ApproachType(str(d["approach_type"])),
            title=str(d["title"]),
            iaf_fixes=tuple(ApproachFix.from_dict(x) for x in d.get("iaf_fixes", ())),
            final_legs=tuple(ApproachFix.from_dict(x) for x in d.get("final_legs", ())),
            final_course_true_deg=float(d["final_course_true_deg"]),
            final_course_mag_deg=float(d["final_course_mag_deg"]),
            glidepath_deg=float(d.get("glidepath_deg", 3.0)),
            da_msl_ft=None if d.get("da_msl_ft") is None else float(d["da_msl_ft"]),
            mda_msl_ft=None if d.get("mda_msl_ft") is None else float(d["mda_msl_ft"]),
            min_vis_sm=float(d.get("min_vis_sm", 0.75)),
            vor_ident=d.get("vor_ident"),
            vor_freq_mhz=None if d.get("vor_freq_mhz") is None else float(d["vor_freq_mhz"]),
            vor_to_from_final=str(d.get("vor_to_from_final", "FROM")),
            iaf_hold=None if d.get("iaf_hold") is None else HoldingPattern.from_dict(d["iaf_hold"]),
            missed_hold=HoldingPattern.from_dict(d["missed_hold"]),
        )


@dataclass(frozen=True, slots=True)
class RnavGuidanceReading:
    """Pure cockpit Garmin WAAS GPS RNAV CDI & LPV Glidepath reading.

    Sign convention matches `IlsReading`:
    - `cdi_dots > 0`: needle RIGHT -> aircraft is LEFT of course -> fly right.
    - `gp_dots > 0`: needle UP -> aircraft is BELOW glidepath -> fly up.
    Full scale is +-5.0 dots.
    """

    valid: bool = False
    mode: str = "TERM"  # "TERM", "LNAV", "LPV"
    cdi_dots: float = 0.0
    gp_valid: bool = False
    gp_dots: float = 0.0
    cross_track_m: float = 0.0
    dist_to_map_nm: float = 0.0
    full_scale_nm: float = 1.0


def compute_rnav_guidance(
    proc: InstrumentApproachProcedure,
    gps_lat_deg: float,
    gps_lon_deg: float,
    gps_alt_msl_ft: float,
    active_leg_role: str = "FINAL",
    lpv_active: bool = True,
) -> RnavGuidanceReading:
    """Compute realistic Garmin WAAS RNAV CDI & angular LPV glidepath dots purely from GPS."""
    map_fix = proc.fix_by_role("MAP")
    if map_fix is None:
        return RnavGuidanceReading(valid=False)

    ue, un = heading_to_unit_en(proc.final_course_true_deg)
    re, rn = un, -ue  # +cross = right of inbound final course
    e_m, n_m = latlon_to_enu_m(gps_lat_deg, gps_lon_deg, map_fix.lat_deg, map_fix.lon_deg)
    along_m = e_m * ue + n_m * un  # Negative approaching MAP
    cross_m = e_m * re + n_m * rn
    dist_to_map_m = max(0.0, -along_m)
    dist_to_map_nm = math.hypot(e_m, n_m) / M_PER_NM

    role_u = active_leg_role.upper()
    is_final = role_u in ("FINAL", "FAF", "STEPDOWN", "MAP")
    use_lpv = is_final and lpv_active and (proc.da_msl_ft is not None) and (
        proc.approach_type in (ApproachType.RNAV_LPV, ApproachType.RNAV_LNAV)
    )

    if use_lpv:
        mode = "LPV"
        # Garmin WAAS LPV angular lateral sensitivity: +-2.0 deg from aimpoint beyond threshold,
        # floor at +-0.12 nm near threshold (~222 m full scale)
        ang_full_scale_m = (dist_to_map_m + 1800.0) * math.tan(math.radians(2.0))
        full_scale_m = max(0.12 * M_PER_NM, min(1.0 * M_PER_NM, ang_full_scale_m))
    elif is_final:
        mode = "LNAV"
        full_scale_m = 0.30 * M_PER_NM
    else:
        mode = "TERM"
        full_scale_m = 1.00 * M_PER_NM

    # Positive cdi_dots => aircraft is LEFT (cross_m < 0) -> fly RIGHT
    cdi_dots = max(-5.0, min(5.0, (-cross_m / max(50.0, full_scale_m)) * 5.0))

    gp_valid = False
    gp_dots = 0.0
    if use_lpv and along_m < -40.0 and dist_to_map_nm <= 11.0:
        gp_valid = True
        # Target vertical crossing height: MAP elevation + 50 ft TCH at aimpoint 80 m past MAP
        aim_dist_m = max(40.0, 80.0 - along_m)
        ref_elev_ft = map_fix.min_alt_msl_ft
        dh_m = (gps_alt_msl_ft - ref_elev_ft) * M_PER_FT
        elev_ang_deg = math.degrees(math.atan2(dh_m, aim_dist_m))
        gp_err_deg = proc.glidepath_deg - elev_ang_deg
        # +-0.7 deg full scale = +-5.0 dots (matches ILS glideslope scaling)
        gp_dots = max(-5.0, min(5.0, gp_err_deg * (5.0 / 0.7)))

    return RnavGuidanceReading(
        valid=True,
        mode=mode,
        cdi_dots=cdi_dots,
        gp_valid=gp_valid,
        gp_dots=gp_dots,
        cross_track_m=cross_m,
        dist_to_map_nm=dist_to_map_nm,
        full_scale_nm=full_scale_m / M_PER_NM,
    )


class ProcedureCatalog:
    """Indexed collection of published FAA instrument approach procedures."""

    def __init__(
        self,
        procedures: tuple[InstrumentApproachProcedure, ...] | list[InstrumentApproachProcedure] = (),
    ) -> None:
        self.procedures: tuple[InstrumentApproachProcedure, ...] = tuple(procedures)
        self._by_id: dict[str, InstrumentApproachProcedure] = {
            p.id.upper(): p for p in self.procedures
        }
        self._by_airport: dict[str, list[InstrumentApproachProcedure]] = {}
        for p in self.procedures:
            self._by_airport.setdefault(p.airport_icao.upper(), []).append(p)

    def __len__(self) -> int:
        return len(self.procedures)

    def get(self, procedure_id: str) -> InstrumentApproachProcedure | None:
        return self._by_id.get(procedure_id.upper())

    def for_airport(self, icao: str) -> tuple[InstrumentApproachProcedure, ...]:
        return tuple(self._by_airport.get(icao.upper(), ()))

    def find(
        self,
        icao: str,
        runway_end_id: str | None = None,
        approach_type: ApproachType | None = None,
    ) -> InstrumentApproachProcedure | None:
        for p in self._by_airport.get(icao.upper(), ()):
            if runway_end_id is not None and p.runway_end_id.upper() != runway_end_id.upper():
                continue
            if approach_type is not None and p.approach_type != approach_type:
                continue
            return p
        return None

    def to_list(self) -> list[dict[str, Any]]:
        return [p.to_dict() for p in self.procedures]


def _round_up_100(alt_ft: float) -> float:
    return math.ceil(alt_ft / 100.0) * 100.0


def _sample_max_terrain_ft(
    lat1: float,
    lon1: float,
    lat2: float,
    lon2: float,
    terrain: TerrainGrid | None,
    obstacles: ObstacleCatalog | None,
    fallback_elev_ft: float,
    samples: int = 24,
) -> float:
    if terrain is not None:
        return terrain.max_elevation_along_segment_ft(
            lat1,
            lon1,
            lat2,
            lon2,
            samples=samples,
            corridor_half_width_deg=0.015,
            obstacle_catalog=obstacles,
        )
    max_z = fallback_elev_ft
    if obstacles is not None and len(obstacles) > 0:
        for obs, _ in obstacles.obstacles_along_segment(
            lat1, lon1, lat2, lon2, corridor_half_width_m=900.0
        ):
            max_z = max(max_z, obs.top_msl_ft)
    return max_z


def _sample_area_max_terrain_ft(
    center_lat: float,
    center_lon: float,
    radius_m: float,
    terrain: TerrainGrid | None,
    obstacles: ObstacleCatalog | None,
    fallback_elev_ft: float,
) -> float:
    """Sample peak terrain + obstacle top inside `radius_m` of a holding fix."""
    if terrain is None:
        return fallback_elev_ft
    max_z = terrain.elevation_ft(center_lat, center_lon)
    for ring_frac in (0.5, 1.0):
        r = radius_m * ring_frac
        for k in range(8):
            az = k * 45.0
            ue, un = heading_to_unit_en(az)
            la, lo = enu_to_latlon(r * ue, r * un, center_lat, center_lon)
            max_z = max(max_z, terrain.elevation_ft(la, lo))
    if obstacles is not None and len(obstacles) > 0:
        for obs in obstacles.obstacles_near(center_lat, center_lon, radius_m=radius_m):
            max_z = max(max_z, obs.top_msl_ft)
    return max_z


def _build_terrain_safe_mahp(
    airport: Airport,
    runway_end_id: str,
    final_course_true_deg: float,
    terrain: TerrainGrid | None,
    obstacles: ObstacleCatalog | None,
    nav_source: str = "GPS",
    vor: VorBeacon | None = None,
) -> HoldingPattern:
    """Place a terrain-safe Missed Approach Holding Pattern (`MAHP`) past the departure end."""
    _, thr, opp = airport.get_runway_by_end(runway_end_id)
    base_elev = thr.elevation_ft

    # Evaluate straight-ahead, offset, and climbing-turn-back sectors (e.g., KTVL RWY 18 turning
    # back over flat Lake Tahoe instead of climbing into the 10,000+ ft Sierra Crest wall).
    best_score = float("inf")
    best_lat, best_lon = opp.lat_deg, opp.lon_deg
    best_hdg = final_course_true_deg
    best_peak_ft = base_elev

    for off_deg in (0.0, -25.0, 25.0, -55.0, 55.0, -90.0, 90.0, -135.0, 135.0, 180.0):
        az = wrap_360(final_course_true_deg + off_deg)
        ue, un = heading_to_unit_en(az)
        dist_m = 5.5 * M_PER_NM
        cand_lat, cand_lon = enu_to_latlon(dist_m * ue, dist_m * un, opp.lat_deg, opp.lon_deg)
        seg_peak = _sample_max_terrain_ft(
            opp.lat_deg, opp.lon_deg, cand_lat, cand_lon, terrain, obstacles, base_elev, samples=16
        )
        hold_peak = _sample_area_max_terrain_ft(
            cand_lat, cand_lon, 4800.0, terrain, obstacles, base_elev
        )
        # Also sample full RIGHT-turn holding racetrack footprint (4.5 km outbound + 4.2 km holding side)
        in_true = wrap_360(az + 180.0)
        ue_i, un_i = heading_to_unit_en(in_true)
        re_i, rn_i = un_i, -ue_i
        if terrain is not None:
            for along in (-4800.0, -3000.0, -1500.0, 0.0, 1200.0):
                for cross in (-1200.0, 0.0, 1800.0, 3400.0, 4600.0):
                    rla, rlo = enu_to_latlon(
                        along * ue_i + cross * re_i,
                        along * un_i + cross * rn_i,
                        cand_lat,
                        cand_lon,
                    )
                    hold_peak = max(hold_peak, terrain.elevation_ft(rla, rlo))
        peak_ft = max(seg_peak, hold_peak)
        # Prefer straight ahead when terrain is benign, else strongly prefer lower basin/water
        score = peak_ft + abs(off_deg) * 10.0
        if score < best_score:
            best_score = score
            best_lat, best_lon = cand_lat, cand_lon
            best_hdg = az
            best_peak_ft = peak_ft

    min_hold_alt = _round_up_100(max(base_elev + 1600.0, best_peak_ft + 1000.0))
    # Never cap below best_peak_ft + 1000 ft so the holding racetrack always clears terrain safely
    min_hold_alt = max(min_hold_alt, _round_up_100(best_peak_ft + 1000.0))
    inbound_true = wrap_360(best_hdg + 180.0)
    inbound_mag = wrap_360(inbound_true - airport.mag_variation_deg)
    fix_name = f"MA{airport.icao[1:]}"[:5].upper()

    return HoldingPattern(
        fix_name=fix_name,
        fix_lat_deg=best_lat,
        fix_lon_deg=best_lon,
        inbound_course_true_deg=inbound_true,
        inbound_course_mag_deg=inbound_mag,
        turn_direction="RIGHT",
        leg_time_s=60.0,
        leg_length_nm=None,
        min_alt_msl_ft=min_hold_alt,
        nav_source=nav_source,
        vor_ident=vor.ident if vor is not None else None,
        vor_freq_mhz=vor.freq_mhz if vor is not None else None,
    )


def _build_rnav_t_approach(
    airport: Airport,
    runway_end_id: str,
    terrain: TerrainGrid | None,
    obstacles: ObstacleCatalog | None,
) -> InstrumentApproachProcedure:
    """Build a terrain-cleared FAA RNAV (GPS) T-architecture LPV/LNAV approach."""
    rwy, thr, _ = airport.get_runway_by_end(runway_end_id)
    crs_true = thr.heading_true_deg
    crs_mag = thr.heading_mag_deg
    ue, un = heading_to_unit_en(crs_true)
    re, rn = un, -ue

    def _pt(along_nm: float, cross_nm: float) -> tuple[float, float]:
        e = along_nm * M_PER_NM * ue + cross_nm * M_PER_NM * re
        n = along_nm * M_PER_NM * un + cross_nm * M_PER_NM * rn
        return enu_to_latlon(e, n, thr.lat_deg, thr.lon_deg)

    map_lat, map_lon = thr.lat_deg, thr.lon_deg
    step_lat, step_lon = _pt(-2.0, 0.0)
    faf_lat, faf_lon = _pt(-5.0, 0.0)
    if_lat, if_lon = _pt(-8.5, 0.0)
    iaf_l_lat, iaf_l_lon = _pt(-8.5, -4.0)
    iaf_c_lat, iaf_c_lon = _pt(-12.0, 0.0)
    iaf_r_lat, iaf_r_lon = _pt(-8.5, 4.0)

    # Check final approach glidepath clearance against DEM + 3D obstacles
    glidepath_deg = 3.0
    if terrain is not None:
        for cand_gp in (3.0, 3.3, 3.5):
            faf_gp_alt = thr.elevation_ft + 50.0 + (5.0 * M_PER_NM * math.tan(math.radians(cand_gp)) * FT_PER_M)
            min_clr_ft, _ = terrain.raycast_ridge_clearance_ft(
                faf_lat,
                faf_lon,
                faf_gp_alt,
                map_lat,
                map_lon,
                thr.elevation_ft + 50.0,
                step_m=200.0,
                clearance_pad_ft=180.0,
                obstacle_catalog=obstacles,
            )
            glidepath_deg = cand_gp
            if min_clr_ft >= 0.0:
                break

    tan_gp = math.tan(math.radians(glidepath_deg))
    # Compute stepdown, FAF, IF, and IAF minimum altitudes clearing DEM + obstacles
    terr_final_inner = _sample_max_terrain_ft(
        step_lat, step_lon, map_lat, map_lon, terrain, obstacles, thr.elevation_ft, samples=16
    )
    terr_final_outer = _sample_max_terrain_ft(
        faf_lat, faf_lon, step_lat, step_lon, terrain, obstacles, thr.elevation_ft, samples=16
    )
    terr_inter = _sample_max_terrain_ft(
        if_lat, if_lon, faf_lat, faf_lon, terrain, obstacles, thr.elevation_ft, samples=20
    )

    # DA (LPV) >= 250 ft above threshold; MDA (LNAV) >= 420 ft above threshold & terrain-cleared
    da_msl_ft = round(max(thr.elevation_ft + 250.0, terr_final_inner + 250.0 if terr_final_inner > thr.elevation_ft + 120.0 else thr.elevation_ft + 250.0), 0)
    mda_msl_ft = _round_up_100(max(thr.elevation_ft + 420.0, terr_final_inner + 320.0))

    step_gp_alt = thr.elevation_ft + 50.0 + (2.0 * M_PER_NM * tan_gp * FT_PER_M)
    step_alt = _round_up_100(max(step_gp_alt, terr_final_outer + 350.0, mda_msl_ft + 200.0))

    faf_gp_alt = thr.elevation_ft + 50.0 + (5.0 * M_PER_NM * tan_gp * FT_PER_M)
    faf_alt = _round_up_100(max(faf_gp_alt, terr_final_outer + 500.0, step_alt + 400.0))

    if_alt = _round_up_100(max(faf_alt + 300.0, terr_inter + 600.0))

    # T-transition IAFs
    iaf_specs = [
        ("L", iaf_l_lat, iaf_l_lon),
        ("C", iaf_c_lat, iaf_c_lon),
        ("R", iaf_r_lat, iaf_r_lon),
    ]
    iaf_fixes: list[ApproachFix] = []
    pfx = airport.icao[1:4].upper()
    for suffix, ilat, ilon in iaf_specs:
        terr_t = _sample_max_terrain_ft(
            ilat, ilon, if_lat, if_lon, terrain, obstacles, thr.elevation_ft, samples=16
        )
        iaf_alt = _round_up_100(max(if_alt + 200.0, terr_t + 800.0))
        iaf_fixes.append(
            ApproachFix(
                name=f"{pfx}I{suffix}",
                lat_deg=ilat,
                lon_deg=ilon,
                role="IAF",
                min_alt_msl_ft=iaf_alt,
            )
        )

    center_iaf = iaf_fixes[1]
    iaf_hold = HoldingPattern(
        fix_name=center_iaf.name,
        fix_lat_deg=center_iaf.lat_deg,
        fix_lon_deg=center_iaf.lon_deg,
        inbound_course_true_deg=crs_true,
        inbound_course_mag_deg=crs_mag,
        turn_direction="RIGHT",
        leg_time_s=60.0,
        leg_length_nm=4.0,
        min_alt_msl_ft=center_iaf.min_alt_msl_ft,
        nav_source="GPS",
    )

    final_legs = (
        ApproachFix(name=f"{pfx}IF", lat_deg=if_lat, lon_deg=if_lon, role="IF", min_alt_msl_ft=if_alt),
        ApproachFix(name=f"{pfx}FA", lat_deg=faf_lat, lon_deg=faf_lon, role="FAF", min_alt_msl_ft=faf_alt),
        ApproachFix(name=f"{pfx}SD", lat_deg=step_lat, lon_deg=step_lon, role="STEPDOWN", min_alt_msl_ft=step_alt),
        ApproachFix(name=f"RW{runway_end_id}", lat_deg=map_lat, lon_deg=map_lon, role="MAP", min_alt_msl_ft=thr.elevation_ft + 50.0),
    )

    missed_hold = _build_terrain_safe_mahp(
        airport, runway_end_id, crs_true, terrain, obstacles, nav_source="GPS"
    )

    _ = rwy
    return InstrumentApproachProcedure(
        id=f"{airport.icao}_RNAV_{runway_end_id}",
        airport_icao=airport.icao,
        runway_end_id=runway_end_id,
        approach_type=ApproachType.RNAV_LPV,
        title=f"RNAV (GPS) RWY {runway_end_id}",
        iaf_fixes=tuple(iaf_fixes),
        final_legs=final_legs,
        final_course_true_deg=crs_true,
        final_course_mag_deg=crs_mag,
        glidepath_deg=glidepath_deg,
        da_msl_ft=da_msl_ft,
        mda_msl_ft=mda_msl_ft,
        min_vis_sm=0.75,
        missed_hold=missed_hold,
        iaf_hold=iaf_hold,
    )


def _build_vor_dme_approach(
    airport: Airport,
    runway_end_id: str,
    vor: VorBeacon,
    terrain: TerrainGrid | None,
    obstacles: ObstacleCatalog | None,
) -> InstrumentApproachProcedure:
    """Build a published GPS-denied VOR/DME non-precision approach tied to `vor`."""
    _, thr, _ = airport.get_runway_by_end(runway_end_id)
    d_vor_thr_nm = distance_m(vor.lat_deg, vor.lon_deg, thr.lat_deg, thr.lon_deg) / M_PER_NM

    # Determine whether the final approach tracks TO the VOR (station near/past threshold)
    # or FROM the VOR (station upwind of threshold on final approach course).
    brg_v_to_thr = bearing_deg(vor.lat_deg, vor.lon_deg, thr.lat_deg, thr.lon_deg)
    brg_thr_to_v = bearing_deg(thr.lat_deg, thr.lon_deg, vor.lat_deg, vor.lon_deg)

    if d_vor_thr_nm <= 0.35:
        # On-field VOR (e.g., KSJC SJC): final course aligns with runway TO the VOR
        crs_true = thr.heading_true_deg
        vor_to_from_final = "TO"
    elif abs(heading_diff_deg(brg_thr_to_v, thr.heading_true_deg)) <= 45.0:
        # Station ahead of threshold along final (e.g., KOAK OAK, KMOD MOD): track TO VOR
        crs_true = brg_thr_to_v
        vor_to_from_final = "TO"
    else:
        # Station behind threshold (e.g., KCCR CCR, KSAC SAC, KSTS PYE, KTRK SWR, KRNO FMG): track FROM VOR
        crs_true = brg_v_to_thr
        vor_to_from_final = "FROM"

    crs_mag = wrap_360(crs_true - vor.mag_variation_deg)
    ue, un = heading_to_unit_en(crs_true)

    # Helper: point at signed distance `s_nm` along `crs_true` from the VOR station
    # (negative = approaching VOR on TO side; positive = past VOR on FROM side)
    def _vor_pt(s_nm: float) -> tuple[float, float, float]:
        lat, lon = enu_to_latlon(s_nm * M_PER_NM * ue, s_nm * M_PER_NM * un, vor.lat_deg, vor.lon_deg)
        return lat, lon, abs(s_nm)

    if vor_to_from_final == "TO":
        # MAP right before threshold (on TO side of VOR)
        map_s = -(d_vor_thr_nm + 0.25)
        step_s = map_s - 2.2
        faf_s = map_s - 5.0
        if_s = map_s - 8.0
        iaf_s = map_s - 10.5
    else:
        # Final proceeds FROM VOR toward threshold at `s = +d_vor_thr_nm`
        map_s = max(0.8, d_vor_thr_nm - 0.30)
        if d_vor_thr_nm >= 6.0:
            # Distant VOR (KSTS/PYE, KTRK/SWR): FAF and stepdown are both on FROM side
            step_s = max(1.0, map_s - 2.2)
            faf_s = max(1.5, map_s - 5.0)
            if_s = max(0.5, faf_s - 3.0)
            iaf_s = if_s - 2.5
        elif d_vor_thr_nm >= 3.8:
            # Mid-distance VOR (KSAC/SAC at 4.5 nm): FAF right at VOR, stepdown halfway
            step_s = 0.52 * map_s
            faf_s = 0.0
            if_s = -3.0
            iaf_s = -6.0
        else:
            # Near VOR (KCCR/CCR at 2.96 nm): FAF at VOR station passage (0.0 DME), stepdown at 1.4 DME
            step_s = 0.52 * map_s
            faf_s = 0.0
            if_s = -3.5
            iaf_s = -6.5

    iaf_lat, iaf_lon, iaf_dme = _vor_pt(iaf_s)
    if_lat, if_lon, if_dme = _vor_pt(if_s)
    faf_lat, faf_lon, faf_dme = _vor_pt(faf_s)
    step_lat, step_lon, step_dme = _vor_pt(step_s)
    map_lat, map_lon, map_dme = _vor_pt(map_s)

    # Terrain + obstacle clearance on every segment
    terr_inner = _sample_max_terrain_ft(
        step_lat, step_lon, map_lat, map_lon, terrain, obstacles, thr.elevation_ft, samples=16
    )
    terr_outer = _sample_max_terrain_ft(
        faf_lat, faf_lon, step_lat, step_lon, terrain, obstacles, thr.elevation_ft, samples=16
    )
    terr_inter = _sample_max_terrain_ft(
        if_lat, if_lon, faf_lat, faf_lon, terrain, obstacles, thr.elevation_ft, samples=16
    )
    terr_iaf = _sample_max_terrain_ft(
        iaf_lat, iaf_lon, if_lat, if_lon, terrain, obstacles, thr.elevation_ft, samples=16
    )

    mda_msl_ft = _round_up_100(max(thr.elevation_ft + 460.0, terr_inner + 350.0))
    step_dist_nm = max(0.8, map_s - step_s)
    faf_dist_nm = max(2.2, map_s - faf_s)
    step_alt = _round_up_100(
        max(
            mda_msl_ft + 250.0,
            thr.elevation_ft + step_dist_nm * M_PER_NM * math.tan(math.radians(3.1)) * FT_PER_M,
            terr_outer + 380.0,
        )
    )
    faf_alt = _round_up_100(
        max(
            step_alt + 400.0,
            thr.elevation_ft + faf_dist_nm * M_PER_NM * math.tan(math.radians(3.1)) * FT_PER_M,
            terr_outer + 500.0,
            terr_inter + 500.0,
        )
    )
    if_alt = _round_up_100(max(faf_alt + 200.0, terr_inter + 650.0))
    iaf_alt = _round_up_100(max(if_alt + 200.0, terr_iaf + 800.0))

    vid = vor.ident.upper()
    iaf_fix = ApproachFix(
        name=f"{vid}{round(iaf_dme):02d}",
        lat_deg=iaf_lat,
        lon_deg=iaf_lon,
        role="IAF",
        min_alt_msl_ft=iaf_alt,
        dme_nm=round(iaf_dme, 2),
    )
    final_legs = (
        ApproachFix(
            name=f"{vid}{round(if_dme):02d}",
            lat_deg=if_lat,
            lon_deg=if_lon,
            role="IF",
            min_alt_msl_ft=if_alt,
            dme_nm=round(if_dme, 2),
        ),
        ApproachFix(
            name=vid if faf_dme < 0.2 else f"{vid}FA",
            lat_deg=faf_lat,
            lon_deg=faf_lon,
            role="FAF",
            min_alt_msl_ft=faf_alt,
            dme_nm=round(faf_dme, 2),
        ),
        ApproachFix(
            name=f"{vid}SD",
            lat_deg=step_lat,
            lon_deg=step_lon,
            role="STEPDOWN",
            min_alt_msl_ft=step_alt,
            dme_nm=round(step_dme, 2),
        ),
        ApproachFix(
            name=f"MAP{runway_end_id}",
            lat_deg=map_lat,
            lon_deg=map_lon,
            role="MAP",
            min_alt_msl_ft=mda_msl_ft,
            dme_nm=round(map_dme, 2),
        ),
    )

    iaf_hold = HoldingPattern(
        fix_name=iaf_fix.name,
        fix_lat_deg=iaf_fix.lat_deg,
        fix_lon_deg=iaf_fix.lon_deg,
        inbound_course_true_deg=crs_true,
        inbound_course_mag_deg=crs_mag,
        turn_direction="RIGHT",
        leg_time_s=60.0,
        leg_length_nm=4.0,
        min_alt_msl_ft=iaf_alt,
        nav_source="VOR",
        vor_ident=vor.ident,
        vor_freq_mhz=vor.freq_mhz,
    )

    # Missed approach hold: at the VOR itself if safe/nearby, else terrain-safe MAHP on VOR radial
    vor_hold_peak = _sample_area_max_terrain_ft(
        vor.lat_deg, vor.lon_deg, 3500.0, terrain, obstacles, thr.elevation_ft
    )
    if d_vor_thr_nm <= 6.0 and vor_hold_peak < thr.elevation_ft + 2500.0:
        missed_hold = HoldingPattern(
            fix_name=vor.ident,
            fix_lat_deg=vor.lat_deg,
            fix_lon_deg=vor.lon_deg,
            inbound_course_true_deg=crs_true,
            inbound_course_mag_deg=crs_mag,
            turn_direction="RIGHT",
            leg_time_s=60.0,
            leg_length_nm=None,
            min_alt_msl_ft=_round_up_100(max(thr.elevation_ft + 1800.0, vor_hold_peak + 1000.0)),
            nav_source="VOR",
            vor_ident=vor.ident,
            vor_freq_mhz=vor.freq_mhz,
        )
    else:
        missed_hold = _build_terrain_safe_mahp(
            airport, runway_end_id, crs_true, terrain, obstacles, nav_source="VOR", vor=vor
        )

    return InstrumentApproachProcedure(
        id=f"{airport.icao}_VOR_DME_{runway_end_id}",
        airport_icao=airport.icao,
        runway_end_id=runway_end_id,
        approach_type=ApproachType.VOR_DME,
        title=f"VOR/DME RWY {runway_end_id} ({vor.ident} {vor.freq_mhz:.2f})",
        iaf_fixes=(iaf_fix,),
        final_legs=final_legs,
        final_course_true_deg=crs_true,
        final_course_mag_deg=crs_mag,
        glidepath_deg=3.1,
        da_msl_ft=None,
        mda_msl_ft=mda_msl_ft,
        min_vis_sm=1.0,
        missed_hold=missed_hold,
        vor_ident=vor.ident,
        vor_freq_mhz=vor.freq_mhz,
        vor_to_from_final=vor_to_from_final,
        iaf_hold=iaf_hold,
    )


_PRIMARY_RNAV_RUNWAYS: dict[str, str] = {
    "KPAO": "31",
    "KSQL": "30",
    "KHAF": "30",
    "KSFO": "28L",
    "KMRY": "10R",
    "KSJC": "30L",
    "KRHV": "31R",
    "KWVI": "20",
    "1C9": "23",
    "KOAK": "30",
    "KHWD": "28L",
    "KCCR": "19R",
    "KLVK": "25R",
    "KDVO": "31",
    "KAPC": "19R",
    "KSTS": "32",
    "KSAC": "20",
    "KSCK": "29R",
    "KMOD": "28R",
    "O22": "17",
    "KPVF": "23",
    "KGOO": "25",
    "KTVL": "18",
    "KTRK": "29",
    "KRNO": "17R",
}

_VOR_DME_SPECS: tuple[tuple[str, str, str], ...] = (
    ("KCCR", "19R", "CCR"),
    ("KOAK", "30", "OAK"),
    ("KSJC", "12R", "SJC"),
    ("KMOD", "28R", "MOD"),
    ("KSAC", "02", "SAC"),
    ("KSTS", "32", "PYE"),
    ("KTRK", "11", "SWR"),
    ("KRNO", "17R", "FMG"),
)


def build_norcal_procedures(
    airports: dict[str, Airport],
    vors: tuple[VorBeacon, ...] = NORCAL_VORS,
    terrain: TerrainGrid | None = None,
    obstacles: ObstacleCatalog | None = None,
) -> ProcedureCatalog:
    """Build all 25 RNAV (GPS) LPV/LNAV approaches and 8 VOR/DME approaches for NorCal–Sierra."""
    procs: list[InstrumentApproachProcedure] = []
    vor_map = {v.ident.upper(): v for v in vors}

    # 1. 25 RNAV (GPS) T-architecture LPV/LNAV approaches (one per airport)
    for icao, ap in airports.items():
        rwy_id = _PRIMARY_RNAV_RUNWAYS.get(icao.upper())
        if rwy_id is None:
            rwy_id = next(iter(ap.runways.values())).end_a.id
        else:
            try:
                ap.get_runway_by_end(rwy_id)
            except KeyError:
                rwy_id = next(iter(ap.runways.values())).end_a.id
        procs.append(_build_rnav_t_approach(ap, rwy_id, terrain, obstacles))

    # 2. 8 Published VOR/DME non-precision approaches
    for icao, rwy_id, vor_ident in _VOR_DME_SPECS:
        ap = airports.get(icao)
        vor = vor_map.get(vor_ident)
        if ap is None or vor is None:
            continue
        try:
            ap.get_runway_by_end(rwy_id)
        except KeyError:
            continue
        procs.append(_build_vor_dme_approach(ap, rwy_id, vor, terrain, obstacles))

    return ProcedureCatalog(tuple(procs))
