"""Terrain-aware Cross-Country Route, Descent, and Pattern-Entry Planner (Zero-Cheat).

Lives strictly under `leftseat.pilot/` and imports ONLY `leftseat.core`.
Plans departure -> cruise waypoints -> Top of Descent -> 45-degree destination pattern
entry using published `Airport` charts and `TerrainGrid` elevation contours.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.airport import Airport
from leftseat.core.geo import (
    FT_PER_M,
    M_PER_FT,
    bearing_deg,
    distance_m,
    enu_to_latlon,
    heading_diff_deg,
    heading_to_unit_en,
    wrap_360,
)
from leftseat.core.terrain import TerrainGrid


@dataclass(frozen=True, slots=True)
class RouteWaypoint:
    """Single 3D geographic navigation waypoint along a cross-country route."""

    name: str
    lat_deg: float
    lon_deg: float
    target_alt_msl_ft: float
    capture_radius_m: float = 450.0


@dataclass(frozen=True, slots=True)
class FlightPlan:
    """Complete ramp-to-ramp cross-country or local pattern flight plan."""

    departure: Airport
    destination: Airport
    departure_runway_id: str
    destination_runway_id: str
    departure_parking_id: str
    destination_parking_id: str
    is_cross_country: bool
    cruise_alt_msl_ft: float
    cruise_ias_kt: float
    max_terrain_ft: float
    waypoints: tuple[RouteWaypoint, ...]
    pattern_entry_lat_deg: float
    pattern_entry_lon_deg: float
    top_of_descent_dist_m: float


def choose_best_runway_for_wind(airport: Airport, wind_from_true_deg: float) -> str:
    """Select the runway end with maximum headwind component."""
    best_id = next(iter(airport.runways.values())).end_a.id
    best_hw = -1e9
    for rwy in airport.runways.values():
        for thr in (rwy.end_a, rwy.end_b):
            hw = math.cos(math.radians(heading_diff_deg(wind_from_true_deg, thr.heading_true_deg)))
            if hw > best_hw:
                best_hw = hw
                best_id = thr.id
    return best_id


def compute_pattern_entry_point(
    destination: Airport,
    runway_end_id: str,
    downwind_offset_m: float = -1150.0,
    entry_along_m: float = 1250.0,
) -> tuple[float, float]:
    """Compute a clean left-downwind entry point (lat, lon) aligned with the destination pattern.

    Places the entry point slightly upwind of midfield on the left downwind corridor
    (along=+1250 m, cross=-1150 m) so the aircraft rolls smoothly onto the downwind leg
    with plenty of stabilization distance before abeam threshold.
    """
    rwy, _, _ = destination.get_runway_by_end(runway_end_id)
    e, n = rwy.enu_from_local(
        runway_end_id,
        entry_along_m,
        downwind_offset_m,
        destination.ref_lat_deg,
        destination.ref_lon_deg,
    )
    return destination.enu_to_latlon(e, n)


def build_flight_plan(
    departure: Airport,
    destination: Airport | None = None,
    departure_runway_id: str | None = None,
    destination_runway_id: str | None = None,
    departure_parking_id: str = "PARK_1",
    destination_parking_id: str = "PARK_1",
    cruise_alt_msl_ft: float | None = None,
    cruise_ias_kt: float = 95.0,
    terrain: TerrainGrid | None = None,
    wind_from_true_deg: float = 310.0,
    min_terrain_clearance_ft: float = 1200.0,
) -> FlightPlan:
    """Build a terrain-cleared cross-country or local-pattern `FlightPlan`."""
    dest = destination or departure
    is_xc = dest.icao.upper() != departure.icao.upper()

    dep_rwy = departure_runway_id or choose_best_runway_for_wind(departure, wind_from_true_deg)
    dst_rwy = destination_runway_id or (
        dep_rwy if not is_xc else choose_best_runway_for_wind(dest, wind_from_true_deg)
    )

    if not is_xc:
        pat_alt = departure.elevation_ft + departure.pattern_altitude_agl_ft
        entry_lat, entry_lon = compute_pattern_entry_point(departure, dst_rwy)
        return FlightPlan(
            departure=departure,
            destination=departure,
            departure_runway_id=dep_rwy,
            destination_runway_id=dst_rwy,
            departure_parking_id=departure_parking_id,
            destination_parking_id=destination_parking_id,
            is_cross_country=False,
            cruise_alt_msl_ft=pat_alt,
            cruise_ias_kt=cruise_ias_kt,
            max_terrain_ft=departure.elevation_ft,
            waypoints=(),
            pattern_entry_lat_deg=entry_lat,
            pattern_entry_lon_deg=entry_lon,
            top_of_descent_dist_m=0.0,
        )

    entry_lat, entry_lon = compute_pattern_entry_point(dest, dst_rwy, downwind_offset_m=-1150.0, entry_along_m=1250.0)
    # Upwind downwind-corridor lead-in point so aircraft aligns smoothly onto destination left downwind
    dst_rwy_obj, dst_thr, _ = dest.get_runway_by_end(dst_rwy)
    lead_e, lead_n = dst_rwy_obj.enu_from_local(
        dst_rwy, 2800.0, -1150.0, dest.ref_lat_deg, dest.ref_lon_deg
    )
    lead_lat, lead_lon = dest.enu_to_latlon(lead_e, lead_n)

    # Sample terrain along direct corridor to guarantee safe VFR obstacle clearance
    max_terr = max(departure.elevation_ft, dest.elevation_ft)
    if terrain is not None:
        max_terr = max(
            max_terr,
            terrain.max_elevation_along_segment_ft(
                departure.ref_lat_deg,
                departure.ref_lon_deg,
                lead_lat,
                lead_lon,
                samples=50,
            ),
        )

    # Choose VFR hemispherical cruise altitude (odd+500 eastbound, even+500 westbound)
    # clearing max terrain by at least `min_terrain_clearance_ft`
    dest_pat_alt = dest.elevation_ft + dest.pattern_altitude_agl_ft
    min_safe_alt = max(
        departure.elevation_ft + 1500.0,
        dest_pat_alt + 1000.0,
        max_terr + min_terrain_clearance_ft,
    )
    if cruise_alt_msl_ft is not None:
        chosen_alt = max(cruise_alt_msl_ft, max_terr + 900.0)
    else:
        crs_true = bearing_deg(departure.ref_lat_deg, departure.ref_lon_deg, dest.ref_lat_deg, dest.ref_lon_deg)
        crs_mag = wrap_360(crs_true - departure.mag_variation_deg)
        eastbound = 0.0 <= crs_mag < 180.0
        # Round up to next VFR cruising altitude per FAR 91.159 (odd+500 eastbound mag, even+500 westbound mag)
        base_k = int(math.ceil((min_safe_alt - 500.0) / 1000.0))
        if eastbound and (base_k % 2 == 0):
            base_k += 1
        elif (not eastbound) and (base_k % 2 == 1):
            base_k += 1
        chosen_alt = max(3500.0, base_k * 1000.0 + 500.0)

    # Top-of-descent distance: gentle ~2.8 deg descent (~450-500 fpm at 95 kt) from cruise to dest pattern alt
    alt_to_lose_ft = max(0.0, chosen_alt - dest_pat_alt)
    # Add 2,200 m buffer so aircraft arrives leveled at pattern altitude prior to pattern entry
    nominal_tod_m = (alt_to_lose_ft * M_PER_FT) / math.tan(math.radians(2.8)) + 2200.0
    min_phys_tod_m = (alt_to_lose_ft * M_PER_FT) / math.tan(math.radians(4.8)) + 1600.0
    total_dist_m = distance_m(departure.ref_lat_deg, departure.ref_lon_deg, entry_lat, entry_lon)
    # Preserve cruise segment on normal hops, while avoiding impossible >5 deg dives on high short hops
    tod_cap_m = max(4500.0, total_dist_m * 0.42, min(total_dist_m * 0.78, min_phys_tod_m))
    tod_dist_m = min(nominal_tod_m, tod_cap_m)

    # Departure climbout waypoint (1.5 nm along departure runway heading, turning smoothly on course)
    _, dep_thr, _ = departure.get_runway_by_end(dep_rwy)
    ue, un = heading_to_unit_en(dep_thr.heading_true_deg)
    dep_wp_lat, dep_wp_lon = enu_to_latlon(2000.0 * ue, 2000.0 * un, dep_thr.lat_deg, dep_thr.lon_deg)

    waypoints = (
        RouteWaypoint(
            name=f"DEP_{departure.icao}",
            lat_deg=dep_wp_lat,
            lon_deg=dep_wp_lon,
            target_alt_msl_ft=chosen_alt,
            capture_radius_m=600.0,
        ),
        RouteWaypoint(
            name=f"ENTRY45_{dest.icao}",
            lat_deg=lead_lat,
            lon_deg=lead_lon,
            target_alt_msl_ft=dest_pat_alt,
            capture_radius_m=550.0,
        ),
        RouteWaypoint(
            name=f"DOWNWIND_{dest.icao}_{dst_rwy}",
            lat_deg=entry_lat,
            lon_deg=entry_lon,
            target_alt_msl_ft=dest_pat_alt,
            capture_radius_m=450.0,
        ),
    )

    _ = (FT_PER_M, wrap_360)
    return FlightPlan(
        departure=departure,
        destination=dest,
        departure_runway_id=dep_rwy,
        destination_runway_id=dst_rwy,
        departure_parking_id=departure_parking_id,
        destination_parking_id=destination_parking_id,
        is_cross_country=True,
        cruise_alt_msl_ft=chosen_alt,
        cruise_ias_kt=cruise_ias_kt,
        max_terrain_ft=max_terr,
        waypoints=waypoints,
        pattern_entry_lat_deg=entry_lat,
        pattern_entry_lon_deg=entry_lon,
        top_of_descent_dist_m=tod_dist_m,
    )
