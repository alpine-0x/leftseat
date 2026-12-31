"""Terrain-aware Cross-Country Route, 2 Hz Glide-Footprint/EFATO & Weather Diversion Planner.

Lives strictly under `leftseat.pilot/` and imports ONLY `leftseat.core`.
Plans:
- Departure -> cruise waypoints -> Top of Descent -> 45-degree destination pattern entry
- Continuous 2 Hz Reachable Glide-Footprint & EFATO ("Impossible Turn") energy solver
  evaluating all known runways + tagged flat emergency fields with wind-adjusted (L/D)_eff
  and bank-turn altitude loss Delta h_turn(Delta psi)
- VFR-into-IMC Weather Diversion & ILS alternate selection (e.g. KHAF coastal fog -> KSJC ILS)
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np

from leftseat.core.airport import Airport
from leftseat.core.airspace import AirspaceCatalog
from leftseat.core.bus import FisbMetar
from leftseat.core.geo import (
    FT_PER_M,
    G_MPS2,
    KT_TO_MPS,
    M_PER_FT,
    MPS_TO_KT,
    bearing_deg,
    distance_m,
    enu_to_latlon,
    heading_diff_deg,
    heading_to_unit_en,
    wgs84_deg_to_m_scales,
    wrap_360,
)
from leftseat.core.nav import M_PER_NM, IlsApproach
from leftseat.core.obstacles import ObstacleCatalog
from leftseat.core.terrain import TerrainGrid

_RING_AZ_DEG = tuple(idx * 10.0 for idx in range(36))
_RING_AZ_RAD = np.deg2rad(np.arange(0.0, 360.0, 10.0, dtype=np.float64))
_RING_UE_ARR = np.sin(_RING_AZ_RAD)
_RING_UN_ARR = np.cos(_RING_AZ_RAD)


@dataclass(frozen=True, slots=True)
class RouteWaypoint:
    """Single 3D geographic navigation waypoint along a cross-country route."""

    name: str
    lat_deg: float
    lon_deg: float
    target_alt_msl_ft: float
    capture_radius_m: float = 450.0
    is_shelf_step: bool = False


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
    downwind_offset_m: float | None = None,
    entry_along_m: float = 1250.0,
) -> tuple[float, float]:
    """Compute a clean downwind entry point (lat, lon) aligned with the destination pattern.

    Respects `thr.traffic_pattern` (`"LEFT"` -> `-1150 m`, `"RIGHT"` -> `+1150 m`) unless an
    explicit `downwind_offset_m` is passed.
    """
    rwy, thr, _ = destination.get_runway_by_end(runway_end_id)
    if downwind_offset_m is None:
        s = 1.0 if thr.traffic_pattern == "RIGHT" else -1.0
        downwind_offset_m = s * 1150.0
    e, n = rwy.enu_from_local(
        runway_end_id,
        entry_along_m,
        downwind_offset_m,
        destination.ref_lat_deg,
        destination.ref_lon_deg,
    )
    return destination.enu_to_latlon(e, n)


def compute_pattern_entry_waypoints(
    destination: Airport,
    runway_end_id: str,
    approach_from_lat_deg: float,
    approach_from_lon_deg: float,
    pattern_entry_mode: str = "AUTO",
) -> tuple[RouteWaypoint, ...]:
    """Compute authentic FAA AIM 4-3-3 Left/Right traffic pattern entry waypoints.

    Supports:
    - `"45_DOWNWIND"`: True 45-degree midfield intercept (`(along=+2050 m, cross=s*2850 m)` ->
      `(along=+350 m, cross=s*1150 m)` -> downwind alignment).
    - `"OVERHEAD_TEARDROP"`: Crosses midfield overhead at `dest_pat_alt + 500 ft`, flies `1.75 nm`
      into the active pattern side while descending to `dest_pat_alt`, and executes a 225-degree
      teardrop onto the 45-degree midfield downwind entry.
    - `"AUTO"`: Uses `"OVERHEAD_TEARDROP"` at non-towered CTAF airports when arriving from the
      dead/non-pattern side, otherwise uses `"45_DOWNWIND"`.
    """
    rwy, thr, _ = destination.get_runway_by_end(runway_end_id)
    s = 1.0 if thr.traffic_pattern == "RIGHT" else -1.0
    pat_alt = destination.elevation_ft + destination.pattern_altitude_agl_ft
    mid_along_m = 0.5 * rwy.length_m

    def _rwy_latlon(along_m: float, cross_m: float) -> tuple[float, float]:
        e, n = rwy.enu_from_local(
            runway_end_id,
            along_m,
            cross_m,
            destination.ref_lat_deg,
            destination.ref_lon_deg,
        )
        return destination.enu_to_latlon(e, n)

    mode_u = pattern_entry_mode.strip().upper()
    if mode_u == "AUTO":
        _, app_cross_m = rwy.local_frame(
            runway_end_id,
            approach_from_lat_deg,
            approach_from_lon_deg,
            destination.ref_lat_deg,
            destination.ref_lon_deg,
        )
        from_dead_side = (app_cross_m * s) < -600.0
        use_teardrop = (not destination.frequencies.towered) and from_dead_side
    else:
        use_teardrop = mode_u == "OVERHEAD_TEARDROP"

    # Standard 45-degree midfield intercept point:
    # From (along=+2050, cross=s*2850) to (along=+350, cross=s*1150) has delta_along=-1700,
    # delta_cross=-s*1700 -> exact 45.0 deg intercept onto midfield downwind!
    e45_lat, e45_lon = _rwy_latlon(2050.0, s * 2850.0)
    # Upwind downwind-corridor alignment point for crisp roll-out onto downwind leg
    dw_lat, dw_lon = _rwy_latlon(1150.0, s * 1150.0)

    wps: list[RouteWaypoint] = []
    if use_teardrop:
        ovh_lat, ovh_lon = _rwy_latlon(mid_along_m, 0.0)
        # 1.75 nm (~3241 m) out into the active pattern side, slightly upwind for smooth 225-deg teardrop
        td_out_m = 1.75 * M_PER_NM
        td_lat, td_lon = _rwy_latlon(mid_along_m + 350.0, s * td_out_m)
        # Teardrop turn apex slightly upwind before rolling onto the 45-deg intercept
        td_turn_lat, td_turn_lon = _rwy_latlon(mid_along_m + 1850.0, s * (td_out_m + 450.0))
        wps.extend(
            [
                RouteWaypoint(
                    name=f"OVERHEAD_{destination.icao}",
                    lat_deg=ovh_lat,
                    lon_deg=ovh_lon,
                    target_alt_msl_ft=pat_alt + 500.0,
                    capture_radius_m=480.0,
                    is_shelf_step=True,
                ),
                RouteWaypoint(
                    name=f"TEARDROP_OUT_{destination.icao}",
                    lat_deg=td_lat,
                    lon_deg=td_lon,
                    target_alt_msl_ft=pat_alt + 200.0,
                    capture_radius_m=520.0,
                    is_shelf_step=True,
                ),
                RouteWaypoint(
                    name=f"TEARDROP_TURN_{destination.icao}",
                    lat_deg=td_turn_lat,
                    lon_deg=td_turn_lon,
                    target_alt_msl_ft=pat_alt,
                    capture_radius_m=550.0,
                    is_shelf_step=True,
                ),
            ]
        )

    wps.append(
        RouteWaypoint(
            name=f"ENTRY45_{destination.icao}",
            lat_deg=e45_lat,
            lon_deg=e45_lon,
            target_alt_msl_ft=pat_alt,
            capture_radius_m=550.0,
            is_shelf_step=True,
        )
    )
    wps.append(
        RouteWaypoint(
            name=f"DOWNWIND_{destination.icao}_{runway_end_id}",
            lat_deg=dw_lat,
            lon_deg=dw_lon,
            target_alt_msl_ft=pat_alt,
            capture_radius_m=480.0,
            is_shelf_step=True,
        )
    )
    return tuple(wps)


def _dilate_3x3_max(arr: np.ndarray) -> np.ndarray:
    """Fast vectorized 3x3 maximum filter without scipy dependency."""
    padded = np.pad(arr, 1, mode="edge")
    out = arr.copy()
    for di in range(3):
        for dj in range(3):
            sl = padded[di : di + arr.shape[0], dj : dj + arr.shape[1]]
            np.maximum(out, sl, out=out)
    return out


def plan_xc_route_3d(
    start_lat_deg: float,
    start_lon_deg: float,
    start_alt_msl_ft: float,
    goal_lat_deg: float,
    goal_lon_deg: float,
    goal_alt_msl_ft: float,
    preferred_cruise_alt_ft: float,
    *,
    terrain: TerrainGrid | None = None,
    obstacles: ObstacleCatalog | None = None,
    airspace: AirspaceCatalog | None = None,
    avoid_class_b: bool = False,
    avoid_class_c: bool = False,
    cleared_icaos: set[str] | frozenset[str] | tuple[str, ...] = (),
    min_terrain_clearance_ft: float = 1000.0,
    max_ceiling_ft: float = 11500.0,
    cell_size_m: float = 2500.0,
    lateral_pad_m: float = 650.0,
    wind_east_mps: float = 0.0,
    wind_north_mps: float = 0.0,
) -> tuple[RouteWaypoint, ...]:
    """3D terrain-pass & airspace-aware A* cross-country route planner.

    - Fast direct-corridor gate (< 0.2 ms) skips search when direct flight neither penetrates
      forbidden airspace nor crosses high mountain barriers (> 6,500 ft MSL).
    - Otherwise solves 3D A* over a vectorized corridor DEM + obstacle + `AirspaceCatalog` grid
      to thread mountain passes (Echo Summit, Donner Pass), bypass Restricted areas (`R-2531`),
      and duck under or around denied Class B / Class C shelves, followed by 3D string-pulling.
    """
    total_dist_m = distance_m(start_lat_deg, start_lon_deg, goal_lat_deg, goal_lon_deg)
    if total_dist_m < 6000.0:
        return ()

    obs_cat = obstacles if obstacles is not None else (terrain.obstacle_catalog if terrain is not None else None)
    pref_alt = max(1500.0, min(max_ceiling_ft, preferred_cruise_alt_ft))

    # 1. Fast direct-corridor gate (< 0.2 ms)
    direct_airspace_hits = (
        airspace.segment_penetrations(
            start_lat_deg,
            start_lon_deg,
            pref_alt,
            goal_lat_deg,
            goal_lon_deg,
            pref_alt,
            avoid_class_b=avoid_class_b,
            avoid_class_c=avoid_class_c,
            cleared_icaos=cleared_icaos,
            samples=max(20, int(total_dist_m / 2000.0)),
            lateral_pad_m=lateral_pad_m,
            vertical_pad_ft=150.0,
        )
        if airspace is not None
        else []
    )
    direct_max_terr_ft = (
        terrain.max_elevation_along_segment_ft(
            start_lat_deg,
            start_lon_deg,
            goal_lat_deg,
            goal_lon_deg,
            samples=max(24, int(total_dist_m / 2500.0)),
            corridor_half_width_deg=0.012,
            obstacle_catalog=obs_cat,
        )
        if terrain is not None
        else 0.0
    )
    wind_kt = math.hypot(wind_east_mps, wind_north_mps) * MPS_TO_KT
    strong_mtn_wind = (terrain is not None) and (wind_kt >= 14.0) and (direct_max_terr_ft > 4500.0)
    eff_min_clr_ft = min_terrain_clearance_ft
    if strong_mtn_wind:
        eff_min_clr_ft = max(
            min_terrain_clearance_ft,
            min(2000.0, 1000.0 + 50.0 * (wind_kt - 12.0)),
        )
    mountain_barrier = (
        direct_max_terr_ft > 6500.0
        or strong_mtn_wind
        or (direct_max_terr_ft + eff_min_clr_ft > pref_alt)
    )
    if not direct_airspace_hits and not mountain_barrier:
        return ()

    # 2. Construct corridor-aligned local ENU 2D grid + candidate altitude shelves
    crs_true = bearing_deg(start_lat_deg, start_lon_deg, goal_lat_deg, goal_lon_deg)
    ue, un = heading_to_unit_en(crs_true)
    re, rn = un, -ue  # +v = right of start->goal

    u_pad = min(14000.0, max(6000.0, 0.12 * total_dist_m))
    v_half = max(24000.0, min(46000.0, 0.48 * total_dist_m))
    u_min = -u_pad
    u_max = total_dist_m + u_pad
    v_min = -v_half
    v_max = v_half

    # Keep grid compact (~<= 2600 horiz cells) while resolving ~1.8 km mountain passes in < 25 ms
    target_cell_m = min(cell_size_m, 1800.0) if mountain_barrier else cell_size_m
    eff_cell_m = max(target_cell_m, math.sqrt(((u_max - u_min) * (v_max - v_min)) / 2600.0))
    nu = max(9, int(round((u_max - u_min) / eff_cell_m)) + 1)
    nv = max(9, int(round((v_max - v_min) / eff_cell_m)) + 1)
    if nv % 2 == 0:
        nv += 1

    u_vals = np.linspace(u_min, u_max, nu)
    v_vals = np.linspace(v_min, v_max, nv)
    du_m = float(u_vals[1] - u_vals[0])
    dv_m = float(v_vals[1] - v_vals[0])
    VV, UU = np.meshgrid(v_vals, u_vals)  # shape (nu, nv)

    east_grid = UU * ue + VV * re
    north_grid = UU * un + VV * rn

    # Fast local tangent-plane inverse to geodetic grid
    from leftseat.core.geo import _wgs84_radii

    m_rad, n_rad = _wgs84_radii(start_lat_deg)
    m_per_lat = math.radians(1.0) * m_rad
    m_per_lon = math.radians(1.0) * n_rad * math.cos(math.radians(start_lat_deg))
    lat_grid = start_lat_deg + north_grid / m_per_lat
    lon_grid = start_lon_deg + east_grid / m_per_lon

    if terrain is not None:
        terr_grid = terrain._elevation_ft_vec(lat_grid, lon_grid)
        terr_dilated = _dilate_3x3_max(terr_grid)
        if wind_kt >= 14.0:
            dz_de_grid, dz_dn_grid = terrain.gradient_en_vec(lat_grid, lon_grid, span_m=1000.0)
            w0_mps_grid = wind_east_mps * dz_de_grid + wind_north_mps * dz_dn_grid
            # Positive severity strictly on leeward downslopes (V_h . grad h < -0.35 m/s)
            lee_sink_grid = np.maximum(0.0, -w0_mps_grid - 0.35)
        else:
            lee_sink_grid = None
    else:
        terr_grid = np.zeros((nu, nv), dtype=np.float64)
        terr_dilated = terr_grid
        lee_sink_grid = None

    # Build candidate altitude shelves (4..6 layers)
    alt_candidates: set[float] = {round(pref_alt, -1)}
    if avoid_class_b or avoid_class_c or direct_airspace_hits:
        for shelf_alt in (1800.0, 2200.0, 2800.0, 3500.0, 4500.0, 5500.0):
            if shelf_alt <= max_ceiling_ft:
                alt_candidates.add(shelf_alt)
    if mountain_barrier or max(start_alt_msl_ft, goal_alt_msl_ft) > 4000.0:
        for mtn_alt in (7500.0, 8500.0, 9500.0, 10500.0, 11500.0):
            if mtn_alt <= max_ceiling_ft:
                alt_candidates.add(mtn_alt)
    alt_candidates.add(min(max_ceiling_ft, max(1500.0, round(start_alt_msl_ft / 500.0) * 500.0)))
    alt_candidates.add(min(max_ceiling_ft, max(1500.0, round(goal_alt_msl_ft / 500.0) * 500.0)))
    alts_ft = sorted(alt_candidates)
    # Trim to at most 7 layers keeping lowest, preferred, and highest
    if len(alts_ft) > 7:
        keep_idx = sorted(
            {0, len(alts_ft) - 1}
            | {min(range(len(alts_ft)), key=lambda k: abs(alts_ft[k] - pref_alt))}
            | set(int(round(i * (len(alts_ft) - 1) / 6.0)) for i in range(7))
        )
        alts_ft = [alts_ft[i] for i in keep_idx]
    nk = len(alts_ft)

    # Precompute vectorized forbidden mask (airspace + terrain clearance) per altitude layer
    forb = np.zeros((nk, nu, nv), dtype=bool)
    for k, alt_k in enumerate(alts_ft):
        if airspace is not None:
            forb[k] |= airspace.mask_forbidden_grid(
                lat_grid,
                lon_grid,
                alt_k,
                avoid_class_b=avoid_class_b,
                avoid_class_c=avoid_class_c,
                cleared_icaos=cleared_icaos,
                lateral_pad_m=lateral_pad_m,
                vertical_pad_ft=150.0,
            )
        # Hard terrain clearance floor (raised in strong cross-mountain winds, relaxed slightly > 8500 ft if needed)
        eff_clr = eff_min_clr_ft if alt_k <= 8000.0 else min(eff_min_clr_ft, max(800.0, eff_min_clr_ft - 350.0))
        forb[k] |= (terr_grid + eff_clr) > alt_k

    # Locate start & goal grid indices
    si = int(np.argmin(np.abs(u_vals - 0.0)))
    sj = int(np.argmin(np.abs(v_vals - 0.0)))
    gi = int(np.argmin(np.abs(u_vals - total_dist_m)))
    gj = sj

    # Pick feasible start/goal altitude layers (unblock immediate start/goal cells so search always connects)
    sk = min(
        range(nk),
        key=lambda k: (1e6 if forb[k, si, sj] else 0.0) + abs(alts_ft[k] - pref_alt),
    )
    gk = min(
        range(nk),
        key=lambda k: (1e6 if forb[k, gi, gj] else 0.0) + abs(alts_ft[k] - max(goal_alt_msl_ft, pref_alt)),
    )
    forb[sk, si, sj] = False
    forb[gk, gi, gj] = False

    # 3. Run 3D A* over (k, i, j)
    # 8-connected horizontal moves + optional +-1 altitude shelf transition
    horiz_dirs = (
        (-1, 0, du_m),
        (1, 0, du_m),
        (0, -1, dv_m),
        (0, 1, dv_m),
        (-1, -1, math.hypot(du_m, dv_m)),
        (-1, 1, math.hypot(du_m, dv_m)),
        (1, -1, math.hypot(du_m, dv_m)),
        (1, 1, math.hypot(du_m, dv_m)),
    )
    goal_u = float(u_vals[gi])
    goal_v = float(v_vals[gj])

    start_node = (sk, si, sj)
    g_score: dict[tuple[int, int, int], float] = {start_node: 0.0}
    came_from: dict[tuple[int, int, int], tuple[int, int, int]] = {}
    heap: list[tuple[float, float, int, int, int]] = [
        (math.hypot(goal_u - float(u_vals[si]), goal_v - float(v_vals[sj])), 0.0, sk, si, sj)
    ]

    best_goal: tuple[int, int, int] | None = None
    while heap:
        _, cur_g, ck, ci, cj = heapq.heappop(heap)
        if cur_g > g_score.get((ck, ci, cj), float("inf")) + 1e-6:
            continue
        if ci == gi and cj == gj:
            best_goal = (ck, ci, cj)
            break

        cur_alt = alts_ft[ck]
        # Candidate altitude layers reachable in one cell step
        k_choices = [ck]
        if ck > 0:
            k_choices.append(ck - 1)
        if ck + 1 < nk:
            k_choices.append(ck + 1)

        for di, dj, step_m in horiz_dirs:
            ni = ci + di
            nj = cj + dj
            if ni < 0 or ni >= nu or nj < 0 or nj >= nv:
                continue
            z_dil = float(terr_dilated[ni, nj])
            z_cell = float(terr_grid[ni, nj])
            for nk_idx in k_choices:
                if forb[nk_idx, ni, nj]:
                    continue
                nxt_alt = alts_ft[nk_idx]
                dh_ft = abs(nxt_alt - cur_alt)
                # Ensure climb gradient is physically achievable by C172P (~650 fpm at 76 kt ~ 300 ft/km)
                if nxt_alt > cur_alt and dh_ft > max(1200.0, step_m * 0.42):
                    continue
                # Step cost J = d_horiz + w_alt*|dh| + w_ceil*max(0, h-h_pref) + w_ridge*phi_ridge
                ridge_pen = 0.0
                if mountain_barrier:
                    # Guide 3D A* through shortest low-energy Sierra saddles (Echo Summit ~7,415 ft, Donner Pass ~7,120 ft)
                    ridge_pen = (
                        max(0.0, z_cell - 7100.0) * 8.0
                        + max(0.0, z_dil - 8100.0) * 1.5
                    )
                clr_margin = nxt_alt - z_cell
                if clr_margin < eff_min_clr_ft + 400.0:
                    ridge_pen += (eff_min_clr_ft + 400.0 - clr_margin) * 2.0
                if lee_sink_grid is not None:
                    lee_mps = float(lee_sink_grid[ni, nj])
                    if lee_mps > 0.0:
                        agl_decay = math.exp(-max(0.0, clr_margin) / 2600.0)
                        ridge_pen += lee_mps * 4200.0 * agl_decay
                ceil_pen = max(0.0, nxt_alt - pref_alt) * (1.2 if strong_mtn_wind else 4.0)
                alt_chg_pen = dh_ft * 1.8
                step_cost = step_m + alt_chg_pen + ceil_pen + ridge_pen

                ng = cur_g + step_cost
                nxt = (nk_idx, ni, nj)
                if ng < g_score.get(nxt, float("inf")):
                    g_score[nxt] = ng
                    came_from[nxt] = (ck, ci, cj)
                    h_val = math.hypot(goal_u - float(u_vals[ni]), goal_v - float(v_vals[nj]))
                    heapq.heappush(heap, (ng + h_val, ng, nk_idx, ni, nj))

    if best_goal is None:
        return ()

    # Reconstruct raw 3D grid path
    raw_nodes: list[tuple[int, int, int]] = []
    cur: tuple[int, int, int] | None = best_goal
    while cur is not None:
        raw_nodes.append(cur)
        cur = came_from.get(cur)
    raw_nodes.reverse()
    if len(raw_nodes) <= 2:
        return ()

    # Convert to (lat, lon, alt_ft)
    raw_pts: list[tuple[float, float, float]] = [
        (float(lat_grid[i, j]), float(lon_grid[i, j]), float(alts_ft[k]))
        for (k, i, j) in raw_nodes
    ]
    raw_pts[0] = (start_lat_deg, start_lon_deg, raw_pts[0][2])
    raw_pts[-1] = (goal_lat_deg, goal_lon_deg, raw_pts[-1][2])

    # Peak terrain along raw A* path so string-pulling never shortcuts back over a mountain ridge
    raw_peak_terr_ft = (
        max(float(terr_grid[i, j]) for (_, i, j) in raw_nodes)
        if mountain_barrier
        else 0.0
    )

    # 4. 3D Line-of-Sight String-Pulling preserving airspace & mountain-pass clearances
    def _seg_clear(a: tuple[float, float, float], b: tuple[float, float, float]) -> bool:
        d_ab = distance_m(a[0], a[1], b[0], b[1])
        n_samp = max(14, int(d_ab / 1000.0))
        if airspace is not None:
            hits = airspace.segment_penetrations(
                a[0],
                a[1],
                a[2],
                b[0],
                b[1],
                b[2],
                avoid_class_b=avoid_class_b,
                avoid_class_c=avoid_class_c,
                cleared_icaos=cleared_icaos,
                samples=n_samp,
                lateral_pad_m=lateral_pad_m * 0.9,
                vertical_pad_ft=120.0,
            )
            if hits:
                return False
        if terrain is not None:
            seg_corridor = 0.004 if mountain_barrier else 0.010
            seg_max_z = terrain.max_elevation_along_segment_ft(
                a[0],
                a[1],
                b[0],
                b[1],
                samples=n_samp,
                corridor_half_width_deg=seg_corridor,
                obstacle_catalog=obs_cat,
            )
            min_seg_alt = min(a[2], b[2])
            eff_clr = eff_min_clr_ft if min_seg_alt <= 8000.0 else min(eff_min_clr_ft, max(800.0, eff_min_clr_ft - 350.0))
            if seg_max_z + eff_clr > min_seg_alt:
                return False
            # Do not cut across a severe lee-downdraft bowl during string-pulling
            if lee_sink_grid is not None and wind_kt >= 14.0:
                t_s = np.linspace(0.0, 1.0, max(10, n_samp))
                s_lats = a[0] + t_s * (b[0] - a[0])
                s_lons = a[1] + t_s * (b[1] - a[1])
                s_alts = a[2] + t_s * (b[2] - a[2])
                s_terr = terrain._elevation_ft_vec(s_lats, s_lons)
                s_de, s_dn = terrain.gradient_en_vec(s_lats, s_lons, span_m=1000.0)
                s_w0 = wind_east_mps * s_de + wind_north_mps * s_dn
                s_agl = np.maximum(0.0, s_alts - s_terr)
                if bool(np.any((s_w0 < -1.8) & (s_agl < 2200.0))):
                    return False
            # Do not cut across a higher ridge when threading a Sierra pass
            if mountain_barrier:
                if seg_max_z > max(raw_peak_terr_ft + 200.0, 7700.0):
                    return False
        return True

    pulled: list[tuple[float, float, float]] = [raw_pts[0]]
    idx = 0
    while idx < len(raw_pts) - 1:
        far = len(raw_pts) - 1
        while far > idx + 1:
            if abs(raw_pts[far][2] - raw_pts[idx][2]) <= 1.0 and _seg_clear(raw_pts[idx], raw_pts[far]):
                break
            far -= 1
        pulled.append(raw_pts[far])
        idx = far

    # Emit intermediate waypoints (exclude start and goal, enforce >= 4.0 km spacing unless shelf step)
    out_wps: list[RouteWaypoint] = []
    prev_lat, prev_lon, prev_alt = pulled[0]
    for k_wp, (wlat, wlon, walt) in enumerate(pulled[1:-1], start=1):
        d_prev = distance_m(prev_lat, prev_lon, wlat, wlon)
        d_goal = distance_m(wlat, wlon, goal_lat_deg, goal_lon_deg)
        alt_changed = abs(walt - prev_alt) > 150.0
        if (d_prev < 4000.0 and not alt_changed) or d_goal < 3500.0:
            continue
        is_shelf = (walt < pref_alt - 250.0) or alt_changed
        label = f"PASS_{k_wp}" if (mountain_barrier and not direct_airspace_hits) else f"ASTAR_{k_wp}"
        out_wps.append(
            RouteWaypoint(
                name=label,
                lat_deg=wlat,
                lon_deg=wlon,
                target_alt_msl_ft=walt,
                capture_radius_m=950.0,
                is_shelf_step=is_shelf,
            )
        )
        prev_lat, prev_lon, prev_alt = wlat, wlon, walt

    # If the entire route stayed at a lower under-shelf altitude with 1 straight leg, emit a midpoint shelf step
    if not out_wps and direct_airspace_hits and pulled[0][2] < pref_alt - 250.0:
        mid_lat = 0.5 * (start_lat_deg + goal_lat_deg)
        mid_lon = 0.5 * (start_lon_deg + goal_lon_deg)
        out_wps.append(
            RouteWaypoint(
                name="SHELF_MID",
                lat_deg=mid_lat,
                lon_deg=mid_lon,
                target_alt_msl_ft=pulled[0][2],
                capture_radius_m=950.0,
                is_shelf_step=True,
            )
        )
    return tuple(out_wps)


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
    obstacles: ObstacleCatalog | None = None,
    wind_from_true_deg: float = 310.0,
    min_terrain_clearance_ft: float = 1200.0,
    airspace: AirspaceCatalog | None = None,
    avoid_class_b: bool = False,
    avoid_class_c: bool = False,
    cleared_icaos: set[str] | frozenset[str] | tuple[str, ...] = (),
    pattern_entry_mode: str = "AUTO",
    wind_east_mps: float = 0.0,
    wind_north_mps: float = 0.0,
) -> FlightPlan:
    """Build a terrain-, obstacle-, and 3D-airspace-cleared cross-country or local-pattern `FlightPlan`."""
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

    dst_rwy_obj, dst_thr, _ = dest.get_runway_by_end(dst_rwy)
    pat_side = 1.0 if dst_thr.traffic_pattern == "RIGHT" else -1.0
    dest_pat_alt = dest.elevation_ft + dest.pattern_altitude_agl_ft

    # Choose pattern entry waypoint sequence (Right/Left traffic, 45-deg or Overhead Teardrop)
    use_advanced_entry = (
        pattern_entry_mode.strip().upper() in ("45_DOWNWIND", "OVERHEAD_TEARDROP")
        or dst_thr.traffic_pattern == "RIGHT"
    )
    if use_advanced_entry:
        entry_wps = compute_pattern_entry_waypoints(
            destination=dest,
            runway_end_id=dst_rwy,
            approach_from_lat_deg=departure.ref_lat_deg,
            approach_from_lon_deg=departure.ref_lon_deg,
            pattern_entry_mode=pattern_entry_mode,
        )
        lead_lat, lead_lon = entry_wps[0].lat_deg, entry_wps[0].lon_deg
        entry_lat, entry_lon = entry_wps[-1].lat_deg, entry_wps[-1].lon_deg
    else:
        entry_lat, entry_lon = compute_pattern_entry_point(
            dest, dst_rwy, downwind_offset_m=pat_side * 1150.0, entry_along_m=1250.0
        )
        lead_e, lead_n = dst_rwy_obj.enu_from_local(
            dst_rwy, 2800.0, pat_side * 1150.0, dest.ref_lat_deg, dest.ref_lon_deg
        )
        lead_lat, lead_lon = dest.enu_to_latlon(lead_e, lead_n)
        entry_wps = (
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

    # Sample terrain + charted obstacle tops along direct corridor for safe VFR clearance
    obs_cat = obstacles if obstacles is not None else (terrain.obstacle_catalog if terrain is not None else None)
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
                obstacle_catalog=obs_cat,
            ),
        )
    elif obs_cat is not None and len(obs_cat) > 0:
        for obs, _ in obs_cat.obstacles_along_segment(
            departure.ref_lat_deg, departure.ref_lon_deg, lead_lat, lead_lon, corridor_half_width_m=1800.0
        ):
            if obs.top_msl_ft > max_terr:
                max_terr = obs.top_msl_ft

    # Departure climbout waypoint (along departure runway heading)
    _, dep_thr, _ = departure.get_runway_by_end(dep_rwy)
    ue, un = heading_to_unit_en(dep_thr.heading_true_deg)
    dep_wp_lat, dep_wp_lon = enu_to_latlon(2000.0 * ue, 2000.0 * un, dep_thr.lat_deg, dep_thr.lon_deg)

    # Determine preferred cruise altitude (FAA AIM 7-5-6 mountain-wind clearance scaling up to 2,000 ft)
    wind_spd_kt = math.hypot(wind_east_mps, wind_north_mps) * MPS_TO_KT
    wind_clr_bonus_ft = (
        min(1000.0, max(0.0, (wind_spd_kt - 14.0) * 65.0)) if max_terr > 3000.0 else 0.0
    )
    eff_min_clearance_ft = min_terrain_clearance_ft + wind_clr_bonus_ft

    if cruise_alt_msl_ft is not None:
        pref_alt = float(cruise_alt_msl_ft)
    else:
        min_safe_alt = max(
            departure.elevation_ft + 1500.0,
            dest_pat_alt + 1000.0,
            max_terr + eff_min_clearance_ft,
        )
        crs_true = bearing_deg(departure.ref_lat_deg, departure.ref_lon_deg, dest.ref_lat_deg, dest.ref_lon_deg)
        crs_mag = wrap_360(crs_true - departure.mag_variation_deg)
        eastbound = 0.0 <= crs_mag < 180.0
        base_k = int(math.ceil((min_safe_alt - 500.0) / 1000.0))
        if eastbound and (base_k % 2 == 0):
            base_k += 1
        elif (not eastbound) and (base_k % 2 == 1):
            base_k += 1
        pref_alt = max(3500.0, min(11500.0, base_k * 1000.0 + 500.0))

    # Run 3D terrain-pass & airspace-aware A* planner when airspace, mountain barriers, or strong mountain winds exist
    astar_wps: tuple[RouteWaypoint, ...] = ()
    if airspace is not None or (terrain is not None and (max_terr > 6500.0 or (wind_spd_kt >= 14.0 and max_terr > 4500.0))):
        astar_wps = plan_xc_route_3d(
            start_lat_deg=dep_wp_lat,
            start_lon_deg=dep_wp_lon,
            start_alt_msl_ft=departure.elevation_ft + 1000.0,
            goal_lat_deg=lead_lat,
            goal_lon_deg=lead_lon,
            goal_alt_msl_ft=dest_pat_alt,
            preferred_cruise_alt_ft=pref_alt,
            terrain=terrain,
            obstacles=obs_cat,
            airspace=airspace,
            avoid_class_b=avoid_class_b,
            avoid_class_c=avoid_class_c,
            cleared_icaos=cleared_icaos,
            min_terrain_clearance_ft=min(eff_min_clearance_ft, 2000.0) if wind_clr_bonus_ft > 0.0 else min(min_terrain_clearance_ft, 1000.0),
            wind_east_mps=wind_east_mps,
            wind_north_mps=wind_north_mps,
        )

    # Recompute route max terrain along the actual planned legs (may be much lower through a Sierra pass!)
    if astar_wps and terrain is not None:
        leg_pts = (
            [(dep_wp_lat, dep_wp_lon)]
            + [(w.lat_deg, w.lon_deg) for w in astar_wps]
            + [(lead_lat, lead_lon)]
        )
        is_mtn_pass = any(w.name.startswith("PASS_") for w in astar_wps)
        pass_corridor = 0.004 if is_mtn_pass else 0.012
        route_max_terr = max(departure.elevation_ft, dest.elevation_ft)
        for p1, p2 in zip(leg_pts[:-1], leg_pts[1:]):
            route_max_terr = max(
                route_max_terr,
                terrain.max_elevation_along_segment_ft(
                    p1[0],
                    p1[1],
                    p2[0],
                    p2[1],
                    samples=28,
                    corridor_half_width_deg=pass_corridor,
                    obstacle_catalog=obs_cat,
                ),
            )
        max_terr = route_max_terr
        chosen_alt = (
            max(pref_alt, max_terr + 900.0)
            if cruise_alt_msl_ft is not None
            else max(pref_alt, min(11500.0, max_terr + min_terrain_clearance_ft))
        )
    elif cruise_alt_msl_ft is not None:
        chosen_alt = max(cruise_alt_msl_ft, max_terr + 900.0)
    else:
        chosen_alt = pref_alt

    # If A* selected an under-shelf start altitude (avoid_class_b), match departure waypoint to it
    dep_wp_alt = astar_wps[0].target_alt_msl_ft if (astar_wps and astar_wps[0].is_shelf_step) else chosen_alt
    dep_wp_is_shelf = bool(astar_wps and astar_wps[0].is_shelf_step)

    # Top-of-descent distance: gentle ~2.8 deg descent (~450-500 fpm at 95 kt) from cruise to dest pattern alt
    alt_to_lose_ft = max(0.0, chosen_alt - dest_pat_alt)
    nominal_tod_m = (alt_to_lose_ft * M_PER_FT) / math.tan(math.radians(2.8)) + 2200.0
    min_phys_tod_m = (alt_to_lose_ft * M_PER_FT) / math.tan(math.radians(4.8)) + 1600.0
    total_dist_m = distance_m(departure.ref_lat_deg, departure.ref_lon_deg, entry_lat, entry_lon)
    tod_cap_m = max(4500.0, total_dist_m * 0.42, min(total_dist_m * 0.78, min_phys_tod_m))
    tod_dist_m = min(nominal_tod_m, tod_cap_m)

    waypoints = (
        RouteWaypoint(
            name=f"DEP_{departure.icao}",
            lat_deg=dep_wp_lat,
            lon_deg=dep_wp_lon,
            target_alt_msl_ft=dep_wp_alt,
            capture_radius_m=600.0,
            is_shelf_step=dep_wp_is_shelf,
        ),
        *astar_wps,
        *entry_wps,
    )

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


# ---------------------------------------------------------------------------
# Phase 4: 2 Hz Reachable Glide-Footprint & EFATO ("Impossible Turn") Solver
# ---------------------------------------------------------------------------

@dataclass(frozen=True, slots=True)
class GlideCandidate:
    """Single evaluated emergency landing site (runway end, emergency field, or forward sector)."""

    site_id: str
    name: str
    site_type: str  # "RUNWAY", "EMERGENCY_FIELD", "FORWARD_CORRIDOR", "WATER_DITCHING"
    airport_icao: str | None
    runway_end_id: str | None
    lat_deg: float
    lon_deg: float
    elevation_ft: float
    heading_true_deg: float
    length_ft: float
    width_ft: float
    distance_m: float
    bearing_true_deg: float
    turn_angle_deg: float
    turn_alt_loss_ft: float
    eff_ld: float
    height_margin_ft: float
    reachable: bool
    is_turnback: bool
    score: float


@dataclass(frozen=True, slots=True)
class GlideSolution:
    """Output of one 2 Hz Glide-Footprint & EFATO energy-margin solve."""

    sim_time_s: float
    best_candidate: GlideCandidate
    candidates: tuple[GlideCandidate, ...]
    turnback_viable: bool
    turnback_margin_ft: float
    footprint_ring_latlon: tuple[tuple[float, float], ...]


def compute_effective_glide_ratio(
    bearing_true_deg: float,
    wind_east_mps: float,
    wind_north_mps: float,
    alt_msl_ft: float = 1500.0,
    oat_c: float = 15.0,
    flaps_deg: float = 0.0,
    base_clean_ld: float = 8.4,
    best_glide_ias_kt: float = 65.0,
) -> float:
    """Compute wind- and flap-adjusted effective glide ratio (L/D)_eff along `bearing_true_deg`.

    JSBSim C172P true clean L/D is ~9.76 at 65 KIAS; default `base_clean_ld=8.4`
    includes a ~14% conservative safety buffer for turbulence, alignment, and flare.
    """
    # Flap drag degradation calibrated against JSBSim c172p (9.76 -> 8.32 -> 7.77 -> 7.24)
    f = max(0.0, min(30.0, flaps_deg))
    flap_factor = 1.0 - 0.25 * (f / 30.0)
    ld_still = max(4.5, base_clean_ld * flap_factor)

    h_ft = max(0.0, alt_msl_ft)
    sigma_isa = max(0.45, (1.0 - 6.8756e-6 * h_ft) ** 4.256)
    t_isa_k = max(216.65, 288.15 - 0.0019812 * h_ft)
    t_oat_k = max(200.0, oat_c + 273.15)
    sigma = max(0.40, min(1.25, sigma_isa * (t_isa_k / t_oat_k)))

    v_tas_mps = (best_glide_ias_kt * KT_TO_MPS) / math.sqrt(sigma)
    v_sink_mps = v_tas_mps / ld_still

    ue, un = heading_to_unit_en(bearing_true_deg)
    re, rn = un, -ue
    w_along = wind_east_mps * ue + wind_north_mps * un
    w_cross = wind_east_mps * re + wind_north_mps * rn
    v_air_along = math.sqrt(max(4.0, v_tas_mps * v_tas_mps - w_cross * w_cross))
    v_ground = max(5.0, v_air_along + w_along)
    return max(0.8, v_ground / max(0.5, v_sink_mps))


def compute_turn_altitude_loss_ft(
    turn_angle_deg: float,
    alt_msl_ft: float = 1500.0,
    oat_c: float = 15.0,
    bank_deg: float = 30.0,
    best_glide_ias_kt: float = 65.0,
    base_clean_ld: float = 8.4,
) -> float:
    """Compute realistic altitude loss Delta h_turn(Delta psi) during an emergency gliding turn.

    Includes:
    - Increased induced-drag sink rate in banked flight (~cos(phi)^-1.5)
    - Pilot/executive recognition & roll-in lag
    - Teardrop realignment turn overhead for > 110 deg ("impossible turn") reversals
    """
    dpsi = abs(turn_angle_deg)
    if dpsi < 4.0:
        return 0.0

    h_ft = max(0.0, alt_msl_ft)
    sigma_isa = max(0.45, (1.0 - 6.8756e-6 * h_ft) ** 4.256)
    t_isa_k = max(216.65, 288.15 - 0.0019812 * h_ft)
    t_oat_k = max(200.0, oat_c + 273.15)
    sigma = max(0.40, min(1.25, sigma_isa * (t_isa_k / t_oat_k)))

    v_tas_mps = (best_glide_ias_kt * KT_TO_MPS) / math.sqrt(sigma)
    phi_rad = math.radians(max(15.0, min(42.0, bank_deg)))
    omega_rad_s = (G_MPS2 * math.tan(phi_rad)) / v_tas_mps
    v_sink_level_fps = (v_tas_mps / base_clean_ld) * FT_PER_M
    # Load factor n = 1/cos(phi) increases power-off sink rate by ~n^1.5
    v_sink_bank_fps = v_sink_level_fps * (1.0 / (math.cos(phi_rad) ** 1.5))

    # For a >110 deg reversal (turnback), aircraft must actually execute a ~220-240 deg
    # teardrop to re-align with the departure runway centerline, plus ~3.5 s recognition/roll lag.
    if dpsi >= 110.0:
        eff_turn_deg = dpsi + 55.0
        lag_s = 3.5
    elif dpsi >= 45.0:
        eff_turn_deg = dpsi + 10.0
        lag_s = 1.8
    else:
        eff_turn_deg = dpsi
        lag_s = 0.6

    turn_time_s = math.radians(eff_turn_deg) / max(0.03, omega_rad_s)
    return v_sink_bank_fps * turn_time_s + v_sink_level_fps * lag_s


class GlideFootprintSolver:
    """Continuous 2 Hz Reachable Glide-Footprint & EFATO Energy-Margin Solver (Zero-Cheat).

    Evaluates all published runway ends and tagged flat emergency fields using ONLY
    charted airport/terrain data and `EstimatedState` (never simulator ground truth).
    """

    UPDATE_INTERVAL_S = 0.5  # 2 Hz
    EFATO_LOW_AGL_FT = 700.0
    TURNBACK_RESERVE_FT = 150.0

    def __init__(
        self,
        airports: dict[str, Airport],
        terrain: TerrainGrid | None = None,
        obstacles: ObstacleCatalog | None = None,
        base_clean_ld: float = 8.4,
    ) -> None:
        self.airports = dict(airports)
        self.terrain = terrain
        self.obstacles = (
            obstacles
            if obstacles is not None
            else (terrain.obstacle_catalog if terrain is not None else None)
        )
        self.base_clean_ld = base_clean_ld
        self._last_solve_t: float = -1000.0
        self.last_solution: GlideSolution | None = None

    def reset(self) -> None:
        self._last_solve_t = -1000.0
        self.last_solution = None

    def maybe_update(
        self,
        sim_time_s: float,
        lat_deg: float,
        lon_deg: float,
        alt_msl_ft: float,
        heading_true_deg: float,
        wind_east_mps: float = 0.0,
        wind_north_mps: float = 0.0,
        oat_c: float = 15.0,
        flaps_deg: float = 0.0,
        force: bool = False,
        prop_windmilling: bool = False,
        weight_scale_factor: float = 1.0,
        airframe_icing_suspected: bool = False,
    ) -> GlideSolution:
        """Run at 2 Hz (or immediately when `force=True`) and cache latest `GlideSolution`."""
        if (
            (not force)
            and self.last_solution is not None
            and (sim_time_s - self._last_solve_t) < self.UPDATE_INTERVAL_S
        ):
            return self.last_solution
        self._last_solve_t = sim_time_s
        sol = self.solve(
            sim_time_s=sim_time_s,
            lat_deg=lat_deg,
            lon_deg=lon_deg,
            alt_msl_ft=alt_msl_ft,
            heading_true_deg=heading_true_deg,
            wind_east_mps=wind_east_mps,
            wind_north_mps=wind_north_mps,
            oat_c=oat_c,
            flaps_deg=flaps_deg,
            prop_windmilling=prop_windmilling,
            weight_scale_factor=weight_scale_factor,
            airframe_icing_suspected=airframe_icing_suspected,
        )
        self.last_solution = sol
        return sol

    def solve(
        self,
        sim_time_s: float,
        lat_deg: float,
        lon_deg: float,
        alt_msl_ft: float,
        heading_true_deg: float,
        wind_east_mps: float = 0.0,
        wind_north_mps: float = 0.0,
        oat_c: float = 15.0,
        flaps_deg: float = 0.0,
        prop_windmilling: bool = False,
        weight_scale_factor: float = 1.0,
        airframe_icing_suspected: bool = False,
    ) -> GlideSolution:
        """Evaluate every candidate runway & emergency field plus 360-deg glide footprint ring."""
        eff_base_ld = 7.7 if prop_windmilling else self.base_clean_ld
        if airframe_icing_suspected:
            eff_base_ld *= 0.78
        glide_ias_kt = 65.0 * max(1.0, min(1.15, weight_scale_factor)) + (6.0 if airframe_icing_suspected else 0.0)
        local_terr_ft = (
            self.terrain.elevation_ft(lat_deg, lon_deg)
            if self.terrain is not None
            else min((ap.elevation_ft for ap in self.airports.values()), default=0.0)
        )
        agl_ft = max(0.0, alt_msl_ft - local_terr_ft)
        low_efato_regime = agl_ft < self.EFATO_LOW_AGL_FT

        evaluated: list[GlideCandidate] = []
        best_turnback_margin = -9999.0
        m_per_deg_lat, m_per_deg_lon = wgs84_deg_to_m_scales(lat_deg)
        inv_m_lat = 1.0 / m_per_deg_lat
        inv_m_lon = 1.0 / m_per_deg_lon
        rad_to_deg = 180.0 / math.pi

        def _eval_site(
            site_id: str,
            name: str,
            site_type: str,
            airport_icao: str | None,
            runway_end_id: str | None,
            t_lat: float,
            t_lon: float,
            elev_ft: float,
            site_hdg: float,
            length_ft: float,
            width_ft: float,
        ) -> None:
            nonlocal best_turnback_margin
            e_m = (t_lon - lon_deg) * m_per_deg_lon
            n_m = (t_lat - lat_deg) * m_per_deg_lat
            d2 = e_m * e_m + n_m * n_m
            if d2 > 2025000000.0:  # 45000.0 ** 2
                return
            d_m = math.sqrt(d2)
            brg = (math.atan2(e_m, n_m) * rad_to_deg) % 360.0 if d_m > 5.0 else heading_true_deg
            turn_deg = abs(heading_diff_deg(brg, heading_true_deg))
            # Heading reversal relative to runway landing direction (catches reciprocal runway ends
            # whose far threshold lies ahead during climbout on a long runway like KTVL!)
            site_hdg_diff = abs(heading_diff_deg(site_hdg, heading_true_deg))
            # Alignment turn at destination if approach bearing differs strongly from runway axis
            align_deg = abs(heading_diff_deg(site_hdg, brg))
            is_turnback = (turn_deg >= 110.0) or (site_hdg_diff >= 110.0)
            if is_turnback:
                eff_turn_deg = max(turn_deg, site_hdg_diff)
            else:
                eff_turn_deg = turn_deg + (0.35 * align_deg if d_m < 4000.0 else 0.20 * align_deg)

            turn_loss_ft = compute_turn_altitude_loss_ft(
                eff_turn_deg,
                alt_msl_ft=alt_msl_ft,
                oat_c=oat_c,
                bank_deg=30.0,
                base_clean_ld=eff_base_ld,
                best_glide_ias_kt=glide_ias_kt,
            )
            eff_ld = compute_effective_glide_ratio(
                bearing_true_deg=brg,
                wind_east_mps=wind_east_mps,
                wind_north_mps=wind_north_mps,
                alt_msl_ft=alt_msl_ft,
                oat_c=oat_c,
                flaps_deg=0.0,  # Clean glide during cruise/enroute glide
                base_clean_ld=eff_base_ld,
                best_glide_ias_kt=glide_ias_kt,
            )
            glide_req_ft = (d_m * FT_PER_M) / eff_ld
            h_avail_ft = alt_msl_ft - elev_ft
            margin_ft = h_avail_ft - turn_loss_ft - glide_req_ft

            # Strict EFATO ("Impossible Turn") energy guard:
            # Below 700 ft AGL, reject turnbacks, reciprocal runways, or >60 deg heading turns!
            if low_efato_regime and (is_turnback or turn_deg > 60.0 or site_hdg_diff > 60.0):
                reachable = False
            elif is_turnback:
                reachable = margin_ft >= self.TURNBACK_RESERVE_FT
            else:
                reachable = margin_ft >= 0.0

            # Phase 8: Ray-marched 3D terrain & vertical obstacle ridge-occlusion check
            if reachable and self.terrain is not None and d_m > 350.0:
                min_clr_ft, _ = self.terrain.raycast_ridge_clearance_ft(
                    lat_deg,
                    lon_deg,
                    alt_msl_ft - turn_loss_ft,
                    t_lat,
                    t_lon,
                    elev_ft + 35.0,
                    step_m=250.0,
                    clearance_pad_ft=50.0,
                    obstacle_catalog=self.obstacles,
                )
                if min_clr_ft < 0.0:
                    reachable = False
                    margin_ft = min(margin_ft - abs(min_clr_ft), min_clr_ft)

            if is_turnback and site_type == "RUNWAY":
                best_turnback_margin = max(best_turnback_margin, margin_ft)

            # Wind alignment bonus (prefer landing into headwind)
            ue, un = heading_to_unit_en(site_hdg)
            headwind_mps = -(wind_east_mps * ue + wind_north_mps * un)

            # Composite ranking score (higher is better)
            if not reachable:
                score = -10000.0 + margin_ft
            else:
                type_bonus = 600.0 if site_type == "RUNWAY" else (250.0 if site_type == "EMERGENCY_FIELD" else 0.0)
                margin_score = min(500.0, margin_ft)
                len_score = min(220.0, length_ft * 0.05)
                align_penalty = 1.6 * turn_deg + 1.2 * align_deg
                hw_bonus = 12.0 * headwind_mps
                score = type_bonus + margin_score + len_score + hw_bonus - align_penalty

            evaluated.append(
                GlideCandidate(
                    site_id=site_id,
                    name=name,
                    site_type=site_type,
                    airport_icao=airport_icao,
                    runway_end_id=runway_end_id,
                    lat_deg=t_lat,
                    lon_deg=t_lon,
                    elevation_ft=elev_ft,
                    heading_true_deg=site_hdg,
                    length_ft=length_ft,
                    width_ft=width_ft,
                    distance_m=d_m,
                    bearing_true_deg=brg,
                    turn_angle_deg=turn_deg,
                    turn_alt_loss_ft=turn_loss_ft,
                    eff_ld=eff_ld,
                    height_margin_ft=margin_ft,
                    reachable=reachable,
                    is_turnback=is_turnback,
                    score=score,
                )
            )

        # 1. All published airport runway ends
        for ap in self.airports.values():
            for rwy in ap.runways.values():
                for thr in (rwy.end_a, rwy.end_b):
                    _eval_site(
                        site_id=f"{ap.icao}_RWY_{thr.id}",
                        name=f"{ap.icao} Runway {thr.id}",
                        site_type="RUNWAY",
                        airport_icao=ap.icao,
                        runway_end_id=thr.id,
                        t_lat=thr.lat_deg,
                        t_lon=thr.lon_deg,
                        elev_ft=thr.elevation_ft,
                        site_hdg=thr.heading_true_deg,
                        length_ft=rwy.length_ft,
                        width_ft=rwy.width_ft,
                    )

        # 2. All tagged flat emergency fields (evaluate approach end in both directions)
        if self.terrain is not None:
            for ef in self.terrain.emergency_fields:
                half_len_m = 0.35 * ef.length_ft * M_PER_FT
                for suffix, hdg in (("A", ef.heading_true_deg), ("B", wrap_360(ef.heading_true_deg + 180.0))):
                    ue, un = heading_to_unit_en(hdg)
                    # Approach-end touchdown threshold of the emergency strip
                    entry_lat, entry_lon = enu_to_latlon(
                        -half_len_m * ue, -half_len_m * un, ef.lat_deg, ef.lon_deg
                    )
                    _eval_site(
                        site_id=f"{ef.id}_{suffix}",
                        name=ef.name,
                        site_type="EMERGENCY_FIELD",
                        airport_icao=None,
                        runway_end_id=None,
                        t_lat=entry_lat,
                        t_lon=entry_lon,
                        elev_ft=ef.elevation_ft,
                        site_hdg=hdg,
                        length_ft=ef.length_ft,
                        width_ft=ef.width_ft,
                    )

        # 3. Always include a guaranteed-safe Forward Emergency Corridor (or Water Ditching) fallback,
        #    sampling 0 deg / -25 deg / +25 deg to avoid rising ridges straight ahead (e.g. KTVL).
        best_fwd_cand: GlideCandidate | None = None
        for offset_deg in (0.0, -25.0, 25.0):
            fwd_hdg = wrap_360(heading_true_deg + offset_deg)
            fwd_ld = compute_effective_glide_ratio(
                fwd_hdg, wind_east_mps, wind_north_mps, alt_msl_ft, oat_c, 0.0, eff_base_ld, best_glide_ias_kt=glide_ias_kt
            )
            fwd_dist_m = max(120.0, min(1800.0, (max(40.0, agl_ft) * M_PER_FT) * fwd_ld * 0.72))
            ue_f, un_f = heading_to_unit_en(fwd_hdg)
            fwd_lat, fwd_lon = enu_to_latlon(fwd_dist_m * ue_f, fwd_dist_m * un_f, lat_deg, lon_deg)
            fwd_elev_ft = (
                self.terrain.elevation_ft(fwd_lat, fwd_lon) if self.terrain is not None else local_terr_ft
            )
            t_loss_f = compute_turn_altitude_loss_ft(
                abs(offset_deg), alt_msl_ft=alt_msl_ft, oat_c=oat_c, bank_deg=20.0, base_clean_ld=eff_base_ld, best_glide_ias_kt=glide_ias_kt
            )
            fwd_is_water = bool(self.terrain is not None and self.terrain.is_water(fwd_lat, fwd_lon))
            raw_margin_ft = (alt_msl_ft - fwd_elev_ft) - t_loss_f - (fwd_dist_m * FT_PER_M) / fwd_ld
            fwd_margin_ft = max(0.0, raw_margin_ft)
            # Strongly prefer dry land within +-25 deg over ditching into water when shoreline is reachable
            water_penalty = -180.0 if fwd_is_water else 0.0
            fwd_score = 50.0 + min(180.0, raw_margin_ft) - 0.6 * abs(offset_deg) + water_penalty
            cand = GlideCandidate(
                site_id="FORWARD_SECTOR",
                name="Straight-Ahead Forced Landing Sector",
                site_type="FORWARD_CORRIDOR",
                airport_icao=None,
                runway_end_id=None,
                lat_deg=fwd_lat,
                lon_deg=fwd_lon,
                elevation_ft=fwd_elev_ft,
                heading_true_deg=fwd_hdg,
                length_ft=1800.0,
                width_ft=150.0,
                distance_m=fwd_dist_m,
                bearing_true_deg=fwd_hdg,
                turn_angle_deg=abs(offset_deg),
                turn_alt_loss_ft=t_loss_f,
                eff_ld=fwd_ld,
                height_margin_ft=fwd_margin_ft,
                reachable=True,
                is_turnback=False,
                score=fwd_score,
            )
            if best_fwd_cand is None or cand.score > best_fwd_cand.score:
                best_fwd_cand = cand
        assert best_fwd_cand is not None

        # Water ditching fallback when over open water (and no land runway/field is reachable)
        if self.terrain is not None and self.terrain.is_water(best_fwd_cand.lat_deg, best_fwd_cand.lon_deg):
            wind_spd_mps = math.hypot(wind_east_mps, wind_north_mps)
            wind_spd_kt = wind_spd_mps * MPS_TO_KT
            wind_from_true_deg = (
                wrap_360(math.degrees(math.atan2(wind_east_mps, wind_north_mps)) + 180.0)
                if wind_spd_mps > 0.2
                else heading_true_deg
            )
            ditch_hdg = wind_from_true_deg if wind_spd_kt >= 6.0 else best_fwd_cand.heading_true_deg
            ditch_ld = compute_effective_glide_ratio(
                ditch_hdg, wind_east_mps, wind_north_mps, alt_msl_ft, oat_c, 0.0, eff_base_ld, best_glide_ias_kt=glide_ias_kt
            )
            ditch_dist_m = max(120.0, min(1800.0, (max(40.0, agl_ft) * M_PER_FT) * ditch_ld * 0.72))
            ue_d, un_d = heading_to_unit_en(ditch_hdg)
            ditch_lat, ditch_lon = enu_to_latlon(ditch_dist_m * ue_d, ditch_dist_m * un_d, lat_deg, lon_deg)
            if not self.terrain.is_water(ditch_lat, ditch_lon):
                ditch_hdg = best_fwd_cand.heading_true_deg
                ditch_ld = best_fwd_cand.eff_ld
                ditch_dist_m = best_fwd_cand.distance_m
                ditch_lat = best_fwd_cand.lat_deg
                ditch_lon = best_fwd_cand.lon_deg
            ditch_elev_ft = self.terrain.elevation_ft(ditch_lat, ditch_lon)
            ditch_turn_deg = abs(heading_diff_deg(ditch_hdg, heading_true_deg))
            t_loss_d = compute_turn_altitude_loss_ft(
                ditch_turn_deg, alt_msl_ft=alt_msl_ft, oat_c=oat_c, bank_deg=25.0, base_clean_ld=eff_base_ld, best_glide_ias_kt=glide_ias_kt
            )
            raw_margin_d = (alt_msl_ft - ditch_elev_ft) - t_loss_d - (ditch_dist_m * FT_PER_M) / ditch_ld
            best_fwd_cand = GlideCandidate(
                site_id="WATER_DITCHING",
                name=(
                    "Emergency Alpine Lake Ditching (Into Wind)"
                    if ditch_elev_ft > 100.0
                    else "Emergency Water Ditching (Into Wind)"
                ),
                site_type="WATER_DITCHING",
                airport_icao=None,
                runway_end_id=None,
                lat_deg=ditch_lat,
                lon_deg=ditch_lon,
                elevation_ft=ditch_elev_ft,
                heading_true_deg=ditch_hdg,
                length_ft=1800.0,
                width_ft=150.0,
                distance_m=ditch_dist_m,
                bearing_true_deg=ditch_hdg,
                turn_angle_deg=ditch_turn_deg,
                turn_alt_loss_ft=t_loss_d,
                eff_ld=ditch_ld,
                height_margin_ft=max(0.0, raw_margin_d),
                reachable=True,
                is_turnback=False,
                score=50.0 + min(180.0, raw_margin_d),
            )

        evaluated.append(best_fwd_cand)

        evaluated.sort(key=lambda c: c.score, reverse=True)
        best = evaluated[0]

        # 4. Compute 36-azimuth (10 deg resolution) ray-marched reachable glide-footprint polygon
        if self.terrain is not None:
            start_alts = np.empty(36, dtype=np.float64)
            eff_lds = np.empty(36, dtype=np.float64)
            for idx, az in enumerate(_RING_AZ_DEG):
                dpsi = abs(heading_diff_deg(az, heading_true_deg))
                t_loss = compute_turn_altitude_loss_ft(
                    dpsi, alt_msl_ft=alt_msl_ft, oat_c=oat_c, base_clean_ld=eff_base_ld, best_glide_ias_kt=glide_ias_kt
                )
                start_alts[idx] = alt_msl_ft - t_loss
                eff_lds[idx] = compute_effective_glide_ratio(
                    az, wind_east_mps, wind_north_mps, alt_msl_ft, oat_c, flaps_deg, eff_base_ld, best_glide_ias_kt=glide_ias_kt
                )
            r_arr = self.terrain.raycast_glide_ring_m(
                lat_deg,
                lon_deg,
                start_alts,
                _RING_UE_ARR,
                _RING_UN_ARR,
                eff_lds,
                max_dist_m=45000.0,
                step_m=250.0,
                obstacle_catalog=self.obstacles,
            )
            ring = [
                (
                    lat_deg + (float(r_arr[idx]) * float(_RING_UN_ARR[idx])) * inv_m_lat,
                    lon_deg + (float(r_arr[idx]) * float(_RING_UE_ARR[idx])) * inv_m_lon,
                )
                for idx in range(36)
            ]
        else:
            ring = []
            for idx, az in enumerate(_RING_AZ_DEG):
                dpsi = abs(heading_diff_deg(az, heading_true_deg))
                t_loss = compute_turn_altitude_loss_ft(
                    dpsi, alt_msl_ft=alt_msl_ft, oat_c=oat_c, base_clean_ld=eff_base_ld, best_glide_ias_kt=glide_ias_kt
                )
                ld_az = compute_effective_glide_ratio(
                    az, wind_east_mps, wind_north_mps, alt_msl_ft, oat_c, flaps_deg, eff_base_ld, best_glide_ias_kt=glide_ias_kt
                )
                h_rem_ft = max(0.0, agl_ft - t_loss)
                r_m = (h_rem_ft * M_PER_FT) * ld_az
                ring.append(
                    (
                        lat_deg + (r_m * float(_RING_UN_ARR[idx])) * inv_m_lat,
                        lon_deg + (r_m * float(_RING_UE_ARR[idx])) * inv_m_lon,
                    )
                )

        turnback_viable = (not low_efato_regime) and (best_turnback_margin >= self.TURNBACK_RESERVE_FT)
        return GlideSolution(
            sim_time_s=sim_time_s,
            best_candidate=best,
            candidates=tuple(evaluated[:8]),
            turnback_viable=turnback_viable,
            turnback_margin_ft=best_turnback_margin if best_turnback_margin > -9000.0 else -999.0,
            footprint_ring_latlon=tuple(ring),
        )


# ---------------------------------------------------------------------------
# Phase 4: VFR-into-IMC Weather Diversion & Alternate Selection
# ---------------------------------------------------------------------------

@dataclass(frozen=True, slots=True)
class DiversionPlan:
    """Alternate airport & ILS/VFR approach diversion plan."""

    reason: str
    alternate_airport: Airport
    runway_end_id: str
    ils: IlsApproach | None
    iaf_lat_deg: float
    iaf_lon_deg: float
    iaf_alt_msl_ft: float
    course_true_deg: float
    distance_m: float


def is_metar_imc(metar: FisbMetar | None) -> bool:
    """FAA Basic VFR minimums check: IMC if ceiling < 1,000 ft AGL or visibility < 3.0 SM."""
    if metar is None:
        return False
    return (metar.ceiling_agl_ft < 1000.0) or (metar.visibility_sm < 3.0)


def is_metar_below_ils_minimums(
    metar: FisbMetar | None,
    min_ceiling_agl_ft: float = 200.0,
    min_visibility_sm: float = 0.5,
) -> bool:
    """FAA Category I ILS minimums check: below minimums if ceiling < 200 ft AGL or vis < 0.5 SM."""
    if metar is None:
        return False
    return (metar.ceiling_agl_ft < min_ceiling_agl_ft) or (metar.visibility_sm < min_visibility_sm)


def select_weather_diversion_alternate(
    lat_deg: float,
    lon_deg: float,
    airports: dict[str, Airport],
    exclude_icaos: set[str] | None = None,
    wind_from_true_deg: float = 310.0,
    terrain: TerrainGrid | None = None,
    reason: str = "VFR_INTO_IMC",
    require_ils: bool = True,
) -> DiversionPlan:
    """Select optimal ILS-equipped (or nearest VFR) diversion alternate & compute IAF."""
    excluded = {c.upper() for c in (exclude_icaos or set())}
    best_tuple: tuple[float, Airport, str, IlsApproach | None] | None = None

    for ap in airports.values():
        if ap.icao.upper() in excluded:
            continue
        d_m = distance_m(lat_deg, lon_deg, ap.ref_lat_deg, ap.ref_lon_deg)
        for rwy in ap.runways.values():
            for thr in (rwy.end_a, rwy.end_b):
                if require_ils and thr.ils is None:
                    continue
                hw = math.cos(math.radians(heading_diff_deg(wind_from_true_deg, thr.heading_true_deg)))
                # Score: strongly prefer ILS + close distance + long runway + headwind,
                # applying realistic GA airspace avoidance weights to Class B (KSFO) & Bravo-veil Metro (KOAK)
                ils_bonus = 50000.0 if thr.ils is not None else 0.0
                len_bonus = min(4000.0, rwy.length_ft * 0.35)
                hw_bonus = 1800.0 * hw
                # Prefer primary left/right runway (e.g. 30L over 30R when equal)
                primary_bonus = 200.0 if thr.id.endswith("L") else 0.0
                airspace_penalty = (
                    -30000.0
                    if ap.frequencies.airspace_class.upper() == "B"
                    else (-18000.0 if ap.icao.upper() == "KOAK" else 0.0)
                )
                score = ils_bonus + len_bonus + hw_bonus + primary_bonus + airspace_penalty - d_m
                if best_tuple is None or score > best_tuple[0]:
                    best_tuple = (score, ap, thr.id, thr.ils)

    if best_tuple is None:
        if require_ils:
            # Fallback to nearest airport even without ILS if catalog has no ILS airports
            return select_weather_diversion_alternate(
                lat_deg=lat_deg,
                lon_deg=lon_deg,
                airports=airports,
                exclude_icaos=exclude_icaos,
                wind_from_true_deg=wind_from_true_deg,
                terrain=terrain,
                reason=reason,
                require_ils=False,
            )
        ap = next(iter(airports.values()))
        rwy_id = choose_best_runway_for_wind(ap, wind_from_true_deg)
        _, thr, _ = ap.get_runway_by_end(rwy_id)
        best_tuple = (0.0, ap, rwy_id, thr.ils)

    _, alt_ap, rwy_id, ils = best_tuple
    rwy_obj, thr, _ = alt_ap.get_runway_by_end(rwy_id)

    # Place Initial Approach Fix (IAF) 6.0 nm (11,112 m) out along extended localizer course
    iaf_dist_m = 10500.0 if ils is not None else 4000.0
    iaf_e, iaf_n = rwy_obj.enu_from_local(
        rwy_id, -iaf_dist_m, 0.0, alt_ap.ref_lat_deg, alt_ap.ref_lon_deg
    )
    iaf_lat, iaf_lon = alt_ap.enu_to_latlon(iaf_e, iaf_n)

    # Intercept altitude slightly below 3.0 deg glideslope at 5.7 nm (~1,800 ft AGL), terrain-cleared
    gs_deg = ils.glideslope_deg if ils is not None else 3.0
    gs_alt_at_iaf = thr.elevation_ft + (iaf_dist_m * math.tan(math.radians(gs_deg)) * FT_PER_M)
    iaf_alt = max(thr.elevation_ft + 1600.0, min(thr.elevation_ft + 2200.0, gs_alt_at_iaf - 80.0))
    if terrain is not None:
        iaf_terr = terrain.elevation_ft(iaf_lat, iaf_lon)
        iaf_alt = max(iaf_alt, iaf_terr + 800.0)

    return DiversionPlan(
        reason=reason,
        alternate_airport=alt_ap,
        runway_end_id=rwy_id,
        ils=ils,
        iaf_lat_deg=iaf_lat,
        iaf_lon_deg=iaf_lon,
        iaf_alt_msl_ft=iaf_alt,
        course_true_deg=thr.heading_true_deg,
        distance_m=distance_m(lat_deg, lon_deg, alt_ap.ref_lat_deg, alt_ap.ref_lon_deg),
    )


def select_wind_diversion_alternate(
    lat_deg: float,
    lon_deg: float,
    airports: dict[str, Airport],
    wind_from_true_deg: float,
    wind_speed_kt: float,
    exclude_icaos: set[str] | None = None,
    terrain: TerrainGrid | None = None,
    reason: str = "EXCESSIVE_CROSSWIND",
    max_crosswind_kt: float = 17.5,
) -> DiversionPlan:
    """Select optimal wind-aligned diversion alternate scored primarily by minimum crosswind."""
    excluded = {c.upper() for c in (exclude_icaos or set())}
    best_tuple: tuple[float, Airport, str, IlsApproach | None] | None = None

    for ap in airports.values():
        if ap.icao.upper() in excluded:
            continue
        d_m = distance_m(lat_deg, lon_deg, ap.ref_lat_deg, ap.ref_lon_deg)
        for rwy in ap.runways.values():
            for thr in (rwy.end_a, rwy.end_b):
                dpsi_rad = math.radians(heading_diff_deg(wind_from_true_deg, thr.heading_true_deg))
                xwind_kt = abs(math.sin(dpsi_rad)) * wind_speed_kt
                hw_kt = math.cos(dpsi_rad) * wind_speed_kt

                limit_penalty = (
                    -500000.0 - 10000.0 * (xwind_kt - max_crosswind_kt)
                    if xwind_kt > max_crosswind_kt
                    else 0.0
                )
                # Balance minimum crosswind (strong preference for head-on alignment in gales)
                # against diversion distance, towered services, and Class B/Metro avoidance.
                if xwind_kt <= 14.5:
                    xwind_score = -1400.0 * xwind_kt
                else:
                    xwind_score = -1400.0 * 14.5 - 3200.0 * (xwind_kt - 14.5)
                hw_score = 600.0 * hw_kt
                len_bonus = min(3000.0, rwy.length_ft * 0.40)
                tower_bonus = 3500.0 if ap.frequencies.towered else 0.0
                airspace_penalty = (
                    -30000.0
                    if ap.frequencies.airspace_class.upper() == "B"
                    else (-18000.0 if ap.icao.upper() == "KOAK" else 0.0)
                )
                dist_penalty = -0.65 * d_m
                score = (
                    limit_penalty
                    + xwind_score
                    + hw_score
                    + len_bonus
                    + tower_bonus
                    + airspace_penalty
                    + dist_penalty
                )
                if best_tuple is None or score > best_tuple[0]:
                    best_tuple = (score, ap, thr.id, thr.ils)

    if best_tuple is None:
        if excluded:
            return select_wind_diversion_alternate(
                lat_deg=lat_deg,
                lon_deg=lon_deg,
                airports=airports,
                wind_from_true_deg=wind_from_true_deg,
                wind_speed_kt=wind_speed_kt,
                exclude_icaos=None,
                terrain=terrain,
                reason=reason,
                max_crosswind_kt=max_crosswind_kt,
            )
        ap = next(iter(airports.values()))
        rwy_id = choose_best_runway_for_wind(ap, wind_from_true_deg)
        _, thr, _ = ap.get_runway_by_end(rwy_id)
        best_tuple = (0.0, ap, rwy_id, thr.ils)

    _, alt_ap, rwy_id, ils = best_tuple
    rwy_obj, thr, _ = alt_ap.get_runway_by_end(rwy_id)

    iaf_dist_m = 10500.0 if ils is not None else 4500.0
    iaf_e, iaf_n = rwy_obj.enu_from_local(
        rwy_id, -iaf_dist_m, 0.0, alt_ap.ref_lat_deg, alt_ap.ref_lon_deg
    )
    iaf_lat, iaf_lon = alt_ap.enu_to_latlon(iaf_e, iaf_n)

    gs_deg = ils.glideslope_deg if ils is not None else 3.0
    gs_alt_at_iaf = thr.elevation_ft + (iaf_dist_m * math.tan(math.radians(gs_deg)) * FT_PER_M)
    iaf_alt = max(thr.elevation_ft + 1600.0, min(thr.elevation_ft + 2200.0, gs_alt_at_iaf - 80.0))
    if terrain is not None:
        iaf_terr = terrain.elevation_ft(iaf_lat, iaf_lon)
        iaf_alt = max(iaf_alt, iaf_terr + 800.0)

    return DiversionPlan(
        reason=reason,
        alternate_airport=alt_ap,
        runway_end_id=rwy_id,
        ils=ils,
        iaf_lat_deg=iaf_lat,
        iaf_lon_deg=iaf_lon,
        iaf_alt_msl_ft=iaf_alt,
        course_true_deg=thr.heading_true_deg,
        distance_m=distance_m(lat_deg, lon_deg, alt_ap.ref_lat_deg, alt_ap.ref_lon_deg),
    )
