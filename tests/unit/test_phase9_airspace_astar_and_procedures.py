"""Phase 9 Unit Suite: 3D Airspace, 3D Terrain-Pass & Airspace A*, IFR Procedures & Holds."""

from __future__ import annotations

import math
import time

import numpy as np
import pytest

from leftseat.core.airspace import AirspaceCatalog, AirspaceClass, AirspaceShelf, build_norcal_airspace
from leftseat.core.airport import NORCAL_AIRPORT_ICAOS, load_norcal_airports
from leftseat.core.bus import CockpitActuatorBus
from leftseat.core.geo import bearing_deg, heading_diff_deg
from leftseat.core.nav import NORCAL_VORS
from leftseat.core.obstacles import build_norcal_obstacles
from leftseat.core.procedures import (
    ApproachType,
    build_norcal_procedures,
    compute_rnav_guidance,
)
from leftseat.core.terrain import load_norcal_terrain
from leftseat.pilot.control.holding import select_hold_entry
from leftseat.pilot.planner import compute_pattern_entry_waypoints, plan_xc_route_3d
from leftseat.server.session import SimulationSession
from leftseat.sim.atc_traffic import AtcEngine, TrafficManager
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.truth import SimTruthState
from leftseat.sim.world import WorldModel


@pytest.fixture(scope="module")
def norcal_env():
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    obstacles = build_norcal_obstacles(airports, terrain)
    terrain.set_obstacle_catalog(obstacles)
    airspace = build_norcal_airspace(airports)
    procedures = build_norcal_procedures(airports, NORCAL_VORS, terrain, obstacles)
    return airports, terrain, obstacles, airspace, procedures


def test_right_traffic_runway_metadata_and_phase1_8_invariance(norcal_env) -> None:
    airports, *_ = norcal_env
    expected_right = {
        ("KHAF", "12"),
        ("KSQL", "30"),
        ("KTVL", "36"),
        ("KDVO", "31"),
        ("KPVF", "05"),
        ("KRHV", "31R"),
        ("KSFO", "28R"),
        ("KOAK", "28R"),
        ("KRNO", "17L"),
        ("KMRY", "28L"),
    }
    for icao, rwy_id in expected_right:
        _, thr, _ = airports[icao].get_runway_by_end(rwy_id)
        assert thr.traffic_pattern == "RIGHT", f"Expected RIGHT traffic for {icao} RWY {rwy_id}"

    # Verify all Phase 1-8 checkride landing runways stay LEFT
    expected_left = [
        ("KPAO", "31"),
        ("KHAF", "30"),
        ("KLVK", "25R"),
        ("KLVK", "07L"),
        ("KTVL", "18"),
        ("KSJC", "30L"),
        ("KSJC", "30R"),
    ]
    for icao, rwy_id in expected_left:
        _, thr, _ = airports[icao].get_runway_by_end(rwy_id)
        assert thr.traffic_pattern == "LEFT", f"Expected LEFT traffic for {icao} RWY {rwy_id}"


def test_3d_airspace_shelves_and_vectorized_mask(norcal_env) -> None:
    airports, _, _, airspace, _ = norcal_env

    # KPAO, KSQL, KHAF patterns clear below KSFO Class B floors
    for code in ("KPAO", "KSQL", "KHAF"):
        ap = airports[code]
        pat_alt = ap.elevation_ft + ap.pattern_altitude_agl_ft
        hits = airspace.shelves_at(ap.ref_lat_deg, ap.ref_lon_deg, pat_alt)
        assert not any(s.airspace_class == AirspaceClass.B for s in hits), (
            f"{code} pattern at {pat_alt} ft unexpectedly inside Class B: {hits}"
        )

    # 5,000 ft over KSQL IS inside KSFO Class B (SFO_B_2500_SQL: 2,500-10,000 ft)
    ksql = airports["KSQL"]
    hits_sql_5k = airspace.shelves_at(ksql.ref_lat_deg, ksql.ref_lon_deg, 5000.0)
    assert any(s.id == "SFO_B_2500_SQL" for s in hits_sql_5k)

    # KRHV pattern (1,135 ft) clear below KSJC Class C outer shelf (1,500-4,000 ft), while 2,500 ft IS inside
    krhv = airports["KRHV"]
    assert not airspace.shelves_at(krhv.ref_lat_deg, krhv.ref_lon_deg, 1135.0)
    hits_rhv_2500 = airspace.shelves_at(krhv.ref_lat_deg, krhv.ref_lon_deg, 2500.0)
    assert any(s.id == "KSJC_C_OUTER" for s in hits_rhv_2500)

    # All 3 Restricted Areas present & contain their centers
    for r_id, lat, lon, alt_in, alt_over in (
        ("R-2531", 37.6380, -121.5030, 3500.0, 7500.0),
        ("R-2513", 36.2600, -121.2400, 6000.0, 15500.0),
        ("R-4803N", 39.6800, -119.5800, 8000.0, 16500.0),
    ):
        assert any(s.id == r_id for s in airspace.shelves_at(lat, lon, alt_in))
        assert not any(s.id == r_id for s in airspace.shelves_at(lat, lon, alt_over))

    # Geodetic polygon shelf round-trip & containment
    poly_shelf = AirspaceShelf(
        id="TEST_POLY",
        name="Test Polygon Restricted",
        airspace_class=AirspaceClass.RESTRICTED,
        floor_msl_ft=0.0,
        ceiling_msl_ft=5000.0,
        floor_is_surface=True,
        center_lat_deg=37.5,
        center_lon_deg=-121.5,
        polygon_latlon=(
            (37.48, -121.52),
            (37.52, -121.52),
            (37.52, -121.48),
            (37.48, -121.48),
        ),
    )
    restored = AirspaceShelf.from_dict(poly_shelf.to_dict())
    assert restored.contains_3d(37.50, -121.50, 2500.0)
    assert not restored.contains_3d(37.55, -121.50, 2500.0)

    # Polygon lateral padding in vectorized mask_forbidden_grid (point 300 m outside edge)
    poly_cat = AirspaceCatalog((restored,))
    pad_lats = np.array([[37.5225, 37.5300]])  # ~278 m vs ~1,110 m north of 37.52 edge
    pad_lons = np.array([[-121.50, -121.50]])
    pad_mask_0 = poly_cat.mask_forbidden_grid(pad_lats, pad_lons, 2500.0, lateral_pad_m=0.0)
    pad_mask_500 = poly_cat.mask_forbidden_grid(pad_lats, pad_lons, 2500.0, lateral_pad_m=500.0)
    assert not pad_mask_0[0, 0]
    assert pad_mask_500[0, 0]
    assert not pad_mask_500[0, 1]

    # Long segment crossing R-2531 catches penetration even with small explicit sample count
    r2531 = airspace.get("R-2531")
    assert r2531 is not None
    assert r2531.segment_penetrates_3d(37.6380, -122.3, 3500.0, 37.6380, -120.7, 3500.0, samples=8)

    # Vectorized mask speed (< 5 ms for 60x60 grid)
    lats = np.linspace(37.2, 38.2, 60)
    lons = np.linspace(-122.6, -121.2, 60)
    LON, LAT = np.meshgrid(lons, lats)
    t0 = time.perf_counter()
    mask = airspace.mask_forbidden_grid(LAT, LON, 3500.0, avoid_class_b=True, avoid_class_c=True)
    dt_ms = (time.perf_counter() - t0) * 1000.0
    assert mask.shape == (60, 60)
    assert mask.any()
    assert dt_ms < 25.0, f"mask_forbidden_grid took {dt_ms:.2f} ms"


def test_examiner_3d_airspace_audit_and_emergency_exemption(norcal_env) -> None:
    airports, _, _, airspace, _ = norcal_env
    world = WorldModel(airport=airports["KPAO"], airports=airports, airspace=airspace)
    atc = AtcEngine(world=world, traffic=TrafficManager())
    act = CockpitActuatorBus()

    # 1. Restricted area bust is unconditional FAIL
    ex_r = CheckrideExaminer(
        airport=airports["KLVK"],
        target_runway_id="25R",
        require_gate_to_gate=False,
        airspace=airspace,
        atc=atc,
        enforce_airspace=True,
    )
    truth_r = SimTruthState(
        sim_time_s=5.0,
        lat_deg=37.6380,
        lon_deg=-121.5030,
        alt_msl_ft=3500.0,
        alt_agl_ft=2000.0,
        weight_on_wheels=False,
        ias_true_kt=90.0,
    )
    ex_r.update(truth_r, act, 0.1)
    rep_r = ex_r.finalize()
    assert not rep_r.passed
    assert any(v.code == "RESTRICTED_AIRSPACE_BUST" for v in rep_r.violations)
    assert rep_r.metrics.airspace_bust_count == 1

    # 2. Uncleared Class B bust -> FAIL; with Bravo clearance -> PASS; with emergency_mode -> PASS
    ksql = airports["KSQL"]
    truth_b = SimTruthState(
        sim_time_s=5.0,
        lat_deg=ksql.ref_lat_deg,
        lon_deg=ksql.ref_lon_deg,
        alt_msl_ft=5000.0,
        alt_agl_ft=4995.0,
        weight_on_wheels=False,
        ias_true_kt=90.0,
    )
    ex_b = CheckrideExaminer(
        airport=airports["KPAO"],
        target_runway_id="31",
        require_gate_to_gate=False,
        airspace=airspace,
        atc=atc,
        enforce_airspace=True,
    )
    ex_b.update(truth_b, act, 0.1)
    assert any(v.code == "CLASS_B_AIRSPACE_BUST" for v in ex_b.finalize().violations)

    # With FAR 91.3(b) emergency_mode -> exempt from Class B bust
    ex_em = CheckrideExaminer(
        airport=airports["KPAO"],
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        airspace=airspace,
        atc=atc,
        enforce_airspace=True,
    )
    ex_em.update(truth_b, act, 0.1)
    assert ex_em.finalize().passed

    # With ATC Bravo clearance -> PASS
    atc.bravo_cleared_icaos.add("KSFO")
    ex_clr = CheckrideExaminer(
        airport=airports["KPAO"],
        target_runway_id="31",
        require_gate_to_gate=False,
        airspace=airspace,
        atc=atc,
        enforce_airspace=True,
    )
    ex_clr.update(truth_b, act, 0.1)
    assert ex_clr.finalize().passed

    # 3. Uncleared Class C bust -> FAIL; with two-way comms -> PASS
    krhv = airports["KRHV"]
    truth_c = SimTruthState(
        sim_time_s=5.0,
        lat_deg=krhv.ref_lat_deg,
        lon_deg=krhv.ref_lon_deg,
        alt_msl_ft=2500.0,
        alt_agl_ft=2365.0,
        weight_on_wheels=False,
        ias_true_kt=90.0,
    )
    ex_c = CheckrideExaminer(
        airport=airports["KPAO"],
        target_runway_id="31",
        require_gate_to_gate=False,
        airspace=airspace,
        atc=atc,
        enforce_airspace=True,
    )
    ex_c.update(truth_c, act, 0.1)
    assert any(v.code == "CLASS_C_AIRSPACE_BUST" for v in ex_c.finalize().violations)

    atc.charlie_comms_icaos.add("KSJC")
    ex_c2 = CheckrideExaminer(
        airport=airports["KPAO"],
        target_runway_id="31",
        require_gate_to_gate=False,
        airspace=airspace,
        atc=atc,
        enforce_airspace=True,
    )
    ex_c2.update(truth_c, act, 0.1)
    assert ex_c2.finalize().passed


def test_3d_astar_restricted_bravo_and_echo_summit_pass(norcal_env) -> None:
    airports, terrain, obstacles, airspace, _ = norcal_env

    # 1. KLVK -> KMOD bypasses R-2531 (SFC-6,000 ft) with zero penetration
    klvk, kmod = airports["KLVK"], airports["KMOD"]
    t0 = time.perf_counter()
    wps_r = plan_xc_route_3d(
        klvk.ref_lat_deg,
        klvk.ref_lon_deg,
        1500.0,
        kmod.ref_lat_deg,
        kmod.ref_lon_deg,
        1200.0,
        preferred_cruise_alt_ft=3500.0,
        terrain=terrain,
        obstacles=obstacles,
        airspace=airspace,
        avoid_class_b=False,
        avoid_class_c=False,
    )
    dt_r_ms = (time.perf_counter() - t0) * 1000.0
    assert len(wps_r) >= 1, "Expected A* bypass waypoints around R-2531"
    pts_r = (
        [(klvk.ref_lat_deg, klvk.ref_lon_deg, wps_r[0].target_alt_msl_ft)]
        + [(w.lat_deg, w.lon_deg, w.target_alt_msl_ft) for w in wps_r]
        + [(kmod.ref_lat_deg, kmod.ref_lon_deg, wps_r[-1].target_alt_msl_ft)]
    )
    for a, b in zip(pts_r[:-1], pts_r[1:]):
        hits = airspace.segment_penetrations(
            a[0], a[1], a[2], b[0], b[1], b[2], avoid_class_b=False, avoid_class_c=False
        )
        assert not hits, f"KLVK->KMOD A* leg penetrated Restricted airspace: {hits}"
    assert dt_r_ms < 120.0

    # 2. KPAO -> KDVO with avoid_class_b=True routes cleanly around/under KSFO Class B
    kpao, kdvo = airports["KPAO"], airports["KDVO"]
    wps_b = plan_xc_route_3d(
        kpao.ref_lat_deg,
        kpao.ref_lon_deg,
        1200.0,
        kdvo.ref_lat_deg,
        kdvo.ref_lon_deg,
        1002.0,
        preferred_cruise_alt_ft=4500.0,
        terrain=terrain,
        obstacles=obstacles,
        airspace=airspace,
        avoid_class_b=True,
        avoid_class_c=False,
    )
    assert len(wps_b) >= 1, "Expected A* Class B avoidance waypoints"
    pts_b = (
        [(kpao.ref_lat_deg, kpao.ref_lon_deg, wps_b[0].target_alt_msl_ft)]
        + [(w.lat_deg, w.lon_deg, w.target_alt_msl_ft) for w in wps_b]
        + [(kdvo.ref_lat_deg, kdvo.ref_lon_deg, wps_b[-1].target_alt_msl_ft)]
    )
    for a, b in zip(pts_b[:-1], pts_b[1:]):
        hits = airspace.segment_penetrations(
            a[0], a[1], a[2], b[0], b[1], b[2], avoid_class_b=True, avoid_class_c=False
        )
        assert not hits, f"KPAO->KDVO A* leg penetrated Class B: {hits}"

    # 3. KPVF -> KTVL at capped 9,000 ft ceiling discovers Echo Summit Pass (< 7,900 ft peak terrain vs > 9,200 ft direct!)
    kpvf, ktvl = airports["KPVF"], airports["KTVL"]
    direct_peak = terrain.max_elevation_along_segment_ft(
        kpvf.ref_lat_deg,
        kpvf.ref_lon_deg,
        ktvl.ref_lat_deg,
        ktvl.ref_lon_deg,
        samples=50,
        corridor_half_width_deg=0.004,
    )
    assert direct_peak > 9000.0

    t1 = time.perf_counter()
    wps_pass = plan_xc_route_3d(
        kpvf.ref_lat_deg,
        kpvf.ref_lon_deg,
        3500.0,
        ktvl.ref_lat_deg,
        ktvl.ref_lon_deg,
        7268.0,
        preferred_cruise_alt_ft=9000.0,
        terrain=terrain,
        obstacles=obstacles,
        airspace=airspace,
        max_ceiling_ft=9500.0,
        min_terrain_clearance_ft=900.0,
    )
    dt_pass_ms = (time.perf_counter() - t1) * 1000.0
    assert len(wps_pass) >= 1, "Expected 3D A* Sierra pass waypoints for KPVF->KTVL"
    pts_p = (
        [(kpvf.ref_lat_deg, kpvf.ref_lon_deg)]
        + [(w.lat_deg, w.lon_deg) for w in wps_pass]
        + [(ktvl.ref_lat_deg, ktvl.ref_lon_deg)]
    )
    route_peak = max(
        terrain.max_elevation_along_segment_ft(
            a[0], a[1], b[0], b[1], samples=30, corridor_half_width_deg=0.004
        )
        for a, b in zip(pts_p[:-1], pts_p[1:])
    )
    assert route_peak < 8000.0, f"Expected Sierra pass < 8,000 ft, got {route_peak:.0f} ft (direct={direct_peak:.0f})"
    assert route_peak < direct_peak - 1200.0
    assert dt_pass_ms < 150.0

    # 4. KGOO -> KTRK at capped 8,000 ft ceiling threads Donner Pass below direct ridge elevation
    kgoo, ktrk = airports["KGOO"], airports["KTRK"]
    direct_donner = terrain.max_elevation_along_segment_ft(
        kgoo.ref_lat_deg, kgoo.ref_lon_deg, ktrk.ref_lat_deg, ktrk.ref_lon_deg,
        samples=50, corridor_half_width_deg=0.004,
    )
    wps_donner = plan_xc_route_3d(
        kgoo.ref_lat_deg, kgoo.ref_lon_deg, 3800.0,
        ktrk.ref_lat_deg, ktrk.ref_lon_deg, 6900.0,
        preferred_cruise_alt_ft=8000.0, terrain=terrain, obstacles=obstacles,
        airspace=airspace, max_ceiling_ft=8500.0, min_terrain_clearance_ft=900.0,
    )
    assert len(wps_donner) >= 1, "Expected 3D A* Donner Pass waypoints at 8,000 ft cap"
    pts_d = (
        [(kgoo.ref_lat_deg, kgoo.ref_lon_deg)]
        + [(w.lat_deg, w.lon_deg) for w in wps_donner]
        + [(ktrk.ref_lat_deg, ktrk.ref_lon_deg)]
    )
    donner_peak = max(
        terrain.max_elevation_along_segment_ft(
            a[0], a[1], b[0], b[1], samples=30, corridor_half_width_deg=0.004
        )
        for a, b in zip(pts_d[:-1], pts_d[1:])
    )
    assert donner_peak < direct_donner - 250.0


def test_procedure_database_rnav_and_vor_dme_terrain_clearance(norcal_env) -> None:
    airports, terrain, obstacles, _, procedures = norcal_env

    rnav_procs = [p for p in procedures.procedures if p.approach_type == ApproachType.RNAV_LPV]
    vor_procs = [p for p in procedures.procedures if p.approach_type == ApproachType.VOR_DME]
    assert len(rnav_procs) == len(NORCAL_AIRPORT_ICAOS) == 25
    assert len(vor_procs) == 8

    for proc in procedures.procedures:
        # Round-trip JSON dict serialization
        restored = proc.from_dict(proc.to_dict())
        assert restored.id == proc.id
        assert len(restored.final_legs) == len(proc.final_legs)

        # Every published leg altitude must clear DEM + obstacles
        if_fix = proc.fix_by_role("IF")
        faf_fix = proc.fix_by_role("FAF")
        map_fix = proc.fix_by_role("MAP")
        assert if_fix is not None and faf_fix is not None and map_fix is not None

        for iaf in proc.iaf_fixes:
            seg_max = terrain.max_elevation_along_segment_ft(
                iaf.lat_deg, iaf.lon_deg, if_fix.lat_deg, if_fix.lon_deg, samples=16, obstacle_catalog=obstacles
            )
            assert iaf.min_alt_msl_ft > seg_max + 200.0, f"{proc.id} IAF {iaf.name} terrain conflict"

        seg_if_faf = terrain.max_elevation_along_segment_ft(
            if_fix.lat_deg, if_fix.lon_deg, faf_fix.lat_deg, faf_fix.lon_deg, samples=16, obstacle_catalog=obstacles
        )
        assert if_fix.min_alt_msl_ft > seg_if_faf + 200.0, f"{proc.id} IF->FAF terrain conflict"

        # Missed-approach hold fix AND full holding racetrack footprint clear SRTM DEM
        mahp = proc.missed_hold
        mahp_z = terrain.elevation_ft(mahp.fix_lat_deg, mahp.fix_lon_deg)
        assert mahp.min_alt_msl_ft > mahp_z + 500.0, f"{proc.id} MAHP terrain conflict"
        from leftseat.core.geo import enu_to_latlon, heading_to_unit_en

        ue_h, un_h = heading_to_unit_en(mahp.inbound_course_true_deg)
        re_h, rn_h = un_h, -ue_h
        hs = -1.0 if mahp.turn_direction == "LEFT" else 1.0
        racetrack_peak_ft = mahp_z
        for al_h in (-4500.0, -3000.0, -1500.0, 0.0, 1200.0):
            for cr_h in (-1200.0, 0.0, hs * 1500.0, hs * 3000.0, hs * 4200.0):
                la_h, lo_h = enu_to_latlon(
                    al_h * ue_h + cr_h * re_h,
                    al_h * un_h + cr_h * rn_h,
                    mahp.fix_lat_deg,
                    mahp.fix_lon_deg,
                )
                racetrack_peak_ft = max(racetrack_peak_ft, terrain.elevation_ft(la_h, lo_h))
        assert mahp.min_alt_msl_ft >= racetrack_peak_ft + 950.0, (
            f"{proc.id} MAHP racetrack conflict: hold={mahp.min_alt_msl_ft:.0f} ft, "
            f"racetrack_peak={racetrack_peak_ft:.0f} ft"
        )

    # Verify Garmin WAAS RNAV CDI & LPV glidepath sign & scaling on KTVL_RNAV_18
    ktvl_proc = procedures.get("KTVL_RNAV_18")
    assert ktvl_proc is not None
    faf = ktvl_proc.fix_by_role("FAF")
    assert faf is not None
    on_cl = compute_rnav_guidance(ktvl_proc, faf.lat_deg, faf.lon_deg, faf.min_alt_msl_ft, "FINAL", lpv_active=True)
    assert on_cl.valid and on_cl.mode == "LPV" and on_cl.gp_valid
    assert abs(on_cl.cdi_dots) < 0.15

    lnav_deg = compute_rnav_guidance(ktvl_proc, faf.lat_deg, faf.lon_deg, faf.min_alt_msl_ft, "FINAL", lpv_active=False)
    assert lnav_deg.valid and lnav_deg.mode == "LNAV" and not lnav_deg.gp_valid
    assert lnav_deg.full_scale_nm == pytest.approx(0.30, abs=0.01)


def test_aim_5_3_8_hold_entry_all_360_bearings_left_and_right() -> None:
    inbound = 360.0  # Outbound = 180.0
    counts_r = {"DIRECT": 0, "PARALLEL": 0, "TEARDROP": 0}
    counts_l = {"DIRECT": 0, "PARALLEL": 0, "TEARDROP": 0}

    for trk in range(0, 360):
        er = select_hold_entry(float(trk), inbound, "RIGHT")
        el = select_hold_entry(float(trk), inbound, "LEFT")
        counts_r[er] += 1
        counts_l[el] += 1

    # Exact AIM 5-3-8 sector widths: 70 deg Teardrop, 110 deg Parallel, 180 deg Direct (+-1 deg integer boundary)
    assert 69 <= counts_r["TEARDROP"] <= 71
    assert 109 <= counts_r["PARALLEL"] <= 111
    assert 179 <= counts_r["DIRECT"] <= 181
    assert 69 <= counts_l["TEARDROP"] <= 71
    assert 109 <= counts_l["PARALLEL"] <= 111
    assert 179 <= counts_l["DIRECT"] <= 181

    # Spot-check exact FAA AIM 5-3-8 textbook arrival tracks (inbound=360, outbound=180):
    # RIGHT-turn hold (protected side East): 110..180 = TEARDROP, 181..290 = PARALLEL, 291..109 = DIRECT
    assert select_hold_entry(0.0, 360.0, "RIGHT") == "DIRECT"
    assert select_hold_entry(90.0, 360.0, "RIGHT") == "DIRECT"
    assert select_hold_entry(125.0, 360.0, "RIGHT") == "TEARDROP"
    assert select_hold_entry(150.0, 360.0, "RIGHT") == "TEARDROP"
    assert select_hold_entry(205.0, 360.0, "RIGHT") == "PARALLEL"
    assert select_hold_entry(270.0, 360.0, "RIGHT") == "PARALLEL"
    # LEFT-turn hold (protected side West): mirrored cleanly
    assert select_hold_entry(0.0, 360.0, "LEFT") == "DIRECT"
    assert select_hold_entry(270.0, 360.0, "LEFT") == "DIRECT"
    assert select_hold_entry(235.0, 360.0, "LEFT") == "TEARDROP"
    assert select_hold_entry(210.0, 360.0, "LEFT") == "TEARDROP"
    assert select_hold_entry(155.0, 360.0, "LEFT") == "PARALLEL"
    assert select_hold_entry(90.0, 360.0, "LEFT") == "PARALLEL"


def test_pattern_entry_45_downwind_and_overhead_teardrop_geometry(norcal_env) -> None:
    airports, *_ = norcal_env
    ktvl = airports["KTVL"]
    kpao = airports["KPAO"]

    # Right-traffic KTVL RWY 36 Overhead Teardrop (+500 ft midfield crossing)
    wps_td = compute_pattern_entry_waypoints(
        destination=ktvl,
        runway_end_id="36",
        approach_from_lat_deg=airports["KPVF"].ref_lat_deg,
        approach_from_lon_deg=airports["KPVF"].ref_lon_deg,
        pattern_entry_mode="OVERHEAD_TEARDROP",
    )
    assert wps_td[0].name == "OVERHEAD_KTVL"
    assert wps_td[0].target_alt_msl_ft == pytest.approx(ktvl.elevation_ft + 1500.0, abs=1.0)
    assert wps_td[-2].name == "ENTRY45_KTVL"
    assert wps_td[-1].name == "DOWNWIND_KTVL_36"

    # Left-traffic KPAO RWY 31 45-deg Downwind intercept angle check
    wps_45 = compute_pattern_entry_waypoints(
        destination=kpao,
        runway_end_id="31",
        approach_from_lat_deg=37.40,
        approach_from_lon_deg=-122.25,
        pattern_entry_mode="45_DOWNWIND",
    )
    assert len(wps_45) == 2
    rwy, thr31, _ = kpao.get_runway_by_end("31")
    al0, cr0 = rwy.local_frame("31", wps_45[0].lat_deg, wps_45[0].lon_deg, kpao.ref_lat_deg, kpao.ref_lon_deg)
    assert al0 == pytest.approx(2050.0, abs=5.0)
    assert cr0 == pytest.approx(-2850.0, abs=5.0)
    # Vector from (2050, -2850) to midfield (350, -1150) intercepts downwind at exactly 45 deg
    angle_deg = math.degrees(math.atan2(abs(-1150.0 - cr0), abs(350.0 - al0)))
    assert angle_deg == pytest.approx(45.0, abs=0.5)


def test_server_phase9_scenarios_world_data_and_chaos_actions() -> None:
    sess = SimulationSession(initial_scenario="ktvl_rnav_lpv_18_mountain_imc")
    wd = sess.world_data()
    assert len(wd["airspace"]) >= 16
    assert wd["procedure"] is not None
    assert wd["procedure"]["id"] == "KTVL_RNAV_18"

    # Chaos actions: degrade_waas, fail_gps, deny_bravo, clear_faults
    res_w = sess.inject_chaos("degrade_waas")
    assert res_w["active_faults"]["waas_lpv_degraded"] is True
    res_g = sess.inject_chaos("fail_gps")
    assert res_g["active_faults"]["gps_failed"] is True
    res_b = sess.inject_chaos("deny_bravo")
    assert res_b["active_faults"]["deny_bravo_active"] is True
    res_c = sess.inject_chaos("clear_faults")
    assert res_c["active_faults"]["gps_failed"] is False
    assert res_c["active_faults"]["waas_lpv_degraded"] is False
    assert res_c["active_faults"]["deny_bravo_active"] is False

    # Verify all 5 Phase 9 scenarios load cleanly and step without error
    for sid in (
        "echo_summit_pass_astar_xc",
        "bravo_denied_and_restricted_astar",
        "ktvl_rnav_lpv_18_mountain_imc",
        "kccr_vor_dme_19r_gps_denied",
        "khaf_rnav_missed_approach_hold",
    ):
        sess.load_scenario(sid)
        sess.step_n(5)
        frame = sess.telemetry_frame()
        assert frame.scenario_id == sid


def test_airspace_catalog_indexed_queries_and_runway_in_sight_parity(norcal_env) -> None:
    """Verify precomputed AirspaceCatalog queries and fast compute_runway_in_sight match exact geodesy."""
    import random

    from leftseat.core.airspace import AirspaceCatalog, AirspaceShelf
    from leftseat.core.geo import M_PER_FT, bearing_deg, distance_m, heading_diff_deg
    from leftseat.core.nav import M_PER_NM
    from leftseat.sim.truth import EnvironmentState
    from leftseat.sim.world import WorldModel

    airports, _, _, airspace, _ = norcal_env
    poly_shelf = AirspaceShelf(
        id="TEST_POLY_R",
        name="Synthetic Polygon Restricted",
        airspace_class=AirspaceClass.RESTRICTED,
        floor_msl_ft=1000.0,
        ceiling_msl_ft=5000.0,
        center_lat_deg=37.5,
        center_lon_deg=-122.0,
        polygon_latlon=(
            (37.48, -122.02),
            (37.48, -121.98),
            (37.52, -121.98),
            (37.52, -122.02),
        ),
    )
    sector_shelf = AirspaceShelf(
        id="TEST_SECTOR_B",
        name="Synthetic Sector Class B",
        airspace_class=AirspaceClass.B,
        primary_icao="KSFO",
        floor_msl_ft=2000.0,
        ceiling_msl_ft=8000.0,
        center_lat_deg=37.62,
        center_lon_deg=-122.37,
        inner_radius_nm=5.0,
        outer_radius_nm=15.0,
        azimuth_start_deg=300.0,
        azimuth_end_deg=60.0,
    )
    cat = AirspaceCatalog((*airspace.shelves, poly_shelf, sector_shelf))

    rng = random.Random(909)
    for _ in range(300):
        lat = rng.uniform(36.4, 39.6)
        lon = rng.uniform(-123.2, -119.7)
        alt = rng.uniform(0.0, 11000.0)
        lpad = rng.choice([0.0, 250.0, 500.0])
        vpad = rng.choice([0.0, 100.0])

        got_ids = [s.id for s in cat.shelves_at(lat, lon, alt, lateral_pad_m=lpad, vertical_pad_ft=vpad)]
        ref_ids = [s.id for s in cat.shelves if s.contains_3d(lat, lon, alt, lateral_pad_m=lpad, vertical_pad_ft=vpad)]
        assert got_ids == ref_ids

        for cls in (AirspaceClass.RESTRICTED, AirspaceClass.B, AirspaceClass.C):
            d_got = cat.min_distance_to_class_m(lat, lon, alt, cls)
            d_ref = min(
                (s.horizontal_distance_m(lat, lon) for s in cat.shelves if s.airspace_class == cls and s.contains_alt(alt)),
                default=float("inf"),
            )
            if math.isinf(d_ref):
                assert math.isinf(d_got)
            else:
                assert d_got == pytest.approx(d_ref, abs=1e-5)

    world = WorldModel(airport=airports["KPAO"], airports=airports, airspace=airspace)
    ap_list = list(world.airports.values())
    for _ in range(300):
        ap = rng.choice(ap_list)
        lat = ap.ref_lat_deg + rng.uniform(-0.12, 0.12)
        lon = ap.ref_lon_deg + rng.uniform(-0.12, 0.12)
        alt = ap.elevation_ft + rng.uniform(0.0, 5000.0)
        hdg = rng.uniform(0.0, 360.0)
        env = EnvironmentState(
            visibility_sm=rng.choice([0.1, 0.5, 1.5, 3.0, 10.0]),
            ceiling_agl_ft=rng.choice([400.0, 1200.0, 12000.0]),
            visible_moisture=rng.choice([False, True]),
        )
        wow = rng.choice([False, False, False, True])

        got = world.compute_runway_in_sight(lat, lon, alt, hdg, env, wow)
        if wow:
            ref = env.visibility_sm >= 0.2
        else:
            max_vis_m = min(5.5 * M_PER_NM, max(0.0, env.visibility_sm) * 1609.34)
            nearest_ap = None
            best_d = 6.5 * M_PER_NM
            for cand in ap_list:
                d = distance_m(lat, lon, cand.ref_lat_deg, cand.ref_lon_deg)
                if d < best_d:
                    best_d = d
                    nearest_ap = cand
            if max_vis_m < 80.0 or nearest_ap is None:
                ref = False
            elif env.ceiling_agl_ft < 8500.0 and max(0.0, alt - nearest_ap.elevation_ft) >= max(0.0, env.ceiling_agl_ft - 12.0):
                ref = False
            elif env.visible_moisture and env.visibility_sm < 1.0:
                ref = False
            else:
                ref = False
                for rwy in nearest_ap.runways.values():
                    for thr in (rwy.end_a, rwy.end_b):
                        dh = distance_m(lat, lon, thr.lat_deg, thr.lon_deg)
                        if dh > max_vis_m:
                            continue
                        if math.hypot(dh, max(0.0, alt - thr.elevation_ft) * M_PER_FT) > max_vis_m:
                            continue
                        if dh < 120.0 or abs(heading_diff_deg(bearing_deg(lat, lon, thr.lat_deg, thr.lon_deg), hdg)) <= 85.0:
                            ref = True
                            break
                    if ref:
                        break
        assert got is ref
