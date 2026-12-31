"""Phase 11 Unit Suite: 8-Sector TRACON/MVA, Multi-Path Taxiway Graphs, 3D CPA FAR 91.113 & Examiner Audits."""

from __future__ import annotations

import math

from leftseat.core.airport import build_kpao_airport, load_norcal_airports
from leftseat.core.bus import AdsbTarget, CockpitActuatorBus
from leftseat.core.geo import distance_m, enu_to_latlon, heading_diff_deg, heading_to_unit_en
from leftseat.core.nav import M_PER_NM
from leftseat.core.terrain import load_norcal_terrain
from leftseat.core.tracon import build_norcal_tracon_catalog
from leftseat.pilot.control.taxi import StanleyTaxiController
from leftseat.pilot.control.traffic_avoidance import (
    Far91113TrafficSupervisor,
    GroundTrafficYieldAdvisor,
    compute_traffic_cpa,
)
from leftseat.pilot.estimator import StateEstimator
from leftseat.server.session import SimulationSession
from leftseat.sim.atc_traffic import AtcEngine, TrafficAircraft, TrafficManager
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.truth import SimTruthState
from leftseat.sim.world import WorldModel


def test_tracon_catalog_8_sectors_cover_all_25_airports_and_dem_grid() -> None:
    cat = build_norcal_tracon_catalog()
    assert len(cat.sectors) == 8

    airports = load_norcal_airports()
    assert len(airports) == 25
    for icao, ap in airports.items():
        sec_geo = cat.sector_at(ap.ref_lat_deg, ap.ref_lon_deg)
        sec_ap = cat.sector_for_airport(icao)
        assert sec_geo.id == sec_ap.id, f"{icao}: geo={sec_geo.id}, catalog={sec_ap.id}"
        assert ap.frequencies.approach_mhz is not None
        assert sec_geo.matches_frequency(ap.frequencies.approach_mhz)
        matched = cat.sector_for_frequency(ap.frequencies.approach_mhz, ap.ref_lat_deg, ap.ref_lon_deg)
        assert matched is not None and matched.id == sec_geo.id

    # Dense sweep across full 36.2N-39.8N, 123.3W-119.5W SRTM theater: every point covered cleanly
    for lat_i in range(363, 398, 4):
        for lon_i in range(-1232, -1195, 4):
            sec = cat.sector_at(lat_i / 10.0, lon_i / 10.0)
            assert sec.id in {s.id for s in cat.sectors}


def test_tracon_boundary_hysteresis_and_terps_mva_clearance() -> None:
    cat = build_norcal_tracon_catalog()
    terrain = load_norcal_terrain()

    # Cross NCT_EAST_BAY -> NCT_SOUTH_BAY boundary at lat=37.54, lon=-121.90
    sec_north = cat.sector_at(37.60, -121.90)
    assert sec_north.id == "NCT_EAST_BAY"

    # Just 0.5 nm south of border (~37.531): hysteresis (1.5 nm) holds NCT_EAST_BAY
    sec_near = cat.sector_at_with_hysteresis(37.531, -121.90, "NCT_EAST_BAY", hysteresis_nm=1.5)
    assert sec_near.id == "NCT_EAST_BAY"

    # 2.5 nm south of border (~37.498): hands off cleanly to NCT_SOUTH_BAY
    sec_past = cat.sector_at_with_hysteresis(37.498, -121.90, "NCT_EAST_BAY", hysteresis_nm=1.5)
    assert sec_past.id == "NCT_SOUTH_BAY"

    # Flat sector MVA (>= base_mva_ft & >= terrain + 1,000 ft, rounded up to 100 ft)
    s_sb = cat.get("NCT_SOUTH_BAY")
    assert s_sb is not None
    mva_sjc = cat.minimum_vectoring_altitude_ft(s_sb, 37.3626, -121.9290, terrain)
    assert mva_sjc >= 2200.0
    assert mva_sjc % 100.0 == 0.0

    # Mountainous Sierra sector MVA (>= 8,500 ft & >= local terrain + 2,000 ft)
    s_zoa = cat.get("ZOA_SIERRA_RENO")
    assert s_zoa is not None and s_zoa.is_mountainous
    crest_lat, crest_lon = 39.3201, -120.1396
    mva_sierra = cat.minimum_vectoring_altitude_ft(s_zoa, crest_lat, crest_lon, terrain)
    local_terr = terrain.elevation_ft(crest_lat, crest_lon)
    assert mva_sierra >= max(8500.0, local_terr + 2000.0)
    assert mva_sierra % 100.0 == 0.0


def test_all_25_airports_have_park2_delta_40m_offset_and_explicit_a_star_routing() -> None:
    airports = load_norcal_airports()
    for code, ap in airports.items():
        assert "PARK_1" in ap.nodes and "PARK_2" in ap.nodes, f"{code} missing PARK_1/PARK_2"
        assert "A_2" in ap.nodes and "D_2" in ap.nodes, f"{code} missing Alpha/Delta nodes"
        sep_m = distance_m(
            ap.nodes["A_2"].lat_deg,
            ap.nodes["A_2"].lon_deg,
            ap.nodes["D_2"].lat_deg,
            ap.nodes["D_2"].lon_deg,
        )
        assert 38.0 <= sep_m <= 42.0, f"{code} Alpha-Delta lateral sep {sep_m:.1f}m != 40m"

        rwy = next(iter(ap.runways.values()))
        end_a = rwy.end_a.id

        # Unconstrained default matches Phases 1-10 Alpha routing
        r_def = ap.route_a_star("PARK_1", f"RUNUP_{end_a}")
        seq_def = ap.extract_taxiway_sequence(r_def)
        assert seq_def[0] == "A", f"{code} default route unexpectedly left Alpha: {seq_def}"

        # Explicit preferred Delta clearance
        r_delta = ap.route_a_star("PARK_1", f"RUNUP_{end_a}", preferred_taxiways=("D", "A1"))
        seq_delta = ap.extract_taxiway_sequence(r_delta)
        assert "D" in seq_delta and "A" not in seq_delta, f"{code} Delta route failed: {seq_delta}"

        # Blocked Alpha dynamic reroute
        r_blk = ap.route_a_star("A_RAMP_S", f"RUNUP_{end_a}", blocked_taxiways=frozenset({"A"}))
        seq_blk = ap.extract_taxiway_sequence(r_blk)
        assert "D" in seq_blk and "A" not in seq_blk, f"{code} blocked Alpha reroute failed: {seq_blk}"

        # Nearest node lookup excludes runway by default
        nn = ap.nearest_node_id(ap.nodes["D_2"].lat_deg, ap.nodes["D_2"].lon_deg, exclude_runway=True)
        assert nn == "D_2"


def test_mode_c_squawk_octal_clamping_on_actuator_bus() -> None:
    act = CockpitActuatorBus.cold_and_dark()
    assert act.squawk_code == 1200
    act.squawk_code = 4215
    act.clamp_inplace()
    assert act.squawk_code == 4215
    # Non-octal digits 8/9 clamp to 7
    act.squawk_code = 4895
    act.clamp_inplace()
    assert act.squawk_code == 4775
    # Out-of-range resets to 1200 VFR
    act.squawk_code = 9999
    act.clamp_inplace()
    assert act.squawk_code == 1200


def test_far91113_3d_cpa_geometries_and_hysteresis_recovery() -> None:
    own_lat, own_lon, own_alt = 37.65, -121.50, 3500.0
    own_gs, own_trk = 95.0, 90.0  # Eastbound

    # 1. Head-On (FAR 91.113(e)): intruder 2.5 nm ahead westbound
    ho_lat, ho_lon = enu_to_latlon(2.5 * M_PER_NM, 0.0, own_lat, own_lon)
    tgt_ho = AdsbTarget("A1", "N_HO", ho_lat, ho_lon, own_alt, 95.0, 270.0, 0.0, False)
    cpa_ho = compute_traffic_cpa(own_lat, own_lon, own_alt, own_gs, own_trk, 0.0, tgt_ho)
    assert cpa_ho.geometry == "HEAD_ON"
    assert cpa_ho.d_h_cpa_nm < 0.05
    assert cpa_ho.threat_level == "RA"

    # 2. Crossing from Right (FAR 91.113(d)): intruder 2.0 nm SE heading North
    cr_lat, cr_lon = enu_to_latlon(2.0 * M_PER_NM, -2.0 * M_PER_NM, own_lat, own_lon)
    tgt_cr = AdsbTarget("A2", "N_CR", cr_lat, cr_lon, own_alt, 95.0, 0.0, 0.0, False)
    cpa_cr = compute_traffic_cpa(own_lat, own_lon, own_alt, own_gs, own_trk, 0.0, tgt_cr)
    assert cpa_cr.geometry == "CROSSING_FROM_RIGHT"
    assert cpa_cr.d_h_cpa_nm < 0.08
    assert cpa_cr.threat_level in ("TA", "RA")

    # 3. Overtaking (FAR 91.113(f)): slower 65 kt aircraft 0.7 nm directly ahead eastbound
    ov_lat, ov_lon = enu_to_latlon(0.7 * M_PER_NM, 0.0, own_lat, own_lon)
    tgt_ov = AdsbTarget("A3", "N_OV", ov_lat, ov_lon, own_alt, 65.0, 90.0, 0.0, False)
    cpa_ov = compute_traffic_cpa(own_lat, own_lon, own_alt, own_gs, own_trk, 0.0, tgt_ov)
    assert cpa_ov.geometry == "OVERTAKING"

    # 4. Left-crossing stand-on (far, t_cpa > 32 s) vs close-in NORDO blunderer RA (t_cpa <= 32 s)
    cl_far_lat, cl_far_lon = enu_to_latlon(2.5 * M_PER_NM, 2.5 * M_PER_NM, own_lat, own_lon)
    tgt_cl_far = AdsbTarget("A4", "N_CL_FAR", cl_far_lat, cl_far_lon, own_alt, 95.0, 180.0, 0.0, False)
    cl_near_lat, cl_near_lon = enu_to_latlon(0.7 * M_PER_NM, 0.7 * M_PER_NM, own_lat, own_lon)
    tgt_cl_near = AdsbTarget("A5", "N_BLUNDER", cl_near_lat, cl_near_lon, own_alt, 95.0, 180.0, 0.0, False)

    kpao = build_kpao_airport()
    est = StateEstimator(kpao).state
    est.weight_on_wheels = False
    est.wheel_agl_ft = 2500.0
    est.lat_deg = own_lat
    est.lon_deg = own_lon
    est.alt_msl_ft = own_alt
    est.groundspeed_kt = own_gs
    est.track_true_deg = own_trk
    est.heading_true_deg = own_trk
    est.vsi_fpm = 0.0
    est.sim_time_s = 10.0

    # Far left-crosser: ownship is stand-on (does not evade prematurely)
    sup = Far91113TrafficSupervisor()
    cmd_far = sup.step(est, (tgt_cl_far,), nominal_track_deg=90.0)
    assert cmd_far.active is False

    # Close-in NORDO blunderer from left: triggers BLUNDER_RA right turn + climb
    cmd_blunder = sup.step(est, (tgt_cl_near,), nominal_track_deg=90.0)
    assert cmd_blunder.active is True
    assert cmd_blunder.geometry == "BLUNDER_RA"
    assert cmd_blunder.avoid_heading_true_deg is not None
    assert heading_diff_deg(cmd_blunder.avoid_heading_true_deg, 90.0) > 25.0
    assert cmd_blunder.avoid_alt_offset_ft >= 200.0

    # Head-on triggers right turn + holds for 3.0 s post-CPA divergence hysteresis
    sup.reset()
    cmd_ho = sup.step(est, (tgt_ho,), nominal_track_deg=90.0)
    assert cmd_ho.active is True
    assert cmd_ho.geometry == "HEAD_ON"
    assert heading_diff_deg(cmd_ho.avoid_heading_true_deg or 90.0, 90.0) > 30.0

    # Move target 1.0 nm behind diverging -> stays latched for < 3 s, clears at >= 3 s
    beh_lat, beh_lon = enu_to_latlon(-1.0 * M_PER_NM, 0.0, own_lat, own_lon)
    tgt_clear = AdsbTarget("A1", "N_HO", beh_lat, beh_lon, own_alt, 95.0, 270.0, 0.0, False)
    est.sim_time_s = 11.0
    assert sup.step(est, (tgt_clear,), nominal_track_deg=90.0).active is True
    est.sim_time_s = 12.5
    assert sup.step(est, (tgt_clear,), nominal_track_deg=90.0).active is True
    est.sim_time_s = 14.2
    assert sup.step(est, (tgt_clear,), nominal_track_deg=90.0).active is False

    # 5. Regression: active closing head-on threat at range 2.6..1.6 nm must NEVER chatter off/on
    sup.reset()
    transitions = []
    prev_active = False
    for step_i in range(40):
        t = step_i * 0.5
        est.sim_time_s = t
        d_nm = 2.6 - 0.05 * t
        c_lat, c_lon = enu_to_latlon(d_nm * M_PER_NM, 0.0, own_lat, own_lon)
        tgt_c = AdsbTarget("A1", "N_HO", c_lat, c_lon, own_alt, 95.0, 270.0, 0.0, False)
        c_cmd = sup.step(est, (tgt_c,), nominal_track_deg=90.0)
        if c_cmd.active != prev_active:
            transitions.append((t, c_cmd.active))
            prev_active = c_cmd.active
    assert transitions == [(0.0, True)], f"Unexpected avoidance chatter: {transitions}"

    # 6. Regression: dual simultaneous intruders pick imminent RA over earlier-indexed overtaking target
    sup.reset()
    est.sim_time_s = 10.0
    ov2_lat, ov2_lon = enu_to_latlon(0.45 * M_PER_NM, 0.0, own_lat, own_lon)
    tgt_slow = AdsbTarget("A_OV", "N_SLOW", ov2_lat, ov2_lon, own_alt, 65.0, 90.0, 0.0, False)
    ho2_lat, ho2_lon = enu_to_latlon(0.8 * M_PER_NM, 0.0, own_lat, own_lon)
    tgt_imminent = AdsbTarget("A_HO", "N_IMMINENT", ho2_lat, ho2_lon, own_alt, 105.0, 270.0, 0.0, False)
    cmd_dual = sup.step(est, (tgt_slow, tgt_imminent), nominal_track_deg=90.0)
    assert cmd_dual.active is True
    assert cmd_dual.threat_callsign == "N_IMMINENT"
    assert cmd_dual.geometry == "HEAD_ON"


def test_ground_traffic_yield_advisor_queue_crossing_headon_and_stanley_stop() -> None:
    kpao = build_kpao_airport()
    route = kpao.route_a_star("PARK_1", "RUNUP_31")
    advisor = GroundTrafficYieldAdvisor()
    est = StateEstimator(kpao).state
    est.weight_on_wheels = True
    est.groundspeed_kt = 5.0

    # Place ownship at A_RAMP_S heading toward A_2 along Alpha
    n_start = kpao.nodes["A_RAMP_S"]
    n_next = kpao.nodes["A_2"]
    seg_idx = next(i for i, n in enumerate(route) if n.id == "A_RAMP_S")
    est.lat_deg = n_start.lat_deg
    est.lon_deg = n_start.lon_deg
    est.east_m, est.north_m = kpao.node_enu("A_RAMP_S")
    e1, n1 = kpao.node_enu("A_RAMP_S")
    e2, n2 = kpao.node_enu("A_2")
    seg_hdg = math.degrees(math.atan2(e2 - e1, n2 - n1)) % 360.0
    est.heading_true_deg = seg_hdg
    ue, un = heading_to_unit_en(seg_hdg)

    # 1. Lead traffic 20 m ahead same direction -> QUEUE_FOLLOW full stop (0.0 kt)
    q_lat, q_lon = enu_to_latlon(20.0 * ue, 20.0 * un, n_start.lat_deg, n_start.lon_deg)
    tgt_q = AdsbTarget("G1", "N_LEAD", q_lat, q_lon, kpao.elevation_ft + 4.0, 2.0, seg_hdg, 0.0, True)
    adv_q = advisor.step(kpao, est, route, seg_idx, (tgt_q,))
    assert adv_q.yield_active is True
    assert adv_q.reason == "QUEUE_FOLLOW"
    assert adv_q.speed_cap_kt == 0.0

    # Hysteresis: still holds at 26 m (< 29 m resume threshold), resumes at 35 m
    q26_lat, q26_lon = enu_to_latlon(26.0 * ue, 26.0 * un, n_start.lat_deg, n_start.lon_deg)
    tgt_q26 = AdsbTarget("G1", "N_LEAD", q26_lat, q26_lon, kpao.elevation_ft + 4.0, 3.0, seg_hdg, 0.0, True)
    assert advisor.step(kpao, est, route, seg_idx, (tgt_q26,)).speed_cap_kt == 0.0
    q35_lat, q35_lon = enu_to_latlon(35.0 * ue, 35.0 * un, n_start.lat_deg, n_start.lon_deg)
    tgt_q35 = AdsbTarget("G1", "N_LEAD", q35_lat, q35_lon, kpao.elevation_ft + 4.0, 5.0, seg_hdg, 0.0, True)
    adv_q35 = advisor.step(kpao, est, route, seg_idx, (tgt_q35,))
    assert adv_q35.speed_cap_kt is not None and adv_q35.speed_cap_kt > 1.5

    # 2. Head-on opposing blocker 40 m ahead on Alpha -> detects HEAD_ON_BLOCKER & edge "A"
    advisor.reset()
    ho_lat, ho_lon = enu_to_latlon(40.0 * ue, 40.0 * un, n_start.lat_deg, n_start.lon_deg)
    tgt_ho = AdsbTarget("G2", "N_OPPOSE", ho_lat, ho_lon, kpao.elevation_ft + 4.0, 5.0, (seg_hdg + 180.0) % 360.0, 0.0, True)
    adv_ho = advisor.step(kpao, est, route, seg_idx, (tgt_ho,))
    assert adv_ho.yield_active is True
    assert adv_ho.reason == "HEAD_ON_BLOCKER"
    assert adv_ho.head_on_blocked_edge == "A"
    assert adv_ho.speed_cap_kt == 0.0

    # 3. StanleyTaxiController holding for traffic (speed_cap_kt=0.0) must NOT report arrived=True
    ctrl = StanleyTaxiController(kpao, route)
    act = CockpitActuatorBus.cold_and_dark()
    est.groundspeed_kt = 0.0
    est.sim_time_s = 5.0
    st = ctrl.step(est, act, 1.0 / 60.0, traffic_speed_cap_kt=0.0)
    assert st.arrived is False
    assert act.throttle == 0.0
    assert act.parking_brake is True


def test_examiner_phase11_nmac_ground_collision_taxi_deviation_and_missed_handoff() -> None:
    world = WorldModel.norcal("KSJC")
    ksjc = world.airports["KSJC"]
    traffic = TrafficManager()
    atc = AtcEngine(world=world, traffic=traffic, player_callsign="N172LS")
    ex = CheckrideExaminer(airport=ksjc, target_runway_id="30L", require_gate_to_gate=False, atc=atc)
    act = CockpitActuatorBus.cold_and_dark()
    act.avionics_master = True
    act.com_freq_mhz = 125.35

    # 1. Missed handoff (> 35 s without retuning to pending_handoff_freq_mhz)
    atc.pending_handoff_freq_mhz = 120.10
    atc.pending_handoff_issued_t = 10.0
    truth = SimTruthState(
        sim_time_s=50.0,
        lat_deg=ksjc.ref_lat_deg,
        lon_deg=ksjc.ref_lon_deg,
        alt_msl_ft=3500.0,
        alt_agl_ft=3438.0,
        weight_on_wheels=False,
        bus_voltage_v=28.0,
    )
    ex.update(truth, act, 0.1, pilot_phase="CruiseNavigation")
    assert "ATC_HANDOFF_MISSED" in {v.code for v in ex.snapshot().violations}

    # 2. Airborne NMAC (< 500 ft horiz & < 200 ft vert)
    traffic.add(
        TrafficAircraft.enroute(
            "E1", "N_NMAC", [(ksjc.ref_lat_deg, ksjc.ref_lon_deg, 3550.0)], speed_kt=90.0
        )
    )
    ex.update(truth, act, 0.1, pilot_phase="CruiseNavigation")
    assert "NEAR_MIDAIR_COLLISION" in {v.code for v in ex.snapshot().violations}

    # 3. Ground collision (< 15 m) & Taxi Route Deviation (> 4.5 s on uncleared Alpha when Delta assigned)
    traffic.clear()
    atc.pending_handoff_freq_mhz = None
    atc.active_taxi_clearances["KSJC"] = ("D", "A1")
    a2 = ksjc.nodes["A_2"]
    ex_gnd = CheckrideExaminer(airport=ksjc, target_runway_id="30L", require_gate_to_gate=False, atc=atc)
    t_gnd = SimTruthState(
        sim_time_s=10.0,
        lat_deg=a2.lat_deg,
        lon_deg=a2.lon_deg,
        alt_msl_ft=ksjc.elevation_ft + 4.0,
        alt_agl_ft=4.0,
        groundspeed_kt=5.0,
        weight_on_wheels=True,
        bus_voltage_v=28.0,
    )
    # Taxies 5.0 s on Alpha while cleared via Delta (no blocker on Delta)
    for k in range(50):
        t_gnd.sim_time_s = 10.0 + k * 0.1
        ex_gnd.update(t_gnd, act, 0.1, pilot_phase="TaxiToRunup")
    assert "TAXI_ROUTE_DEVIATION" in {v.code for v in ex_gnd.snapshot().violations}

    # Place ground aircraft 8 m away -> GROUND_TRAFFIC_COLLISION
    traffic.add(TrafficAircraft.on_ground_taxi("G9", "N_GND", ksjc, [a2, ksjc.nodes["A_1_N"]], speed_kt=0.0))
    t_gnd.sim_time_s = 20.0
    ex_gnd.update(t_gnd, act, 0.1, pilot_phase="TaxiToRunup")
    assert "GROUND_TRAFFIC_COLLISION" in {v.code for v in ex_gnd.snapshot().violations}

    # 4. Intermediate ground hold-short bust & Tower runway HOLD_SHORT bust -> HOLD_SHORT_BUST
    traffic.clear()
    atc_hs = AtcEngine(world=world, traffic=traffic, player_callsign="N172LS")
    atc_hs._active_ground_hold_short_node = "A_2"
    atc_hs._active_ground_hold_airport = "KSJC"
    ex_hs = CheckrideExaminer(airport=ksjc, target_runway_id="30L", require_gate_to_gate=False, atc=atc_hs)
    t_hs = SimTruthState(
        sim_time_s=15.0,
        lat_deg=a2.lat_deg,
        lon_deg=a2.lon_deg,
        alt_msl_ft=ksjc.elevation_ft + 4.0,
        alt_agl_ft=4.0,
        groundspeed_kt=5.0,
        weight_on_wheels=True,
        bus_voltage_v=28.0,
    )
    ex_hs.update(t_hs, act, 0.1, pilot_phase="TaxiToRunup")
    assert "HOLD_SHORT_BUST" in {v.code for v in ex_hs.snapshot().violations}

    atc_rw = AtcEngine(world=world, traffic=traffic, player_callsign="N172LS")
    atc_rw._holding_short_airport = "KSJC"
    atc_rw._holding_short_rwy = "30L"
    ex_rw = CheckrideExaminer(airport=ksjc, target_runway_id="30L", require_gate_to_gate=False, atc=atc_rw)
    _, thr30l, _ = ksjc.get_runway_by_end("30L")
    t_rw = SimTruthState(
        sim_time_s=20.0,
        lat_deg=thr30l.lat_deg,
        lon_deg=thr30l.lon_deg,
        alt_msl_ft=ksjc.elevation_ft + 4.0,
        alt_agl_ft=4.0,
        groundspeed_kt=5.0,
        weight_on_wheels=True,
        bus_voltage_v=28.0,
    )
    ex_rw.update(t_rw, act, 0.1, pilot_phase="LineUpAndTakeoff")
    assert "HOLD_SHORT_BUST" in {v.code for v in ex_rw.snapshot().violations}


def test_server_phase11_scenarios_world_data_and_chaos_triggers() -> None:
    sess = SimulationSession(initial_scenario="tracon_multi_sector_vectors_ils_ksjc")
    wd = sess.world_data()
    assert len(wd["tracon_sectors"]) == 8

    # Verify all 5 Phase 11 Live Console Scenarios load, step, and serialize cleanly
    for sid in (
        "tracon_multi_sector_vectors_ils_ksjc",
        "enroute_far91113_headon_and_crossing_xc",
        "explicit_taxi_clearance_and_ground_yield_ksjc",
        "untowered_ctaf_overtake_and_ground_khaf",
        "sierra_zoa_center_handoff_to_reno_krno",
    ):
        sess.load_scenario(sid)
        sess.step_n(5)
        fr = sess.telemetry_frame()
        assert fr.scenario_id == sid
        assert isinstance(fr.actuators.squawk_code, int)
        assert isinstance(fr.pilot.active_taxi_route, list)

    # Verify 3 new Phase 11 Chaos triggers & clear_faults
    sess.load_scenario("airborne_bay_cruise")
    r1 = sess.inject_chaos("enroute_traffic_conflict")
    assert r1["active_faults"]["enroute_traffic_conflict"] is True
    r2 = sess.inject_chaos("atc_radar_vector")
    assert r2["active_faults"]["atc_radar_vector_active"] is True
    r3 = sess.inject_chaos("ground_taxi_conflict")
    assert r3["active_faults"]["ground_taxi_conflict"] is True
    rc = sess.inject_chaos("clear_faults")
    assert rc["active_faults"]["enroute_traffic_conflict"] is False
    assert rc["active_faults"]["atc_radar_vector_active"] is False
    assert rc["active_faults"]["ground_taxi_conflict"] is False
