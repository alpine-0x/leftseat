"""Unit tests for Phase 4 Fault-Isolating Sensor Voters, 2 Hz Glide/EFATO Solver & Diversion."""

from __future__ import annotations

from leftseat.core.airport import build_kpao_airport, load_norcal_airports
from leftseat.core.bus import AvionicsSensorBus, CockpitActuatorBus, FisbMetar
from leftseat.core.geo import heading_diff_deg
from leftseat.core.terrain import load_norcal_terrain
from leftseat.pilot.control.ils import IlsApproachController
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.control.tecs import TECSController
from leftseat.pilot.estimator import (
    EstimatedState,
    StateEstimator,
    c172p_aero_model_ias_kt,
    c172p_trim_alpha_deg,
)
from leftseat.pilot.executive.blackboard import PilotBlackboard
from leftseat.pilot.executive.bt import Status
from leftseat.pilot.executive.emergencies import (
    AlternatorFailureSupervisor,
    EngineOutEmergencyNode,
    WeatherDiversionAndIlsNode,
)
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.pilot.planner import (
    GlideFootprintSolver,
    compute_effective_glide_ratio,
    compute_turn_altitude_loss_ft,
    is_metar_below_ils_minimums,
    is_metar_imc,
    select_weather_diversion_alternate,
    select_wind_diversion_alternate,
)
from leftseat.sim.electrical import ElectricalSystem
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.truth import EnvironmentState, FaultConfig
from leftseat.sim.world import WeatherCell, WindModel, WorldModel


def _airborne_sensors(
    t: float,
    ias_kt: float = 90.0,
    gps_gs_kt: float = 94.0,
    alt_ft: float = 3000.0,
    pitch_deg: float = 1.3,
    roll_deg: float = 0.0,
    dg_hdg_deg: float = 311.0,
    vac_inhg: float = 5.0,
    tc_dps: float = 0.0,
    rpm: float = 2065.0,
    oat_c: float = 10.0,
    lat: float = 37.4611,
    lon: float = -122.1150,
) -> AvionicsSensorBus:
    return AvionicsSensorBus(
        sim_time_s=t,
        ias_kt=ias_kt,
        altimeter_ft=alt_ft,
        vsi_fpm=0.0,
        attitude_pitch_deg=pitch_deg,
        attitude_roll_deg=roll_deg,
        dg_heading_deg=dg_hdg_deg,
        vacuum_inhg=vac_inhg,
        turn_rate_dps=tc_dps,
        slip_ball_norm=0.0,
        turn_coord_powered=True,
        mag_compass_deg=dg_hdg_deg,
        tach_rpm=rpm,
        oil_pressure_psi=65.0,
        engine_audible_firing=True,
        bus_voltage_v=28.0,
        ammeter_a=1.0,
        oat_c=oat_c,
        avionics_powered=True,
        gps_valid=True,
        gps_lat_deg=lat,
        gps_lon_deg=lon,
        gps_alt_msl_ft=alt_ft,
        gps_groundspeed_kt=gps_gs_kt,
        gps_track_deg=(dg_hdg_deg + 13.0) % 360.0,
        radar_alt_valid=False,
        weight_on_wheels=False,
    )


def test_c172p_trim_alpha_and_aero_model_ias_accuracy() -> None:
    # Calibrated JSBSim c172p steady trim alpha points
    assert abs(c172p_trim_alpha_deg(65.0, 0.0) - 5.51) < 0.2
    assert abs(c172p_trim_alpha_deg(90.0, 0.0) - 1.32) < 0.2
    assert abs(c172p_trim_alpha_deg(65.0, 30.0) - 2.06) < 0.2

    # Aero model IAS matches steady level cruise & clean glide within ~5 kt
    v_cruise = c172p_aero_model_ias_kt(
        rpm=2065.0, pitch_deg=1.35, roll_deg=0.0, flaps_deg=0.0, vs_mps=0.0, sigma=0.93, attitude_valid=True
    )
    assert 85.0 <= v_cruise <= 95.0

    v_glide = c172p_aero_model_ias_kt(
        rpm=0.0, pitch_deg=-0.4, roll_deg=0.0, flaps_deg=0.0, vs_mps=-3.66, sigma=0.90, attitude_valid=False
    )
    assert 60.0 <= v_glide <= 70.0


def test_pitot_voter_detects_blocked_pitot_and_recovers_after_thaw() -> None:
    ap = build_kpao_airport()
    est = StateEstimator(ap)
    dt = 1.0 / 60.0

    # 4 s healthy airborne cruise at 90 KIAS (3000 ft MSL -> TAS ~ 94 kt)
    for k in range(240):
        s = _airborne_sensors(k * dt, ias_kt=90.0, gps_gs_kt=94.0)
        st = est.update(s, dt)
    assert not st.pitot_blocked
    assert abs(st.ias_kt - 90.0) < 2.0

    # Pitot blocks & falsely spikes to 122 kt while true flight stays 90 kt
    for k in range(240, 360):
        s = _airborne_sensors(k * dt, ias_kt=122.0, gps_gs_kt=94.0)
        st = est.update(s, dt)
    assert st.pitot_blocked
    assert st.pitot_heat_recommended
    # Output IAS seamlessly follows synthetic IAS (~90 kt), NOT bogus 122 kt pitot!
    assert 84.0 <= st.ias_kt <= 96.0

    # Pitot thaws back to 90 kt for 4 s -> recovers cleanly
    for k in range(360, 620):
        s = _airborne_sensors(k * dt, ias_kt=90.0, gps_gs_kt=94.0)
        st = est.update(s, dt)
    assert not st.pitot_blocked
    assert abs(st.ias_kt - 90.0) < 1.5


def test_pitot_voter_immune_to_wind_shear_when_aero_model_agrees() -> None:
    ap = build_kpao_airport()
    est = StateEstimator(ap)
    dt = 1.0 / 60.0

    for k in range(240):
        s = _airborne_sensors(k * dt, ias_kt=90.0, gps_gs_kt=94.0)
        est.update(s, dt)

    # Sudden 16 kt headwind shear drops GPS groundspeed from 94 -> 78 kt,
    # while pitot IAS and aerodynamic model both still agree at 90 kt!
    for k in range(240, 360):
        s = _airborne_sensors(k * dt, ias_kt=90.0, gps_gs_kt=78.0, pitch_deg=1.35, rpm=2065.0)
        st = est.update(s, dt)
    assert not st.pitot_blocked


def test_vacuum_voter_detects_suction_loss_and_silent_ai_tumble() -> None:
    ap = build_kpao_airport()
    est = StateEstimator(ap)
    dt = 1.0 / 60.0

    for k in range(180):
        st = est.update(_airborne_sensors(k * dt, vac_inhg=5.0, roll_deg=0.0, tc_dps=0.0), dt)
    assert not st.vacuum_gyro_failed

    # 1. Suction loss (< 3.5 inHg) flags VACUUM_GYRO_FAILED within 0.5 s & ignores tumbled AI
    for k in range(180, 240):
        st = est.update(
            _airborne_sensors(k * dt, vac_inhg=1.2, roll_deg=48.0, pitch_deg=-28.0, tc_dps=0.0),
            dt,
        )
    assert st.vacuum_gyro_failed
    assert st.partial_panel_active
    assert abs(st.roll_deg) < 5.0
    assert -5.0 <= st.pitch_deg <= 8.0

    # 2. Independent silent AI tumble (normal suction, AI shows +45 deg bank while TC = 0 deg/s!)
    est2 = StateEstimator(ap)
    for k in range(120):
        est2.update(_airborne_sensors(k * dt, vac_inhg=5.0, roll_deg=0.0, tc_dps=0.0), dt)
    for k in range(120, 220):
        st2 = est2.update(_airborne_sensors(k * dt, vac_inhg=5.0, roll_deg=45.0, tc_dps=0.0), dt)
    assert st2.vacuum_gyro_failed
    assert st2.partial_panel_active


def test_efato_350ft_rejects_impossible_turn_and_selects_forward_field() -> None:
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    kpao = airports["KPAO"]
    rwy, thr, _ = kpao.get_runway_by_end("31")

    # Position 1,100 m past RWY 31 threshold at 350 ft AGL climbing on runway heading 324 deg
    e, n = rwy.enu_from_local("31", 1100.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat, lon = kpao.enu_to_latlon(e, n)

    solver = GlideFootprintSolver(airports=airports, terrain=terrain)
    sol = solver.maybe_update(
        sim_time_s=10.0,
        lat_deg=lat,
        lon_deg=lon,
        alt_msl_ft=kpao.elevation_ft + 350.0,
        heading_true_deg=thr.heading_true_deg,
        force=True,
    )
    assert not sol.turnback_viable
    assert sol.turnback_margin_ft < 0.0
    assert sol.best_candidate.site_id == "EF_PAO_BAYLANDS_A"
    assert sol.best_candidate.reachable
    assert not sol.best_candidate.is_turnback
    assert len(sol.footprint_ring_latlon) == 24

    # 2 Hz caching behavior: calling 0.2 s later returns cached solution; 0.55 s later re-solves
    sol_cached = solver.maybe_update(
        sim_time_s=10.2, lat_deg=lat, lon_deg=lon, alt_msl_ft=354.0, heading_true_deg=324.0
    )
    assert sol_cached is sol
    sol_fresh = solver.maybe_update(
        sim_time_s=10.55, lat_deg=lat, lon_deg=lon, alt_msl_ft=354.0, heading_true_deg=324.0
    )
    assert sol_fresh is not sol


def test_high_altitude_turnback_and_wind_adjusted_glide_physics() -> None:
    # Wind-adjusted effective L/D: tailwind > calm > headwind, clean > flaps 30
    ld_calm = compute_effective_glide_ratio(360.0, 0.0, 0.0, flaps_deg=0.0)
    ld_tail = compute_effective_glide_ratio(360.0, 0.0, 8.0, flaps_deg=0.0)
    ld_head = compute_effective_glide_ratio(360.0, 0.0, -8.0, flaps_deg=0.0)
    ld_f30 = compute_effective_glide_ratio(360.0, 0.0, 0.0, flaps_deg=30.0)
    assert ld_tail > ld_calm > ld_head
    assert ld_calm > ld_f30

    # 180 deg turnback loses > 400 ft (explaining the 350 ft AGL "impossible turn"!)
    loss_180 = compute_turn_altitude_loss_ft(180.0, alt_msl_ft=400.0)
    loss_20 = compute_turn_altitude_loss_ft(20.0, alt_msl_ft=400.0)
    assert loss_180 > 400.0
    assert loss_20 < 120.0

    # At 1,800 ft AGL near KPAO, paved KPAO runway IS comfortably reachable!
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    kpao = airports["KPAO"]
    rwy, thr, _ = kpao.get_runway_by_end("31")
    e, n = rwy.enu_from_local("31", 1200.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat, lon = kpao.enu_to_latlon(e, n)
    sol = GlideFootprintSolver(airports=airports, terrain=terrain).solve(
        sim_time_s=0.0,
        lat_deg=lat,
        lon_deg=lon,
        alt_msl_ft=1804.0,
        heading_true_deg=thr.heading_true_deg,
    )
    assert sol.turnback_viable
    assert sol.best_candidate.site_type == "RUNWAY"


def test_imc_metar_check_and_khaf_coastal_fog_diversion_to_ksjc_ils() -> None:
    vfr = FisbMetar("KPAO", 310.0, 5.0, 0.0, 10.0, 5000.0, 16.0, 9.0, 29.92)
    lifr_ceil = FisbMetar("KHAF", 300.0, 6.0, 0.0, 5.0, 200.0, 12.0, 11.8, 29.92)
    ifr_vis = FisbMetar("KHAF", 300.0, 6.0, 0.0, 1.5, 2500.0, 12.0, 11.5, 29.92)
    boundary_vfr = FisbMetar("KHAF", 300.0, 6.0, 0.0, 3.0, 1000.0, 14.0, 10.0, 29.92)
    assert not is_metar_imc(None)
    assert not is_metar_imc(vfr)
    assert not is_metar_imc(boundary_vfr)
    assert is_metar_imc(lifr_ceil)
    assert is_metar_imc(ifr_vis)

    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    khaf = airports["KHAF"]
    div = select_weather_diversion_alternate(
        lat_deg=37.495,
        lon_deg=-122.34,
        airports=airports,
        exclude_icaos={khaf.icao},
        wind_from_true_deg=310.0,
        terrain=terrain,
        require_ils=True,
    )
    assert div.alternate_airport.icao == "KSJC"
    assert div.ils is not None
    assert div.runway_end_id in ("30L", "30R")
    assert div.iaf_alt_msl_ft >= div.alternate_airport.elevation_ft + 1600.0


def test_alternator_supervisor_transient_reset_vs_persistent_load_shed() -> None:
    dt = 1.0 / 60.0

    # 1. Persistent alternator failure -> attempts ALT reset -> isolates & sheds non-essential loads
    sup = AlternatorFailureSupervisor()
    bb = PilotBlackboard()
    bb.dt = dt
    bb.actuators = CockpitActuatorBus(
        master_bat=True,
        master_alt=True,
        avionics_master=True,
        landing_light=True,
        nav_lights=True,
        strobe_lights=True,
        beacon_light=True,
        pitot_heat=True,
    )
    ap = build_kpao_airport()
    est = StateEstimator(ap)
    for k in range(360):  # 6 s
        s = _airborne_sensors(k * dt)
        s.bus_voltage_v = 23.6
        s.ammeter_a = -28.0
        s.low_volts_annunciator = True
        st = est.update(s, dt)
        sup.update(st, bb)

    assert sup.load_shed_active
    assert bb.alternator_failed_detected
    assert bb.electrical_load_shed_active
    assert not bb.actuators.master_alt
    assert bb.actuators.master_bat
    assert bb.actuators.avionics_master
    assert not bb.actuators.landing_light
    assert not bb.actuators.nav_lights
    assert not bb.actuators.strobe_lights
    assert not bb.actuators.pitot_heat

    # 2. Transient over-voltage relay trip -> recovers after 1-shot ALT reset!
    sup2 = AlternatorFailureSupervisor()
    bb2 = PilotBlackboard()
    bb2.dt = dt
    bb2.actuators = CockpitActuatorBus(master_bat=True, master_alt=True, avionics_master=True, nav_lights=True)
    est2 = StateEstimator(ap)
    alt_was_cycled_off = False
    for k in range(360):
        s = _airborne_sensors(k * dt)
        if not bb2.actuators.master_alt:
            alt_was_cycled_off = True
        if alt_was_cycled_off and bb2.actuators.master_alt:
            s.bus_voltage_v = 28.0
            s.ammeter_a = 4.0
            s.low_volts_annunciator = False
        else:
            s.bus_voltage_v = 23.8
            s.ammeter_a = -15.0
            s.low_volts_annunciator = True
        st2 = est2.update(s, dt)
        sup2.update(st2, bb2)

    assert alt_was_cycled_off
    assert not sup2.load_shed_active
    assert "ALTERNATOR_RESET_RECOVERED" in bb2.events
    assert bb2.actuators.master_alt
    assert bb2.actuators.nav_lights


def test_silent_frozen_at_zero_ai_detected_without_suction_drop() -> None:
    """AI frozen at 0 deg roll during sustained coordinated 3 deg/s turn at altitude is caught."""
    ap = build_kpao_airport()
    est = StateEstimator(ap)
    dt = 1.0 / 60.0

    for k in range(360):  # 6 s in coordinated right turn (normal 5.0 inHg suction)
        t = k * dt
        hdg = (310.0 + 3.0 * t) % 360.0
        s = _airborne_sensors(
            t,
            ias_kt=90.0,
            gps_gs_kt=90.0,
            alt_ft=2500.0,
            roll_deg=0.0,  # Frozen at 0 deg!
            dg_hdg_deg=hdg,
            vac_inhg=5.0,
            tc_dps=3.0,
            lat=37.4611 + 1e-5 * k,
            lon=-122.1150,
        )
        s.gps_track_deg = (hdg + 13.0) % 360.0
        st = est.update(s, dt)

    assert st.vacuum_gyro_failed
    assert st.partial_panel_active


def test_trapped_pitot_descent_crossing_true_ias_does_not_falsely_recover() -> None:
    """A permanently blocked pitot descending across true IAS (~-1.45 kt/s) must stay PITOT_BLOCKED."""
    ap = build_kpao_airport()
    est = StateEstimator(ap)
    dt = 1.0 / 60.0

    # 1. Establish normal cruise, then trigger pitot blockage with high trapped reading (115 kt vs 75 kt)
    for k in range(300):  # 5 s
        t = k * dt
        ias = 75.0 if k < 180 else 115.0
        st = est.update(_airborne_sensors(t, ias_kt=ias, gps_gs_kt=78.0, alt_ft=3500.0, rpm=1930.0), dt)
    assert st.pitot_blocked

    # 2. Simulate descending at -500 fpm where trapped pitot drifts at -1.45 kt/s right across 75 kt
    alt_ft = 3500.0
    pitot_kt = 81.0
    for k in range(300, 900):  # 10 s crossing from 81 kt -> 66.5 kt past 75 kt!
        t = k * dt
        alt_ft -= (500.0 / 60.0) * dt
        pitot_kt = max(0.0, pitot_kt - 1.45 * dt)
        s = _airborne_sensors(t, ias_kt=pitot_kt, gps_gs_kt=78.0, alt_ft=alt_ft, rpm=1750.0)
        s.vsi_fpm = -500.0
        st = est.update(s, dt)
        assert st.pitot_blocked, f"Falsely cleared PITOT_BLOCKED at t={t:.2f}s pitot={pitot_kt:.1f}kt"


def test_efato_rejects_reciprocal_runway_ahead_on_long_strip() -> None:
    """During KTVL RWY 18 climbout at 350 ft AGL, far threshold RWY 36 is a turnback and must be rejected."""
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    ktvl = airports["KTVL"]
    rwy, thr18, _ = ktvl.get_runway_by_end("18")
    # 900 m down the 2,603 m runway: RWY 36 threshold is STILL 1,700 m straight ahead!
    e, n = rwy.enu_from_local("18", 900.0, 0.0, ktvl.ref_lat_deg, ktvl.ref_lon_deg)
    lat, lon = ktvl.enu_to_latlon(e, n)

    solver = GlideFootprintSolver(airports=airports, terrain=terrain)
    sol = solver.solve(
        sim_time_s=20.0,
        lat_deg=lat,
        lon_deg=lon,
        alt_msl_ft=ktvl.elevation_ft + 350.0,
        heading_true_deg=thr18.heading_true_deg,
        oat_c=22.0,
    )
    assert not sol.turnback_viable
    assert sol.best_candidate.site_id != "KTVL_RWY_36"
    assert sol.best_candidate.turn_angle_deg <= 30.0
    rwy36 = next((c for c in sol.candidates if c.site_id == "KTVL_RWY_36"), None)
    if rwy36 is not None:
        assert rwy36.is_turnback
        assert not rwy36.reachable


def test_non_ils_diversion_fallback_and_below_ils_minimums_helper() -> None:
    """WeatherDiversionAndIlsNode must handle non-ILS fallback cleanly without crashing."""
    airports = load_norcal_airports()
    kpao, khaf = airports["KPAO"], airports["KHAF"]
    div = select_weather_diversion_alternate(
        lat_deg=kpao.ref_lat_deg,
        lon_deg=kpao.ref_lon_deg,
        airports={"KPAO": kpao, "KHAF": khaf},
        exclude_icaos={"KHAF"},
        require_ils=True,
    )
    assert div.alternate_airport.icao == "KPAO"
    assert div.ils is None

    est = StateEstimator(kpao)
    node = WeatherDiversionAndIlsNode("VisualDiv", div, est, TECSController(), L1LateralController())
    bb = PilotBlackboard()
    bb.sensors = _airborne_sensors(1.0)
    assert node.tick(bb) == Status.RUNNING

    assert is_metar_below_ils_minimums(
        FisbMetar("KSJC", 310.0, 4.0, 0.0, visibility_sm=0.2, ceiling_agl_ft=100.0, oat_c=12.0, dewpoint_c=12.0, altimeter_inhg=29.92)
    )
    assert not is_metar_below_ils_minimums(
        FisbMetar("KSJC", 310.0, 4.0, 0.0, visibility_sm=1.0, ceiling_agl_ft=400.0, oat_c=12.0, dewpoint_c=12.0, altimeter_inhg=29.92)
    )


def test_second_engine_failure_after_restart_finishes_mission_dead_stick() -> None:
    """After an earlier in-flight restart, a later permanent failure must finish dead-stick, not resume Climb."""
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    kpao = airports["KPAO"]
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        start_airborne=True,
        enable_emergencies=True,
        terrain=terrain,
        airports_catalog=airports,
    )
    dt = 1.0 / 60.0
    t = 0.0

    # 1. Establish healthy airborne cruise at 2,000 ft MSL near KPAO
    for _ in range(60):
        t += dt
        _, done = pilot.step(_airborne_sensors(t, ias_kt=88.0, gps_gs_kt=90.0, alt_ft=2000.0), dt)
        assert not done

    # 2. First engine failure (recoverable) -> triggers EngineOutEmergencyNode
    for _ in range(40):
        t += dt
        s = _airborne_sensors(t, ias_kt=70.0, gps_gs_kt=72.0, alt_ft=1950.0, rpm=0.0)
        s.engine_audible_firing = False
        _, done = pilot.step(s, dt)
        assert not done
    assert pilot.bb.engine_failure_detected
    assert isinstance(pilot._active_emergency_node, EngineOutEmergencyNode)

    # 3. Engine restarts cleanly in flight -> resumes powered flight
    for _ in range(120):
        t += dt
        s = _airborne_sensors(t, ias_kt=72.0, gps_gs_kt=74.0, alt_ft=1850.0, rpm=1650.0)
        s.engine_audible_firing = True
        _, done = pilot.step(s, dt)
        assert not done
        if pilot.bb.engine_restarted and pilot._active_emergency_node is None:
            break
    assert pilot.bb.engine_restarted
    assert not pilot.bb.engine_failure_detected
    assert not pilot.bb.flight_completed
    assert pilot.bb.phase == "Climb"
    assert pilot.last_status == Status.RUNNING

    # 4. Second engine failure (permanent) -> must preempt again, glide, touch down, and finish mission!
    for _ in range(40):
        t += dt
        s = _airborne_sensors(t, ias_kt=68.0, gps_gs_kt=70.0, alt_ft=1600.0, rpm=0.0)
        s.engine_audible_firing = False
        _, done = pilot.step(s, dt)
        assert not done
    assert pilot.bb.engine_failure_detected
    assert isinstance(pilot._active_emergency_node, EngineOutEmergencyNode)

    # Keep engine permanently dead through touchdown & rollout to full stop
    done = False
    lat = 37.4611
    for k in range(300):
        t += dt
        gs_kt = max(0.0, 30.0 - 0.5 * k)
        lat += max(1e-7, gs_kt * 0.514444 * dt / 111320.0)
        s = _airborne_sensors(t, ias_kt=gs_kt, gps_gs_kt=gs_kt, alt_ft=kpao.elevation_ft + 4.4, rpm=0.0, lat=lat)
        s.engine_audible_firing = False
        s.weight_on_wheels = True
        s.radar_alt_valid = True
        s.radar_alt_agl_ft = 4.4
        _, done = pilot.step(s, dt)
        if done:
            break

    assert done, "Mission should complete after dead-stick landing following an earlier restart"
    assert pilot.last_status == Status.SUCCESS
    assert pilot.bb.flight_completed
    assert pilot.bb.outcome in ("DEAD_STICK_LANDING_SAFE", "EFATO_LANDING_SAFE")
    assert pilot.bb.phase != "Climb"
    assert pilot.bb.engine_failure_detected
    assert pilot.bb.engine_restarted
    assert pilot.bb.events.count("RESUMING_POWERED_FLIGHT_AFTER_RESTART") == 1

    # Subsequent step after completion stays finished
    t += dt
    s_post = _airborne_sensors(t, ias_kt=0.0, gps_gs_kt=0.0, alt_ft=kpao.elevation_ft + 4.4, rpm=0.0)
    s_post.engine_audible_firing = False
    s_post.weight_on_wheels = True
    _, done_post = pilot.step(s_post, dt)
    assert done_post
    assert pilot.bb.phase != "Climb"


def test_ils_approach_controller_go_around_resequences_to_iaf() -> None:
    """When allow_go_around=True triggers a go-around, IlsApproachController re-sequences cleanly to IAF."""
    airports = load_norcal_airports()
    ksjc = airports["KSJC"]
    rwy, thr, _ = ksjc.get_runway_by_end("30L")
    assert thr.ils is not None

    iaf_e, iaf_n = rwy.enu_from_local("30L", -12000.0, 0.0, ksjc.ref_lat_deg, ksjc.ref_lon_deg)
    iaf_lat, iaf_lon = ksjc.enu_to_latlon(iaf_e, iaf_n)
    iaf_alt_ft = ksjc.elevation_ft + 2100.0

    ctrl = IlsApproachController(
        airport=ksjc,
        runway_end_id="30L",
        ils=thr.ils,
        tecs=TECSController(),
        lateral=L1LateralController(),
        iaf_lat_deg=iaf_lat,
        iaf_lon_deg=iaf_lon,
        iaf_alt_msl_ft=iaf_alt_ft,
    )
    act = CockpitActuatorBus(
        master_bat=True,
        master_alt=True,
        avionics_master=True,
        throttle=0.45,
        flaps_detent_deg=30,
    )
    dt = 1.0 / 60.0

    def _make_est(
        along_m: float,
        cross_m: float,
        wheel_agl_ft: float,
        ias_kt: float = 68.0,
        vsi_fpm: float = -350.0,
        flaps_deg: float = 30.0,
        loc_dots: float = 0.0,
        gs_dots: float = 0.0,
        hdg_deg: float | None = None,
    ) -> EstimatedState:
        e_ac, n_ac = rwy.enu_from_local("30L", along_m, cross_m, ksjc.ref_lat_deg, ksjc.ref_lon_deg)
        lat_ac, lon_ac = ksjc.enu_to_latlon(e_ac, n_ac)
        crs = thr.ils.course_true_deg if hdg_deg is None else hdg_deg
        return EstimatedState(
            sim_time_s=10.0,
            valid_position=True,
            lat_deg=lat_ac,
            lon_deg=lon_ac,
            east_m=e_ac,
            north_m=n_ac,
            groundspeed_kt=ias_kt,
            groundspeed_mps=ias_kt * 0.514444,
            track_true_deg=crs,
            heading_true_deg=crs,
            heading_mag_deg=(crs - ksjc.mag_variation_deg) % 360.0,
            alt_msl_ft=thr.elevation_ft + 4.4 + wheel_agl_ft,
            wheel_agl_ft=wheel_agl_ft,
            radar_alt_valid=(wheel_agl_ft < 2500.0),
            vsi_fpm=vsi_fpm,
            vs_mps=vsi_fpm * 0.00508,
            flare_vs_fpm=vsi_fpm,
            ias_kt=ias_kt,
            ias_mps=ias_kt * 0.514444,
            flaps_deg=flaps_deg,
            ils_valid=True,
            ils_loc_dots=loc_dots,
            ils_gs_valid=True,
            ils_gs_dots=gs_dots,
            avionics_powered=True,
            weight_on_wheels=False,
        )

    # 1. Establish localizer/glideslope inside approach sector, then hand off to FINAL_LANDING
    st = ctrl.step(_make_est(along_m=-5000.0, cross_m=0.0, wheel_agl_ft=900.0), act, dt, allow_go_around=True)
    assert st.subphase == "ILS_TRACK"
    assert st.loc_captured and st.gs_captured
    st = ctrl.step(_make_est(along_m=-1500.0, cross_m=0.0, wheel_agl_ft=300.0), act, dt, allow_go_around=True)
    assert st.subphase == "FINAL_LANDING"
    assert st.loc_captured and st.gs_captured

    # 2. Trigger go-around at <= 200 ft stabilized gate via large lateral offset (45 m > 22 m)
    st = ctrl.step(_make_est(along_m=-900.0, cross_m=45.0, wheel_agl_ft=180.0, flaps_deg=30.0), act, dt, allow_go_around=True)
    assert st.subphase == "GO_AROUND"
    assert ctrl.subphase == "GO_AROUND"
    assert st.go_around_triggered
    assert st.approach_status is not None
    assert not st.approach_status.go_around_complete

    # 3. Mid-climbout below 450 ft AGL -> remains in GO_AROUND while retracting flaps
    st = ctrl.step(_make_est(along_m=-200.0, cross_m=10.0, wheel_agl_ft=260.0, ias_kt=68.0, vsi_fpm=500.0, flaps_deg=20.0), act, dt, allow_go_around=True)
    assert st.subphase == "GO_AROUND"
    assert st.go_around_triggered

    # 4. Climb past 450 ft AGL with positive climb and clean flaps -> cleanly re-sequences to IAF_ENROUTE
    for _ in range(4):
        st = ctrl.step(
            _make_est(
                along_m=400.0,
                cross_m=0.0,
                wheel_agl_ft=480.0,
                ias_kt=72.0,
                vsi_fpm=550.0,
                flaps_deg=float(act.flaps_detent_deg),
            ),
            act,
            dt,
            allow_go_around=True,
        )
        if st.subphase == "IAF_ENROUTE":
            break
    assert st.subphase == "IAF_ENROUTE"
    assert ctrl.subphase == "IAF_ENROUTE"
    assert not st.loc_captured
    assert not st.gs_captured
    assert not st.go_around_triggered
    assert st.approach_status is not None
    assert st.approach_status.go_around_complete

    # 5. Does NOT prematurely re-capture localizer inside approach sector or while flying outbound near IAF
    st = ctrl.step(_make_est(along_m=-3000.0, cross_m=0.0, wheel_agl_ft=1200.0, ias_kt=88.0, vsi_fpm=200.0, flaps_deg=0.0), act, dt, allow_go_around=True)
    assert st.subphase == "IAF_ENROUTE"
    outbound_hdg = (thr.ils.course_true_deg + 180.0) % 360.0
    st = ctrl.step(
        _make_est(
            along_m=-11000.0,
            cross_m=900.0,
            wheel_agl_ft=2000.0,
            ias_kt=88.0,
            vsi_fpm=100.0,
            flaps_deg=0.0,
            hdg_deg=outbound_hdg,
        ),
        act,
        dt,
        allow_go_around=True,
    )
    assert st.subphase == "IAF_ENROUTE"

    # 6. Reaching the IAF inbound cleanly re-enters LOC_CAPTURE -> ILS_TRACK -> FINAL_LANDING
    st = ctrl.step(_make_est(along_m=-11500.0, cross_m=0.0, wheel_agl_ft=2100.0, ias_kt=80.0, vsi_fpm=0.0, flaps_deg=0.0), act, dt, allow_go_around=True)
    assert st.subphase == "ILS_TRACK"
    assert st.loc_captured and st.gs_captured
    st = ctrl.step(_make_est(along_m=-1500.0, cross_m=0.0, wheel_agl_ft=300.0, ias_kt=68.0, vsi_fpm=-350.0, flaps_deg=20.0), act, dt, allow_go_around=True)
    assert st.subphase == "FINAL_LANDING"

    # 7. Immediate go-around completion during FINAL_LANDING (clean flaps & >= 450 ft) reports go_around_triggered=False
    act.flaps_detent_deg = 0
    st = ctrl.step(
        _make_est(along_m=-1400.0, cross_m=0.0, wheel_agl_ft=480.0, ias_kt=76.0, vsi_fpm=500.0, flaps_deg=0.0),
        act,
        dt,
        allow_go_around=True,
        atc_go_around=True,
    )
    assert st.subphase == "IAF_ENROUTE"
    assert not st.go_around_triggered


def test_second_engine_failure_during_resumed_diversion_finishes_dead_stick() -> None:
    """Engine restart mid-diversion resumes WeatherDiversion; a later permanent failure lands dead-stick."""
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    pilot = GateToGatePilot(
        airport=airports["KPAO"],
        destination_airport=airports["KHAF"],
        runway_end_id="31",
        destination_runway_id="30",
        start_airborne=True,
        enable_emergencies=True,
        terrain=terrain,
        airports_catalog=airports,
    )
    khaf_imc = FisbMetar(
        "KHAF",
        290.0,
        6.0,
        0.0,
        visibility_sm=0.5,
        ceiling_agl_ft=200.0,
        oat_c=11.0,
        dewpoint_c=11.0,
        altimeter_inhg=29.92,
    )
    dt = 1.0 / 60.0
    t = 0.0

    # 1. Trigger IMC diversion to KSJC
    for _ in range(90):
        t += dt
        s = _airborne_sensors(t, ias_kt=88.0, gps_gs_kt=90.0, alt_ft=2400.0)
        s.fisb_metar = khaf_imc
        _, done = pilot.step(s, dt)
        assert not done
    assert isinstance(pilot._active_emergency_node, WeatherDiversionAndIlsNode)

    # 2. First (recoverable) engine failure suspends WeatherDiversionAndIlsNode
    for _ in range(40):
        t += dt
        s = _airborne_sensors(t, ias_kt=70.0, gps_gs_kt=72.0, alt_ft=2300.0, rpm=0.0)
        s.engine_audible_firing = False
        s.fisb_metar = khaf_imc
        _, done = pilot.step(s, dt)
        assert not done
    assert isinstance(pilot._active_emergency_node, EngineOutEmergencyNode)

    # 3. Engine restarts -> resumes WeatherDiversionAndIlsNode
    for _ in range(120):
        t += dt
        s = _airborne_sensors(t, ias_kt=72.0, gps_gs_kt=74.0, alt_ft=2200.0, rpm=1700.0)
        s.engine_audible_firing = True
        s.fisb_metar = khaf_imc
        _, done = pilot.step(s, dt)
        assert not done
        if isinstance(pilot._active_emergency_node, WeatherDiversionAndIlsNode):
            break
    assert isinstance(pilot._active_emergency_node, WeatherDiversionAndIlsNode)
    assert pilot.bb.engine_restarted

    # 4. Second (permanent) engine failure -> glides & lands dead-stick without falsely resuming diversion
    for _ in range(40):
        t += dt
        s = _airborne_sensors(t, ias_kt=68.0, gps_gs_kt=70.0, alt_ft=1800.0, rpm=0.0)
        s.engine_audible_firing = False
        s.fisb_metar = khaf_imc
        _, done = pilot.step(s, dt)
        assert not done
    assert isinstance(pilot._active_emergency_node, EngineOutEmergencyNode)

    done = False
    lat = 37.4611
    for k in range(300):
        t += dt
        gs_kt = max(0.0, 30.0 - 0.5 * k)
        lat += max(1e-7, gs_kt * 0.514444 * dt / 111320.0)
        s = _airborne_sensors(t, ias_kt=gs_kt, gps_gs_kt=gs_kt, alt_ft=11.4, rpm=0.0, lat=lat)
        s.engine_audible_firing = False
        s.weight_on_wheels = True
        s.radar_alt_valid = True
        s.radar_alt_agl_ft = 4.4
        s.fisb_metar = khaf_imc
        _, done = pilot.step(s, dt)
        if done:
            break
    assert done
    assert pilot.last_status == Status.SUCCESS
    assert pilot.bb.flight_completed
    assert pilot.bb.outcome in ("DEAD_STICK_LANDING_SAFE", "EFATO_LANDING_SAFE")
    assert pilot.bb.events.count("RESUMING_DIVERSION_AFTER_ENGINE_RESTART") == 1


def test_static_port_blockage_voter_criterion_a_wind_freeze_pitot_guard_and_recovery() -> None:
    """Criterion A (>65 ft disagree >= 1s), GPS alt/VSI fallback, synthetic IAS, wind freeze, pitot guard & recovery."""
    ap = build_kpao_airport()
    est = StateEstimator(ap)
    dt = 1.0 / 60.0

    # 1. Establish steady 4 s airborne cruise at 3,000 ft MSL, 90 KIAS, 94 kt GS (heading 311, track 324)
    for k in range(240):
        s = _airborne_sensors(k * dt, ias_kt=90.0, gps_gs_kt=94.0, alt_ft=3000.0)
        st = est.update(s, dt)
    assert not st.static_port_blocked
    assert not st.pitot_blocked

    # 2. Static port freezes at 3,000 ft while aircraft climbs at +1800 fpm at climb power (2450 RPM);
    #    physically, trapped static pressure corrupts raw pitot IAS progressively with altitude delta
    gps_alt = 3000.0
    corrupted_ias = 90.0
    wind_e_frozen = None
    wind_n_frozen = None
    for k in range(240, 720):  # 8 s climb (+240 ft)
        t = k * dt
        gps_alt += (1800.0 / 60.0) * dt
        delta_h = gps_alt - 3000.0
        corrupted_ias = max(40.0, 90.0 - 0.065 * delta_h)
        s = _airborne_sensors(t, ias_kt=corrupted_ias, gps_gs_kt=94.0, alt_ft=3000.0, pitch_deg=7.5, rpm=2450.0)
        s.gps_alt_msl_ft = gps_alt
        s.vsi_fpm = 0.0
        st = est.update(s, dt)
        if st.static_port_blocked and wind_e_frozen is None:
            wind_e_frozen = st.wind_east_mps
            wind_n_frozen = st.wind_north_mps

    assert st.static_port_blocked
    assert wind_e_frozen is not None
    assert not st.pitot_blocked, "Pitot voter must NOT false-trip when static port is blocked!"
    assert not st.pitot_heat_recommended
    assert abs(st.raw_baro_alt_msl_ft - 3000.0) < 0.5
    # Output altitude & VSI switch cleanly to GPS
    assert st.alt_msl_ft > 3150.0
    assert st.vsi_fpm > 1000.0
    assert st.vs_mps > 5.0
    # Synthetic IAS forced instead of corrupted raw pitot (~74.4 kt)
    assert st.ias_kt >= 80.0
    assert st.ias_kt > corrupted_ias + 5.0
    # Wind-triangle updates frozen once static port blocked
    assert st.wind_east_mps == wind_e_frozen
    assert st.wind_north_mps == wind_n_frozen

    # 3. Static port clears and matches GPS altitude & VSI within tolerance for >= 3.0 s -> clean recovery
    for k in range(720, 1260):  # 9.0 s (allows 10 Hz GPS alpha-beta VSI to settle + 3.0 s recovery timer)
        t = k * dt
        s = _airborne_sensors(t, ias_kt=90.0, gps_gs_kt=94.0, alt_ft=gps_alt, pitch_deg=1.3, rpm=2065.0)
        s.gps_alt_msl_ft = gps_alt
        s.vsi_fpm = 0.0
        st = est.update(s, dt)
    assert not st.static_port_blocked
    assert abs(st.alt_msl_ft - gps_alt) < 15.0


def test_static_port_blockage_voter_criterion_b_frozen_vsi_detection() -> None:
    """Criterion B: baro VSI frozen (<40 fpm) while GPS climbs/descends >220 fpm for >=1.2 s."""
    ap = build_kpao_airport()
    est = StateEstimator(ap)
    dt = 1.0 / 60.0

    for k in range(180):
        st = est.update(_airborne_sensors(k * dt, ias_kt=88.0, gps_gs_kt=90.0, alt_ft=2500.0), dt)
    assert not st.static_port_blocked

    # Climb at +450 fpm in GPS while baro VSI & altimeter freeze (even before >65 ft alt delta!)
    gps_alt = 2500.0
    for k in range(180, 360):  # 3 s -> +22.5 ft (< 65 ft, so ONLY Criterion B can trip!)
        t = k * dt
        gps_alt += (450.0 / 60.0) * dt
        s = _airborne_sensors(t, ias_kt=82.0, gps_gs_kt=86.0, alt_ft=2500.0, pitch_deg=4.5, rpm=2300.0)
        s.gps_alt_msl_ft = gps_alt
        s.vsi_fpm = 0.0
        st = est.update(s, dt)

    assert st.static_port_blocked
    assert st.vsi_fpm > 220.0


def test_terrain_is_water_and_glide_solver_water_ditching_candidate() -> None:
    """TerrainGrid.is_water classifies ocean/bay vs all 7 airports; GlideFootprintSolver aligns ditching into wind."""
    terrain = load_norcal_terrain()
    airports = load_norcal_airports()

    # Open Pacific offshore KHAF & Monterey Bay are water
    assert terrain.is_water(37.5134, -122.6512) is True
    assert terrain.is_water(36.6870, -121.9630) is True
    # All 7 NorCal airports are land (>= 4 ft)
    for icao, ap in airports.items():
        assert terrain.is_water(ap.ref_lat_deg, ap.ref_lon_deg) is False, f"{icao} flagged as water"

    # Offshore KHAF with 10 kt wind from 290 deg (>= 6 kt) -> WATER_DITCHING aligned into 290 deg
    solver = GlideFootprintSolver(airports=airports, terrain=terrain)
    wind = WindModel(wind_from_true_deg=290.0, speed_kt=10.0)
    wn_fps, we_fps, _ = wind.sample_ne_down_fps(0.0, 1500.0)
    sol = solver.solve(
        sim_time_s=0.0,
        lat_deg=37.5134,
        lon_deg=-122.6512,
        alt_msl_ft=1500.0,
        heading_true_deg=180.0,
        wind_east_mps=we_fps * 0.3048,
        wind_north_mps=wn_fps * 0.3048,
    )
    assert sol.best_candidate.site_type == "WATER_DITCHING"
    assert sol.best_candidate.site_id == "WATER_DITCHING"
    assert sol.best_candidate.elevation_ft == 0.0
    assert abs(heading_diff_deg(sol.best_candidate.heading_true_deg, 290.0)) < 5.0


def test_select_wind_diversion_alternate_picks_low_crosswind_runway() -> None:
    """22 kt crosswind on KPAO 31/13 (~054 deg) diverts away from KPAO to wind-aligned KLVK 07L/07R."""
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    kpao = airports["KPAO"]
    _, thr31, _ = kpao.get_runway_by_end("31")
    wind_from_deg = (thr31.heading_true_deg + 90.0) % 360.0  # ~054 deg beam crosswind to KPAO 31/13

    div = select_wind_diversion_alternate(
        lat_deg=kpao.ref_lat_deg,
        lon_deg=kpao.ref_lon_deg,
        airports=airports,
        wind_from_true_deg=wind_from_deg,
        wind_speed_kt=22.0,
        exclude_icaos={"KPAO"},
        terrain=terrain,
    )
    assert div.alternate_airport.icao != "KPAO"
    assert div.alternate_airport.icao == "KLVK"
    assert div.runway_end_id in ("07L", "07R")
    assert div.iaf_alt_msl_ft >= div.alternate_airport.elevation_ft + 1600.0


def test_electrical_system_inoperable_flaps_freezes_position_and_zeroes_load() -> None:
    """When faults.flaps_inoperable=True, flaps_deg stays frozen and flap_load_a == 0.0."""
    elec = ElectricalSystem(initial_soc=0.95, initial_flaps_deg=10.0)
    act = CockpitActuatorBus(master_bat=True, master_alt=True, avionics_master=True, flaps_detent_deg=30)

    # Normal baseline with operable flaps moving -> draws +8.0 A flap motor load
    out_ok = elec.step(1.0 / 60.0, act, engine_rpm=1800.0, faults=FaultConfig(flaps_inoperable=False))
    load_moving = out_ok.total_load_a
    flaps_after_move = out_ok.flaps_deg
    assert flaps_after_move > 10.0

    # Fault active -> position frozen and 8.0 A flap load zeroed out
    faults_inop = FaultConfig(flaps_inoperable=True)
    for _ in range(60):
        out_inop = elec.step(1.0 / 60.0, act, engine_rpm=1800.0, faults=faults_inop)
    assert abs(out_inop.flaps_deg - flaps_after_move) < 1e-6
    assert abs((load_moving - out_inop.total_load_a) - 8.0) < 1e-3


def test_jsbsim_and_simulation_trim_override_latches_and_clears() -> None:
    """JSBSimBridge trim_override and C172PSimulation elevator_trim_stuck latch & clear cleanly."""
    world = WorldModel.norcal("KPAO")
    kpao = world.airports["KPAO"]
    sim = C172PSimulation(world=world, seed=712, noise_scale=0.0)
    sim.reset_airborne(kpao.ref_lat_deg, kpao.ref_lon_deg, 2500.0, 88.0, 324.0)

    # 1. Implicit latch: set elevator_trim=0.22, engage elevator_trim_stuck, then try commanding -0.40
    sim.actuators.elevator_trim = 0.22
    sim.faults.elevator_trim_stuck = True
    assert sim._effective_trim_override() == 0.22

    sim.actuators.elevator_trim = -0.40
    sim.step_physics(sim.actuators)
    # Latched trim stays 0.22 (JSBSim fcs/pitch-trim-cmd-norm == -eff_trim == -0.22)
    assert sim._effective_trim_override() == 0.22
    assert abs(sim.jsb._n_trim.get_double_value() - (-0.22)) < 1e-4

    # 2. Explicit stuck_elevator_trim_value overrides latched value
    sim.faults.stuck_elevator_trim_value = -0.55
    sim.step_physics(sim.actuators)
    assert abs(sim.jsb._n_trim.get_double_value() - 0.55) < 1e-4

    # 3. Direct JSBSimBridge.step(..., trim_override=0.33) applies override
    sim.jsb.step(
        sim.actuators,
        sim.electrical.last_output,
        sim.engine.last_output,
        sim.env,
        trim_override=0.33,
    )
    assert abs(sim.jsb._n_trim.get_double_value() - (-0.33)) < 1e-4

    # 4. Clearing fault restores live actuator trim
    sim.faults.elevator_trim_stuck = False
    sim.faults.stuck_elevator_trim_value = None
    assert sim._effective_trim_override() is None
    sim.step_physics(sim.actuators)
    assert abs(sim.jsb._n_trim.get_double_value() - 0.40) < 1e-4

    # 5. reset_airborne clears latched trim
    sim.faults.elevator_trim_stuck = True
    sim.actuators.elevator_trim = 0.15
    assert sim._effective_trim_override() == 0.15
    sim.reset_airborne(kpao.ref_lat_deg, kpao.ref_lon_deg, 2500.0, 88.0, 324.0)
    assert sim._latched_stuck_trim is None


def test_weather_cell_downdraft_fpm_agl_blending() -> None:
    """WeatherCell.downdraft_fpm ramps from 0 below 35 ft AGL to full strength above 100 ft AGL."""
    cell = WeatherCell(
        name="MicroburstCell",
        center_lat_deg=37.46,
        center_lon_deg=-122.11,
        radius_nm=1.0,
        downdraft_fpm=1050.0,
    )
    _, _, vd_low = cell.wind_ne_down_fps(0.0, 20.0, 20.0)
    _, _, vd_35 = cell.wind_ne_down_fps(0.0, 35.0, 35.0)
    _, _, vd_mid = cell.wind_ne_down_fps(0.0, 67.5, 67.5)
    _, _, vd_100 = cell.wind_ne_down_fps(0.0, 100.0, 100.0)
    _, _, vd_hi = cell.wind_ne_down_fps(0.0, 500.0, 500.0)

    full_fps = 1050.0 / 60.0  # +17.5 fps down-positive
    assert vd_low == 0.0
    assert vd_35 == 0.0
    assert abs(vd_mid - 0.5 * full_fps) < 1e-4
    assert abs(vd_100 - full_fps) < 1e-4
    assert abs(vd_hi - full_fps) < 1e-4


def test_static_port_blockage_level_off_extreme_ias_no_pitot_false_trip() -> None:
    """After static blockage at altitude, climbing/descending & leveling off with ias_kt=45/154 keeps pitot_blocked=False."""
    dt = 1.0 / 60.0

    for label, target_alt_ft, corrupted_ias_kt in [
        ("climb_leveloff_low_ias_45", 4200.0, 45.0),
        ("descend_leveloff_high_ias_154", 1000.0, 154.0),
    ]:
        ap = build_kpao_airport()
        est = StateEstimator(ap)

        # 1. Establish healthy airborne cruise at 3,000 ft MSL for 4 s
        for k in range(240):
            st = est.update(_airborne_sensors(k * dt, ias_kt=90.0, gps_gs_kt=94.0, alt_ft=3000.0), dt)
        assert not st.static_port_blocked
        assert not st.pitot_blocked

        # 2. Static port blocks at 3,000 ft while aircraft climbs/descends to target_alt_ft, then levels off for 6 s
        gps_alt = 3000.0
        rate_fps = (target_alt_ft - 3000.0) / 8.0
        for k in range(240, 240 + 14 * 60):  # 8 s transition + 6 s leveled off at target_alt_ft
            t = k * dt
            if k < 240 + 8 * 60:
                gps_alt += rate_fps * dt
            else:
                gps_alt = target_alt_ft
            frac = min(1.0, abs(gps_alt - 3000.0) / abs(target_alt_ft - 3000.0))
            raw_ias = 90.0 + frac * (corrupted_ias_kt - 90.0)
            s = _airborne_sensors(t, ias_kt=raw_ias, gps_gs_kt=94.0, alt_ft=3000.0, pitch_deg=1.3, rpm=2065.0)
            s.gps_alt_msl_ft = gps_alt
            s.vsi_fpm = 0.0
            st = est.update(s, dt)

        assert st.static_port_blocked, f"[{label}] static_port_blocked should remain True"
        assert not st.pitot_blocked, f"[{label}] pitot_blocked false-tripped on static blockage!"
        assert not st.pitot_heat_recommended, f"[{label}] pitot_heat_recommended false-tripped!"
        assert abs(st.alt_msl_ft - target_alt_ft) < 30.0
        assert 75.0 <= st.ias_kt <= 105.0, f"[{label}] expected synthetic IAS, got {st.ias_kt:.1f} kt"


def test_static_port_slow_100fpm_drift_does_not_chase_bias_or_falsely_recover() -> None:
    """Slow ~100 fpm GPS altitude drift with frozen static port must not pull _baro_gps_bias_ft or prevent/clear detection."""
    ap = build_kpao_airport()
    est = StateEstimator(ap)
    dt = 1.0 / 60.0

    # 1. Establish 4 s unblocked cruise at 3,000 ft MSL
    for k in range(240):
        st = est.update(_airborne_sensors(k * dt, ias_kt=90.0, gps_gs_kt=94.0, alt_ft=3000.0), dt)
    assert not st.static_port_blocked

    # 2. Freeze static port at 3,000 ft while drifting slowly at +100 fpm for 75 s (+125 ft total)
    gps_alt = 3000.0
    tripped = False
    for k in range(240, 240 + 75 * 60):
        t = k * dt
        gps_alt += (100.0 / 60.0) * dt
        s = _airborne_sensors(t, ias_kt=88.0, gps_gs_kt=94.0, alt_ft=3000.0, pitch_deg=1.8, rpm=2120.0)
        s.gps_alt_msl_ft = gps_alt
        s.vsi_fpm = 0.0
        st = est.update(s, dt)
        if st.static_port_blocked:
            tripped = True
        elif tripped:
            raise AssertionError(f"static_port_blocked falsely recovered during slow drift at t={t:.2f}s")

    assert tripped, "Slow 100 fpm drift failed to trigger static_port_blocked once discrepancy exceeded 65 ft"
    assert st.static_port_blocked
    assert abs(est._baro_gps_bias_ft) < 10.0, f"Bias chased slow drift: {est._baro_gps_bias_ft:.2f} ft"

    # 3. Level off with static port still frozen for 10 more seconds -> remains blocked, never falsely recovers
    for k in range(240 + 75 * 60, 240 + 85 * 60):
        t = k * dt
        s = _airborne_sensors(t, ias_kt=88.0, gps_gs_kt=94.0, alt_ft=3000.0, pitch_deg=1.3, rpm=2065.0)
        s.gps_alt_msl_ft = gps_alt
        s.vsi_fpm = 0.0
        st = est.update(s, dt)
        assert st.static_port_blocked, f"static_port_blocked falsely recovered while leveled off at t={t:.2f}s"
