"""Phase 9 Full-Physics JSBSim Checkrides: 3D Airspace A*, Sierra Pass, Right-Traffic Teardrop, RNAV LPV->LNAV, GPS-Denied VOR/DME & Missed-Approach Hold."""

from __future__ import annotations

import math

from leftseat.core.geo import enu_to_latlon, heading_to_unit_en
from leftseat.pilot.executive.bt import Status
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.sim.atc_traffic import AtcEngine, TrafficManager
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.truth import FaultConfig
from leftseat.sim.world import WeatherCell, WindModel, WorldModel


def destination_point(lat_deg: float, lon_deg: float, bearing_true_deg: float, dist_m: float) -> tuple[float, float]:
    ue, un = heading_to_unit_en(bearing_true_deg)
    return enu_to_latlon(ue * dist_m, un * dist_m, lat_deg, lon_deg)


def test_phase9_echo_summit_3d_astar_and_right_traffic_teardrop() -> None:
    """3D A* Sierra Pass (KPVF -> Echo Summit -> KTVL) + Right-Traffic Overhead Teardrop onto KTVL RWY 36."""
    world = WorldModel.norcal("KPVF", wind=WindModel.calm(), oat_c=10.0, seed=901)
    kpvf = world.airports["KPVF"]
    ktvl = world.airports["KTVL"]
    _, thr36, _ = ktvl.get_runway_by_end("36")
    assert thr36.traffic_pattern == "RIGHT"

    # Start airborne climbing east out of KPVF foothills at 8,000 ft MSL so full Echo Summit crossing + KTVL teardrop runs briskly
    lat0, lon0 = destination_point(kpvf.ref_lat_deg, kpvf.ref_lon_deg, 82.0, 22000.0)
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=901, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, 8200.0, 86.0, 80.0, throttle=0.82)

    pilot = GateToGatePilot(
        airport=kpvf,
        runway_end_id="23",
        destination_airport=ktvl,
        destination_runway_id="36",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=9000.0,
        cruise_ias_kt=88.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        use_atc=True,
        start_airborne=True,
        pattern_entry_mode="OVERHEAD_TEARDROP",
        mission_timeout_s=2400.0,
    )
    # Confirm 3D A* discovered Sierra pass waypoints + Overhead Teardrop waypoints!
    wp_names = [w.name for w in pilot.flight_plan.waypoints]
    assert any(n.startswith("PASS_") or n.startswith("ASTAR_") for n in wp_names), f"Missing 3D A* pass waypoints: {wp_names}"
    assert any("OVERHEAD" in n for n in wp_names), f"Missing overhead midfield entry: {wp_names}"
    assert any("TEARDROP" in n for n in wp_names), f"Missing teardrop turn waypoint: {wp_names}"

    examiner = CheckrideExaminer(
        airport=kpvf,
        target_runway_id="23",
        destination_airport=ktvl,
        destination_runway_id="36",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=pilot.flight_plan.cruise_alt_msl_ft,
        cruise_ias_kt=88.0,
        require_gate_to_gate=False,
        require_high_da_leaning=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    sim.run_headless(pilot.step, max_sim_seconds=2200.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"Echo Summit + Teardrop failed: phase={pilot.bb.phase}, events={pilot.bb.events[-12:]}"
    assert any("PATTERN_RIGHT_DOWNWIND" in e for e in pilot.bb.events), f"Expected RIGHT traffic pattern events: {pilot.bb.events}"
    assert report.metrics.landed_on_runway
    assert report.metrics.touchdowns[0].runway_end_id == "36"
    assert report.metrics.airspace_bust_count == 0
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_phase9_dynamic_bravo_denial_and_restricted_3d_astar_reroute() -> None:
    """Part A: Live ATC Class B denial triggers dynamic 3D A* reroute (KPAO->KDVO, 0 busts).
    Part B: KLVK->KMOD automatically threads around Restricted R-2531 (0 busts).
    """
    # --- Part A: Dynamic Bravo Denial (KPAO -> KDVO) ---
    world_b = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=902)
    kpao = world_b.airports["KPAO"]
    kdvo = world_b.airports["KDVO"]
    atc_b = AtcEngine(
        world=world_b,
        traffic=TrafficManager(),
        player_callsign="N172LS",
        deny_bravo_transition=True,
    )
    sim_b = C172PSimulation(world=world_b, seed=902, noise_scale=1.0, atc=atc_b)
    # Start airborne just outside SFO Class B 4,000 ft shelf heading NW toward KSFO Class B at 3,500 ft
    lat0, lon0 = destination_point(kpao.ref_lat_deg, kpao.ref_lon_deg, 325.0, 2200.0)
    sim_b.reset_airborne(lat0, lon0, 2600.0, 90.0, 325.0, throttle=0.68)

    pilot_b = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=kdvo,
        destination_runway_id="31",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=3500.0,
        cruise_ias_kt=90.0,
        terrain=world_b.terrain,
        obstacles=world_b.obstacles,
        airports_catalog=world_b.airports,
        airspace=world_b.airspace,
        procedures=world_b.procedures,
        use_atc=True,
        start_airborne=True,
        avoid_class_b=False,  # Expects clearance; must dynamically reroute when ATC denies!
        mission_timeout_s=2600.0,
    )
    examiner_b = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        destination_airport=kdvo,
        destination_runway_id="31",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=3500.0,
        cruise_ias_kt=90.0,
        require_gate_to_gate=False,
        alternate_airports=world_b.airports,
        terrain=world_b.terrain,
        obstacles=world_b.obstacles,
        airspace=world_b.airspace,
        atc=atc_b,
        enforce_airspace=True,
    )

    sim_b.run_headless(pilot_b.step, max_sim_seconds=2500.0, examiner=examiner_b, phase_fn=lambda: pilot_b.bb.phase)
    report_b = examiner_b.finalize()

    assert pilot_b.last_status == Status.SUCCESS, f"Bravo denial reroute failed: phase={pilot_b.bb.phase}, events={pilot_b.bb.events[-12:]}"
    assert pilot_b.bb.airspace_reroute_active, f"Expected dynamic Class B reroute! events={pilot_b.bb.events}"
    assert any("ATC_BRAVO_DENIED_REROUTING_AROUND_SHELF" in e for e in pilot_b.bb.events)
    assert report_b.metrics.airspace_bust_count == 0, report_b.summary()
    assert report_b.metrics.landed_on_runway
    assert report_b.passed, report_b.summary()

    # --- Part B: Restricted R-2531 Static 3D A* Avoidance (KLVK -> KMOD) ---
    world_r = WorldModel.norcal("KLVK", wind=WindModel.calm(), oat_c=16.0, seed=903)
    klvk = world_r.airports["KLVK"]
    kmod = world_r.airports["KMOD"]
    atc_r = AtcEngine(world=world_r, traffic=TrafficManager(), player_callsign="N172LS")
    sim_r = C172PSimulation(world=world_r, seed=903, noise_scale=1.0, atc=atc_r)
    lat_r, lon_r = destination_point(klvk.ref_lat_deg, klvk.ref_lon_deg, 92.0, 2600.0)
    sim_r.reset_airborne(lat_r, lon_r, 3500.0, 90.0, 92.0, throttle=0.68)

    pilot_r = GateToGatePilot(
        airport=klvk,
        runway_end_id="25R",
        destination_airport=kmod,
        destination_runway_id="28R",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=3500.0,
        cruise_ias_kt=90.0,
        terrain=world_r.terrain,
        obstacles=world_r.obstacles,
        airports_catalog=world_r.airports,
        airspace=world_r.airspace,
        procedures=world_r.procedures,
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=2700.0,
    )
    examiner_r = CheckrideExaminer(
        airport=klvk,
        target_runway_id="25R",
        destination_airport=kmod,
        destination_runway_id="28R",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=3500.0,
        cruise_ias_kt=90.0,
        require_gate_to_gate=False,
        alternate_airports=world_r.airports,
        terrain=world_r.terrain,
        obstacles=world_r.obstacles,
        airspace=world_r.airspace,
        atc=atc_r,
        enforce_airspace=True,
    )

    sim_r.run_headless(pilot_r.step, max_sim_seconds=2600.0, examiner=examiner_r, phase_fn=lambda: pilot_r.bb.phase)
    report_r = examiner_r.finalize()

    assert pilot_r.last_status == Status.SUCCESS, f"R-2531 bypass failed: phase={pilot_r.bb.phase}, events={pilot_r.bb.events[-12:]}"
    assert report_r.metrics.airspace_bust_count == 0, report_r.summary()
    assert report_r.metrics.landed_on_runway
    assert report_r.passed, report_r.summary()


def test_phase9_ktvl_rnav_lpv_18_with_mid_approach_waas_downgrade() -> None:
    """Mountain IMC RNAV (GPS) RWY 18 at KTVL with live mid-approach WAAS degradation (LPV -> LNAV) & landing."""
    world_ref = WorldModel.norcal("KTVL")
    ktvl_ref = world_ref.airports["KTVL"]
    proc = world_ref.procedures.get("KTVL_RNAV_18")
    assert proc is not None

    imc_cell = WeatherCell(
        name="TahoeBasinStratus",
        center_lat_deg=ktvl_ref.ref_lat_deg,
        center_lon_deg=ktvl_ref.ref_lon_deg,
        radius_nm=20.0,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.0,
        cloud_base_msl_ft=ktvl_ref.elevation_ft + 850.0,
        cloud_top_msl_ft=11500.0,
        visibility_sm=2.0,
    )
    world = WorldModel.norcal("KTVL", wind=WindModel.calm(), weather_cells=[imc_cell], oat_c=8.0, seed=904)
    ktvl = world.airports["KTVL"]
    iaf = proc.iaf_fixes[0]
    faf = proc.fix_by_role("FAF")
    map_fix = proc.fix_by_role("MAP")
    assert faf is not None and map_fix is not None
    lat0, lon0 = destination_point(iaf.lat_deg, iaf.lon_deg, (proc.final_course_true_deg + 180.0) % 360.0, 2200.0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=904, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, iaf.min_alt_msl_ft, 88.0, proc.final_course_true_deg, throttle=0.72)

    pilot = GateToGatePilot(
        airport=ktvl,
        runway_end_id="18",
        destination_airport=ktvl,
        destination_runway_id="18",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        approach_procedure_id="KTVL_RNAV_18",
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=1100.0,
    )
    examiner = CheckrideExaminer(
        airport=ktvl,
        target_runway_id="18",
        require_gate_to_gate=False,
        require_high_da_leaning=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    waas_injected = False

    def _step_with_waas_downgrade(sensors, dt):
        nonlocal waas_injected
        # Inject mid-approach WAAS vertical degradation once established past IF heading into FAF
        if (not waas_injected) and pilot.bb.active_waypoint in (faf.name, map_fix.name):
            waas_injected = True
            sim.faults = FaultConfig(waas_lpv_degraded=True)
        return pilot.step(sensors, dt)

    sim.run_headless(_step_with_waas_downgrade, max_sim_seconds=1000.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert waas_injected, f"WAAS degradation never triggered; events={pilot.bb.events}"
    assert pilot.last_status == Status.SUCCESS, f"KTVL RNAV LPV->LNAV failed: phase={pilot.bb.phase}, events={pilot.bb.events[-12:]}"
    assert pilot.bb.lpv_downgraded_to_lnav
    assert "LPV_DOWNGRADED_TO_LNAV" in pilot.bb.events
    assert report.metrics.landed_on_runway
    assert report.metrics.touchdowns[0].runway_end_id == "18"
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_phase9_kccr_gps_denied_vor_dme_19r_imc_checkride() -> None:
    """GPS-Denied (`gps_failed=True`) raw VOR/DME RWY 19R IMC approach at KCCR via CCR (117.00) + DME stepdowns."""
    world_ref = WorldModel.norcal("KCCR")
    kccr_ref = world_ref.airports["KCCR"]
    proc = world_ref.procedures.get("KCCR_VOR_DME_19R")
    assert proc is not None

    imc_cell = WeatherCell(
        name="DiabloValleyMarine",
        center_lat_deg=kccr_ref.ref_lat_deg,
        center_lon_deg=kccr_ref.ref_lon_deg,
        radius_nm=18.0,
        oat_sl_c=14.0,
        dewpoint_sl_c=13.2,
        cloud_base_msl_ft=kccr_ref.elevation_ft + 850.0,
        cloud_top_msl_ft=4800.0,
        visibility_sm=2.0,
    )
    world = WorldModel.norcal("KCCR", wind=WindModel.calm(), weather_cells=[imc_cell], oat_c=14.0, seed=905)
    kccr = world.airports["KCCR"]
    iaf = proc.iaf_fixes[0]
    lat0, lon0 = destination_point(iaf.lat_deg, iaf.lon_deg, (proc.final_course_true_deg + 180.0) % 360.0, 2000.0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(gps_failed=True),
        seed=905,
        noise_scale=1.0,
        atc=atc,
    )
    sim.reset_airborne(lat0, lon0, iaf.min_alt_msl_ft, 88.0, proc.final_course_true_deg, throttle=0.65)

    pilot = GateToGatePilot(
        airport=kccr,
        runway_end_id="19R",
        destination_airport=kccr,
        destination_runway_id="19R",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        approach_procedure_id="KCCR_VOR_DME_19R",
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=1000.0,
    )
    examiner = CheckrideExaminer(
        airport=kccr,
        target_runway_id="19R",
        require_gate_to_gate=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    saw_vor_nav_source = False

    def _step_track_vor(sensors, dt):
        nonlocal saw_vor_nav_source
        act, done = pilot.step(sensors, dt)
        if pilot.estimator.state.nav_position_source == "VOR_DME":
            saw_vor_nav_source = True
        return act, done

    sim.run_headless(_step_track_vor, max_sim_seconds=950.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert saw_vor_nav_source, "Estimator never fused VOR/DME position source during GPS failure"
    assert not pilot.estimator.state.gps_valid
    assert pilot.last_status == Status.SUCCESS, f"KCCR GPS-denied VOR/DME failed: phase={pilot.bb.phase}, events={pilot.bb.events[-12:]}"
    assert report.metrics.landed_on_runway
    assert report.metrics.touchdowns[0].runway_end_id == "19R"
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_phase9_khaf_rnav_missed_approach_to_published_hold_in_wind() -> None:
    """Below-minimums coastal fog (100 ft / 0.25 SM) + 12 kt wind on KHAF RNAV 30 -> Missed Approach -> Published Hold."""
    world_ref = WorldModel.norcal("KHAF")
    khaf_ref = world_ref.airports["KHAF"]
    proc = world_ref.procedures.get("KHAF_RNAV_30")
    assert proc is not None

    fog_cell = WeatherCell(
        name="HalfMoonBayZeroZeroFog",
        center_lat_deg=khaf_ref.ref_lat_deg,
        center_lon_deg=khaf_ref.ref_lon_deg,
        radius_nm=22.0,
        oat_sl_c=11.0,
        dewpoint_sl_c=11.0,
        cloud_base_msl_ft=khaf_ref.elevation_ft + 100.0,
        cloud_top_msl_ft=2400.0,
        visibility_sm=0.25,
    )
    wind = WindModel(wind_from_true_deg=240.0, speed_kt=12.0, gust_kt=2.0, seed=906)
    world = WorldModel.norcal("KHAF", wind=wind, weather_cells=[fog_cell], oat_c=11.0, seed=906)
    khaf = world.airports["KHAF"]

    # Start just outside FAF so approach to DA + Missed Approach climb + Hold entry + full circuit fits cleanly
    if_fix = proc.fix_by_role("IF")
    faf = proc.fix_by_role("FAF")
    assert if_fix is not None and faf is not None
    lat0, lon0 = destination_point(faf.lat_deg, faf.lon_deg, (proc.final_course_true_deg + 180.0) % 360.0, 4500.0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=906, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, if_fix.min_alt_msl_ft, 85.0, proc.final_course_true_deg, throttle=0.65)

    pilot = GateToGatePilot(
        airport=khaf,
        runway_end_id="30",
        destination_airport=khaf,
        destination_runway_id="30",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        approach_procedure_id="KHAF_RNAV_30",
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=1300.0,
    )
    examiner = CheckrideExaminer(
        airport=khaf,
        target_runway_id="30",
        require_gate_to_gate=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    sim.run_headless(pilot.step, max_sim_seconds=1200.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"KHAF missed approach hold failed: phase={pilot.bb.phase}, events={pilot.bb.events[-12:]}"
    assert pilot.bb.outcome == "MISSED_APPROACH_HOLD_ESTABLISHED"
    assert any("MISSED_APPROACH_KHAF_RNAV_30" in e for e in pilot.bb.events)
    assert any("MISSED_HOLD_CIRCUIT_COMPLETE" in e for e in pilot.bb.events)
    assert pilot.bb.holding_entry_type in ("DIRECT", "TEARDROP", "PARALLEL")
    assert not report.metrics.landed_on_runway, "Must NOT land in 100 ft / 0.25 SM fog below minimums!"
    assert report.metrics.airspace_bust_count == 0
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_phase9_atc_directed_iaf_course_reversal_hold_and_approach_release() -> None:
    """ATC-directed IAF holding pattern (`hold_next_arrival_circuits=1`) executes exactly 1 circuit,
    reports established on inbound, receives `CLEARED_APPROACH`, and lands cleanly on KTVL RWY 18.
    """
    world_ref = WorldModel.norcal("KTVL")
    ktvl_ref = world_ref.airports["KTVL"]
    proc = world_ref.procedures.get("KTVL_RNAV_18")
    assert proc is not None

    imc_cell = WeatherCell(
        name="TahoeHoldImc",
        center_lat_deg=ktvl_ref.ref_lat_deg,
        center_lon_deg=ktvl_ref.ref_lon_deg,
        radius_nm=20.0,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.0,
        cloud_base_msl_ft=ktvl_ref.elevation_ft + 850.0,
        cloud_top_msl_ft=11500.0,
        visibility_sm=2.0,
    )
    world = WorldModel.norcal("KTVL", wind=WindModel.calm(), weather_cells=[imc_cell], oat_c=8.0, seed=910)
    ktvl = world.airports["KTVL"]
    iaf_c = proc.iaf_fixes[1]
    lat0, lon0 = destination_point(iaf_c.lat_deg, iaf_c.lon_deg, (proc.final_course_true_deg + 180.0) % 360.0, 2500.0)

    atc = AtcEngine(
        world=world,
        traffic=TrafficManager(),
        player_callsign="N172LS",
        hold_next_arrival_circuits=1,
    )
    sim = C172PSimulation(world=world, seed=910, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, iaf_c.min_alt_msl_ft, 88.0, proc.final_course_true_deg, throttle=0.72)

    pilot = GateToGatePilot(
        airport=ktvl,
        runway_end_id="18",
        destination_airport=ktvl,
        destination_runway_id="18",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        approach_procedure_id="KTVL_RNAV_18",
        hold_at_iaf_circuits=1,
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=1400.0,
    )
    examiner = CheckrideExaminer(
        airport=ktvl,
        target_runway_id="18",
        require_gate_to_gate=False,
        require_high_da_leaning=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    sim.run_headless(pilot.step, max_sim_seconds=1350.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    intents = [r.intent.value for r in pilot.radio.log]
    assert "HOLD_AT_FIX" in intents, f"ATC never issued HOLD_AT_FIX: {intents}"
    assert "REPORT_ESTABLISHED_HOLD" in intents, f"Pilot never reported established in hold: {intents}"
    assert "CLEARED_APPROACH" in intents, f"ATC never cleared approach after hold: {intents}"
    assert pilot.last_status == Status.SUCCESS, f"IAF+ATC hold failed: phase={pilot.bb.phase}, events={pilot.bb.events[-12:]}"
    assert report.metrics.landed_on_runway
    assert report.metrics.touchdowns[0].runway_end_id == "18"
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_phase9_rnav_gps_failure_mid_approach_executes_safe_missed_approach() -> None:
    """Injecting total GPS failure (`gps_failed=True`) mid-approach on RNAV-only KTVL_RNAV_18
    must immediately abort to a terrain-safe Missed Approach Hold over Lake Tahoe (0 CFIT, 0 violations).
    """
    world_ref = WorldModel.norcal("KTVL")
    ktvl_ref = world_ref.airports["KTVL"]
    proc = world_ref.procedures.get("KTVL_RNAV_18")
    assert proc is not None

    imc_cell = WeatherCell(
        name="TahoeGpsOutImc",
        center_lat_deg=ktvl_ref.ref_lat_deg,
        center_lon_deg=ktvl_ref.ref_lon_deg,
        radius_nm=20.0,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.0,
        cloud_base_msl_ft=ktvl_ref.elevation_ft + 850.0,
        cloud_top_msl_ft=11500.0,
        visibility_sm=2.0,
    )
    world = WorldModel.norcal("KTVL", wind=WindModel.calm(), weather_cells=[imc_cell], oat_c=8.0, seed=911)
    ktvl = world.airports["KTVL"]
    iaf0 = proc.iaf_fixes[0]
    faf = proc.fix_by_role("FAF")
    assert faf is not None
    lat0, lon0 = destination_point(iaf0.lat_deg, iaf0.lon_deg, (proc.final_course_true_deg + 180.0) % 360.0, 2200.0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=911, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, iaf0.min_alt_msl_ft, 88.0, proc.final_course_true_deg, throttle=0.72)

    pilot = GateToGatePilot(
        airport=ktvl,
        runway_end_id="18",
        destination_airport=ktvl,
        destination_runway_id="18",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        approach_procedure_id="KTVL_RNAV_18",
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=1200.0,
    )
    examiner = CheckrideExaminer(
        airport=ktvl,
        target_runway_id="18",
        require_gate_to_gate=False,
        require_high_da_leaning=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    gps_killed = False

    def _step_kill_gps(sensors, dt):
        nonlocal gps_killed
        if (not gps_killed) and pilot.bb.active_waypoint == faf.name:
            gps_killed = True
            sim.faults = FaultConfig(gps_failed=True)
        return pilot.step(sensors, dt)

    sim.run_headless(_step_kill_gps, max_sim_seconds=1100.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert gps_killed
    assert pilot.last_status == Status.SUCCESS, f"RNAV GPS-lost missed approach failed: phase={pilot.bb.phase}"
    assert pilot.bb.outcome == "MISSED_APPROACH_HOLD_ESTABLISHED"
    assert "RNAV_GPS_LOST_MISSED_APPROACH" in pilot.bb.events
    assert not report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert len(report.violations) == 0
