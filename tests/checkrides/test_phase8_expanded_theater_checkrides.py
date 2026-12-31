"""Phase 8 Full-Physics Checkrides: Expanded 23-Airport Theater, Real DEM, Tahoe Ditching & Obstacles."""

from __future__ import annotations

from leftseat.pilot.executive.bt import Status
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.sim.atc_traffic import AtcEngine, TrafficManager
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.truth import FaultConfig
from leftseat.sim.world import WeatherCell, WindModel, WorldModel


def test_ksfo_class_b_ils_28l_and_downtown_skyline_obstacle_audit() -> None:
    """Full 120 Hz JSBSim ILS 28L autoland at Class B KSFO with real DEM & 3D obstacle auditing."""
    world_ref = WorldModel.norcal("KSFO")
    ksfo_ref = world_ref.airports["KSFO"]
    imc_cell = WeatherCell(
        name="SanFranciscoBayMarineLayer",
        center_lat_deg=ksfo_ref.ref_lat_deg,
        center_lon_deg=ksfo_ref.ref_lon_deg,
        radius_nm=18.0,
        oat_sl_c=13.0,
        dewpoint_sl_c=12.4,
        cloud_base_msl_ft=ksfo_ref.elevation_ft + 450.0,
        cloud_top_msl_ft=4200.0,
        visibility_sm=1.5,
    )
    world = WorldModel.norcal("KSFO", weather_cells=[imc_cell], oat_c=13.0, seed=811)
    ksfo = world.airports["KSFO"]
    rwy, thr, _ = ksfo.get_runway_by_end("28L")
    e0, n0 = rwy.enu_from_local("28L", -13500.0, 600.0, ksfo.ref_lat_deg, ksfo.ref_lon_deg)
    lat0, lon0 = ksfo.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=811, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, 2200.0, 88.0, (thr.heading_true_deg - 15.0) % 360.0, throttle=0.62)

    pilot = GateToGatePilot(
        airport=ksfo,
        runway_end_id="28L",
        destination_airport=ksfo,
        destination_runway_id="28L",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        force_ils_approach=True,
    )
    examiner = CheckrideExaminer(
        airport=ksfo,
        target_runway_id="28L",
        require_gate_to_gate=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
    )

    sim.run_headless(pilot.step, max_sim_seconds=560.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"KSFO ILS failed: phase={pilot.bb.phase}, events={pilot.bb.events[-8:]}"
    assert pilot.bb.ils_loc_captured and pilot.bb.ils_gs_captured
    assert report.metrics.landed_on_runway
    assert report.metrics.touchdowns[0].runway_end_id == "28L"
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_krno_high_desert_4415ft_ils_17r_checkride() -> None:
    """Full 120 Hz JSBSim ILS 17R approach at high-desert Class C Reno-Tahoe (KRNO 4,415 ft MSL)."""
    world = WorldModel.norcal("KRNO", wind=WindModel.calm(), oat_c=14.0, seed=812)
    krno = world.airports["KRNO"]
    rwy, thr, _ = krno.get_runway_by_end("17R")
    e0, n0 = rwy.enu_from_local("17R", -13000.0, -450.0, krno.ref_lat_deg, krno.ref_lon_deg)
    lat0, lon0 = krno.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=812, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, krno.elevation_ft + 2200.0, 88.0, (thr.heading_true_deg + 12.0) % 360.0, throttle=0.68)

    pilot = GateToGatePilot(
        airport=krno,
        runway_end_id="17R",
        destination_airport=krno,
        destination_runway_id="17R",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        force_ils_approach=True,
    )
    examiner = CheckrideExaminer(
        airport=krno,
        target_runway_id="17R",
        require_gate_to_gate=False,
        require_high_da_leaning=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
    )

    sim.run_headless(pilot.step, max_sim_seconds=560.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"KRNO ILS failed: phase={pilot.bb.phase}, events={pilot.bb.events[-8:]}"
    assert pilot.bb.ils_loc_captured and pilot.bb.ils_gs_captured
    assert report.metrics.landed_on_runway
    assert report.metrics.touchdowns[0].runway_end_id == "17R"
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_kpvf_short_field_vx_obstacle_departure_and_sierra_crossing_to_ktvl() -> None:
    """Cold-and-dark Sierra Foothill Mesa (KPVF 2,585 ft) Vx obstacle departure -> KTVL (6,268 ft) XC."""
    # Standard ISA day at 2,585 ft MSL (~10 C) so true MSL matches indicated baro altitude at 10,500 ft
    world = WorldModel.norcal("KPVF", wind=WindModel.calm(), oat_c=10.0, seed=813)
    kpvf = world.airports["KPVF"]
    ktvl = world.airports["KTVL"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=813, noise_scale=1.0, atc=atc)

    pilot = GateToGatePilot(
        airport=kpvf,
        runway_end_id="23",
        destination_airport=ktvl,
        destination_runway_id="18",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=10500.0,
        cruise_ias_kt=88.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        use_atc=True,
        mission_timeout_s=3600.0,
    )
    # Departure trees at KPVF must automatically raise Vx obstacle-clearance height above 50 ft!
    assert pilot.departure_obstacle_clearance_agl_ft > 50.0

    examiner = CheckrideExaminer(
        airport=kpvf,
        target_runway_id="23",
        parking_node_id="PARK_1",
        destination_airport=ktvl,
        destination_runway_id="18",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=pilot.flight_plan.cruise_alt_msl_ft,
        cruise_ias_kt=88.0,
        require_gate_to_gate=True,
        require_high_da_leaning=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
    )

    sim.run_headless(pilot.step, max_sim_seconds=3500.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"KPVF->KTVL failed: phase={pilot.bb.phase}, events={pilot.bb.events[-12:]}"
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert "LIFTOFF_CLIMB_VX" in pilot.bb.events
    assert "OBSTACLE_CLEAR_CLIMB_VY" in pilot.bb.events
    assert report.metrics.landed_on_runway
    assert report.metrics.touchdowns[0].runway_end_id == "18"
    assert report.metrics.returned_to_parking
    assert report.metrics.shutdown_secured
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_lake_tahoe_6225ft_alpine_water_ditching_checkride() -> None:
    """Engine seizure offshore over Lake Tahoe (6,225 ft MSL) executes alpine lake water ditching."""
    wind = WindModel(wind_from_true_deg=240.0, speed_kt=9.0, gust_kt=2.0, seed=814)
    world = WorldModel.norcal("KTVL", wind=wind, oat_c=12.0, seed=814)
    ktvl = world.airports["KTVL"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(engine_seized=True),
        seed=814,
        noise_scale=1.0,
        atc=atc,
    )
    # Center of Lake Tahoe (6,225 ft MSL surface, ~1,375 ft AGL at 7,600 ft MSL, beyond shore glide range)
    sim.reset_airborne(
        lat_deg=39.09,
        lon_deg=-120.04,
        alt_msl_ft=7600.0,
        ias_kt=80.0,
        heading_true_deg=10.0,
        throttle=0.0,
    )

    pilot = GateToGatePilot(
        airport=ktvl,
        runway_end_id="36",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        enable_emergencies=True,
    )
    examiner = CheckrideExaminer(
        airport=ktvl,
        target_runway_id="36",
        require_gate_to_gate=False,
        require_high_da_leaning=False,
        emergency_mode=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
    )

    sim.run_headless(pilot.step, max_sim_seconds=360.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"Lake Tahoe ditch failed: phase={pilot.bb.phase}, events={pilot.bb.events[-10:]}"
    assert pilot.bb.outcome == "WATER_DITCHING_SAFE"
    assert pilot.bb.water_ditching_active
    assert len(report.metrics.touchdowns) >= 1
    assert report.metrics.touchdowns[0].runway_end_id == "WATER_DITCHING"
    assert sim.truth.alt_msl_ft >= 6200.0  # Touched down on 6,225 ft alpine lake surface!
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_phase8_live_console_scenarios_kgoo_ridge_efato_and_ksjc_skyline_ils() -> None:
    """Verify Phase 8 Live Console scenarios run end-to-end with 0 violations (and XC timeout scales)."""
    from leftseat.core.geo import distance_m
    from leftseat.server.session import SimulationSession

    # 1. Sierra Ridge-Shadowed Glide Solver (KGOO 3,152 ft) -> dead-stick landing on KGOO RWY 25
    sess_kgoo = SimulationSession("ridge_shadow_efato_kgoo")
    for _ in range(int(360 * 60)):
        sess_kgoo.step_once(force=True)
        if sess_kgoo.pilot.last_status in (Status.SUCCESS, Status.FAILURE):
            break
    rep_kgoo = sess_kgoo.examiner.finalize()
    assert sess_kgoo.pilot.last_status == Status.SUCCESS
    assert sess_kgoo.pilot.bb.outcome == "DEAD_STICK_LANDING_SAFE"
    assert rep_kgoo.metrics.landed_on_runway
    assert rep_kgoo.metrics.touchdowns[0].runway_end_id == "25"
    assert rep_kgoo.passed, rep_kgoo.summary()
    assert len(rep_kgoo.violations) == 0
    sol = sess_kgoo.pilot.glide_solver.last_solution
    assert sol is not None and len(sol.footprint_ring_latlon) == 36
    rings = [
        distance_m(sess_kgoo.sim.truth.lat_deg, sess_kgoo.sim.truth.lon_deg, la, lo)
        for la, lo in sol.footprint_ring_latlon
    ]
    assert max(rings) > min(rings) * 1.35  # Foothill ridges visibly deform the glide ring

    # 2. San Jose ILS 30L over Downtown Skyline -> obstacle proximity audited, 0 violations
    sess_sjc = SimulationSession("ksjc_downtown_skyline_ils")
    for _ in range(int(560 * 60)):
        sess_sjc.step_once(force=True)
        if sess_sjc.pilot.last_status in (Status.SUCCESS, Status.FAILURE):
            break
    rep_sjc = sess_sjc.examiner.finalize()
    assert sess_sjc.pilot.last_status == Status.SUCCESS
    assert rep_sjc.metrics.landed_on_runway
    assert rep_sjc.metrics.touchdowns[0].runway_end_id == "30L"
    assert 50.0 < rep_sjc.metrics.min_obstacle_clearance_ft < 600.0
    assert rep_sjc.passed, rep_sjc.summary()
    assert len(rep_sjc.violations) == 0

    # 3. Long-range KSFO -> KTVL Sierra XC auto-scales mission timeout above 6,000 s
    sess_xc = SimulationSession("ksfo_to_ktvl_sierra_xc")
    assert sess_xc.pilot._effective_timeout_s >= 6000.0
