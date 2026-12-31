"""Phase 7 Extreme Scenario & Edge-Case Torture Checkride Suite.

22 headless checkride torture tests covering all 7 NorCal airports (KPAO, KSQL, KHAF,
KSJC, KLVK, KMRY, KTVL) strictly across the Zero-Cheat Hardware Boundary
(`AvionicsSensorBus` / `CockpitActuatorBus`) at 120 Hz JSBSim physics + 60 Hz autonomy,
audited by the independent ground-truth `CheckrideExaminer`.
"""

from __future__ import annotations

import math

import pytest

from leftseat.core.bus import AdsbTarget, FisbMetar, FuelSelector, MagnetoPosition
from leftseat.core.geo import distance_m
from leftseat.pilot.executive.bt import Status
from leftseat.pilot.executive.checklists import build_phase1_ground_mission_tree
from leftseat.pilot.executive.blackboard import PilotBlackboard
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.sim.atc_traffic import AtcEngine, TrafficAircraft, TrafficManager
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.truth import EnvironmentState, FaultConfig
from leftseat.sim.world import WeatherCell, WindModel, WorldModel


def test_blocked_static_port_climb_cruise_and_landing_checkride() -> None:
    """Blocked static port injected in climb from KPAO -> KHAF switches to GPS alt/VSI + synth IAS & lands cleanly."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=14.0, seed=704)
    kpao = world.airports["KPAO"]
    khaf = world.airports["KHAF"]
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=704, noise_scale=1.0, atc=atc)
    sim.reset_airborne(kpao.ref_lat_deg - 0.004, kpao.ref_lon_deg - 0.032, 2200.0, 88.0, 250.0, throttle=0.72)

    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=khaf,
        destination_runway_id="30",
        cruise_alt_msl_ft=3800.0,
        cruise_ias_kt=90.0,
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=1400.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        destination_airport=khaf,
        destination_runway_id="30",
        cruise_alt_msl_ft=3800.0,
        cruise_ias_kt=90.0,
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    injected = False

    def step_static(sensors, dt):
        nonlocal injected
        if (not injected) and sim.truth.sim_time_s >= 3.0:
            injected = True
            sim.faults.static_port_blocked = True
        return pilot.step(sensors, dt)

    sim.run_headless(step_static, max_sim_seconds=1500.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert injected
    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-8:]}"
    assert pilot.bb.static_port_fault_detected
    assert "STATIC_PORT_BLOCKED_GPS_ALT_ACTIVE" in pilot.bb.events
    assert not pilot.bb.pitot_fault_detected, "Pitot voter must not false-trip on blocked static port"
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_total_pitot_static_blockage_in_imc_ils_autoland() -> None:
    """Simultaneous pitot + static blockage in IMC on KSJC ILS 30L lands cleanly on synthetic IAS & GPS alt."""
    w_ref = WorldModel.norcal("KSJC")
    ksjc_ref = w_ref.airports["KSJC"]
    imc_cell = WeatherCell(
        name="SanJosePitotStaticImc",
        center_lat_deg=ksjc_ref.ref_lat_deg,
        center_lon_deg=ksjc_ref.ref_lon_deg,
        radius_nm=20.0,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.7,
        cloud_base_msl_ft=ksjc_ref.elevation_ft + 400.0,
        cloud_top_msl_ft=5000.0,
        visibility_sm=1.2,
    )
    world = WorldModel.norcal("KSJC", weather_cells=[imc_cell], oat_c=12.0, seed=702)
    ksjc = world.airports["KSJC"]
    rwy, thr, _ = ksjc.get_runway_by_end("30L")
    e0, n0 = rwy.enu_from_local("30L", -14000.0, 600.0, ksjc.ref_lat_deg, ksjc.ref_lon_deg)
    lat0, lon0 = ksjc.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(pitot_blocked=True, static_port_blocked=False),
        seed=702,
        noise_scale=1.0,
        atc=atc,
    )
    sim.reset_airborne(lat0, lon0, 2400.0, 96.0, (thr.heading_true_deg - 15.0) % 360.0, throttle=0.45)
    pilot = GateToGatePilot(
        airport=ksjc,
        runway_end_id="30L",
        destination_airport=ksjc,
        destination_runway_id="30L",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        force_ils_approach=True,
    )
    examiner = CheckrideExaminer(
        airport=ksjc,
        target_runway_id="30L",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    static_injected = False

    def step_pitot_static(sensors, dt):
        nonlocal static_injected
        # Pitot freezes first at 96 kt, slows on approach -> pitot voter trips, then static port freezes too
        if (not static_injected) and pilot.bb.pitot_fault_detected and sim.truth.sim_time_s >= 6.0:
            static_injected = True
            sim.faults.static_port_blocked = True
        return pilot.step(sensors, dt)

    sim.run_headless(step_pitot_static, max_sim_seconds=600.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert static_injected
    assert pilot.last_status == Status.SUCCESS, f"events={pilot.bb.events[-8:]}"
    assert pilot.bb.static_port_fault_detected
    assert pilot.bb.pitot_fault_detected
    assert pilot.bb.ils_loc_captured
    assert pilot.bb.ils_gs_captured
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_kmry_monterey_triple_fault_imc_crosswind_ils_autoland() -> None:
    """KMRY ILS 10R in IMC + 10 kt crosswind + turbulence with Vacuum, Pitot, and Alternator failed."""
    base_w = WorldModel.norcal("KMRY")
    kmry_ref = base_w.airports["KMRY"]
    _, thr10r, _ = kmry_ref.get_runway_by_end("10R")
    wind = WindModel.crosswind_for_runway(
        thr10r.heading_true_deg, crosswind_kt=10.0, gust_kt=3.0, from_right=True, headwind_kt=2.0, seed=703
    )
    imc_cell = WeatherCell(
        name="MontereyMarineLayer",
        center_lat_deg=kmry_ref.ref_lat_deg,
        center_lon_deg=kmry_ref.ref_lon_deg,
        radius_nm=20.0,
        wind=wind,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.5,
        cloud_base_msl_ft=kmry_ref.elevation_ft + 350.0,
        cloud_top_msl_ft=4500.0,
        visibility_sm=1.2,
    )
    world = WorldModel.norcal(
        "KMRY", wind=wind, weather_cells=[imc_cell], oat_c=12.0, turbulence_intensity=0.30, seed=703
    )
    kmry = world.airports["KMRY"]
    rwy, thr, _ = kmry.get_runway_by_end("10R")
    e0, n0 = rwy.enu_from_local("10R", -14000.0, 600.0, kmry.ref_lat_deg, kmry.ref_lon_deg)
    lat0, lon0 = kmry.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(vacuum_pump_failed=True, pitot_blocked=True, alternator_failed=True),
        seed=703,
        noise_scale=1.0,
        atc=atc,
    )
    sim.reset_airborne(lat0, lon0, 2500.0, 88.0, thr.heading_true_deg, throttle=0.65)
    pilot = GateToGatePilot(
        airport=kmry,
        runway_end_id="10R",
        destination_airport=kmry,
        destination_runway_id="10R",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        force_ils_approach=True,
    )
    examiner = CheckrideExaminer(
        airport=kmry,
        target_runway_id="10R",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    sim.run_headless(pilot.step, max_sim_seconds=600.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"events={pilot.bb.events[-10:]}"
    assert pilot.bb.vacuum_fault_detected
    assert pilot.bb.partial_panel_active
    assert pilot.bb.pitot_fault_detected
    assert pilot.bb.alternator_failed_detected
    assert pilot.bb.electrical_load_shed_active
    assert pilot.bb.ils_loc_captured
    assert pilot.bb.ils_gs_captured
    assert report.metrics.landed_on_runway
    assert report.metrics.touchdowns[0].runway_end_id == "10R"
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_pacific_ocean_emergency_water_ditching_poh_checkride() -> None:
    """Engine failure offshore west of KHAF beyond land glide range executes C172P POH into-wind ditching."""
    wind = WindModel(wind_from_true_deg=290.0, speed_kt=10.0, gust_kt=2.0, seed=701)
    world = WorldModel.norcal("KHAF", wind=wind, oat_c=14.0, seed=701)
    khaf = world.airports["KHAF"]
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(engine_seized=True),
        seed=701,
        noise_scale=1.0,
        atc=atc,
    )
    sim.reset_airborne(37.5134, -122.6512, 1800.0, 85.0, 270.0, throttle=0.0)
    pilot = GateToGatePilot(
        airport=khaf,
        runway_end_id="30",
        destination_airport=khaf,
        destination_runway_id="30",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=khaf,
        target_runway_id="30",
        require_gate_to_gate=False,
        emergency_mode=True,
        terrain=world.terrain,
        alternate_airports=world.airports,
    )

    sim.run_headless(pilot.step, max_sim_seconds=360.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-8:]}"
    assert pilot.bb.outcome == "WATER_DITCHING_SAFE"
    assert pilot.bb.water_ditching_active
    assert "WATER_DITCHING_TOUCHDOWN_SAFE" in pilot.bb.events
    assert sim.actuators.flaps_detent_deg == 30
    assert sim.actuators.mixture == 0.0
    assert sim.actuators.fuel_selector == FuelSelector.OFF
    assert sim.actuators.magneto_switch == MagnetoPosition.OFF
    assert not sim.actuators.master_bat
    assert not sim.actuators.master_alt
    assert len(report.metrics.touchdowns) >= 1
    assert report.metrics.touchdowns[0].runway_end_id == "WATER_DITCHING"
    assert report.metrics.touchdowns[0].sink_rate_fpm < 350.0
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_inoperable_flaps_stuck_up_no_flap_crosswind_landing() -> None:
    """Inoperable flaps stuck at 0 deg in KPAO 8 kt crosswind adapts speed/flare/braking and lands safely."""
    base_w = WorldModel.norcal("KPAO")
    _, thr31, _ = base_w.airports["KPAO"].get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(
        thr31.heading_true_deg, crosswind_kt=8.0, gust_kt=2.0, from_right=True, headwind_kt=2.0, seed=705
    )
    world = WorldModel.norcal("KPAO", wind=wind, oat_c=15.0, seed=705)
    kpao = world.airports["KPAO"]
    rwy, _, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", 250.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    sim = C172PSimulation(world=world, faults=FaultConfig(flaps_inoperable=True), seed=705, noise_scale=1.0)
    sim.reset_airborne(lat0, lon0, kpao.elevation_ft + 1000.0, 86.0, (thr31.heading_true_deg + 180.0) % 360.0)
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    sim.run_headless(pilot.step, max_sim_seconds=450.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"events={pilot.bb.events[-8:]}"
    assert pilot.bb.flaps_inoperable_detected
    assert sim.truth.flaps_deg < 1.0
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_inoperable_flaps_stuck_down_30deg_go_around_vfe_envelope_protection() -> None:
    """Flaps jammed at 30 deg with a go-around on first final stays strictly below 85 KIAS Vfe and lands safely."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=706)
    kpao = world.airports["KPAO"]
    rwy, thr31, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", 250.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    sim = C172PSimulation(world=world, faults=FaultConfig(flaps_inoperable=True), seed=706, noise_scale=1.0)
    sim.reset_airborne(
        lat0,
        lon0,
        kpao.elevation_ft + 1000.0,
        70.0,
        (thr31.heading_true_deg + 180.0) % 360.0,
        flaps_deg=30.0,
        throttle=0.65,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
        mission_timeout_s=1000.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    e_inc, n_inc = rwy.enu_from_local("31", 120.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat_inc, lon_inc = kpao.enu_to_latlon(e_inc, n_inc)
    intruder = AdsbTarget(
        "A99999", "N911RW", lat_inc, lon_inc, kpao.elevation_ft + 4.0, 2.0, thr31.heading_true_deg, 0.0, True
    )

    def step_stuck_flaps(sensors, dt):
        if pilot.bb.go_around_count == 0 and "PATTERN_TURNING_FINAL_RWY_31" in pilot.bb.events:
            sim.adsb_targets = (intruder,)
        else:
            sim.adsb_targets = ()
        return pilot.step(sensors, dt)

    sim.run_headless(step_stuck_flaps, max_sim_seconds=800.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"events={pilot.bb.events[-8:]}"
    assert pilot.bb.go_around_count >= 1
    assert pilot.bb.flaps_inoperable_detected
    assert sim.truth.flaps_deg >= 29.0
    assert report.metrics.max_flaps30_ias_kt <= 85.0
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert len(report.violations) == 0


@pytest.mark.parametrize(
    "case_name,ail_in,ele_in,rud_in,thr_in,seed",
    [
        ("power_off_deep_stall", 0.0, 0.80, 0.0, 0.0, 707),
        ("accelerated_banked_stall", 0.45, 0.85, -0.25, 0.25, 717),
    ],
)
def test_deep_aerodynamic_stall_recovery_power_off_and_accelerated_banked(
    case_name: str,
    ail_in: float,
    ele_in: float,
    rud_in: float,
    thr_in: float,
    seed: int,
) -> None:
    """Autonomous stall/upset recovery from power-off and banked accelerated stalls without spin or secondary stall."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=seed)
    kpao = world.airports["KPAO"]
    sim = C172PSimulation(world=world, seed=seed, noise_scale=1.0)
    sim.reset_airborne(37.46, -122.15, 3800.0, 62.0, 250.0, pitch_deg=8.0, roll_deg=0.0, throttle=thr_in)
    pilot = GateToGatePilot(
        airport=kpao,
        destination_airport=world.airports["KHAF"],
        runway_end_id="31",
        destination_runway_id="30",
        cruise_alt_msl_ft=3800.0,
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        destination_airport=world.airports["KHAF"],
        destination_runway_id="30",
        require_gate_to_gate=False,
        emergency_mode=True,
        ignore_initial_stall_s=5.5,
    )

    # Induce a true sustained deep aerodynamic stall before handing off to autonomous stall protection
    stall_act = sim.actuators
    stall_act.aileron = ail_in
    stall_act.elevator = ele_in
    stall_act.rudder = rud_in
    stall_act.throttle = thr_in
    for _ in range(150):  # 2.5 s stall entry
        sim.step_pilot_cycle(stall_act, examiner=examiner, pilot_phase="ManualTakeover")
        pilot.step_manual_shadow(sim.sensors, stall_act, sim.pilot_dt)
        if sim.sensors.stall_warning_horn and sim.truth.ias_true_kt < 47.0:
            break
    # Keep holding stall 0.5 s deeper so stall warning + high pitch/low speed persist cleanly
    for _ in range(30):
        sim.step_pilot_cycle(stall_act, examiner=examiner, pilot_phase="ManualTakeover")
        pilot.step_manual_shadow(sim.sensors, stall_act, sim.pilot_dt)

    min_alt_ft = sim.truth.alt_msl_ft
    recovered_t: float | None = None
    roll_at_recovery: float | None = None

    def step_stall(sensors, dt):
        nonlocal min_alt_ft, recovered_t, roll_at_recovery
        min_alt_ft = min(min_alt_ft, sim.truth.alt_msl_ft)
        act, done = pilot.step(sensors, dt)
        if recovered_t is None and "UNUSUAL_ATTITUDE_RECOVERED" in pilot.bb.events:
            recovered_t = sim.truth.sim_time_s
            roll_at_recovery = abs(sim.truth.roll_deg)
        return act, done

    sim.run_headless(step_stall, max_sim_seconds=25.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert "AUTO_STALL_UPSET_RECOVERY_ENGAGED" in pilot.bb.events, f"[{case_name}] events={pilot.bb.events}"
    assert "UNUSUAL_ATTITUDE_RECOVERED" in pilot.bb.events, f"[{case_name}] events={pilot.bb.events}"
    assert not pilot.unusual_attitude_recovery_active
    assert (3800.0 - min_alt_ft) < 550.0, f"[{case_name}] Excessive altitude loss: {3800.0 - min_alt_ft:.1f} ft"
    assert roll_at_recovery is not None and roll_at_recovery < 12.0
    assert abs(sim.truth.roll_deg) <= 26.0
    assert sim.truth.ias_true_kt >= 65.0
    assert report.metrics.max_load_factor_g <= 3.80
    assert report.metrics.min_load_factor_g >= -1.52
    assert report.passed, f"[{case_name}] {report.summary()}"


def test_microburst_wind_shear_on_final_escape_and_resequence_landing() -> None:
    """1,050 fpm microburst downdraft + tailwind shear on KPAO RWY 31 final triggers WIND_SHEAR_ESCAPE and safe landing."""
    base_w = WorldModel.norcal("KPAO")
    kpao_ref = base_w.airports["KPAO"]
    rwy_mb, thr_mb, _ = kpao_ref.get_runway_by_end("31")
    e_mb, n_mb = rwy_mb.enu_from_local("31", -950.0, 0.0, kpao_ref.ref_lat_deg, kpao_ref.ref_lon_deg)
    lat_mb, lon_mb = kpao_ref.enu_to_latlon(e_mb, n_mb)

    mb_cell = WeatherCell(
        name="FinalMicroburstKPAO",
        center_lat_deg=lat_mb,
        center_lon_deg=lon_mb,
        radius_nm=0.75,
        wind=WindModel(wind_from_true_deg=(thr_mb.heading_true_deg + 180.0) % 360.0, speed_kt=15.0, gust_kt=6.0, seed=708),
        oat_sl_c=18.0,
        dewpoint_sl_c=16.5,
        cloud_base_msl_ft=kpao_ref.elevation_ft + 1200.0,
        cloud_top_msl_ft=5000.0,
        visibility_sm=3.0,
        turbulence_intensity=0.70,
        precipitation=True,
        downdraft_fpm=1050.0,
    )
    world = WorldModel.norcal("KPAO", weather_cells=[mb_cell], oat_c=18.0, seed=708)
    kpao = world.airports["KPAO"]
    rwy, thr, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", 250.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    sim = C172PSimulation(world=world, seed=708, noise_scale=1.0)
    sim.reset_airborne(lat0, lon0, kpao.elevation_ft + 1000.0, 86.0, (thr.heading_true_deg + 180.0) % 360.0)
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
        max_go_arounds=3,
        mission_timeout_s=1200.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    cleared_mb = False

    def step_mb(sensors, dt):
        nonlocal cleared_mb
        # Microburst cell dissipates after the aircraft successfully executes wind-shear escape
        if (not cleared_mb) and pilot.bb.go_around_count >= 1 and sim.truth.alt_agl_ft >= 420.0:
            cleared_mb = True
            world.weather_cells.clear()
        return pilot.step(sensors, dt)

    sim.run_headless(step_mb, max_sim_seconds=900.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"events={pilot.bb.events[-10:]}"
    assert pilot.bb.go_around_count >= 1
    assert pilot.bb.wind_shear_escape_triggered or pilot.bb.last_go_around_reason == "WIND_SHEAR_ESCAPE"
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_gust_balked_landing_go_around_and_second_attempt_success() -> None:
    """Sudden severe lateral/updraft gust on short final triggers BALKED_LANDING_GUST go-around & clean 2nd landing."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=709)
    kpao = world.airports["KPAO"]
    rwy, thr, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", 250.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    sim = C172PSimulation(world=world, seed=709, noise_scale=1.0)
    sim.reset_airborne(lat0, lon0, kpao.elevation_ft + 1000.0, 86.0, (thr.heading_true_deg + 180.0) % 360.0)
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
        max_go_arounds=3,
        mission_timeout_s=1500.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    gust_injected = False
    gust_cleared = False

    def step_gust(sensors, dt):
        nonlocal gust_injected, gust_cleared
        if (
            (not gust_injected)
            and pilot.bb.phase == "ApproachAndLanding"
            and (not sim.truth.weight_on_wheels)
            and sim.truth.alt_agl_ft <= 120.0
        ):
            gust_injected = True
            # Sudden updraft/tailwind gust cell at threshold balloons flare (> +320 fpm) -> BALKED_LANDING_GUST
            world.weather_cells.append(
                WeatherCell(
                    name="ShortFinalGustKPAO",
                    center_lat_deg=thr.lat_deg,
                    center_lon_deg=thr.lon_deg,
                    radius_nm=1.2,
                    wind=WindModel(
                        wind_from_true_deg=(thr.heading_true_deg + 180.0) % 360.0,
                        speed_kt=14.0,
                        gust_kt=5.0,
                        seed=709,
                    ),
                    downdraft_fpm=-950.0,
                )
            )
        if gust_injected and (not gust_cleared) and pilot.bb.go_around_count >= 1 and sim.truth.alt_agl_ft >= 320.0:
            gust_cleared = True
            world.weather_cells.clear()
            world.wind = WindModel.crosswind_for_runway(
                thr.heading_true_deg, crosswind_kt=8.0, gust_kt=2.0, from_right=True, headwind_kt=2.0, seed=709
            )
        return pilot.step(sensors, dt)

    sim.run_headless(step_gust, max_sim_seconds=1400.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert gust_injected
    assert pilot.last_status == Status.SUCCESS, f"events={pilot.bb.events[-10:]}"
    assert pilot.bb.go_around_count >= 1
    assert pilot.bb.last_go_around_reason in (
        "BALKED_LANDING_GUST",
        "LONG_FLOAT_BALKED_LANDING",
        "EXCESSIVE_CROSSWIND_LIMIT",
    )
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_excessive_crosswind_gale_aborts_landing_and_diverts_to_wind_aligned_runway() -> None:
    """22 kt beam crosswind gale on KPAO RWY 31 triggers go-around and wind diversion to aligned KLVK RWY 07L."""
    base_w = WorldModel.norcal("KPAO")
    _, thr31, _ = base_w.airports["KPAO"].get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(
        thr31.heading_true_deg, crosswind_kt=22.0, gust_kt=5.0, from_right=True, headwind_kt=2.0, seed=710
    )
    world = WorldModel.norcal("KPAO", wind=wind, oat_c=16.0, seed=710)
    kpao = world.airports["KPAO"]
    rwy, _, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", 250.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=710, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, kpao.elevation_ft + 1000.0, 86.0, (thr31.heading_true_deg + 180.0) % 360.0)
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        stop_after_diversion_landing=True,
        mission_timeout_s=1800.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    sim.run_headless(pilot.step, max_sim_seconds=1600.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-10:]}"
    assert pilot.bb.outcome == "DIVERSION_LANDING_SAFE"
    assert pilot.bb.diversion_airport_icao == "KLVK"
    assert pilot.bb.diversion_runway_id in ("07L", "07R")
    assert any("WIND_DIVERSION_TO_KLVK" in e for e in pilot.bb.events)
    assert report.metrics.landed_on_runway
    assert report.metrics.touchdowns[0].runway_end_id in ("07L", "07R")
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_total_electrical_avionics_blackout_steam_gauge_no_flap_landing() -> None:
    """Depleted battery + failed alternator causes 0V total electrical blackout; lands no-flap on steam gauges."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=711)
    kpao = world.airports["KPAO"]
    rwy, thr31, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", 400.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    # Simulate total 0V electrical bus blackout (master battery & alternator bus lost)
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(alternator_failed=True),
        seed=711,
        noise_scale=1.0,
    )
    sim.reset_airborne(lat0, lon0, kpao.elevation_ft + 1000.0, 86.0, (thr31.heading_true_deg + 180.0) % 360.0)
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
        mission_timeout_s=800.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    saw_blackout = False

    def step_blackout(sensors, dt):
        nonlocal saw_blackout
        act, done = pilot.step(sensors, dt)
        if sim.truth.sim_time_s >= 2.0:
            act.master_bat = False
            act.master_alt = False
            act.avionics_master = False
        if (not sensors.avionics_powered) and sensors.bus_voltage_v < 10.0:
            saw_blackout = True
        return act, done

    sim.run_headless(step_blackout, max_sim_seconds=600.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert saw_blackout
    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-8:]}"
    assert pilot.bb.electrical_blackout_detected
    assert "ELECTRICAL_BLACKOUT_STEAM_GAUGES_ONLY" in pilot.bb.events
    assert "ELECTRICAL_BLACKOUT_STOPPED_SAFE" in pilot.bb.events
    assert sim.truth.flaps_deg < 2.0
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert len(report.violations) == 0


@pytest.mark.parametrize("stuck_trim_val", [0.45, -0.45])
def test_jammed_elevator_trim_nose_up_and_nose_down_landing(stuck_trim_val: float) -> None:
    """Elevator trim jammed nose-up (+0.45) and nose-down (-0.45) lands cleanly using primary elevator authority."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=712)
    kpao = world.airports["KPAO"]
    rwy, thr31, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", 250.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(elevator_trim_stuck=True, stuck_elevator_trim_value=stuck_trim_val),
        seed=712,
        noise_scale=1.0,
    )
    sim.reset_airborne(lat0, lon0, kpao.elevation_ft + 1000.0, 86.0, (thr31.heading_true_deg + 180.0) % 360.0)
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    sim.run_headless(pilot.step, max_sim_seconds=450.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"trim={stuck_trim_val}, events={pilot.bb.events[-8:]}"
    assert report.metrics.landed_on_runway
    assert report.passed, f"trim={stuck_trim_val}: {report.summary()}"
    assert len(report.violations) == 0


def test_inflight_single_magneto_failure_continues_safely_no_false_engine_out() -> None:
    """In-flight single magneto failure (right_mag_dead=True) must NOT trigger EngineOut or oil-loss diversion."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=713)
    kpao = world.airports["KPAO"]
    khaf = world.airports["KHAF"]
    sim = C172PSimulation(world=world, seed=713, noise_scale=1.0)
    sim.reset_airborne(kpao.ref_lat_deg - 0.004, kpao.ref_lon_deg - 0.032, 3500.0, 90.0, 250.0, throttle=0.70)

    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=khaf,
        destination_runway_id="30",
        cruise_alt_msl_ft=3500.0,
        cruise_ias_kt=88.0,
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
        mission_timeout_s=1600.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        destination_airport=khaf,
        destination_runway_id="30",
        require_gate_to_gate=False,
    )

    injected = False

    def step_mag(sensors, dt):
        nonlocal injected
        if (not injected) and sim.truth.sim_time_s >= 3.0:
            injected = True
            sim.faults.right_mag_dead = True
        return pilot.step(sensors, dt)

    sim.run_headless(step_mag, max_sim_seconds=1500.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert injected
    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-8:]}"
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert not pilot.bb.engine_failure_detected
    assert not pilot.bb.low_oil_pressure_inflight_detected
    assert report.metrics.landed_on_runway
    assert report.metrics.touchdowns[0].runway_end_id == "30"
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_poh_limit_15kt_gusty_crosswind_and_heavy_turbulence_gate_to_gate() -> None:
    """Full cold-and-dark gate-to-gate KPAO flight at 15 kt POH crosswind limit + 5 kt gusts + 0.65 turbulence."""
    base_w = WorldModel.norcal("KPAO")
    _, thr31, _ = base_w.airports["KPAO"].get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(
        thr31.heading_true_deg, crosswind_kt=15.0, gust_kt=5.0, from_right=True, headwind_kt=2.0, seed=714
    )
    world = WorldModel.norcal("KPAO", wind=wind, oat_c=17.0, turbulence_intensity=0.65, seed=714)
    kpao = world.airports["KPAO"]
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=714, noise_scale=1.0, atc=atc)
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        mission_timeout_s=1400.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        cruise_alt_msl_ft=kpao.elevation_ft + 1000.0,
        cruise_ias_kt=90.0,
        cruise_heading_true_deg=(thr31.heading_true_deg + 180.0) % 360.0,
        require_gate_to_gate=True,
    )

    sim.run_headless(pilot.step, max_sim_seconds=1300.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-8:]}"
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert report.metrics.took_off and report.metrics.landed_on_runway and report.metrics.shutdown_secured
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_high_speed_48kt_rto_short_runway_crosswind_abort() -> None:
    """High-speed 48 KIAS rejected takeoff on short 2,443 ft KPAO RWY 31 in 12 kt crosswind stops on runway."""
    base_w = WorldModel.norcal("KPAO")
    _, thr31, _ = base_w.airports["KPAO"].get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(
        thr31.heading_true_deg, crosswind_kt=12.0, gust_kt=3.0, from_right=True, headwind_kt=2.0, seed=715
    )
    world = WorldModel.norcal("KPAO", wind=wind, oat_c=16.0, seed=715)
    kpao = world.airports["KPAO"]
    rwy, _, _ = kpao.get_runway_by_end("31")
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=715, noise_scale=1.0)
    pilot = GateToGatePilot(airport=kpao, runway_end_id="31")
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        require_gate_to_gate=False,
    )

    injected = False

    def step_rto(sensors, dt):
        nonlocal injected
        if (not injected) and pilot.bb.phase == "TakeoffRoll" and sim.truth.ias_true_kt >= 48.0:
            injected = True
            sim.faults.engine_seized = True
        return pilot.step(sensors, dt)

    res = sim.run_headless(step_rto, max_sim_seconds=500.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert injected
    assert pilot.last_status == Status.SUCCESS
    assert pilot.bb.outcome == "ABORTED_TAKEOFF"
    assert pilot.bb.abort_reason == "TAKEOFF_ROLL_ENGINE_POWER_LOSS"
    assert "ABORTED_TAKEOFF_STOPPED" in pilot.bb.events
    assert not report.metrics.took_off
    assert report.metrics.shutdown_secured
    assert report.passed, report.summary()
    assert res.truth.weight_on_wheels
    assert res.truth.groundspeed_kt < 0.6

    along_m, cross_m = rwy.local_frame("31", res.truth.lat_deg, res.truth.lon_deg, kpao.ref_lat_deg, kpao.ref_lon_deg)
    assert 0.0 <= along_m < rwy.length_m
    assert abs(cross_m) < rwy.width_m * 0.5


@pytest.mark.parametrize("efato_agl_ft", [150.0, 450.0, 650.0])
def test_efato_altitude_spectrum_and_mountain_engine_out(efato_agl_ft: float) -> None:
    """EFATO at 150, 450, and 650 ft AGL at KSQL plus high-elevation KTVL mountain engine-out."""
    world = WorldModel.norcal("KSQL", wind=WindModel.calm(), oat_c=16.0, seed=716)
    ksql = world.airports["KSQL"]
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=716, noise_scale=1.0)
    pilot = GateToGatePilot(
        airport=ksql,
        runway_end_id="30",
        terrain=world.terrain,
        airports_catalog=world.airports,
    )
    examiner = CheckrideExaminer(
        airport=ksql,
        target_runway_id="30",
        require_gate_to_gate=False,
        emergency_mode=True,
        terrain=world.terrain,
        alternate_airports=world.airports,
    )

    injected = False

    def step_efato_spec(sensors, dt):
        nonlocal injected
        if (not injected) and (not sim.truth.weight_on_wheels) and sim.truth.alt_agl_ft >= efato_agl_ft:
            injected = True
            sim.faults.engine_seized = True
        return pilot.step(sensors, dt)

    sim.run_headless(step_efato_spec, max_sim_seconds=450.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert injected
    assert pilot.last_status == Status.SUCCESS, f"agl={efato_agl_ft}: events={pilot.bb.events[-8:]}"
    assert pilot.bb.outcome == "EFATO_LANDING_SAFE"
    assert pilot.bb.efato_triggered
    assert report.metrics.max_alpha_airborne_deg < 15.0
    assert report.metrics.touchdowns[0].sink_rate_fpm < 380.0
    assert report.passed, f"agl={efato_agl_ft}: {report.summary()}"

    # Also verify KTVL mountain engine-out at 1,100 ft AGL over Lake Tahoe Basin (once on first param)
    if efato_agl_ft == 450.0:
        w_tvl = WorldModel.norcal("KTVL", oat_c=20.0, seed=726)
        ktvl = w_tvl.airports["KTVL"]
        sim_tvl = C172PSimulation(world=w_tvl, seed=726, noise_scale=1.0)
        sim_tvl.reset_airborne(ktvl.ref_lat_deg, ktvl.ref_lon_deg, ktvl.elevation_ft + 1500.0, 82.0, 11.0, throttle=0.0)
        sim_tvl.faults.engine_seized = True
        pilot_tvl = GateToGatePilot(
            airport=ktvl,
            runway_end_id="18",
            terrain=w_tvl.terrain,
            airports_catalog=w_tvl.airports,
            start_airborne=True,
        )
        ex_tvl = CheckrideExaminer(
            airport=ktvl,
            target_runway_id="18",
            require_gate_to_gate=False,
            emergency_mode=True,
            terrain=w_tvl.terrain,
            alternate_airports=w_tvl.airports,
        )
        sim_tvl.run_headless(pilot_tvl.step, max_sim_seconds=450.0, examiner=ex_tvl, phase_fn=lambda: pilot_tvl.bb.phase)
        rep_tvl = ex_tvl.finalize()
        assert pilot_tvl.last_status == Status.SUCCESS
        assert pilot_tvl.bb.outcome in ("DEAD_STICK_LANDING_SAFE", "EFATO_LANDING_SAFE")
        assert rep_tvl.passed, rep_tvl.summary()


def test_off_field_emergency_strip_dead_stick_salinas_or_coyote() -> None:
    """Engine seizure over Coyote Valley agricultural corridor selects tagged emergency strip and lands safely."""
    world = WorldModel.norcal("KSJC", wind=WindModel.calm(), oat_c=16.0, seed=717)
    assert world.terrain is not None
    coyote = next(ef for ef in world.terrain.emergency_fields if ef.id == "EF_COYOTE_VALLEY")

    sim = C172PSimulation(world=world, faults=FaultConfig(engine_seized=True), seed=717, noise_scale=1.0)
    # 2.5 km south-southeast of EF_COYOTE_VALLEY at 2,100 ft MSL (~1,840 ft AGL) heading 325 toward the strip
    sim.reset_airborne(
        coyote.lat_deg - 0.020,
        coyote.lon_deg + 0.015,
        coyote.elevation_ft + 1800.0,
        75.0,
        325.0,
        throttle=0.0,
    )
    pilot = GateToGatePilot(
        airport=world.airports["KSJC"],
        runway_end_id="30L",
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=world.airports["KSJC"],
        target_runway_id="30L",
        require_gate_to_gate=False,
        emergency_mode=True,
        terrain=world.terrain,
        alternate_airports=world.airports,
    )

    sim.run_headless(pilot.step, max_sim_seconds=400.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"events={pilot.bb.events[-8:]}"
    assert pilot.bb.outcome == "DEAD_STICK_LANDING_SAFE"
    assert pilot.bb.emergency_landing_site_id is not None
    assert "EF_COYOTE_VALLEY" in pilot.bb.emergency_landing_site_id
    assert report.metrics.touchdowns[0].runway_end_id == "OFF_FIELD"
    assert report.metrics.touchdowns[0].sink_rate_fpm < 380.0
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_inflight_oil_pressure_loss_precautionary_diversion_to_seizure_cascade() -> None:
    """In-flight oil pump failure triggers precautionary diversion, then seamlessly hands off to dead-stick on seizure."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=718)
    kpao = world.airports["KPAO"]
    khaf = world.airports["KHAF"]
    ksql = world.airports["KSQL"]

    sim = C172PSimulation(world=world, seed=718, noise_scale=1.0)
    # Midway between KSQL and KPAO at 2,400 ft MSL so diversion runway is cleanly within glide upon seizure
    sim.reset_airborne(
        0.5 * (kpao.ref_lat_deg + ksql.ref_lat_deg),
        0.5 * (kpao.ref_lon_deg + ksql.ref_lon_deg) - 0.015,
        2400.0,
        90.0,
        310.0,
        throttle=0.68,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=khaf,
        destination_runway_id="30",
        cruise_alt_msl_ft=2400.0,
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        destination_airport=khaf,
        destination_runway_id="30",
        require_gate_to_gate=False,
        emergency_mode=True,
        terrain=world.terrain,
        alternate_airports=world.airports,
    )

    oil_failed = False
    seized = False
    t_oil_div: float | None = None

    def step_cascade(sensors, dt):
        nonlocal oil_failed, seized, t_oil_div
        if (not oil_failed) and sim.truth.sim_time_s >= 2.0:
            oil_failed = True
            sim.faults.oil_pump_failed = True
        if pilot.bb.low_oil_pressure_inflight_detected and t_oil_div is None:
            t_oil_div = sim.truth.sim_time_s
        if (not seized) and t_oil_div is not None and (sim.truth.sim_time_s - t_oil_div) >= 8.0:
            seized = True
            sim.faults.engine_seized = True
        return pilot.step(sensors, dt)

    sim.run_headless(step_cascade, max_sim_seconds=500.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert oil_failed and seized
    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-10:]}"
    assert pilot.bb.low_oil_pressure_inflight_detected
    assert "INFLIGHT_LOW_OIL_PRESSURE_PRECAUTIONARY_DIVERSION" in pilot.bb.events
    assert pilot.bb.engine_failure_detected
    assert pilot.bb.outcome in ("DEAD_STICK_LANDING_SAFE", "EFATO_LANDING_SAFE")
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_double_diversion_fog_gauntlet_with_ils_runway_incursion_missed_approach() -> None:
    """Coastal fog closes KHAF -> KSJC ILS 30L -> short-final runway incursion missed approach -> secondary fog closes KSJC -> KLVK ILS 25R."""
    w_ref = WorldModel.norcal("KPAO")
    khaf_ref = w_ref.airports["KHAF"]
    ksjc_ref = w_ref.airports["KSJC"]
    _, thr_sjc, _ = ksjc_ref.get_runway_by_end("30L")

    fog_khaf = WeatherCell(
        name="CoastalMarineFogKHAF",
        center_lat_deg=khaf_ref.ref_lat_deg,
        center_lon_deg=khaf_ref.ref_lon_deg,
        radius_nm=8.0,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.8,
        cloud_base_msl_ft=khaf_ref.elevation_ft + 200.0,
        cloud_top_msl_ft=2500.0,
        visibility_sm=0.5,
    )
    world = WorldModel.norcal("KPAO", weather_cells=[fog_khaf], oat_c=16.0, seed=719)
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=719, noise_scale=1.0, atc=atc)
    sim.reset_airborne(37.495, -122.34, 4500.0, 92.0, 275.0, throttle=0.68)

    pilot = GateToGatePilot(
        airport=world.airports["KPAO"],
        runway_end_id="31",
        destination_airport=world.airports["KHAF"],
        destination_runway_id="30",
        cruise_alt_msl_ft=4500.0,
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=3000.0,
    )
    examiner = CheckrideExaminer(
        airport=world.airports["KPAO"],
        target_runway_id="31",
        destination_airport=world.airports["KHAF"],
        destination_runway_id="30",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    incursion_injected = False
    fog_sjc_injected = False

    def step_double_div(sensors, dt):
        nonlocal incursion_injected, fog_sjc_injected
        if (
            (not incursion_injected)
            and pilot.bb.diversion_airport_icao == "KSJC"
            and distance_m(sim.truth.lat_deg, sim.truth.lon_deg, ksjc_ref.ref_lat_deg, ksjc_ref.ref_lon_deg) <= 3600.0
            and sim.truth.alt_agl_ft <= 500.0
        ):
            incursion_injected = True
            atc.traffic.add(
                TrafficAircraft.runway_intruder("A99999", "N911RW", ksjc_ref, "30L", along_m=140.0, hold_duration_s=35.0)
            )
        if incursion_injected and (not fog_sjc_injected) and pilot.bb.go_around_count >= 1 and sim.truth.alt_agl_ft >= 450.0:
            fog_sjc_injected = True
            world.weather_cells.append(
                WeatherCell(
                    name="SanJoseBelowMinFog",
                    center_lat_deg=ksjc_ref.ref_lat_deg,
                    center_lon_deg=ksjc_ref.ref_lon_deg,
                    radius_nm=10.0,
                    oat_sl_c=12.0,
                    dewpoint_sl_c=11.9,
                    cloud_base_msl_ft=ksjc_ref.elevation_ft + 50.0,
                    cloud_top_msl_ft=2500.0,
                    visibility_sm=0.1,
                )
            )
            sim._metar_cached = None
            sim._metar_cache_t = -10.0
        return pilot.step(sensors, dt)

    sim.run_headless(step_double_div, max_sim_seconds=2800.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert incursion_injected and fog_sjc_injected
    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-10:]}"
    assert pilot.bb.outcome == "DIVERSION_LANDING_SAFE"
    assert pilot.bb.go_around_count >= 1
    assert "DIVERSION_ALTERNATE_BELOW_ILS_MINIMUMS_KSJC" in pilot.bb.events
    assert pilot.bb.diversion_airport_icao == "KLVK"
    assert report.metrics.landed_on_runway
    assert report.metrics.touchdowns[0].runway_end_id == "25R"
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_low_fuel_single_tank_starvation_restart_and_landing() -> None:
    """Empty LEFT tank starvation triggers Fuel BOTH restart checklist, relights, and completes landing at KPAO."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=720)
    kpao = world.airports["KPAO"]
    rwy, thr31, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", 250.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    sim = C172PSimulation(world=world, seed=720, noise_scale=1.0)
    sim.reset_airborne(lat0, lon0, 2200.0, 88.0, (thr31.heading_true_deg + 180.0) % 360.0, throttle=0.65)
    sim.engine.fuel_left_gal = 0.0
    sim.engine.fuel_right_gal = 12.0
    sim.engine._header_fuel_gal = 0.0

    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
        mission_timeout_s=900.0,
    )
    pilot.bb.actuators.fuel_selector = FuelSelector.LEFT
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    sim.run_headless(pilot.step, max_sim_seconds=900.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"events={pilot.bb.events[-10:]}"
    assert pilot.bb.engine_restart_attempted
    assert pilot.bb.engine_restarted
    assert "RESUMING_POWERED_FLIGHT_AFTER_RESTART" in pilot.bb.events
    assert sim.actuators.fuel_selector == FuelSelector.BOTH
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_worst_case_ground_gauntlet_flooded_cold_carb_ice_fouled_mag_to_flight() -> None:
    """Cold +2 C flooded start + 75% carb ice + 80% fouled right mag clears all run-up faults and flies cleanly."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=2.0, seed=721)
    kpao = world.airports["KPAO"]
    _, thr31, _ = kpao.get_runway_by_end("31")
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        faults=FaultConfig(
            initial_primer_fuel_g=22.0,
            initial_carb_ice=0.75,
            initial_fouling_right=0.80,
        ),
        seed=721,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        mission_timeout_s=1500.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        cruise_alt_msl_ft=kpao.elevation_ft + 1000.0,
        cruise_ias_kt=90.0,
        cruise_heading_true_deg=(thr31.heading_true_deg + 180.0) % 360.0,
        require_gate_to_gate=True,
    )

    sim.run_headless(pilot.step, max_sim_seconds=1500.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-10:]}"
    assert pilot.bb.flooded_recovery_used
    assert pilot.bb.carb_ice_detected
    assert pilot.bb.burnoff_attempts >= 1
    assert pilot.bb.runup_passed
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert report.metrics.started_cold_and_dark
    assert report.metrics.avionics_on_during_crank_events == 0
    assert report.metrics.landed_on_runway
    assert report.metrics.shutdown_secured
    assert report.passed, report.summary()
    assert len(report.violations) == 0


def test_extreme_inverted_dive_compound_fault_and_ksjc_kmry_coastal_tour() -> None:
    """Verifies (1) >155 deg inverted dive + Vacuum + Pitot compound UA recovery, and (2) full ramp-to-ramp KSJC -> KMRY coastal tour."""
    # 1. Inverted (>155 deg roll) dive + Vacuum Pump failed + Pitot Blocked compound UA recovery
    w1 = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=722)
    kpao = w1.airports["KPAO"]
    sim1 = C172PSimulation(
        world=w1,
        faults=FaultConfig(vacuum_pump_failed=True, pitot_blocked=True),
        seed=722,
        noise_scale=1.0,
    )
    sim1.reset_airborne(37.46, -122.15, 4200.0, 95.0, 250.0, pitch_deg=-15.0, roll_deg=160.0, throttle=0.80)
    pilot1 = GateToGatePilot(
        airport=kpao,
        destination_airport=w1.airports["KHAF"],
        runway_end_id="31",
        destination_runway_id="30",
        cruise_alt_msl_ft=4200.0,
        terrain=w1.terrain,
        airports_catalog=w1.airports,
        start_airborne=True,
    )
    pilot1.step_manual_shadow(sim1.sensors, sim1.actuators, sim1.pilot_dt)
    ex1 = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        ignore_initial_stall_s=3.0,
    )
    # Run 3 s to spin up fault voters while holding upset, then arm/verify UA recovery
    for _ in range(90):
        sim1.step_pilot_cycle(sim1.actuators, examiner=ex1, pilot_phase="ManualTakeover")
        pilot1.step_manual_shadow(sim1.sensors, sim1.actuators, sim1.pilot_dt)
    ua_armed = pilot1.engage_from_manual(sim1.sensors, sim1.actuators)
    assert ua_armed
    sim1.run_headless(pilot1.step, max_sim_seconds=25.0, examiner=ex1, phase_fn=lambda: pilot1.bb.phase)
    rep1 = ex1.finalize()
    assert "UNUSUAL_ATTITUDE_RECOVERED" in pilot1.bb.events
    assert pilot1.bb.vacuum_fault_detected
    assert pilot1.bb.pitot_fault_detected
    assert abs(sim1.truth.roll_deg) < 20.0
    assert sim1.truth.alt_agl_ft > 1500.0
    assert rep1.metrics.max_load_factor_g <= 3.80
    assert rep1.metrics.min_load_factor_g >= -1.52
    assert rep1.passed, rep1.summary()

    # 2. Full ramp-to-ramp KSJC -> KMRY Class C coastal tour
    w2 = WorldModel.norcal("KSJC", wind=WindModel.calm(), oat_c=16.0, seed=723)
    ksjc = w2.airports["KSJC"]
    kmry = w2.airports["KMRY"]
    atc2 = AtcEngine(world=w2, traffic=TrafficManager(), player_callsign="N172LS")
    sim2 = C172PSimulation(world=w2, parking_node_id="PARK_1", seed=723, noise_scale=1.0, atc=atc2)
    pilot2 = GateToGatePilot(
        airport=ksjc,
        runway_end_id="30L",
        destination_airport=kmry,
        destination_runway_id="10R",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=5500.0,
        cruise_ias_kt=94.0,
        terrain=w2.terrain,
        airports_catalog=w2.airports,
        use_atc=True,
        mission_timeout_s=3600.0,
    )
    ex2 = CheckrideExaminer(
        airport=ksjc,
        target_runway_id="30L",
        parking_node_id="PARK_1",
        destination_airport=kmry,
        destination_runway_id="10R",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=5500.0,
        cruise_ias_kt=94.0,
        require_gate_to_gate=True,
        require_high_da_leaning=True,
    )
    sim2.run_headless(pilot2.step, max_sim_seconds=3500.0, examiner=ex2, phase_fn=lambda: pilot2.bb.phase)
    rep2 = ex2.finalize()

    assert pilot2.last_status == Status.SUCCESS, f"KSJC->KMRY phase={pilot2.bb.phase}, events={pilot2.bb.events[-10:]}"
    assert pilot2.bb.outcome == "FLIGHT_COMPLETE"
    assert pilot2.bb.cruise_mixture_leaned
    assert rep2.metrics.took_off and rep2.metrics.landed_on_runway and rep2.metrics.shutdown_secured
    assert rep2.metrics.touchdowns[0].runway_end_id == "10R"
    assert rep2.passed, rep2.summary()
    assert len(rep2.violations) == 0
