"""Phase 4 Headless Monte Carlo Torture Suite: "GA Accident-Killer" Emergency & Failure Checkrides.

All flights execute strictly across the Zero-Cheat Hardware Boundary (`AvionicsSensorBus` /
`CockpitActuatorBus`) at 120 Hz JSBSim physics + 60 Hz pilot executive, audited by the
independent ground-truth `CheckrideExaminer`:
1. EFATO at 350 ft AGL (4-condition Monte Carlo: calm, crosswind, headwind, tailwind ->
   zero stall/spin turnbacks, restart attempt, off-field securing checklist, safe touchdown)
2. High-Altitude Engine Failure: Dead-Stick Paved Runway Landing (2 Hz glide solver +
   S-turns + Flaps 30 + Forward Slip) AND Restartable In-Flight Fuel-Starvation Recovery
3. Coastal Fog VFR-into-IMC on KPAO -> KHAF -> Clean Diversion to KSJC ILS 30L w/ ATC
4. Vacuum Pump Failure in IMC + Partial-Panel KSJC ILS Autoland (multi-seed Monte Carlo)
5. Pitot Icing (Freezing Clouds), Permanent Pitot Blockage & In-Flight Carburetor Icing
6. Alternator Failure & Over-Voltage Relay Trip + Electrical Load-Shedding to Safe Landing
"""

from __future__ import annotations

import pytest

from leftseat.core.bus import FuelSelector, MagnetoPosition
from leftseat.pilot.executive.bt import Status
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.sim.atc_traffic import AtcEngine, TrafficManager
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.truth import FaultConfig
from leftseat.sim.world import WeatherCell, WindModel, WorldModel


@pytest.mark.parametrize(
    "case_name,seed,wind_fn",
    [
        ("calm", 411, lambda hdg: WindModel.calm()),
        (
            "crosswind_8kt",
            412,
            lambda hdg: WindModel.crosswind_for_runway(
                hdg, crosswind_kt=8.0, gust_kt=2.0, from_right=True, headwind_kt=2.0, seed=412
            ),
        ),
        (
            "headwind_10kt",
            413,
            lambda hdg: WindModel(wind_from_true_deg=hdg, speed_kt=10.0, gust_kt=2.0, seed=413),
        ),
        (
            "tailwind_5kt",
            414,
            lambda hdg: WindModel(
                wind_from_true_deg=(hdg + 180.0) % 360.0, speed_kt=5.0, gust_kt=1.0, seed=414
            ),
        ),
    ],
)
def test_efato_350ft_agl_monte_carlo_zero_stall_turnback(case_name: str, seed: int, wind_fn) -> None:
    """Injects seized engine at 350 ft AGL after KPAO RWY 31 takeoff across 4 wind conditions."""
    base_world = WorldModel.norcal("KPAO")
    _, thr31, _ = base_world.airports["KPAO"].get_runway_by_end("31")
    world = WorldModel.norcal("KPAO", wind=wind_fn(thr31.heading_true_deg), oat_c=15.0, seed=seed)
    kpao = world.airports["KPAO"]

    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=seed, noise_scale=1.0)
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    injected = False
    max_hdg_change_after_fail = 0.0
    fail_hdg = thr31.heading_true_deg

    def step_efato(sensors, dt):
        nonlocal injected, fail_hdg, max_hdg_change_after_fail
        if (not injected) and (not sim.truth.weight_on_wheels) and sim.truth.alt_agl_ft >= 350.0:
            injected = True
            fail_hdg = sim.truth.heading_true_deg
            sim.faults.engine_seized = True
        elif injected and (not sim.truth.weight_on_wheels):
            diff = abs(((sim.truth.heading_true_deg - fail_hdg + 180.0) % 360.0) - 180.0)
            max_hdg_change_after_fail = max(max_hdg_change_after_fail, diff)
        return pilot.step(sensors, dt)

    sim.run_headless(
        step_efato,
        max_sim_seconds=450.0,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
    report = examiner.finalize()

    assert injected, f"[{case_name}] EFATO never triggered"
    assert pilot.last_status == Status.SUCCESS, f"[{case_name}] phase={pilot.bb.phase}, events={pilot.bb.events[-8:]}"
    assert pilot.bb.outcome == "EFATO_LANDING_SAFE"
    assert pilot.bb.efato_triggered
    assert pilot.bb.efato_turnback_rejected
    assert pilot.bb.engine_restart_attempted
    assert max_hdg_change_after_fail < 65.0, f"[{case_name}] Attempted turnback! dHdg={max_hdg_change_after_fail:.1f}"
    assert report.passed, f"[{case_name}] {report.summary()}"
    assert report.metrics.max_alpha_airborne_deg < 15.0
    assert len(report.metrics.touchdowns) >= 1
    assert report.metrics.touchdowns[0].sink_rate_fpm < 380.0

    # POH Off-Field Forced-Landing Securing Checklist completed before/at touchdown
    assert sim.actuators.mixture == 0.0
    assert sim.actuators.fuel_selector == FuelSelector.OFF
    assert sim.actuators.magneto_switch == MagnetoPosition.OFF
    assert sim.actuators.flaps_detent_deg == 30
    assert not sim.actuators.master_bat
    assert not sim.actuators.master_alt


def test_high_altitude_engine_failure_dead_stick_runway_and_restartable_recovery() -> None:
    """Tests BOTH seized high-alt dead-stick runway glide (slip+flaps) AND restartable fuel recovery."""
    # 1. Seized engine at 3,200 ft MSL approaching KSJC -> 2 Hz glide solver + S-turns + slip + flaps -> PAVED RUNWAY!
    world = WorldModel.norcal("KSJC", oat_c=15.0, seed=420)
    ksjc = world.airports["KSJC"]
    rwy, thr, _ = ksjc.get_runway_by_end("30L")
    e0, n0 = rwy.enu_from_local("30L", -6500.0, -350.0, ksjc.ref_lat_deg, ksjc.ref_lon_deg)
    lat0, lon0 = ksjc.enu_to_latlon(e0, n0)

    sim = C172PSimulation(world=world, seed=420, noise_scale=1.0)
    sim.reset_airborne(lat0, lon0, 3200.0, 90.0, thr.heading_true_deg, throttle=0.65)
    pilot = GateToGatePilot(
        airport=ksjc,
        runway_end_id="30L",
        terrain=world.terrain,
        airports_catalog=world.airports,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=ksjc,
        target_runway_id="30L",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    injected = False

    def step_hi_alt(sensors, dt):
        nonlocal injected
        if (not injected) and sim.truth.sim_time_s >= 3.0:
            injected = True
            sim.faults.engine_seized = True
        return pilot.step(sensors, dt)

    sim.run_headless(
        step_hi_alt,
        max_sim_seconds=420.0,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
    report = examiner.finalize()

    assert injected
    assert pilot.last_status == Status.SUCCESS, f"events={pilot.bb.events[-8:]}"
    assert pilot.bb.outcome == "DEAD_STICK_LANDING_SAFE"
    assert pilot.bb.engine_restart_attempted
    assert pilot.bb.forward_slip_used
    assert len(pilot.bb.glide_footprint_ring) == 24
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert report.metrics.max_alpha_airborne_deg < 15.0
    assert report.metrics.touchdowns[0].sink_rate_fpm < 380.0

    # 2. Restartable in-flight engine failure (empty LEFT tank starvation -> POH restart switches BOTH & relights!)
    world2 = WorldModel.norcal("KPAO", oat_c=15.0, seed=421)
    kpao = world2.airports["KPAO"]
    sim2 = C172PSimulation(world=world2, seed=421, noise_scale=1.0)
    sim2.reset_airborne(kpao.ref_lat_deg, kpao.ref_lon_deg, 3500.0, 90.0, 324.0, throttle=0.65)
    sim2.engine.fuel_left_gal = 0.0
    sim2.engine.fuel_right_gal = 18.0
    sim2.engine._header_fuel_gal = 0.0

    pilot2 = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=world2.airports["KLVK"],
        destination_runway_id="25R",
        cruise_alt_msl_ft=3500.0,
        terrain=world2.terrain,
        airports_catalog=world2.airports,
        start_airborne=True,
    )
    pilot2.bb.actuators.fuel_selector = FuelSelector.LEFT
    examiner2 = CheckrideExaminer(kpao, target_runway_id="31", require_gate_to_gate=False)

    sim2.run_headless(
        pilot2.step,
        max_sim_seconds=45.0,
        examiner=examiner2,
        phase_fn=lambda: pilot2.bb.phase,
    )
    report2 = examiner2.finalize()

    assert pilot2.bb.engine_restart_attempted
    assert pilot2.bb.engine_restarted
    assert sim2.truth.engine_running
    assert sim2.truth.rpm >= 1600.0
    assert sim2.actuators.fuel_selector == FuelSelector.BOTH
    assert sim2.truth.avionics_on_during_crank_events == 0
    assert report2.passed, report2.summary()


def test_coastal_fog_vfr_into_imc_kpao_to_khaf_diverts_cleanly_to_ksjc_ils() -> None:
    """200 ft AGL / 0.5 SM coastal fog over KHAF triggers VFR-into-IMC escape & KSJC ILS 30L autoland."""
    world_ref = WorldModel.norcal("KPAO")
    khaf = world_ref.airports["KHAF"]
    fog_cell = WeatherCell(
        name="CoastalMarineFogKHAF",
        center_lat_deg=khaf.ref_lat_deg,
        center_lon_deg=khaf.ref_lon_deg,
        radius_nm=8.0,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.8,
        cloud_base_msl_ft=khaf.elevation_ft + 200.0,
        cloud_top_msl_ft=2500.0,
        visibility_sm=0.5,
    )
    world = WorldModel.norcal("KPAO", weather_cells=[fog_cell], oat_c=16.0, seed=430)
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=430, noise_scale=1.0, atc=atc)
    # Start cruising westbound over the Santa Cruz ridge toward KHAF at 4,500 ft MSL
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

    sim.run_headless(
        pilot.step,
        max_sim_seconds=1600.0,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-10:]}"
    assert pilot.bb.outcome == "DIVERSION_LANDING_SAFE"
    assert pilot.bb.weather_diversion_active
    assert pilot.bb.diversion_airport_icao == "KSJC"
    assert pilot.bb.ils_loc_captured
    assert pilot.bb.ils_gs_captured
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert len(report.violations) == 0

    td = report.metrics.touchdowns[0]
    assert td.runway_end_id in ("30L", "30R")
    assert abs(td.cross_m) < 3.0
    assert td.sink_rate_fpm < 250.0
    assert td.crab_deg < 3.0
    # Verify ATC NorCal Approach / KSJC radio contact
    assert any("KSJC" in e.phraseology or "APPROACH" in e.sender for e in pilot.radio.log)


@pytest.mark.parametrize("seed,offset_m", [(441, 1400.0), (442, -1200.0)])
def test_vacuum_pump_failure_in_imc_partial_panel_ils_autoland(seed: int, offset_m: float) -> None:
    """Injects vacuum pump failure in 400 ft IMC overcast; flies partial-panel KSJC ILS 30L to greaser."""
    world_ref = WorldModel.norcal("KSJC")
    ksjc_ref = world_ref.airports["KSJC"]
    imc_cell = WeatherCell(
        name="SanJoseImcOvercast",
        center_lat_deg=ksjc_ref.ref_lat_deg,
        center_lon_deg=ksjc_ref.ref_lon_deg,
        radius_nm=18.0,
        oat_sl_c=13.0,
        dewpoint_sl_c=12.6,
        cloud_base_msl_ft=ksjc_ref.elevation_ft + 400.0,
        cloud_top_msl_ft=5500.0,
        visibility_sm=1.5,
    )
    world = WorldModel.norcal("KSJC", weather_cells=[imc_cell], oat_c=13.0, seed=seed)
    ksjc = world.airports["KSJC"]
    rwy, thr, _ = ksjc.get_runway_by_end("30L")
    e0, n0 = rwy.enu_from_local("30L", -13500.0, offset_m, ksjc.ref_lat_deg, ksjc.ref_lon_deg)
    lat0, lon0 = ksjc.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(vacuum_pump_failed=True),
        seed=seed,
        noise_scale=1.0,
        atc=atc,
    )
    init_hdg = (thr.heading_true_deg + (-20.0 if offset_m > 0 else 20.0)) % 360.0
    sim.reset_airborne(lat0, lon0, 2100.0, 88.0, init_hdg, throttle=0.62)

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

    max_ai_tumble_deg = 0.0

    def step_obs(sensors, dt):
        nonlocal max_ai_tumble_deg
        max_ai_tumble_deg = max(
            max_ai_tumble_deg,
            abs(sensors.attitude_roll_deg - sim.truth.roll_deg),
        )
        return pilot.step(sensors, dt)

    sim.run_headless(
        step_obs,
        max_sim_seconds=560.0,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"seed={seed} events={pilot.bb.events[-8:]}"
    assert pilot.bb.vacuum_fault_detected
    assert pilot.bb.partial_panel_active
    assert max_ai_tumble_deg > 20.0  # Proves vacuum AI truly tumbled while LeftSeat flew partial panel!
    assert pilot.bb.ils_loc_captured
    assert pilot.bb.ils_gs_captured
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()
    assert len(report.violations) == 0

    td = report.metrics.touchdowns[0]
    assert td.runway_end_id == "30L"
    assert abs(td.cross_m) < 3.0
    assert td.sink_rate_fpm < 250.0
    assert td.crab_deg < 3.0


def test_pitot_icing_permanent_pitot_blockage_and_inflight_carb_icing() -> None:
    """Verifies natural pitot icing thaw, permanent pitot blockage survival, and severe carb-ice clearing."""
    # 1. Natural pitot icing in freezing visible moisture -> PITOT_BLOCKED -> Auto Pitot Heat -> Thaw & Recovery
    w1 = WorldModel.norcal("KPAO", oat_c=-3.0, seed=451)
    w1.visible_moisture = True
    kpao = w1.airports["KPAO"]
    sim1 = C172PSimulation(world=w1, seed=451, noise_scale=1.0)
    sim1.reset_airborne(kpao.ref_lat_deg, kpao.ref_lon_deg, 3000.0, 90.0, 324.0, throttle=0.65)
    sim1.instruments.pitot_ice_fraction = 0.92  # Frozen ram port entering climb

    pilot1 = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=w1.airports["KLVK"],
        destination_runway_id="25R",
        cruise_alt_msl_ft=4500.0,
        terrain=w1.terrain,
        airports_catalog=w1.airports,
        start_airborne=True,
    )
    ex1 = CheckrideExaminer(kpao, target_runway_id="31", require_gate_to_gate=False)
    sim1.run_headless(pilot1.step, max_sim_seconds=65.0, examiner=ex1, phase_fn=lambda: pilot1.bb.phase)
    rep1 = ex1.finalize()

    assert pilot1.bb.pitot_fault_detected
    assert "PITOT_HEAT_AUTO_ON" in pilot1.bb.events
    assert "PITOT_BLOCKED_RECOVERED" in pilot1.bb.events
    assert sim1.actuators.pitot_heat
    assert sim1.instruments.pitot_ice_fraction < 0.05
    assert not pilot1.estimator.state.pitot_blocked
    assert rep1.passed, rep1.summary()

    # 2. Permanent mechanical pitot blockage (pitot_blocked=True) during climb -> flies smoothly on synthetic IAS!
    w2 = WorldModel.norcal("KPAO", oat_c=15.0, seed=452)
    sim2 = C172PSimulation(world=w2, faults=FaultConfig(pitot_blocked=True), seed=452, noise_scale=1.0)
    sim2.reset_airborne(kpao.ref_lat_deg, kpao.ref_lon_deg, 2200.0, 86.0, 324.0, throttle=0.65)
    pilot2 = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=w2.airports["KLVK"],
        destination_runway_id="25R",
        cruise_alt_msl_ft=4000.0,
        terrain=w2.terrain,
        airports_catalog=w2.airports,
        start_airborne=True,
    )
    ex2 = CheckrideExaminer(kpao, target_runway_id="31", require_gate_to_gate=False)
    sim2.run_headless(pilot2.step, max_sim_seconds=75.0, examiner=ex2, phase_fn=lambda: pilot2.bb.phase)
    rep2 = ex2.finalize()

    assert pilot2.bb.pitot_fault_detected
    assert pilot2.estimator.state.pitot_blocked
    assert sim2.sensors.ias_kt > 110.0  # Raw pitot wildly wrong (altimeter effect!)
    assert 68.0 <= sim2.truth.ias_true_kt <= 92.0  # True airspeed safely controlled on synthetic IAS!
    assert rep2.passed, rep2.summary()

    # 3. Severe in-flight carburetor icing -> zero-cheat detection -> Carb Heat ON -> full clearing!
    w3 = WorldModel.norcal("KPAO", oat_c=8.0, dewpoint_c=7.2, seed=453)
    sim3 = C172PSimulation(world=w3, seed=453, noise_scale=1.0)
    sim3.reset_airborne(kpao.ref_lat_deg, kpao.ref_lon_deg, 3500.0, 90.0, 90.0, throttle=0.65)
    sim3.engine.carb_ice_fraction = 0.58
    pilot3 = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=w3.airports["KLVK"],
        destination_runway_id="25R",
        cruise_alt_msl_ft=3500.0,
        terrain=w3.terrain,
        airports_catalog=w3.airports,
        start_airborne=True,
    )
    ex3 = CheckrideExaminer(kpao, target_runway_id="31", require_gate_to_gate=False)
    sim3.run_headless(pilot3.step, max_sim_seconds=60.0, examiner=ex3, phase_fn=lambda: pilot3.bb.phase)
    rep3 = ex3.finalize()

    assert any("CARB_ICE_DETECTED" in e for e in pilot3.bb.events)
    assert sim3.engine.carb_ice_fraction < 0.08
    assert sim3.truth.engine_running
    assert rep3.passed, rep3.summary()


@pytest.mark.parametrize(
    "fault_kwarg",
    [{"alternator_failed": True}, {"alternator_overvoltage": True}],
)
def test_alternator_failure_and_overvoltage_electrical_load_shedding_to_landing(fault_kwarg: dict) -> None:
    """Verifies low-volts detection, ALT reset attempt, load-shedding (<11 A), and safe battery-powered landing."""
    world = WorldModel.norcal("KPAO", oat_c=15.0, seed=460)
    kpao = world.airports["KPAO"]
    rwy, thr, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", 800.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    sim = C172PSimulation(world=world, faults=FaultConfig(**fault_kwarg), seed=460, noise_scale=1.0)
    sim.reset_airborne(lat0, lon0, kpao.elevation_ft + 1000.0, 90.0, (thr.heading_true_deg + 180.0) % 360.0, throttle=0.62)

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
        alternate_airports=world.airports,
    )

    min_shed_load_a = 999.0

    def step_alt(sensors, dt):
        nonlocal min_shed_load_a
        act, done = pilot.step(sensors, dt)
        if pilot.bb.electrical_load_shed_active and not sim.truth.weight_on_wheels:
            min_shed_load_a = min(min_shed_load_a, sim.truth.total_load_a)
        return act, done

    sim.run_headless(step_alt, max_sim_seconds=450.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert pilot.bb.alternator_failed_detected
    assert pilot.bb.electrical_load_shed_active
    assert "ALTERNATOR_LOW_VOLTS_RESET_ATTEMPT" in pilot.bb.events
    assert "ALTERNATOR_FAILED_LOAD_SHED_ACTIVE" in pilot.bb.events
    assert min_shed_load_a < 11.0  # Shed from ~25-35 A down to ~9.2 A (base + TC + avionics)
    assert sim.truth.battery_soc > 0.80  # Battery cleanly preserved!
    assert report.metrics.landed_on_runway
    assert report.passed, report.summary()


def test_compound_vacuum_and_pitot_failure_plus_crosswind_partial_panel_ils() -> None:
    """Hardened compound IMC checkrides: (1) Vacuum + Pitot blocked together, (2) Partial-panel 12 kt gusty crosswind."""
    w_ref = WorldModel.norcal("KSJC")
    ksjc_ref = w_ref.airports["KSJC"]
    _, thr_ref, _ = ksjc_ref.get_runway_by_end("30L")

    # 1. Dual sensor failure: vacuum_pump_failed=True AND pitot_blocked=True in IMC on KSJC ILS 30L
    imc1 = WeatherCell(
        name="SanJoseImcDualFault",
        center_lat_deg=ksjc_ref.ref_lat_deg,
        center_lon_deg=ksjc_ref.ref_lon_deg,
        radius_nm=18.0,
        oat_sl_c=13.0,
        dewpoint_sl_c=12.6,
        cloud_base_msl_ft=ksjc_ref.elevation_ft + 400.0,
        cloud_top_msl_ft=5500.0,
        visibility_sm=1.5,
    )
    w1 = WorldModel.norcal("KSJC", weather_cells=[imc1], oat_c=13.0, seed=501)
    ksjc1 = w1.airports["KSJC"]
    rwy1, thr1, _ = ksjc1.get_runway_by_end("30L")
    e0, n0 = rwy1.enu_from_local("30L", -13500.0, 1200.0, ksjc1.ref_lat_deg, ksjc1.ref_lon_deg)
    lat0, lon0 = ksjc1.enu_to_latlon(e0, n0)

    sim1 = C172PSimulation(
        world=w1,
        faults=FaultConfig(vacuum_pump_failed=True, pitot_blocked=True),
        seed=501,
        noise_scale=1.0,
    )
    sim1.reset_airborne(lat0, lon0, 2200.0, 88.0, (thr1.heading_true_deg - 20.0) % 360.0, throttle=0.62)
    pilot1 = GateToGatePilot(
        airport=ksjc1,
        runway_end_id="30L",
        destination_airport=ksjc1,
        destination_runway_id="30L",
        terrain=w1.terrain,
        airports_catalog=w1.airports,
        start_airborne=True,
        force_ils_approach=True,
    )
    ex1 = CheckrideExaminer(
        airport=ksjc1,
        target_runway_id="30L",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=w1.airports,
    )
    sim1.run_headless(pilot1.step, max_sim_seconds=560.0, examiner=ex1, phase_fn=lambda: pilot1.bb.phase)
    rep1 = ex1.finalize()

    assert pilot1.last_status == Status.SUCCESS, f"events={pilot1.bb.events[-8:]}"
    assert pilot1.bb.vacuum_fault_detected
    assert pilot1.bb.pitot_fault_detected
    assert rep1.metrics.landed_on_runway
    assert rep1.passed, rep1.summary()
    assert rep1.metrics.touchdowns[0].sink_rate_fpm < 250.0
    assert abs(rep1.metrics.touchdowns[0].cross_m) < 3.0

    # 2. Partial-panel KSJC ILS 30L under 12 kt gusty crosswind
    wind2 = WindModel.crosswind_for_runway(
        thr_ref.heading_true_deg, crosswind_kt=12.0, gust_kt=4.0, from_right=True, headwind_kt=3.0, seed=502
    )
    w2 = WorldModel.norcal("KSJC", wind=wind2, weather_cells=[imc1], oat_c=13.0, seed=502)
    ksjc2 = w2.airports["KSJC"]
    sim2 = C172PSimulation(
        world=w2,
        faults=FaultConfig(vacuum_pump_failed=True),
        seed=502,
        noise_scale=1.0,
    )
    sim2.reset_airborne(lat0, lon0, 2200.0, 88.0, (thr1.heading_true_deg - 20.0) % 360.0, throttle=0.62)
    pilot2 = GateToGatePilot(
        airport=ksjc2,
        runway_end_id="30L",
        destination_airport=ksjc2,
        destination_runway_id="30L",
        terrain=w2.terrain,
        airports_catalog=w2.airports,
        start_airborne=True,
        force_ils_approach=True,
    )
    ex2 = CheckrideExaminer(
        airport=ksjc2,
        target_runway_id="30L",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=w2.airports,
    )
    sim2.run_headless(pilot2.step, max_sim_seconds=560.0, examiner=ex2, phase_fn=lambda: pilot2.bb.phase)
    rep2 = ex2.finalize()

    assert pilot2.last_status == Status.SUCCESS
    assert pilot2.bb.partial_panel_active
    assert rep2.metrics.landed_on_runway
    assert rep2.passed, rep2.summary()
    assert rep2.metrics.touchdowns[0].sink_rate_fpm < 250.0
    assert abs(rep2.metrics.touchdowns[0].cross_m) < 3.0


def test_ktvl_high_da_mountain_efato_no_reciprocal_turnback() -> None:
    """High-elevation KTVL (6,268 ft MSL, OAT 22 C) EFATO at 350 ft AGL rejects reciprocal RWY 36 & lands safely."""
    world = WorldModel.norcal("KTVL", oat_c=22.0, seed=504)
    ktvl = world.airports["KTVL"]
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=504, noise_scale=1.0)
    pilot = GateToGatePilot(
        airport=ktvl,
        runway_end_id="18",
        terrain=world.terrain,
        airports_catalog=world.airports,
    )
    examiner = CheckrideExaminer(
        airport=ktvl,
        target_runway_id="18",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    injected = False
    fail_hdg = 0.0
    max_dhdg = 0.0

    def step_ktvl(sensors, dt):
        nonlocal injected, fail_hdg, max_dhdg
        if (not injected) and (not sim.truth.weight_on_wheels) and sim.truth.alt_agl_ft >= 350.0:
            injected = True
            fail_hdg = sim.truth.heading_true_deg
            sim.faults.engine_seized = True
        elif injected and (not sim.truth.weight_on_wheels):
            d = abs(((sim.truth.heading_true_deg - fail_hdg + 180.0) % 360.0) - 180.0)
            max_dhdg = max(max_dhdg, d)
        return pilot.step(sensors, dt)

    sim.run_headless(step_ktvl, max_sim_seconds=850.0, examiner=examiner, phase_fn=lambda: pilot.bb.phase)
    report = examiner.finalize()

    assert injected
    assert pilot.last_status == Status.SUCCESS, f"events={pilot.bb.events[-8:]}"
    assert pilot.bb.outcome == "EFATO_LANDING_SAFE"
    assert pilot.bb.emergency_landing_site_id != "KTVL_RWY_36"
    assert max_dhdg < 45.0, f"Unexpected turnback at KTVL: dHdg={max_dhdg:.1f}"
    assert report.passed, report.summary()
    assert report.metrics.touchdowns[0].sink_rate_fpm < 380.0


def test_secondary_alternate_rediversion_and_restart_during_imc_diversion() -> None:
    """Verifies (1) KSJC below ILS minimums -> re-diverts to KLVK ILS, and (2) engine restart preserves IMC diversion."""
    w_ref = WorldModel.norcal("KPAO")
    khaf = w_ref.airports["KHAF"]
    ksjc = w_ref.airports["KSJC"]

    # 1. Both KHAF and KSJC below minimums -> rejects KSJC on FIS-B METAR and lands KLVK ILS 25R!
    fog_khaf = WeatherCell(
        name="FogKHAF",
        center_lat_deg=khaf.ref_lat_deg,
        center_lon_deg=khaf.ref_lon_deg,
        radius_nm=8.0,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.8,
        cloud_base_msl_ft=khaf.elevation_ft + 150.0,
        cloud_top_msl_ft=2500.0,
        visibility_sm=0.4,
    )
    fog_ksjc = WeatherCell(
        name="FogKSJC",
        center_lat_deg=ksjc.ref_lat_deg,
        center_lon_deg=ksjc.ref_lon_deg,
        radius_nm=10.0,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.8,
        cloud_base_msl_ft=ksjc.elevation_ft + 50.0,
        cloud_top_msl_ft=2500.0,
        visibility_sm=0.1,
    )
    w1 = WorldModel.norcal("KPAO", weather_cells=[fog_khaf, fog_ksjc], oat_c=16.0, seed=509)
    sim1 = C172PSimulation(world=w1, seed=509, noise_scale=1.0)
    sim1.reset_airborne(37.495, -122.34, 4500.0, 92.0, 275.0, throttle=0.68)
    pilot1 = GateToGatePilot(
        airport=w1.airports["KPAO"],
        runway_end_id="31",
        destination_airport=w1.airports["KHAF"],
        destination_runway_id="30",
        cruise_alt_msl_ft=4500.0,
        terrain=w1.terrain,
        airports_catalog=w1.airports,
        start_airborne=True,
    )
    ex1 = CheckrideExaminer(
        airport=w1.airports["KPAO"],
        target_runway_id="31",
        destination_airport=w1.airports["KHAF"],
        destination_runway_id="30",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=w1.airports,
    )
    sim1.run_headless(pilot1.step, max_sim_seconds=2200.0, examiner=ex1, phase_fn=lambda: pilot1.bb.phase)
    rep1 = ex1.finalize()

    assert pilot1.last_status == Status.SUCCESS, f"events={pilot1.bb.events[-10:]}"
    assert "DIVERSION_ALTERNATE_BELOW_ILS_MINIMUMS_KSJC" in pilot1.bb.events
    assert pilot1.bb.diversion_airport_icao == "KLVK"
    assert rep1.metrics.landed_on_runway
    assert rep1.passed, rep1.summary()

    # 2. Fuel starvation & restart mid-IMC-diversion -> must resume KSJC ILS (never drop back into KHAF fog!)
    w2 = WorldModel.norcal("KPAO", weather_cells=[fog_khaf], oat_c=16.0, seed=508)
    sim2 = C172PSimulation(world=w2, seed=508, noise_scale=1.0)
    sim2.reset_airborne(37.495, -122.34, 4500.0, 92.0, 275.0, throttle=0.68)
    pilot2 = GateToGatePilot(
        airport=w2.airports["KPAO"],
        runway_end_id="31",
        destination_airport=w2.airports["KHAF"],
        destination_runway_id="30",
        cruise_alt_msl_ft=4500.0,
        terrain=w2.terrain,
        airports_catalog=w2.airports,
        start_airborne=True,
    )
    ex2 = CheckrideExaminer(
        airport=w2.airports["KPAO"],
        target_runway_id="31",
        destination_airport=w2.airports["KHAF"],
        destination_runway_id="30",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=w2.airports,
    )
    starved = False

    def step_div_restart(sensors, dt):
        nonlocal starved
        if (not starved) and pilot2.bb.weather_diversion_active and sim2.truth.sim_time_s > 20.0:
            starved = True
            sim2.engine.fuel_left_gal = 0.0
            sim2.engine._header_fuel_gal = 0.0
            pilot2.bb.actuators.fuel_selector = FuelSelector.LEFT
        return pilot2.step(sensors, dt)

    sim2.run_headless(step_div_restart, max_sim_seconds=1600.0, examiner=ex2, phase_fn=lambda: pilot2.bb.phase)
    rep2 = ex2.finalize()

    assert starved
    assert pilot2.bb.engine_restarted
    assert "RESUMING_DIVERSION_AFTER_ENGINE_RESTART" in pilot2.bb.events
    assert pilot2.last_status == Status.SUCCESS
    assert pilot2.bb.diversion_airport_icao == "KSJC"
    assert rep2.metrics.landed_on_runway
    assert rep2.passed, rep2.summary()
