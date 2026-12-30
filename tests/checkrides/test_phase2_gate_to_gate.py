"""Phase 2 Headless Checkride Suite: Full Gate-to-Gate KPAO Autonomous Flight.

Verifies the complete ramp-to-ramp nominal flight strictly across the Zero-Cheat
Hardware Boundary (`AvionicsSensorBus` / `CockpitActuatorBus`), audited by the
independent ground-truth `CheckrideExaminer`:
- Calm wind full gate-to-gate KPAO checkride (>= 100x real time)
- 12 kt gusty RIGHT crosswind full gate-to-gate KPAO checkride
- 12 kt gusty LEFT crosswind full gate-to-gate KPAO checkride
- Runway-incursion Go-Around & pattern re-sequencing recovery checkride
- Pre-takeoff persistent dead magneto run-up abort safety (never enters runway)
"""

from __future__ import annotations

from leftseat.core.airport import load_airport
from leftseat.core.bus import AdsbTarget, MagnetoPosition
from leftseat.pilot.executive.bt import Status
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.sim.examiner import CheckrideExaminer, CheckrideReport
from leftseat.sim.simulation import C172PSimulation, SimulationRunResult
from leftseat.sim.truth import FaultConfig
from leftseat.sim.world import WindModel, WorldModel


def _run_kpao_gate_to_gate(
    wind: WindModel | None = None,
    faults: FaultConfig | None = None,
    seed: int = 42,
    noise_scale: float = 1.0,
    runway_end_id: str = "31",
    max_sim_seconds: float = 1050.0,
    require_gate_to_gate: bool = True,
) -> tuple[SimulationRunResult, GateToGatePilot, CheckrideReport]:
    kpao = load_airport("KPAO")
    _, thr, _ = kpao.get_runway_by_end(runway_end_id)
    world = WorldModel(airport=kpao, wind=wind or WindModel.calm())
    sim = C172PSimulation(
        world=world,
        faults=faults or FaultConfig(),
        parking_node_id="PARK_1",
        seed=seed,
        noise_scale=noise_scale,
    )
    pilot = GateToGatePilot(airport=kpao, runway_end_id=runway_end_id)
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id=runway_end_id,
        parking_node_id="PARK_1",
        cruise_alt_msl_ft=kpao.elevation_ft + 1000.0,
        cruise_ias_kt=90.0,
        cruise_heading_true_deg=(thr.heading_true_deg + 180.0) % 360.0,
        require_gate_to_gate=require_gate_to_gate,
    )
    res = sim.run_headless(
        pilot.step,
        max_sim_seconds=max_sim_seconds,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
    report = examiner.finalize()
    return res, pilot, report


def test_kpao_gate_to_gate_calm_wind_passes_checkride() -> None:
    res, pilot, report = _run_kpao_gate_to_gate(wind=WindModel.calm(), seed=42)

    assert pilot.last_status == Status.SUCCESS
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert pilot.bb.runup_passed
    assert pilot.bb.flight_completed
    assert report.passed, report.summary()
    assert report.score >= 90.0
    assert len(report.violations) == 0

    m = report.metrics
    assert m.started_cold_and_dark
    assert m.engine_started
    assert m.avionics_on_during_crank_events == 0
    assert m.runup_mag_right_checked and m.runup_mag_left_checked and m.runup_carb_heat_checked
    assert m.took_off and m.landed_on_runway and m.exited_runway
    assert m.returned_to_parking and m.shutdown_secured

    # Precision metrics
    assert m.taxi_centerline_rms_m < 1.5
    assert m.taxi_max_straight_kt <= 12.0
    assert m.taxi_max_turn_kt <= 6.0
    assert m.cruise_samples > 100
    assert m.cruise_max_alt_err_ft <= 100.0
    assert m.cruise_max_ias_err_kt <= 10.0
    assert m.cruise_max_hdg_err_deg <= 10.0

    td = m.touchdowns[0]
    assert 0.0 <= td.along_m <= 248.3
    assert abs(td.cross_m) < 3.0
    assert td.sink_rate_fpm < 250.0
    assert td.crab_deg < 3.0

    # Headless execution speed target >= 100x real time
    assert res.realtime_factor >= 100.0, f"Expected >= 100x real time, got {res.realtime_factor:.1f}x"


def test_kpao_gate_to_gate_12kt_gusty_right_crosswind_passes_checkride() -> None:
    kpao = load_airport("KPAO")
    _, thr, _ = kpao.get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(
        thr.heading_true_deg,
        crosswind_kt=12.0,
        gust_kt=4.0,
        from_right=True,
        headwind_kt=3.0,
        seed=77,
    )
    res, pilot, report = _run_kpao_gate_to_gate(wind=wind, seed=42)

    assert pilot.last_status == Status.SUCCESS
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert report.passed, report.summary()
    assert len(report.violations) == 0

    td = report.metrics.touchdowns[0]
    assert 0.0 <= td.along_m <= 248.3
    assert abs(td.cross_m) < 3.0
    assert td.sink_rate_fpm < 250.0
    assert td.crab_deg < 3.0
    assert report.metrics.taxi_centerline_rms_m < 1.5
    assert report.metrics.taxi_max_turn_kt <= 6.0
    assert res.realtime_factor >= 100.0


def test_kpao_gate_to_gate_12kt_gusty_left_crosswind_passes_checkride() -> None:
    kpao = load_airport("KPAO")
    _, thr, _ = kpao.get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(
        thr.heading_true_deg,
        crosswind_kt=12.0,
        gust_kt=4.0,
        from_right=False,
        headwind_kt=3.0,
        seed=88,
    )
    res, pilot, report = _run_kpao_gate_to_gate(wind=wind, seed=42)

    assert pilot.last_status == Status.SUCCESS
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert report.passed, report.summary()
    assert len(report.violations) == 0

    td = report.metrics.touchdowns[0]
    assert 0.0 <= td.along_m <= 248.3
    assert abs(td.cross_m) < 3.0
    assert td.sink_rate_fpm < 250.0
    assert td.crab_deg < 3.0
    assert report.metrics.taxi_centerline_rms_m < 1.5
    assert report.metrics.taxi_max_turn_kt <= 6.0
    assert res.realtime_factor >= 100.0


def test_kpao_gate_to_gate_runway_incursion_go_around_and_second_attempt_pass() -> None:
    """ADS-B runway incursion on first final triggers Go-Around, re-sequence, and clean landing."""
    kpao = load_airport("KPAO")
    rwy, thr, _ = kpao.get_runway_by_end("31")
    world = WorldModel(airport=kpao, wind=WindModel.calm())
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=55, noise_scale=1.0)
    pilot = GateToGatePilot(airport=kpao, mission_timeout_s=1500.0)
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        cruise_alt_msl_ft=kpao.elevation_ft + 1000.0,
        cruise_ias_kt=90.0,
        cruise_heading_true_deg=(thr.heading_true_deg + 180.0) % 360.0,
        require_gate_to_gate=True,
    )

    e_inc, n_inc = rwy.enu_from_local("31", 120.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat_inc, lon_inc = kpao.enu_to_latlon(e_inc, n_inc)
    intruder = AdsbTarget(
        icao_hex="A54321",
        callsign="N717GA",
        lat_deg=lat_inc,
        lon_deg=lon_inc,
        alt_msl_ft=kpao.elevation_ft + 4.0,
        groundspeed_kt=8.0,
        track_deg=thr.heading_true_deg,
        vertical_rate_fpm=0.0,
        on_ground=True,
    )

    def step_with_incursion(sensors, dt):
        # Place intruder on Runway 31 during first final approach; clear it once go-around begins
        if pilot.bb.go_around_count == 0 and "PATTERN_TURNING_FINAL_RWY_31" in pilot.bb.events:
            sim.adsb_targets = (intruder,)
        else:
            sim.adsb_targets = ()
        return pilot.step(sensors, dt)

    sim.run_headless(
        step_with_incursion,
        max_sim_seconds=1400.0,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS
    assert pilot.bb.go_around_count == 1
    assert pilot.bb.last_go_around_reason == "RUNWAY_OCCUPIED_ADSB"
    assert "GO_AROUND_RESEQUENCING_PATTERN" in pilot.bb.events
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert report.passed, report.summary()


def test_gate_to_gate_aborts_at_runup_pad_on_dead_magneto_and_never_enters_runway() -> None:
    res, pilot, report = _run_kpao_gate_to_gate(
        wind=WindModel.calm(),
        faults=FaultConfig(right_mag_dead=True),
        seed=99,
        max_sim_seconds=400.0,
        require_gate_to_gate=False,
    )
    assert pilot.last_status == Status.SUCCESS
    assert pilot.bb.abort_reason == "PERSISTENT_MAG_FAULT"
    assert pilot.bb.outcome == "ABORTED_MAG_FAULT"
    assert not pilot.bb.runup_passed
    assert not report.metrics.took_off
    assert report.metrics.shutdown_secured
    assert report.passed, report.summary()  # Zero taxi / POH violations before abort!
    assert not res.truth.engine_running
    assert pilot.bb.actuators.magneto_switch == MagnetoPosition.OFF
    assert not pilot.bb.actuators.master_bat


def test_kpao_gate_to_gate_runway_13_crosswind_passes_checkride() -> None:
    """Reciprocal Runway 13 gate-to-gate checkride in 12 kt gusty crosswind."""
    kpao = load_airport("KPAO")
    _, thr13, _ = kpao.get_runway_by_end("13")
    wind = WindModel.crosswind_for_runway(
        thr13.heading_true_deg,
        crosswind_kt=12.0,
        gust_kt=4.0,
        from_right=True,
        headwind_kt=3.0,
        seed=202,
    )
    res, pilot, report = _run_kpao_gate_to_gate(
        wind=wind,
        seed=202,
        runway_end_id="13",
        max_sim_seconds=1150.0,
    )
    assert pilot.last_status == Status.SUCCESS
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert "PATTERN_TURNING_FINAL_RWY_13" in pilot.bb.events
    assert report.passed, report.summary()
    assert len(report.violations) == 0
    td = report.metrics.touchdowns[0]
    assert td.runway_end_id == "13"
    assert 0.0 <= td.along_m <= 248.3
    assert abs(td.cross_m) < 3.0
    assert td.sink_rate_fpm < 250.0
    assert td.crab_deg < 3.0
    assert res.realtime_factor >= 100.0


def test_kpao_gate_to_gate_elevated_noise_2x_crosswind_passes_checkride() -> None:
    """Full gate-to-gate checkride under 2.0x sensor noise and 12 kt gusty left crosswind."""
    kpao = load_airport("KPAO")
    _, thr31, _ = kpao.get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(
        thr31.heading_true_deg,
        crosswind_kt=12.0,
        gust_kt=4.0,
        from_right=False,
        headwind_kt=3.0,
        seed=79,
    )
    res, pilot, report = _run_kpao_gate_to_gate(
        wind=wind,
        seed=79,
        noise_scale=2.0,
        max_sim_seconds=1150.0,
    )
    assert pilot.last_status == Status.SUCCESS
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert report.passed, report.summary()
    assert len(report.violations) == 0
    td = report.metrics.touchdowns[0]
    assert 0.0 <= td.along_m <= 248.3
    assert abs(td.cross_m) < 3.0
    assert td.sink_rate_fpm < 250.0
    assert td.crab_deg < 3.0


def test_takeoff_roll_engine_failure_below_vr_aborts_safely_on_runway() -> None:
    """Engine failure during takeoff roll below Vr triggers AbortedTakeoff, stops on runway, and secures."""
    kpao = load_airport("KPAO")
    rwy, _, _ = kpao.get_runway_by_end("31")
    world = WorldModel(airport=kpao, wind=WindModel.calm())
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=61, noise_scale=1.0)
    pilot = GateToGatePilot(airport=kpao, runway_end_id="31")
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        require_gate_to_gate=False,
    )

    injected = False

    def step_with_roll_failure(sensors, dt):
        nonlocal injected
        # Inject dual-magneto engine failure on takeoff roll once past 25 KIAS (< 55 KIAS Vr)
        if not injected and pilot.bb.phase == "TakeoffRoll" and sim.truth.ias_true_kt >= 28.0:
            injected = True
            sim.faults.left_mag_dead = True
            sim.faults.right_mag_dead = True
        return pilot.step(sensors, dt)

    res = sim.run_headless(
        step_with_roll_failure,
        max_sim_seconds=500.0,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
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

    # Stopped safely within runway bounds
    along_m, cross_m = rwy.local_frame(
        "31", res.truth.lat_deg, res.truth.lon_deg, kpao.ref_lat_deg, kpao.ref_lon_deg
    )
    assert 0.0 <= along_m < rwy.length_m - 100.0
    assert abs(cross_m) < rwy.width_m * 0.5


def test_kpao_persistent_runway_incursion_exhausts_max_go_arounds_and_diverts_safely() -> None:
    """Persistently occupied runway executes max_go_arounds and diverts airborne without ever landing."""
    kpao = load_airport("KPAO")
    rwy, thr, _ = kpao.get_runway_by_end("31")
    world = WorldModel(airport=kpao, wind=WindModel.calm())
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=66, noise_scale=1.0)
    pilot = GateToGatePilot(airport=kpao, mission_timeout_s=1800.0, max_go_arounds=2)
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        cruise_alt_msl_ft=kpao.elevation_ft + 1000.0,
        cruise_ias_kt=90.0,
        cruise_heading_true_deg=(thr.heading_true_deg + 180.0) % 360.0,
        require_gate_to_gate=False,
    )

    e_inc, n_inc = rwy.enu_from_local("31", 120.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat_inc, lon_inc = kpao.enu_to_latlon(e_inc, n_inc)
    persistent_intruder = AdsbTarget(
        icao_hex="A99999",
        callsign="N999ST",
        lat_deg=lat_inc,
        lon_deg=lon_inc,
        alt_msl_ft=kpao.elevation_ft + 4.0,
        groundspeed_kt=0.0,
        track_deg=thr.heading_true_deg,
        vertical_rate_fpm=0.0,
        on_ground=True,
    )

    def step_with_persistent_incursion(sensors, dt):
        # Keep intruder on Runway 31 on EVERY approach once airborne
        if not sim.truth.weight_on_wheels and "PATTERN_TURNING_FINAL_RWY_31" in pilot.bb.events:
            sim.adsb_targets = (persistent_intruder,)
        return pilot.step(sensors, dt)

    res = sim.run_headless(
        step_with_persistent_incursion,
        max_sim_seconds=1600.0,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS
    assert pilot.bb.go_around_count == 2
    assert pilot.bb.last_go_around_reason == "RUNWAY_OCCUPIED_ADSB"
    assert pilot.bb.abort_reason == "MAX_GO_AROUNDS_EXCEEDED"
    assert pilot.bb.outcome == "DIVERTED_MAX_GO_AROUNDS"
    assert pilot.bb.phase == "MissedApproachDiversion"
    assert "GO_AROUND_RESEQUENCING_PATTERN" in pilot.bb.events
    assert "MAX_GO_AROUNDS_EXCEEDED_DIVERTING" in pilot.bb.events

    # Aircraft MUST remain safely airborne with engine running, clean flaps, and ZERO runway touchdowns
    assert not report.metrics.landed_on_runway
    assert len(report.metrics.touchdowns) == 0
    assert not res.truth.weight_on_wheels
    assert res.truth.engine_running
    assert res.truth.alt_agl_ft >= 440.0
    assert res.truth.flaps_deg < 2.0
    assert report.passed, report.summary()

    # Terminal latch safety: stepping pilot.step() after done=True must NEVER reset the BT
    # to ColdAndDark/EngineStart or cut power; it must keep flying safely airborne.
    for _ in range(60 * 10):
        act, done = pilot.step(sim.sensors, 1.0 / 60.0)
        assert done
        sim.step_pilot_cycle(act, examiner=examiner, pilot_phase=pilot.bb.phase)
    post_report = examiner.finalize()
    assert pilot.bb.phase == "MissedApproachDiversion"
    assert pilot.bb.outcome == "DIVERTED_MAX_GO_AROUNDS"
    assert sim.truth.engine_running
    assert not sim.truth.weight_on_wheels
    assert sim.truth.alt_agl_ft >= 500.0
    assert abs(sim.truth.roll_deg) < 5.0
    assert post_report.passed, post_report.summary()
