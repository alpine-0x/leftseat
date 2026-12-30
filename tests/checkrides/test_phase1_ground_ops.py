"""Phase 1 Headless Checkride Suite: Cold-and-Dark Startup, Emergencies, Run-Up & Shutdown.

Runs the full 120 Hz JSBSim + Study Subsystems + 60 Hz Behavior-Tree Executive loop
strictly across the Zero-Cheat Hardware Boundary (`AvionicsSensorBus` / `CockpitActuatorBus`).
"""

from __future__ import annotations

from leftseat.core.bus import MagnetoPosition
from leftseat.pilot.executive.blackboard import PilotBlackboard
from leftseat.pilot.executive.bt import Action, Sequence, Status, WaitDuration
from leftseat.pilot.executive.checklists import (
    build_cold_start_tree,
    build_phase1_ground_mission_tree,
    build_post_start_tree,
    build_runup_tree,
)
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.truth import EnvironmentState, FaultConfig


def _run_phase1_mission(
    env: EnvironmentState | None = None,
    faults: FaultConfig | None = None,
    warm_start: bool = False,
    extra_prime_strokes: int = 0,
    shutdown_after_runup: bool = False,
    seed: int = 42,
    max_sim_seconds: float = 200.0,
):
    sim = C172PSimulation(
        env=env or EnvironmentState(oat_c=12.0, relative_humidity=0.55),
        faults=faults or FaultConfig(),
        seed=seed,
        noise_scale=1.0,
        warm_start=warm_start,
    )
    bb = PilotBlackboard(shutdown_after_runup=shutdown_after_runup)
    tree = build_phase1_ground_mission_tree(
        extra_prime_strokes=extra_prime_strokes,
        shutdown_after_runup=shutdown_after_runup,
    )
    final_status = Status.RUNNING

    def pilot_step(sensors, dt):
        nonlocal final_status
        bb.sensors = sensors
        bb.dt = dt
        final_status = tree.tick(bb)
        return bb.actuators, (final_status != Status.RUNNING)

    result = sim.run_headless(pilot_step, max_sim_seconds=max_sim_seconds)
    return result, bb, final_status


def test_nominal_cold_start_runup_and_shutdown_at_100x_realtime() -> None:
    res, bb, status = _run_phase1_mission(
        env=EnvironmentState(oat_c=10.0, relative_humidity=0.45),
        shutdown_after_runup=True,
        seed=101,
    )
    assert status == Status.SUCCESS
    assert bb.runup_passed
    assert bb.outcome == "SHUTDOWN_COMPLETE"
    assert bb.abort_reason is None
    assert bb.priming_strokes_done == 2
    assert not bb.flooded_recovery_used
    assert bb.burnoff_attempts == 0
    assert bb.oil_pressure_ok
    assert bb.left_mag_drop_rpm <= 125.0
    assert bb.right_mag_drop_rpm <= 125.0
    assert abs(bb.left_mag_drop_rpm - bb.right_mag_drop_rpm) <= 50.0

    # POH Examiner invariants on ground truth
    assert res.truth.avionics_on_during_crank_events == 0
    assert not res.truth.engine_running
    assert res.truth.rpm < 30.0
    assert bb.actuators.magneto_switch == MagnetoPosition.OFF
    assert not bb.actuators.master_bat
    assert not bb.actuators.master_alt
    assert not bb.actuators.avionics_master
    assert res.truth.groundspeed_kt < 0.5

    # Performance target: headless execution at >= 100x real time
    assert res.realtime_factor >= 100.0, (
        f"Expected >= 100x real-time headless speed, got {res.realtime_factor:.1f}x "
        f"({res.sim_time_s:.1f}s sim in {res.wall_time_s:.3f}s wall)"
    )


def test_warm_start_skips_priming_and_passes_runup() -> None:
    res, bb, status = _run_phase1_mission(
        env=EnvironmentState(oat_c=20.0),
        warm_start=True,
        shutdown_after_runup=False,
        seed=102,
    )
    assert status == Status.SUCCESS
    assert bb.priming_strokes_done == 0
    assert not bb.flooded_recovery_used
    assert bb.runup_passed
    assert bb.outcome == "READY_FOR_TAKEOFF"
    assert res.truth.engine_running
    assert res.truth.avionics_powered
    assert res.truth.avionics_on_during_crank_events == 0


def test_flooded_start_recovery_from_pre_flooded_cylinders() -> None:
    res, bb, status = _run_phase1_mission(
        env=EnvironmentState(oat_c=15.0),
        faults=FaultConfig(initial_primer_fuel_g=24.0),
        shutdown_after_runup=False,
        seed=103,
    )
    assert status == Status.SUCCESS
    assert bb.flooded_recovery_used
    assert "FLOODED_START_RECOVERY_INITIATED" in bb.events
    assert "FLOODED_RECOVERY_SUCCESS" in bb.events
    assert bb.runup_passed
    assert bb.outcome == "READY_FOR_TAKEOFF"
    assert res.truth.engine_running
    assert res.truth.avionics_on_during_crank_events == 0


def test_flooded_start_recovery_from_excessive_overpriming() -> None:
    res, bb, status = _run_phase1_mission(
        env=EnvironmentState(oat_c=15.0),
        extra_prime_strokes=7,  # Intentional over-prime -> floods engine
        shutdown_after_runup=False,
        seed=104,
    )
    assert status == Status.SUCCESS
    assert bb.flooded_recovery_used
    assert bb.runup_passed
    assert bb.outcome == "READY_FOR_TAKEOFF"
    assert res.truth.engine_running


def test_low_oil_pressure_triggers_auto_shutdown_within_30s() -> None:
    sim = C172PSimulation(
        env=EnvironmentState(oat_c=15.0),
        faults=FaultConfig(oil_pump_failed=True),
        seed=105,
        noise_scale=1.0,
    )
    bb = PilotBlackboard(shutdown_after_runup=False)
    tree = build_phase1_ground_mission_tree(shutdown_after_runup=False)
    status = Status.RUNNING
    t_engine_started: float | None = None
    t_mixture_ico: float | None = None

    def pilot_step(sensors, dt):
        nonlocal status, t_engine_started, t_mixture_ico
        bb.sensors = sensors
        bb.dt = dt
        if t_engine_started is None and sim.truth.engine_running:
            t_engine_started = sensors.sim_time_s
        status = tree.tick(bb)
        if t_mixture_ico is None and "MIXTURE_ICO" in bb.events:
            t_mixture_ico = sensors.sim_time_s
        return bb.actuators, (status != Status.RUNNING)

    res = sim.run_headless(pilot_step, max_sim_seconds=200.0)
    assert status == Status.SUCCESS
    assert bb.abort_reason == "LOW_OIL_PRESSURE"
    assert bb.outcome == "ABORTED_LOW_OIL_PRESSURE"
    assert not bb.oil_pressure_ok
    assert not bb.runup_passed
    assert "LOW_OIL_PRESSURE_ABORT" in bb.events
    assert "SHUTDOWN_COMPLETE" in bb.events

    # Strict POH invariant: engine must be cut off within 30 s of starting with no oil pressure
    assert t_engine_started is not None and t_mixture_ico is not None
    assert (t_mixture_ico - t_engine_started) < 30.0
    assert res.sim_time_s < 55.0
    assert not res.truth.engine_running
    assert res.truth.rpm < 30.0
    assert bb.actuators.magneto_switch == MagnetoPosition.OFF
    assert not bb.actuators.master_bat
    assert not bb.actuators.avionics_master


def test_carb_ice_detected_and_cleared_during_runup() -> None:
    res, bb, status = _run_phase1_mission(
        env=EnvironmentState(oat_c=10.0, relative_humidity=0.85),
        faults=FaultConfig(initial_carb_ice=0.40),
        shutdown_after_runup=False,
        seed=106,
    )
    assert status == Status.SUCCESS
    assert bb.carb_ice_detected
    assert "CARB_ICE_CLEARED_HEAT_OFF" in bb.events
    assert "CARB_ICE_CLEAR_TIMEOUT_HEAT_OFF" not in bb.events
    assert bb.runup_passed
    assert bb.outcome == "READY_FOR_TAKEOFF"
    # Ground truth verification: carb ice was genuinely melted away!
    assert res.truth.carb_ice_fraction < 0.04
    assert not bb.actuators.carb_heat


def test_severe_carb_ice_clears_cleanly_and_passes_runup() -> None:
    res, bb, status = _run_phase1_mission(
        env=EnvironmentState(oat_c=10.0, relative_humidity=0.85),
        faults=FaultConfig(initial_carb_ice=0.85),
        shutdown_after_runup=False,
        seed=106,
    )
    assert status == Status.SUCCESS
    assert bb.carb_ice_detected
    assert "CARB_ICE_CLEARED_HEAT_OFF" in bb.events
    assert "CARB_ICE_CLEAR_TIMEOUT_HEAT_OFF" not in bb.events
    assert bb.runup_passed
    assert bb.outcome == "READY_FOR_TAKEOFF"
    assert res.truth.carb_ice_fraction < 0.04
    assert not bb.actuators.carb_heat


def test_fouled_magneto_triggers_leaned_burnoff_and_passes_retest() -> None:
    res, bb, status = _run_phase1_mission(
        env=EnvironmentState(oat_c=15.0),
        faults=FaultConfig(initial_fouling_right=0.80),
        shutdown_after_runup=False,
        seed=107,
    )
    assert status == Status.SUCCESS
    assert bb.burnoff_attempts == 1
    assert "PLUG_BURNOFF_STARTED" in bb.events
    assert "PLUG_BURNOFF_PEAK_EGT_HOLD" in bb.events
    assert bb.runup_passed
    assert bb.outcome == "READY_FOR_TAKEOFF"
    # Ground truth verification: right spark plug fouling genuinely burned off!
    assert res.truth.fouling_right < 0.10
    assert bb.right_mag_drop_rpm <= 125.0


def test_persistent_dead_magneto_aborts_runup_and_shuts_down() -> None:
    res, bb, status = _run_phase1_mission(
        env=EnvironmentState(oat_c=15.0),
        faults=FaultConfig(right_mag_dead=True),
        shutdown_after_runup=False,
        seed=108,
    )
    assert status == Status.SUCCESS
    assert bb.abort_reason == "PERSISTENT_MAG_FAULT"
    assert bb.outcome == "ABORTED_MAG_FAULT"
    assert bb.right_mag_dead_detected
    assert not bb.runup_passed
    assert "PERSISTENT_MAG_FAULT_ABORT" in bb.events
    assert "SHUTDOWN_COMPLETE" in bb.events
    assert not res.truth.engine_running
    assert res.truth.rpm < 30.0
    assert bb.actuators.magneto_switch == MagnetoPosition.OFF
    assert not bb.actuators.master_bat


def test_extreme_cold_and_hot_starts_pass_runup() -> None:
    res_cold, bb_cold, st_cold = _run_phase1_mission(
        env=EnvironmentState(oat_c=-10.0, relative_humidity=0.40),
        seed=201,
    )
    assert st_cold == Status.SUCCESS
    assert bb_cold.priming_strokes_done == 3
    assert bb_cold.runup_passed
    assert res_cold.truth.engine_running

    res_hot, bb_hot, st_hot = _run_phase1_mission(
        env=EnvironmentState(oat_c=35.0, relative_humidity=0.25),
        seed=202,
    )
    assert st_hot == Status.SUCCESS
    assert bb_hot.priming_strokes_done == 1
    assert bb_hot.runup_passed
    assert res_hot.truth.engine_running


def test_dead_battery_aborts_preflight_and_secures_switches() -> None:
    res, bb, status = _run_phase1_mission(
        faults=FaultConfig(battery_initial_soc=0.02),
        seed=203,
    )
    assert status == Status.SUCCESS
    assert bb.abort_reason == "PREFLIGHT_BUS_OR_FUEL_FAIL"
    assert bb.outcome == "ABORTED_PREFLIGHT"
    assert not bb.actuators.master_bat
    assert not bb.actuators.master_alt
    assert not bb.actuators.beacon_light
    assert not res.truth.engine_running


def test_alternator_and_vacuum_failures_abort_during_runup() -> None:
    res_alt, bb_alt, st_alt = _run_phase1_mission(
        faults=FaultConfig(alternator_failed=True),
        seed=204,
    )
    assert st_alt == Status.SUCCESS
    assert bb_alt.abort_reason == "RUNUP_SYSTEM_FAULT"
    assert not bb_alt.runup_passed
    assert not res_alt.truth.engine_running
    assert not bb_alt.actuators.master_bat

    res_vac, bb_vac, st_vac = _run_phase1_mission(
        faults=FaultConfig(vacuum_pump_failed=True),
        seed=205,
    )
    assert st_vac == Status.SUCCESS
    assert bb_vac.abort_reason == "RUNUP_SYSTEM_FAULT"
    assert not bb_vac.runup_passed
    assert not res_vac.truth.engine_running
    assert not bb_vac.actuators.master_bat


def test_high_altitude_ktvl_fouled_plug_burnoff_finds_peak_egt() -> None:
    res, bb, status = _run_phase1_mission(
        env=EnvironmentState(field_elevation_ft=6268.0, oat_c=12.0, relative_humidity=0.35),
        faults=FaultConfig(initial_fouling_left=0.78),
        seed=206,
    )
    assert status == Status.SUCCESS
    assert bb.burnoff_attempts == 1
    assert bb.runup_passed
    assert res.truth.fouling_left < 0.10


def test_deterministic_reproducibility() -> None:
    res1, bb1, st1 = _run_phase1_mission(shutdown_after_runup=True, seed=999)
    res2, bb2, st2 = _run_phase1_mission(shutdown_after_runup=True, seed=999)
    assert st1 == st2 == Status.SUCCESS
    assert bb1.events == bb2.events
    assert res1.sim_time_s == res2.sim_time_s
    assert res1.truth.rpm == res2.truth.rpm
    assert res1.truth.fuel_left_gal == res2.truth.fuel_left_gal
    assert res1.truth.battery_soc == res2.truth.battery_soc


def test_non_curable_partial_mag_fault_attempts_burnoff_then_aborts() -> None:
    res, bb, status = _run_phase1_mission(
        env=EnvironmentState(oat_c=15.0),
        faults=FaultConfig(right_mag_partial_fault=True),
        shutdown_after_runup=False,
        seed=301,
    )
    assert status == Status.SUCCESS
    assert bb.burnoff_attempts == 1
    assert not bb.right_mag_dead_detected
    assert bb.abort_reason == "PERSISTENT_MAG_FAULT"
    assert bb.outcome == "ABORTED_MAG_FAULT"
    assert not bb.runup_passed
    assert "PLUG_BURNOFF_STARTED" in bb.events
    assert "PERSISTENT_MAG_FAULT_ABORT" in bb.events
    assert "SHUTDOWN_COMPLETE" in bb.events
    assert not res.truth.engine_running
    assert res.truth.rpm < 30.0
    assert bb.actuators.magneto_switch == MagnetoPosition.OFF
    assert not bb.actuators.master_bat


def test_left_mag_dead_and_empty_tanks_abort_startup_cleanly() -> None:
    # Left mag impulse-couples during START; dead left mag must fail start cleanly & secure cockpit
    res_mag, bb_mag, st_mag = _run_phase1_mission(
        faults=FaultConfig(left_mag_dead=True),
        seed=302,
    )
    assert st_mag == Status.SUCCESS
    assert bb_mag.abort_reason == "ENGINE_START_FAILED"
    assert bb_mag.outcome == "ABORTED_START_FAILURE"
    assert not res_mag.truth.engine_running
    assert not bb_mag.actuators.master_bat
    assert bb_mag.actuators.magneto_switch == MagnetoPosition.OFF
    assert res_mag.truth.battery_soc > 0.70

    # Empty fuel tanks must abort at preflight without cranking
    sim = C172PSimulation(fuel_left_gal=0.0, fuel_right_gal=0.0, seed=303)
    bb = PilotBlackboard()
    tree = build_phase1_ground_mission_tree()
    st = Status.RUNNING

    def step(s, dt):
        nonlocal st
        bb.sensors = s
        bb.dt = dt
        st = tree.tick(bb)
        return bb.actuators, (st != Status.RUNNING)

    res_fuel = sim.run_headless(step, max_sim_seconds=30.0)
    assert st == Status.SUCCESS
    assert bb.abort_reason == "PREFLIGHT_BUS_OR_FUEL_FAIL"
    assert bb.start_attempts == 0
    assert not bb.actuators.master_bat
    assert not res_fuel.truth.engine_running


def test_hot_ktvl_burnoff_and_multiseed_noise_robustness() -> None:
    # Hot high-altitude KTVL (+25 C @ 6268 ft, DA ~ 8800 ft) fouled plug burnoff
    res_hot, bb_hot, st_hot = _run_phase1_mission(
        env=EnvironmentState(field_elevation_ft=6268.0, oat_c=25.0, relative_humidity=0.25),
        faults=FaultConfig(initial_fouling_left=0.78),
        seed=304,
    )
    assert st_hot == Status.SUCCESS
    assert bb_hot.burnoff_attempts == 1
    assert bb_hot.runup_passed
    assert res_hot.truth.fouling_left < 0.08

    # 10-seed nominal sweep: zero false carb-ice triggers and unbiased mag drops (< 90 RPM)
    for seed in range(401, 411):
        res, bb, st = _run_phase1_mission(
            env=EnvironmentState(oat_c=15.0, relative_humidity=0.45),
            seed=seed,
        )
        assert st == Status.SUCCESS
        assert res.truth.engine_running
        assert res.truth.avionics_on_during_crank_events == 0
        assert bb.runup_passed
        assert not bb.carb_ice_detected
        assert bb.left_mag_drop_rpm < 92.0
        assert bb.right_mag_drop_rpm < 92.0


def test_organic_rich_idle_fouling_runup_burnoff_and_retest_pass() -> None:
    """Cold start -> extended rich low-RPM ground idle -> organic fouling -> BT burnoff & pass."""
    # Warm dry ambient keeps carb throat above freezing to isolate organic spark-plug fouling
    sim = C172PSimulation(
        env=EnvironmentState(oat_c=23.0, relative_humidity=0.25),
        faults=FaultConfig(),
        seed=501,
        noise_scale=1.0,
    )
    bb = PilotBlackboard(shutdown_after_runup=False)
    pre_runup_fouling: list[tuple[float, float]] = []

    def _configure_rich_low_idle(b: PilotBlackboard) -> Status:
        b.phase = "ExtendedGroundIdle"
        b.actuators.parking_brake = True
        b.actuators.throttle = 0.03
        b.actuators.mixture = 1.0
        b.actuators.carb_heat = False
        b.log_event("EXTENDED_RICH_IDLE_START")
        return Status.SUCCESS

    def _record_pre_runup_fouling(b: PilotBlackboard) -> Status:
        pre_runup_fouling.append((sim.truth.fouling_left, sim.truth.fouling_right))
        b.log_event("EXTENDED_RICH_IDLE_DONE")
        return Status.SUCCESS

    tree = Sequence(
        "OrganicFoulingCheckride",
        [
            build_cold_start_tree(),
            build_post_start_tree(),
            Action("StartRichLowIdle", _configure_rich_low_idle),
            WaitDuration("HoldRichLowIdle10Min", 600.0),
            Action("RecordOrganicFouling", _record_pre_runup_fouling),
            build_runup_tree(),
        ],
        memory=True,
    )

    final_status = Status.RUNNING

    def pilot_step(sensors, dt):
        nonlocal final_status
        bb.sensors = sensors
        bb.dt = dt
        final_status = tree.tick(bb)
        return bb.actuators, (final_status != Status.RUNNING)

    res = sim.run_headless(pilot_step, max_sim_seconds=800.0)
    assert final_status == Status.SUCCESS
    assert len(pre_runup_fouling) == 1
    foul_l_pre, foul_r_pre = pre_runup_fouling[0]
    assert foul_l_pre >= 0.40 and foul_r_pre >= 0.40

    assert bb.burnoff_attempts == 1
    assert "MAG_CHECK_OUT_OF_LIMITS" in bb.events
    assert "PLUG_BURNOFF_STARTED" in bb.events
    assert "PLUG_BURNOFF_PEAK_EGT_HOLD" in bb.events
    assert "MAG_CHECK_PASSED" in bb.events
    assert bb.runup_passed
    assert bb.outcome == "READY_FOR_TAKEOFF"
    assert bb.abort_reason is None
    assert bb.left_mag_drop_rpm <= 125.0
    assert bb.right_mag_drop_rpm <= 125.0
    assert res.truth.fouling_left < 0.10
    assert res.truth.fouling_right < 0.10
    assert res.truth.engine_running
    assert res.realtime_factor >= 100.0


def test_mid_runup_engine_stall_fails_fast_and_shuts_down() -> None:
    """Unexpected stall/flameout mid-carb-heat, mid-mag-check, or mid-burnoff fails fast."""

    def _run_with_mid_runup_fault(
        trigger_event: str,
        fault_kind: str,
        initial_faults: FaultConfig | None = None,
        seed: int = 601,
    ):
        sim = C172PSimulation(
            env=EnvironmentState(oat_c=15.0, relative_humidity=0.45),
            faults=initial_faults or FaultConfig(),
            seed=seed,
            noise_scale=1.0,
        )
        bb = PilotBlackboard(shutdown_after_runup=False)
        tree = build_phase1_ground_mission_tree(shutdown_after_runup=False)
        status = Status.RUNNING
        t_fault: float | None = None
        t_ico: float | None = None

        def pilot_step(sensors, dt):
            nonlocal status, t_fault, t_ico
            bb.sensors = sensors
            bb.dt = dt
            if t_fault is None and trigger_event in bb.events:
                t_fault = sensors.sim_time_s
                if fault_kind == "seizure":
                    sim.faults.engine_seized = True
                elif fault_kind == "fuel_starvation":
                    sim.engine.fuel_left_gal = 0.0
                    sim.engine.fuel_right_gal = 0.0
                    sim.engine._header_fuel_gal = 0.0
                else:
                    raise ValueError(f"Unknown fault_kind: {fault_kind}")
            status = tree.tick(bb)
            if t_ico is None and "MIXTURE_ICO" in bb.events:
                t_ico = sensors.sim_time_s
            return bb.actuators, (status != Status.RUNNING)

        res = sim.run_headless(pilot_step, max_sim_seconds=200.0)
        return res, bb, status, t_fault, t_ico

    # 1) Engine seizure mid-CarbHeatRunupCheckNode
    res_ch, bb_ch, st_ch, tf_ch, tico_ch = _run_with_mid_runup_fault(
        trigger_event="CARB_HEAT_ON_CHECK",
        fault_kind="seizure",
        seed=601,
    )
    assert st_ch == Status.SUCCESS
    assert tf_ch is not None and tico_ch is not None
    assert (tico_ch - tf_ch) < 2.0
    assert bb_ch.engine_stall_detected
    assert bb_ch.abort_reason == "RUNUP_ENGINE_STALL"
    assert bb_ch.outcome == "ABORTED_ENGINE_STALL"
    assert not bb_ch.runup_passed
    assert "RUNUP_ENGINE_STALL_DETECTED" in bb_ch.events
    assert "RUNUP_ENGINE_STALL_ABORT" in bb_ch.events
    assert "SHUTDOWN_COMPLETE" in bb_ch.events
    assert not res_ch.truth.engine_running
    assert res_ch.truth.rpm < 30.0
    assert bb_ch.actuators.magneto_switch == MagnetoPosition.OFF
    assert not bb_ch.actuators.master_bat
    assert not bb_ch.actuators.avionics_master
    assert not bb_ch.actuators.carb_heat

    # 2) Fuel starvation mid-MagnetoRunupCheckNode (during TEST_RIGHT)
    res_mag, bb_mag, st_mag, tf_mag, tico_mag = _run_with_mid_runup_fault(
        trigger_event="MAG_CHECK_RIGHT",
        fault_kind="fuel_starvation",
        seed=602,
    )
    assert st_mag == Status.SUCCESS
    assert tf_mag is not None and tico_mag is not None
    assert (tico_mag - tf_mag) < 2.5
    assert bb_mag.engine_stall_detected
    assert bb_mag.abort_reason == "RUNUP_ENGINE_STALL"
    assert bb_mag.outcome == "ABORTED_ENGINE_STALL"
    assert bb_mag.burnoff_attempts == 0
    assert not bb_mag.runup_passed
    assert "PERSISTENT_MAG_FAULT_ABORT" not in bb_mag.events
    assert "RUNUP_ENGINE_STALL_ABORT" in bb_mag.events
    assert "SHUTDOWN_COMPLETE" in bb_mag.events
    assert not res_mag.truth.engine_running
    assert res_mag.truth.rpm < 30.0
    assert bb_mag.actuators.magneto_switch == MagnetoPosition.OFF
    assert not bb_mag.actuators.master_bat
    assert not bb_mag.actuators.avionics_master

    # 3) Fuel starvation mid-PlugBurnoffNode (right at start of 20 s HOLD_BURN)
    res_bo, bb_bo, st_bo, tf_bo, tico_bo = _run_with_mid_runup_fault(
        trigger_event="PLUG_BURNOFF_PEAK_EGT_HOLD",
        fault_kind="fuel_starvation",
        initial_faults=FaultConfig(initial_fouling_right=0.80),
        seed=603,
    )
    assert st_bo == Status.SUCCESS
    assert tf_bo is not None and tico_bo is not None
    assert (tico_bo - tf_bo) < 2.0  # Failed fast instead of waiting out 20 s burn timer!
    assert bb_bo.engine_stall_detected
    assert bb_bo.abort_reason == "RUNUP_ENGINE_STALL"
    assert bb_bo.outcome == "ABORTED_ENGINE_STALL"
    assert not bb_bo.runup_passed
    assert "PLUG_BURNOFF_COMPLETE_ENRICHING" not in bb_bo.events
    assert "PERSISTENT_MAG_FAULT_ABORT" not in bb_bo.events
    assert "RUNUP_ENGINE_STALL_ABORT" in bb_bo.events
    assert "SHUTDOWN_COMPLETE" in bb_bo.events
    assert not res_bo.truth.engine_running
    assert res_bo.truth.rpm < 30.0
    assert bb_bo.actuators.magneto_switch == MagnetoPosition.OFF
    assert not bb_bo.actuators.master_bat
    assert not bb_bo.actuators.avionics_master


def test_post_start_stall_and_stall_debounce_boundary_races() -> None:
    """Verify post-start stalls fail fast and stage timers never falsely pass on a dead engine."""

    def _run_delayed_fault(
        trigger_event: str,
        delay_s: float,
        fault_kind: str,
        seed: int,
    ):
        sim = C172PSimulation(
            env=EnvironmentState(oat_c=15.0, relative_humidity=0.45),
            seed=seed,
            noise_scale=1.0,
        )
        bb = PilotBlackboard(shutdown_after_runup=False)
        tree = build_phase1_ground_mission_tree(shutdown_after_runup=False)
        status = Status.RUNNING
        t_ev: float | None = None
        t_fault: float | None = None
        t_ico: float | None = None

        def pilot_step(sensors, dt):
            nonlocal status, t_ev, t_fault, t_ico
            bb.sensors = sensors
            bb.dt = dt
            if t_ev is None and trigger_event in bb.events:
                t_ev = sensors.sim_time_s
            if t_ev is not None and t_fault is None and (sensors.sim_time_s - t_ev) >= delay_s:
                t_fault = sensors.sim_time_s
                if fault_kind == "seizure":
                    sim.faults.engine_seized = True
                elif fault_kind == "fuel_starvation":
                    sim.engine.fuel_left_gal = 0.0
                    sim.engine.fuel_right_gal = 0.0
                    sim.engine._header_fuel_gal = 0.0
                else:
                    raise ValueError(f"Unknown fault_kind: {fault_kind}")
            status = tree.tick(bb)
            if t_ico is None and "MIXTURE_ICO" in bb.events:
                t_ico = sensors.sim_time_s
            return bb.actuators, (status != Status.RUNNING)

        res = sim.run_headless(pilot_step, max_sim_seconds=120.0)
        return res, bb, status, t_fault, t_ico

    # 1) Seizure during PostStartOilPressureCheck must fail fast (< 2 s) as POST_START_ENGINE_STALL
    res_ps, bb_ps, st_ps, tf_ps, tico_ps = _run_delayed_fault(
        "CHECKING_OIL_PRESSURE", 0.0, "seizure", seed=610
    )
    assert st_ps == Status.SUCCESS
    assert tf_ps is not None and tico_ps is not None
    assert (tico_ps - tf_ps) < 2.0
    assert bb_ps.engine_stall_detected
    assert bb_ps.abort_reason == "POST_START_ENGINE_STALL"
    assert bb_ps.outcome == "ABORTED_ENGINE_STALL"
    assert "OIL_PRESSURE_GREEN" not in bb_ps.events
    assert "RUNUP_INITIATED" not in bb_ps.events
    assert not res_ps.truth.engine_running

    # 2) Fuel starvation during WaitAvionicsAndGyros must fail fast before entering run-up
    res_av, bb_av, st_av, tf_av, tico_av = _run_delayed_fault(
        "AVIONICS_MASTER_ON", 0.1, "fuel_starvation", seed=611
    )
    assert st_av == Status.SUCCESS
    assert tf_av is not None and tico_av is not None
    assert (tico_av - tf_av) < 2.0
    assert bb_av.engine_stall_detected
    assert bb_av.abort_reason == "POST_START_ENGINE_STALL"
    assert "RUNUP_INITIATED" not in bb_av.events
    assert not res_av.truth.engine_running

    # 3) Seizure 0.15 s before IdleCheckNode ends must classify as RUNUP_ENGINE_STALL, not SYSTEM_FAULT
    res_id, bb_id, st_id, _, _ = _run_delayed_fault(
        "RUNUP_IDLE_CHECK", 2.65, "seizure", seed=612
    )
    assert st_id == Status.SUCCESS
    assert bb_id.engine_stall_detected
    assert bb_id.abort_reason == "RUNUP_ENGINE_STALL"
    assert bb_id.outcome == "ABORTED_ENGINE_STALL"
    assert bb_id.phase == "EmergencyShutdown"
    assert "IDLE_CHECK_FAILED" not in bb_id.events
    assert "IDLE_CHECK_PASSED" not in bb_id.events
    assert not res_id.truth.engine_running

    # 4) Fuel starvation 0.20 s before MagnetoRunupCheckNode RECOVER_BOTH_2 ends must NOT emit MAG_CHECK_PASSED
    res_mg, bb_mg, st_mg, _, _ = _run_delayed_fault(
        "MAG_CHECK_LEFT", 4.80, "fuel_starvation", seed=613
    )
    assert st_mg == Status.SUCCESS
    assert bb_mg.engine_stall_detected
    assert bb_mg.abort_reason == "RUNUP_ENGINE_STALL"
    assert "MAG_CHECK_PASSED" not in bb_mg.events
    assert not res_mg.truth.engine_running

    # 5) Fuel starvation 0.20 s before CarbHeat HEAT_OFF_VERIFY ends must NOT emit CARB_HEAT_CHECK_COMPLETE
    res_ch, bb_ch, st_ch, _, _ = _run_delayed_fault(
        "CARB_HEAT_ON_CHECK", 5.80, "fuel_starvation", seed=614
    )
    assert st_ch == Status.SUCCESS
    assert bb_ch.engine_stall_detected
    assert bb_ch.abort_reason == "RUNUP_ENGINE_STALL"
    assert "CARB_HEAT_CHECK_COMPLETE" not in bb_ch.events
    assert not res_ch.truth.engine_running

    # 6) Fuel starvation 1 tick before Restore1000Rpm finishes must NEVER declare READY_FOR_TAKEOFF
    res_r1, bb_r1, st_r1, _, _ = _run_delayed_fault(
        "IDLE_CHECK_PASSED", 5.53, "fuel_starvation", seed=910
    )
    assert st_r1 == Status.SUCCESS
    assert bb_r1.engine_stall_detected
    assert not bb_r1.runup_passed
    assert bb_r1.abort_reason == "RUNUP_ENGINE_STALL"
    assert bb_r1.outcome == "ABORTED_ENGINE_STALL"
    assert not res_r1.truth.engine_running


def test_combined_severe_carb_ice_fouled_plugs_elevated_noise_and_cold_dead_mag() -> None:
    """Simultaneous carb ice + fouled plugs at 2x sensor noise, plus -10 C dead-mag relight."""
    sim_combo = C172PSimulation(
        env=EnvironmentState(oat_c=10.0, relative_humidity=0.85),
        faults=FaultConfig(initial_carb_ice=0.85, initial_fouling_right=0.80),
        seed=702,
        noise_scale=2.0,
    )
    bb_combo = PilotBlackboard(shutdown_after_runup=False)
    tree_combo = build_phase1_ground_mission_tree(shutdown_after_runup=False)
    st_combo = Status.RUNNING

    def step_combo(sensors, dt):
        nonlocal st_combo
        bb_combo.sensors = sensors
        bb_combo.dt = dt
        st_combo = tree_combo.tick(bb_combo)
        return bb_combo.actuators, (st_combo != Status.RUNNING)

    res_combo = sim_combo.run_headless(step_combo, max_sim_seconds=200.0)
    assert st_combo == Status.SUCCESS
    assert bb_combo.carb_ice_detected
    assert bb_combo.burnoff_attempts == 1
    assert bb_combo.runup_passed
    assert bb_combo.outcome == "READY_FOR_TAKEOFF"
    assert res_combo.truth.carb_ice_fraction < 0.04
    assert res_combo.truth.fouling_right < 0.10
    assert res_combo.truth.engine_running

    # Cold -10 C dead right magneto must relight cleanly on BOTH and abort as PERSISTENT_MAG_FAULT
    res_cold, bb_cold, st_cold = _run_phase1_mission(
        env=EnvironmentState(oat_c=-10.0, relative_humidity=0.40),
        faults=FaultConfig(right_mag_dead=True),
        shutdown_after_runup=False,
        seed=708,
    )
    assert st_cold == Status.SUCCESS
    assert bb_cold.right_mag_dead_detected
    assert not bb_cold.engine_stall_detected
    assert bb_cold.abort_reason == "PERSISTENT_MAG_FAULT"
    assert bb_cold.outcome == "ABORTED_MAG_FAULT"
    assert not bb_cold.runup_passed
    assert not res_cold.truth.engine_running
