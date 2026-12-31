"""Unit tests for Zero-Cheat C172P instrument physics."""

from __future__ import annotations

import math

from leftseat.core.bus import CockpitActuatorBus
from leftseat.sim.electrical import ElectricalOutput
from leftseat.sim.engine_o320 import EngineOutput
from leftseat.sim.instruments import InstrumentSuite, PSF_PER_INHG, RHO_SL_SLUG_FT3
from leftseat.sim.truth import EnvironmentState, FaultConfig, SimTruthState


def _nominal_elec(avionics: bool = True, pitot_heat: bool = False) -> ElectricalOutput:
    return ElectricalOutput(
        bus_voltage_v=28.0,
        battery_soc=0.95,
        avionics_powered=avionics,
        turn_coord_powered=True,
        pitot_heat_active=pitot_heat,
    )


def _nominal_engine(rpm: float = 2200.0) -> EngineOutput:
    return EngineOutput(running=True, audible_firing=True, rpm=rpm, oil_pressure_psi=65.0)


def test_pitot_icing_freezes_ram_pressure_and_pitot_heat_recovers() -> None:
    inst = InstrumentSuite(seed=1, noise_scale=0.0)
    act = CockpitActuatorBus.cold_and_dark()
    env = EnvironmentState(oat_c=-4.0, visible_moisture=True)
    faults = FaultConfig()
    truth = SimTruthState(
        static_pressure_psf=29.92 * PSF_PER_INHG,
        dynamic_pressure_psf=0.5 * RHO_SL_SLUG_FT3 * (100.0 / 0.5924838) ** 2,
    )

    # Normal IAS ~ 100 kt
    s0 = inst.step(0.1, truth, act, _nominal_elec(pitot_heat=False), _nominal_engine(), env, faults)
    assert abs(s0.ias_kt - 100.0) < 0.5

    # Fly 35 s in freezing visible moisture without pitot heat -> pitot blocks!
    for _ in range(350):
        inst.step(0.1, truth, act, _nominal_elec(pitot_heat=False), _nominal_engine(), env, faults)
    assert inst.pitot_ice_fraction >= 0.85

    # Climb (static pressure drops) while true dynamic pressure stays constant:
    # blocked pitot tube causes ASI to falsely read MUCH higher (altimeter effect)!
    truth.static_pressure_psf = 26.50 * PSF_PER_INHG
    s_iced = inst.step(0.1, truth, act, _nominal_elec(pitot_heat=False), _nominal_engine(), env, faults)
    assert s_iced.ias_kt > 140.0

    # Turn Pitot Heat ON -> ice melts and IAS returns to true 100 kt!
    for _ in range(120):
        s_rec = inst.step(0.1, truth, act, _nominal_elec(pitot_heat=True), _nominal_engine(), env, faults)
    assert inst.pitot_ice_fraction < 0.05
    assert abs(s_rec.ias_kt - 100.0) < 0.5


def test_altimeter_kollsman_and_vsi_lag_filter() -> None:
    inst = InstrumentSuite(seed=2, noise_scale=0.0)
    act = CockpitActuatorBus.cold_and_dark()
    act.kollsman_inhg = 29.92
    env = EnvironmentState()
    faults = FaultConfig()
    truth = SimTruthState(static_pressure_psf=29.92126 * PSF_PER_INHG)

    s_sl = inst.step(0.1, truth, act, _nominal_elec(), _nominal_engine(), env, faults)
    assert abs(s_sl.altimeter_ft) < 2.0

    # Mis-set Kollsman +0.50 inHg -> altimeter reads ~460 ft too high
    act.kollsman_inhg = 30.42
    s_err = inst.step(0.1, truth, act, _nominal_elec(), _nominal_engine(), env, faults)
    assert 430.0 <= s_err.altimeter_ft <= 510.0

    # Climb at 600 fpm (10 ft/s) for 6 s -> VSI lags (~63% of 600 = ~380 fpm after 1 tau)
    act.kollsman_inhg = 29.92
    p_inhg = 29.92126
    for _ in range(60):
        # ~0.00107 inHg drop per ft near sea level -> 1 ft per 0.1 s step = 600 fpm
        p_inhg -= 0.00107
        truth.static_pressure_psf = p_inhg * PSF_PER_INHG
        s_vsi = inst.step(0.1, truth, act, _nominal_elec(), _nominal_engine(), env, faults)
    assert 300.0 <= s_vsi.vsi_fpm <= 470.0


def test_vacuum_gyro_precession_failure_tumble_and_electric_tc_survival() -> None:
    inst = InstrumentSuite(seed=3, noise_scale=0.0)
    act = CockpitActuatorBus.cold_and_dark()
    env = EnvironmentState(mag_variation_deg=13.0)
    faults = FaultConfig()
    truth = SimTruthState(
        heading_true_deg=103.0,  # Magnetic heading = 090 deg
        pitch_deg=2.0,
        roll_deg=0.0,
        r_rad_s=math.radians(3.0),  # Standard-rate 3 deg/s turn
    )

    # Spin up vacuum gyros for 30 s
    for _ in range(300):
        s_up = inst.step(0.1, truth, act, _nominal_elec(), _nominal_engine(2200.0), env, faults)
    assert s_up.vacuum_inhg >= 4.5
    assert inst.gyro_spin_fraction >= 0.95
    assert abs(s_up.attitude_pitch_deg - 2.0) < 0.2
    assert abs(s_up.turn_rate_dps - 3.0) < 0.1

    # Check DG precession over 900 s (~3 deg / 15 min)
    for _ in range(900):
        s_prec = inst.step(1.0, truth, act, _nominal_elec(), _nominal_engine(2200.0), env, faults)
    assert 2.5 <= inst.dg_precession_deg <= 3.5
    assert 92.5 <= s_prec.dg_heading_deg <= 93.5

    # Fail vacuum pump -> vacuum drops to 0, AI tumbles, Electric Turn Coordinator survives!
    faults.vacuum_pump_failed = True
    for _ in range(250):
        s_fail = inst.step(0.1, truth, act, _nominal_elec(), _nominal_engine(2200.0), env, faults)
    assert s_fail.vacuum_inhg < 0.2
    assert abs(s_fail.attitude_roll_deg) > 15.0  # Tumbled!
    assert s_fail.turn_coord_powered
    assert abs(s_fail.turn_rate_dps - 3.0) < 0.1  # Survives vacuum failure!


def test_magnetic_compass_ands_and_unos_errors() -> None:
    inst = InstrumentSuite(seed=4, noise_scale=0.0)
    act = CockpitActuatorBus.cold_and_dark()
    env = EnvironmentState(mag_variation_deg=0.0)
    faults = FaultConfig()

    # ANDS: Accelerating East (090 deg) swings compass toward North (< 90 deg)
    truth = SimTruthState(heading_true_deg=90.0, ax_body_fps2=12.0, roll_deg=0.0)
    for _ in range(60):
        s_ands = inst.step(0.1, truth, act, _nominal_elec(), _nominal_engine(), env, faults)
    assert s_ands.mag_compass_deg < 84.0

    # UNOS: Banking right (+20 deg) on North (0 deg) lags behind (< 360 / > 340 deg)
    inst.reset(seed=4, initial_heading_mag_deg=0.0)
    truth2 = SimTruthState(heading_true_deg=0.0, ax_body_fps2=0.0, roll_deg=20.0)
    for _ in range(60):
        s_unos = inst.step(0.1, truth2, act, _nominal_elec(), _nominal_engine(), env, faults)
    assert 335.0 <= s_unos.mag_compass_deg <= 352.0


def test_avionics_power_gating_for_gps_and_radar_alt() -> None:
    inst = InstrumentSuite(seed=5, noise_scale=0.0)
    act = CockpitActuatorBus.cold_and_dark()
    env = EnvironmentState()
    faults = FaultConfig()
    truth = SimTruthState(lat_deg=37.46, lon_deg=-122.11, alt_msl_ft=500.0, alt_agl_ft=496.0)

    # Avionics OFF -> GPS & RadAlt invalid
    s_off = inst.step(0.1, truth, act, _nominal_elec(avionics=False), _nominal_engine(), env, faults)
    assert not s_off.avionics_powered
    assert not s_off.gps_valid
    assert not s_off.radar_alt_valid

    # Avionics ON -> GPS & RadAlt valid
    s_on = inst.step(0.1, truth, act, _nominal_elec(avionics=True), _nominal_engine(), env, faults)
    assert s_on.avionics_powered
    assert s_on.gps_valid
    assert abs(s_on.gps_lat_deg - 37.46) < 1e-4
    assert s_on.radar_alt_valid
    assert abs(s_on.radar_alt_agl_ft - 496.0) < 1.0

    # Above 2500 ft AGL -> Radar Alt invalid
    truth.alt_agl_ft = 3200.0
    s_hi = inst.step(0.1, truth, act, _nominal_elec(avionics=True), _nominal_engine(), env, faults)
    assert not s_hi.radar_alt_valid


def test_static_port_blockage_and_electric_tc_power_loss() -> None:
    inst = InstrumentSuite(seed=6, noise_scale=0.0)
    act = CockpitActuatorBus.cold_and_dark()
    env = EnvironmentState()
    faults = FaultConfig(static_port_blocked=True)
    qbar_100 = 0.5 * RHO_SL_SLUG_FT3 * (100.0 / 0.5924838) ** 2
    truth = SimTruthState(
        static_pressure_psf=29.92 * PSF_PER_INHG,
        dynamic_pressure_psf=qbar_100,
        r_rad_s=math.radians(3.0),
        ay_body_fps2=-4.0,
    )

    s0 = inst.step(0.1, truth, act, _nominal_elec(), _nominal_engine(), env, faults)
    alt0 = s0.altimeter_ft

    # Climb (true static drops) with blocked static port: altimeter freezes, VSI ~ 0, ASI reads LOW!
    truth.static_pressure_psf = 28.0 * PSF_PER_INHG
    for _ in range(40):
        s_blk = inst.step(0.1, truth, act, _nominal_elec(), _nominal_engine(), env, faults)
    assert abs(s_blk.altimeter_ft - alt0) < 0.5
    assert abs(s_blk.vsi_fpm) < 1.0
    assert s_blk.ias_kt < 50.0  # True static dropped while trapped static stayed high

    # Lose electrical bus power: electric Turn Coordinator spins down, mechanical slip ball survives
    unpowered_elec = ElectricalOutput(
        bus_voltage_v=0.0, battery_soc=0.0, avionics_powered=False, turn_coord_powered=False
    )
    for _ in range(100):
        s_off = inst.step(0.1, truth, act, unpowered_elec, _nominal_engine(), env, faults)
    assert not s_off.turn_coord_powered
    assert abs(s_off.turn_rate_dps) < 0.05
    assert s_off.slip_ball_norm > 0.3  # Mechanical inclinometer works without electricity


def test_flight_telemetry_frame_json_roundtrip() -> None:
    from leftseat.core.telemetry import FlightTelemetryFrame
    from leftseat.sim.simulation import C172PSimulation

    sim = C172PSimulation(seed=7)
    frame = sim.telemetry_frame(
        pilot_phase="ColdAndDark",
        active_checklist="ColdAndDarkStartup",
        active_node="WaitBusSettle",
        events=["BEFORE_START_CHECKLIST_SET"],
    )
    payload = frame.model_dump_json()
    restored = FlightTelemetryFrame.model_validate_json(payload)
    assert restored == frame
    assert restored.pilot.phase == "ColdAndDark"
    assert restored.pilot.active_checklist == "ColdAndDarkStartup"
    assert restored.pilot.active_node == "WaitBusSettle"
    assert not hasattr(restored, "pilot_phase")
    assert restored.events == ["BEFORE_START_CHECKLIST_SET"]


def test_electrical_roughness_and_slip_ball_noise_scaling() -> None:
    import numpy as np

    act = CockpitActuatorBus.cold_and_dark()
    env = EnvironmentState()
    faults = FaultConfig()
    truth = SimTruthState(ay_body_fps2=-1.5, weight_on_wheels=True)
    elec_on = ElectricalOutput(
        bus_voltage_v=28.0,
        battery_soc=0.90,
        battery_current_a=4.5,
        avionics_powered=True,
        turn_coord_powered=True,
    )
    eng_run = EngineOutput(
        running=True, audible_firing=True, rpm=1700.0, oil_pressure_psi=65.0, roughness=0.20
    )

    # Zero noise_scale produces exact deterministic physical values
    inst0 = InstrumentSuite(seed=10, noise_scale=0.0)
    for _ in range(20):
        s0 = inst0.step(0.1, truth, act, elec_on, eng_run, env, faults)
    assert s0.bus_voltage_v == 28.0
    assert s0.ammeter_a == 4.5
    assert s0.engine_roughness_g == 0.20
    assert abs(s0.slip_ball_norm - inst0._slip_ball) < 1e-12

    # Unpowered / engine-off cold-and-dark stays quiet on voltage, ammeter, and roughness
    inst_off = InstrumentSuite(seed=11, noise_scale=1.0)
    elec_off = ElectricalOutput(bus_voltage_v=0.0, battery_current_a=0.0)
    eng_off = EngineOutput(running=False, audible_firing=False, rpm=0.0, roughness=0.0)
    for _ in range(30):
        s_off = inst_off.step(0.1, truth, act, elec_off, eng_off, env, faults)
        assert s_off.bus_voltage_v == 0.0
        assert s_off.ammeter_a == 0.0
        assert s_off.engine_roughness_g == 0.0
        assert -1.0 <= s_off.slip_ball_norm <= 1.0

    # Nominal (1.0) vs elevated (2.0) noise_scale produces proportional Gaussian spread
    stds: dict[float, tuple[float, float, float, float]] = {}
    for scale in (1.0, 2.0):
        inst = InstrumentSuite(seed=123, noise_scale=scale)
        # Settle slip ball filter first
        for _ in range(40):
            inst.step(0.1, truth, act, elec_on, eng_run, env, faults)
        v_s, a_s, r_s, b_s = [], [], [], []
        for _ in range(400):
            s = inst.step(0.05, truth, act, elec_on, eng_run, env, faults)
            assert s.bus_voltage_v >= 0.0
            assert 0.0 <= s.engine_roughness_g <= 1.0
            assert -1.0 <= s.slip_ball_norm <= 1.0
            v_s.append(s.bus_voltage_v)
            a_s.append(s.ammeter_a)
            r_s.append(s.engine_roughness_g)
            b_s.append(s.slip_ball_norm)
        stds[scale] = (
            float(np.std(v_s)),
            float(np.std(a_s)),
            float(np.std(r_s)),
            float(np.std(b_s)),
        )

    for idx, expected_nominal in enumerate((0.05, 0.15, 0.012, 0.008)):
        s1 = stds[1.0][idx]
        s2 = stds[2.0][idx]
        assert 0.5 * expected_nominal <= s1 <= 1.6 * expected_nominal
        assert 1.5 * s1 <= s2 <= 2.5 * s1


def test_slip_ball_sensor_noise_does_not_couple_into_fuel_physics() -> None:
    """Cockpit inclinometer noise must never cause spurious wing-tank fuel uncovering."""
    from leftseat.core.bus import FuelSelector, MagnetoPosition
    from leftseat.sim.simulation import C172PSimulation

    header_mins: list[float] = []
    for scale in (0.0, 60.0):
        sim = C172PSimulation(seed=42, noise_scale=scale, fuel_left_gal=2.0, fuel_right_gal=2.0)
        sim.engine.running = True
        sim.engine.rpm = 1200.0
        act = CockpitActuatorBus.cold_and_dark()
        act.master_bat = True
        act.master_alt = True
        act.magneto_switch = MagnetoPosition.BOTH
        act.fuel_selector = FuelSelector.LEFT
        act.mixture = 1.0
        act.throttle = 0.20
        header_min = sim.engine._header_fuel_gal
        for _ in range(600):
            sim.step_physics(act)
            header_min = min(header_min, sim.engine._header_fuel_gal)
        assert sim.truth.engine_running
        assert not sim.truth.fuel_starved
        header_mins.append(header_min)

    assert header_mins[0] == header_mins[1] == sim.engine.HEADER_CAPACITY_GAL
