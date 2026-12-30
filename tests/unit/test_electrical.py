"""Unit tests for the C172P 28V DC / 24V battery electrical system."""

from __future__ import annotations

from leftseat.core.bus import CockpitActuatorBus, MagnetoPosition
from leftseat.sim.electrical import ElectricalSystem
from leftseat.sim.truth import FaultConfig


def test_cold_and_dark_has_zero_voltage_and_no_drain() -> None:
    elec = ElectricalSystem(initial_soc=0.90)
    act = CockpitActuatorBus.cold_and_dark()
    out = elec.step(1.0, act, engine_rpm=0.0, faults=FaultConfig())
    assert out.bus_voltage_v == 0.0
    assert out.battery_current_a == 0.0
    assert out.battery_soc == 0.90
    assert not out.avionics_powered
    assert not out.low_volts_light


def test_starter_cranking_draw_sag_and_avionics_audit() -> None:
    elec = ElectricalSystem(initial_soc=0.95)
    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.avionics_master = True  # Intentional POH violation to verify audit counter
    act.magneto_switch = MagnetoPosition.START

    out = elec.step(0.1, act, engine_rpm=150.0, faults=FaultConfig())
    assert out.starter_engaged
    assert 145.0 <= out.total_load_a <= 195.0
    assert 17.5 <= out.bus_voltage_v <= 21.0
    assert out.low_volts_light
    assert out.avionics_on_during_crank_events == 1
    assert out.battery_soc < 0.95


def test_alternator_regulates_28v_and_recharges_battery() -> None:
    elec = ElectricalSystem(initial_soc=0.80)
    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.avionics_master = True
    act.beacon_light = True

    for _ in range(120):
        out = elec.step(0.1, act, engine_rpm=1700.0, faults=FaultConfig())

    assert abs(out.bus_voltage_v - 28.0) < 0.05
    assert out.battery_current_a > 0.0
    assert out.alternator_current_a > out.total_load_a
    assert out.battery_soc > 0.80
    assert out.avionics_powered
    assert not out.low_volts_light


def test_alternator_failure_triggers_low_volts_light() -> None:
    elec = ElectricalSystem(initial_soc=0.70)
    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.avionics_master = True
    act.pitot_heat = True
    act.landing_light = True
    faults = FaultConfig(alternator_failed=True)

    out = elec.step(0.1, act, engine_rpm=2200.0, faults=faults)
    assert out.alternator_current_a == 0.0
    assert out.battery_current_a < -20.0
    assert out.bus_voltage_v < 24.5
    assert out.low_volts_light


def test_overvoltage_relay_trips_and_resets_on_alt_cycle() -> None:
    elec = ElectricalSystem(initial_soc=0.90)
    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    faults = FaultConfig(alternator_overvoltage=True)

    out = elec.step(0.1, act, engine_rpm=1700.0, faults=faults)
    assert out.overvoltage_relay_tripped
    assert out.alternator_current_a == 0.0

    # Clear fault, cycle ALT OFF then ON -> relay resets
    faults.alternator_overvoltage = False
    act.master_alt = False
    elec.step(0.1, act, engine_rpm=1700.0, faults=faults)
    act.master_alt = True
    out2 = elec.step(0.1, act, engine_rpm=1700.0, faults=faults)
    assert not out2.overvoltage_relay_tripped
    assert abs(out2.bus_voltage_v - 28.0) < 0.05


def test_flap_motor_requires_bus_power_and_pitot_draws_10a() -> None:
    elec = ElectricalSystem(initial_soc=0.95)
    act = CockpitActuatorBus.cold_and_dark()
    act.flaps_detent_deg = 30

    # Unpowered: flaps must not move
    out_off = elec.step(2.0, act, engine_rpm=0.0, faults=FaultConfig())
    assert out_off.flaps_deg == 0.0

    # Powered: flaps move to 30 deg in ~6 seconds
    act.master_bat = True
    act.master_alt = True
    for _ in range(80):
        out = elec.step(0.1, act, engine_rpm=1500.0, faults=FaultConfig())
    assert abs(out.flaps_deg - 30.0) < 0.1

    # Pitot heat adds ~10 A load
    load_before = out.total_load_a
    act.pitot_heat = True
    out_pitot = elec.step(0.1, act, engine_rpm=1500.0, faults=FaultConfig())
    assert abs((out_pitot.total_load_a - load_before) - 10.0) < 0.2
    assert out_pitot.pitot_heat_active
