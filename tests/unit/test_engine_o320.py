"""Unit tests for the study-level Lycoming O-320-D2J engine & fuel system."""

from __future__ import annotations

from leftseat.core.bus import CockpitActuatorBus, FuelSelector, MagnetoPosition
from leftseat.sim.electrical import ElectricalSystem
from leftseat.sim.engine_o320 import LycomingO320Engine
from leftseat.sim.truth import EnvironmentState, FaultConfig


def _run_coupled(
    eng: LycomingO320Engine,
    elec: ElectricalSystem,
    act: CockpitActuatorBus,
    env: EnvironmentState,
    faults: FaultConfig,
    seconds: float,
    dt: float = 1.0 / 60.0,
    slip_ball: float = 0.0,
):
    steps = int(round(seconds / dt))
    out = eng.last_output
    for _ in range(steps):
        e_out = elec.step(dt, act, eng.rpm, faults)
        out = eng.step(dt, act, e_out, env, faults, slip_ball_norm=slip_ball)
    return out


def test_underprimed_cold_start_cranks_without_catching() -> None:
    env = EnvironmentState(oat_c=5.0)
    faults = FaultConfig()
    elec = ElectricalSystem(initial_soc=0.95)
    eng = LycomingO320Engine(ambient_c=env.oat_c)
    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.throttle = 0.16
    act.mixture = 1.0
    act.magneto_switch = MagnetoPosition.START

    out = _run_coupled(eng, elec, act, env, faults, seconds=4.0)
    assert not out.running
    assert 100.0 <= out.rpm <= 260.0
    assert elec.battery_soc < 0.95


def test_properly_primed_cold_start_catches_and_builds_oil_pressure() -> None:
    env = EnvironmentState(oat_c=10.0)
    faults = FaultConfig()
    elec = ElectricalSystem(initial_soc=0.95)
    eng = LycomingO320Engine(ambient_c=env.oat_c)
    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.primer_stroke_count = 3
    act.primer_locked = True
    act.throttle = 0.16
    act.mixture = 1.0
    act.magneto_switch = MagnetoPosition.START

    # Crank until catch
    for _ in range(300):
        e_out = elec.step(1 / 60.0, act, eng.rpm, faults)
        out = eng.step(1 / 60.0, act, e_out, env, faults)
        if out.rpm >= 520.0:
            act.magneto_switch = MagnetoPosition.BOTH
            break

    assert act.magneto_switch == MagnetoPosition.BOTH
    out = _run_coupled(eng, elec, act, env, faults, seconds=6.0)
    assert out.running
    assert out.rpm >= 750.0
    assert out.oil_pressure_psi >= 35.0


def test_warm_start_succeeds_without_priming() -> None:
    env = EnvironmentState(oat_c=18.0)
    faults = FaultConfig()
    elec = ElectricalSystem(initial_soc=0.95)
    eng = LycomingO320Engine(ambient_c=env.oat_c)
    eng.reset(ambient_c=env.oat_c, warm_start=True)
    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.throttle = 0.16
    act.mixture = 1.0
    act.magneto_switch = MagnetoPosition.START

    for _ in range(240):
        e_out = elec.step(1 / 60.0, act, eng.rpm, faults)
        out = eng.step(1 / 60.0, act, e_out, env, faults)
        if out.rpm >= 520.0:
            act.magneto_switch = MagnetoPosition.BOTH
            break

    out = _run_coupled(eng, elec, act, env, faults, seconds=3.0)
    assert out.running
    assert out.rpm >= 750.0


def test_overprimed_flooded_start_and_poh_recovery() -> None:
    env = EnvironmentState(oat_c=15.0)
    faults = FaultConfig()
    elec = ElectricalSystem(initial_soc=0.95)
    eng = LycomingO320Engine(ambient_c=env.oat_c)
    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    # Excessively over-prime (9 strokes = 27 g -> flooded!)
    act.primer_stroke_count = 9
    act.throttle = 0.16
    act.mixture = 1.0
    act.magneto_switch = MagnetoPosition.START

    out = _run_coupled(eng, elec, act, env, faults, seconds=3.0)
    assert out.cylinders_flooded
    assert not out.running

    # POH Flooded Start: Mixture ICO, Throttle FULL OPEN, crank until firing/clear
    act.mixture = 0.0
    act.throttle = 1.0
    out = _run_coupled(eng, elec, act, env, faults, seconds=3.5)
    assert not out.cylinders_flooded

    # Retard throttle & advance mixture to FULL RICH while cranking
    act.throttle = 0.18
    act.mixture = 1.0
    for _ in range(240):
        e_out = elec.step(1 / 60.0, act, eng.rpm, faults)
        out = eng.step(1 / 60.0, act, e_out, env, faults)
        if out.rpm >= 520.0:
            act.magneto_switch = MagnetoPosition.BOTH
            break

    out = _run_coupled(eng, elec, act, env, faults, seconds=3.0)
    assert out.running
    assert out.rpm >= 750.0


def test_carburetor_icing_accretion_and_carb_heat_melt_recovery() -> None:
    env = EnvironmentState(oat_c=12.0, relative_humidity=0.92)
    faults = FaultConfig()
    elec = ElectricalSystem(initial_soc=0.95)
    eng = LycomingO320Engine(ambient_c=env.oat_c)
    eng.reset(ambient_c=env.oat_c, warm_start=True)

    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.throttle = 0.45
    act.mixture = 1.0
    act.magneto_switch = MagnetoPosition.BOTH
    eng.running = True
    eng.rpm = 1700.0

    # Baseline clean RPM at fixed throttle
    out_clean = _run_coupled(eng, elec, act, env, faults, seconds=4.0)
    clean_rpm = out_clean.rpm

    # Run at partially closed throttle in humid air -> carb ice accretes
    act.throttle = 0.18
    out_icing = _run_coupled(eng, elec, act, env, faults, seconds=90.0)
    assert out_icing.carb_ice_fraction > 0.15

    # Return to run-up throttle 0.45 -> noticeably lower RPM due to venturi ice constriction
    act.throttle = 0.45
    out_iced = _run_coupled(eng, elec, act, env, faults, seconds=3.0)
    assert out_iced.rpm < clean_rpm - 80.0

    # Pull Carb Heat ON -> melts ice with transient roughness, then restores RPM
    act.carb_heat = True
    max_rough = 0.0
    for _ in range(900):  # 15 s
        e_out = elec.step(1 / 60.0, act, eng.rpm, faults)
        out = eng.step(1 / 60.0, act, e_out, env, faults)
        max_rough = max(max_rough, out.roughness)

    assert max_rough >= 0.25  # Water ingestion roughness during melt
    assert out.carb_ice_fraction < 0.02

    # Carb Heat OFF -> full RPM recovered!
    act.carb_heat = False
    out_recovered = _run_coupled(eng, elec, act, env, faults, seconds=3.0)
    assert abs(out_recovered.rpm - clean_rpm) < 35.0


def test_magneto_drop_fouling_and_leaned_burnoff_recovery() -> None:
    env = EnvironmentState(oat_c=15.0)
    faults = FaultConfig(initial_fouling_right=0.80)
    elec = ElectricalSystem(initial_soc=0.95)
    eng = LycomingO320Engine(ambient_c=env.oat_c)
    eng.reset(ambient_c=env.oat_c, faults=faults, warm_start=True)

    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.throttle = 0.46
    act.mixture = 1.0
    act.magneto_switch = MagnetoPosition.BOTH
    eng.running = True
    eng.rpm = 1700.0

    base = _run_coupled(eng, elec, act, env, faults, seconds=3.0).rpm

    # Left mag (clean): nominal ~70-90 RPM drop
    act.magneto_switch = MagnetoPosition.LEFT
    left_rpm = _run_coupled(eng, elec, act, env, faults, seconds=3.0).rpm
    left_drop = base - left_rpm
    assert 45.0 <= left_drop <= 115.0

    # Right mag (fouled): excessive > 150 RPM drop & high roughness
    act.magneto_switch = MagnetoPosition.BOTH
    _run_coupled(eng, elec, act, env, faults, seconds=2.0)
    act.magneto_switch = MagnetoPosition.RIGHT
    out_r = _run_coupled(eng, elec, act, env, faults, seconds=3.0)
    right_drop = base - out_r.rpm
    assert right_drop > 150.0
    assert out_r.roughness > 0.30

    # Perform POH high-RPM leaned burnoff (2100 RPM, stoich mixture ~0.74 for 20 s)
    act.magneto_switch = MagnetoPosition.BOTH
    act.throttle = 0.72
    act.mixture = 0.74
    out_burn = _run_coupled(eng, elec, act, env, faults, seconds=22.0)
    assert out_burn.rpm >= 1950.0
    assert out_burn.fouling_right < 0.08

    # Re-test Right mag at run-up throttle -> back within POH 125 RPM limit!
    act.throttle = 0.46
    act.mixture = 1.0
    base2 = _run_coupled(eng, elec, act, env, faults, seconds=3.0).rpm
    act.magneto_switch = MagnetoPosition.RIGHT
    out_r2 = _run_coupled(eng, elec, act, env, faults, seconds=3.0)
    assert (base2 - out_r2.rpm) <= 125.0


def test_egt_peaks_at_stoichiometric_mixture() -> None:
    env = EnvironmentState(oat_c=15.0)
    faults = FaultConfig()
    elec = ElectricalSystem(initial_soc=0.95)
    eng = LycomingO320Engine(ambient_c=env.oat_c)
    eng.reset(ambient_c=env.oat_c, warm_start=True)

    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.throttle = 0.70
    act.magneto_switch = MagnetoPosition.BOTH
    eng.running = True
    eng.rpm = 2100.0

    egts = {}
    for mix in (1.0, 0.74, 0.58):
        act.mixture = mix
        out = _run_coupled(eng, elec, act, env, faults, seconds=12.0)
        egts[mix] = out.egt_f

    assert egts[0.74] > egts[1.0] + 60.0
    assert egts[0.74] > egts[0.58] + 40.0


def test_fuel_selector_off_and_low_fuel_slip_uncovering() -> None:
    env = EnvironmentState(oat_c=15.0)
    faults = FaultConfig()
    elec = ElectricalSystem(initial_soc=0.95)
    eng = LycomingO320Engine(initial_fuel_left_gal=1.5, initial_fuel_right_gal=1.5)
    eng.reset(initial_fuel_left_gal=1.5, initial_fuel_right_gal=1.5, warm_start=True)

    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.throttle = 0.55
    act.mixture = 1.0
    act.magneto_switch = MagnetoPosition.BOTH
    act.fuel_selector = FuelSelector.LEFT
    eng.running = True
    eng.rpm = 1800.0

    # Uncoordinated left slip with < 3 gal on LEFT tank uncovers pickup port -> starves!
    out = _run_coupled(eng, elec, act, env, faults, seconds=12.0, slip_ball=-0.65)
    assert out.fuel_starved
    assert not out.running


def test_organic_rich_idle_fouling_and_unlocked_primer_leak() -> None:
    env = EnvironmentState(oat_c=15.0, relative_humidity=0.0)  # Dry air to isolate plug fouling
    faults = FaultConfig()
    elec = ElectricalSystem(initial_soc=0.95)
    eng = LycomingO320Engine(ambient_c=env.oat_c)
    eng.reset(ambient_c=env.oat_c, warm_start=True)

    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.magneto_switch = MagnetoPosition.BOTH
    act.throttle = 0.04
    act.mixture = 1.0
    eng.running = True
    eng.rpm = 720.0

    # 10 minutes of low-RPM full-rich ground idling organically fouls spark plugs
    out_idle = _run_coupled(eng, elec, act, env, faults, seconds=600.0, dt=0.1)
    assert out_idle.fouling_left >= 0.40
    assert out_idle.fouling_right >= 0.40

    # At run-up throttle, single-mag drop now exceeds 150 RPM
    act.throttle = 0.46
    base = _run_coupled(eng, elec, act, env, faults, seconds=3.0).rpm
    act.magneto_switch = MagnetoPosition.RIGHT
    r_rpm = _run_coupled(eng, elec, act, env, faults, seconds=3.0).rpm
    assert (base - r_rpm) > 150.0

    # Unlocked primer leaks fuel into intake, enriches mixture (cools EGT at peak), & adds roughness
    eng2 = LycomingO320Engine(ambient_c=env.oat_c)
    eng2.reset(ambient_c=env.oat_c, warm_start=True)
    eng2.running = True
    eng2.rpm = 2000.0
    act2 = CockpitActuatorBus.cold_and_dark()
    act2.master_bat = True
    act2.master_alt = True
    act2.magneto_switch = MagnetoPosition.BOTH
    act2.throttle = 0.65
    act2.mixture = 0.85
    act2.primer_locked = True
    out_locked = _run_coupled(eng2, elec, act2, env, faults, seconds=25.0)
    act2.primer_locked = False
    out_unlocked = _run_coupled(eng2, elec, act2, env, faults, seconds=20.0)
    assert out_unlocked.primer_fuel_mass_g > 0.1
    assert out_unlocked.roughness >= out_locked.roughness + 0.10
    assert out_unlocked.fuel_flow_gph > out_locked.fuel_flow_gph + 0.2
    assert out_unlocked.egt_f < out_locked.egt_f - 10.0


def test_non_curable_partial_magneto_fault_survives_burnoff() -> None:
    env = EnvironmentState(oat_c=15.0)
    faults = FaultConfig(right_mag_partial_fault=True)
    elec = ElectricalSystem(initial_soc=0.95)
    eng = LycomingO320Engine(ambient_c=env.oat_c)
    eng.reset(ambient_c=env.oat_c, faults=faults, warm_start=True)

    act = CockpitActuatorBus.cold_and_dark()
    act.master_bat = True
    act.master_alt = True
    act.magneto_switch = MagnetoPosition.BOTH
    act.throttle = 0.46
    act.mixture = 1.0
    eng.running = True
    eng.rpm = 1700.0

    # Perform full high-RPM leaned burnoff
    act.throttle = 0.72
    act.mixture = 0.74
    _run_coupled(eng, elec, act, env, faults, seconds=22.0)

    # Re-test Right mag -> still audibly firing, but persistent >150 RPM drop!
    act.throttle = 0.46
    act.mixture = 1.0
    base = _run_coupled(eng, elec, act, env, faults, seconds=3.0).rpm
    act.magneto_switch = MagnetoPosition.RIGHT
    out_r = _run_coupled(eng, elec, act, env, faults, seconds=3.0)
    assert out_r.audible_firing
    assert (base - out_r.rpm) > 150.0
