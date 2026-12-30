"""Unit tests for the 120 Hz JSBSim `c172p` 6-DOF bridge."""

from __future__ import annotations

from leftseat.core.bus import CockpitActuatorBus
from leftseat.sim.electrical import ElectricalOutput
from leftseat.sim.engine_o320 import EngineOutput
from leftseat.sim.jsbsim_bridge import JSBSimBridge
from leftseat.sim.truth import EnvironmentState


def test_parked_settle_brake_hold_and_roll_acceleration() -> None:
    env = EnvironmentState(field_elevation_ft=4.0, oat_c=15.0)
    jsb = JSBSimBridge()
    truth0 = jsb.reset_parked(env=env, settle_seconds=0.8)

    assert truth0.weight_on_wheels
    assert truth0.groundspeed_kt < 0.2
    assert abs(truth0.alt_msl_ft - 8.36) < 1.5

    # Hold parking brake at run-up power (80 BHP) -> must stay stationary
    act = CockpitActuatorBus.cold_and_dark()
    act.parking_brake = True
    elec = ElectricalOutput(bus_voltage_v=28.0, flaps_deg=0.0)
    eng = EngineOutput(running=True, rpm=1700.0, bhp=80.0, fuel_left_gal=20.0, fuel_right_gal=20.0)

    for _ in range(120):
        truth_hold = jsb.step(act, elec, eng, env)
    assert truth_hold.weight_on_wheels
    assert truth_hold.groundspeed_kt < 0.5

    # Release brakes at full takeoff power (155 BHP) -> must accelerate cleanly!
    act.parking_brake = False
    act.left_brake = 0.0
    act.right_brake = 0.0
    eng_full = EngineOutput(running=True, rpm=2350.0, bhp=155.0, fuel_left_gal=20.0, fuel_right_gal=20.0)

    for _ in range(240):  # 2.0 s
        truth_roll = jsb.step(act, elec, eng_full, env)
    assert truth_roll.groundspeed_kt > 4.0
    assert truth_roll.weight_on_wheels


def test_airborne_control_surface_and_nosewheel_sign_conventions() -> None:
    """Verify CockpitActuatorBus signs produce physically correct 6-DOF responses."""
    elec = ElectricalOutput(bus_voltage_v=28.0)
    eng = EngineOutput(running=True, rpm=2200.0, bhp=100.0, fuel_left_gal=20.0, fuel_right_gal=20.0)
    env = EnvironmentState(field_elevation_ft=4.0, oat_c=15.0)

    def _run_airborne(ail: float = 0.0, ele: float = 0.0, trim: float = 0.0, rud: float = 0.0):
        jsb = JSBSimBridge()
        jsb.fdm["ic/h-sl-ft"] = 2000.0
        jsb.fdm["ic/vc-kts"] = 90.0
        jsb.fdm["ic/psi-true-deg"] = 90.0
        jsb.fdm["ic/theta-deg"] = 0.0
        jsb.fdm["ic/phi-deg"] = 0.0
        jsb.fdm.run_ic()
        act = CockpitActuatorBus.cold_and_dark()
        act.parking_brake = False
        act.aileron = ail
        act.elevator = ele
        act.elevator_trim = trim
        act.rudder = rud
        for _ in range(30):
            truth = jsb.step(act, elec, eng, env)
        return truth

    base = _run_airborne()
    t_ail = _run_airborne(ail=0.5)
    t_ele = _run_airborne(ele=0.5)
    t_trim = _run_airborne(trim=0.5)
    t_rud = _run_airborne(rud=0.5)

    assert t_ail.p_rad_s > base.p_rad_s + 0.15  # +aileron -> right roll
    assert t_ele.q_rad_s > base.q_rad_s + 0.25  # +elevator -> nose up
    assert t_trim.q_rad_s > base.q_rad_s + 0.25  # +elevator_trim -> nose up
    assert t_rud.r_rad_s > base.r_rad_s + 0.05  # +rudder -> right aerodynamic yaw

    # Ground nosewheel steering: +rudder also turns nose RIGHT (heading increases)
    jsb_g = JSBSimBridge()
    jsb_g.reset_parked(field_elevation_ft=4.0, heading_true_deg=90.0, env=env, settle_seconds=0.5)
    act_g = CockpitActuatorBus.cold_and_dark()
    act_g.parking_brake = False
    act_g.rudder = 0.5
    eng_g = EngineOutput(running=True, rpm=1500.0, bhp=60.0, fuel_left_gal=20.0, fuel_right_gal=20.0)
    for _ in range(300):
        t_g = jsb_g.step(act_g, elec, eng_g, env)
    assert t_g.heading_true_deg > 94.0


def test_high_altitude_ktvl_atmosphere_and_no_density_double_count() -> None:
    """KTVL (6268 ft, +12 C) ambient OAT and full-power thrust must match without density double-lapse."""
    env = EnvironmentState(field_elevation_ft=6268.0, oat_c=12.0)
    jsb = JSBSimBridge()
    t0 = jsb.reset_parked(field_elevation_ft=6268.0, env=env, settle_seconds=0.5)
    jsb_oat_c = (jsb.fdm["atmosphere/T-R"] - 491.67) * 5.0 / 9.0
    assert abs(jsb_oat_c - 12.0) < 0.6

    sigma = t0.air_density_slug_ft3 / 0.0023769
    assert 0.79 <= sigma <= 0.83

    act = CockpitActuatorBus.cold_and_dark()
    act.parking_brake = True
    elec = ElectricalOutput(bus_voltage_v=28.0)
    eng = EngineOutput(
        running=True, rpm=2320.0, bhp=120.6, thrust_lbs=350.6, fuel_left_gal=20.0, fuel_right_gal=20.0
    )
    for _ in range(240):
        jsb.step(act, elec, eng, env)
    jsb_bhp = jsb.fdm["propulsion/engine/power-hp"]
    jsb_thrust = jsb.fdm["propulsion/engine/thrust-lbs"]
    assert 110.0 <= jsb_bhp <= 145.0
    assert 300.0 <= jsb_thrust <= 380.0


def test_ground_crosswind_and_tailwind_aerodynamic_stability() -> None:
    """Patched c172p CLadot/Cmadot/Cmalpha stays planted under 16 kt pure crosswind & tailwind."""
    elec = ElectricalOutput(bus_voltage_v=28.0, flaps_deg=0.0)
    eng = EngineOutput(running=True, rpm=900.0, bhp=12.0, fuel_left_gal=20.0, fuel_right_gal=20.0)
    act = CockpitActuatorBus.cold_and_dark()
    act.parking_brake = False
    act.left_brake = 0.5
    act.right_brake = 0.5

    # Heading 140 deg: pure 16 kt crosswind (u_aero ~ 0) and pure 16 kt tailwind (alpha ~ +-180 deg)
    for wn_fps, we_fps in [(12.0, 23.0), (-20.7, 17.4)]:
        env = EnvironmentState(
            field_elevation_ft=4.0,
            oat_c=15.0,
            wind_north_fps=wn_fps,
            wind_east_fps=we_fps,
        )
        jsb = JSBSimBridge()
        jsb.reset_parked(field_elevation_ft=4.0, heading_true_deg=140.0, env=env, settle_seconds=0.5)
        max_pitch = -999.0
        min_pitch = 999.0
        max_roll = 0.0
        max_ma = 0.0
        for _ in range(120 * 5):
            t = jsb.step(act, elec, eng, env)
            assert t.weight_on_wheels
            max_pitch = max(max_pitch, t.pitch_deg)
            min_pitch = min(min_pitch, t.pitch_deg)
            max_roll = max(max_roll, abs(t.roll_deg))
            max_ma = max(max_ma, abs(jsb.fdm["moments/m-aero-lbsft"]))
        assert -1.0 <= min_pitch and max_pitch <= 5.0
        assert max_roll < 3.0
        assert max_ma < 600.0
