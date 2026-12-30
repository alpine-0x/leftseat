"""Unit tests for the independent ground-truth FAA Checkride & POH Examiner."""

from __future__ import annotations

import math

from leftseat.core.airport import load_airport
from leftseat.core.bus import CockpitActuatorBus
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.truth import SimTruthState


def _make_examiner(require_gate_to_gate: bool = False) -> CheckrideExaminer:
    kpao = load_airport("KPAO")
    _, thr, _ = kpao.get_runway_by_end("31")
    return CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        cruise_alt_msl_ft=1004.0,
        cruise_ias_kt=90.0,
        cruise_heading_true_deg=(thr.heading_true_deg + 180.0) % 360.0,
        require_gate_to_gate=require_gate_to_gate,
    )


def test_examiner_flags_poh_airframe_and_flap_exceedances() -> None:
    ex = _make_examiner()
    act = CockpitActuatorBus.cold_and_dark()
    t = SimTruthState(weight_on_wheels=False, alt_agl_ft=500.0, load_factor_g=1.0)

    # Settle airborne timer > 0.3 s
    for i in range(5):
        t.sim_time_s = i * 0.1
        ex.update(t, act, 0.1)

    # Vne exceedance
    t.sim_time_s = 1.0
    t.ias_true_kt = 162.0
    ex.update(t, act, 0.1)

    # Vfe(10) exceedance
    t.sim_time_s = 1.2
    t.flaps_deg = 10.0
    t.ias_true_kt = 114.0
    ex.update(t, act, 0.1)

    # Vfe(30) exceedance
    t.sim_time_s = 1.4
    t.flaps_deg = 25.0
    t.ias_true_kt = 89.0
    ex.update(t, act, 0.1)

    # +G and -G exceedances
    t.sim_time_s = 1.6
    t.flaps_deg = 0.0
    t.ias_true_kt = 100.0
    t.load_factor_g = 4.1
    ex.update(t, act, 0.1)
    t.sim_time_s = 1.7
    t.load_factor_g = -1.8
    ex.update(t, act, 0.1)

    # Sustained stall break
    t.load_factor_g = 1.0
    t.alpha_deg = 17.5
    for k in range(5):
        t.sim_time_s = 2.0 + k * 0.1
        ex.update(t, act, 0.1)

    rep = ex.finalize()
    codes = {v.code for v in rep.violations}
    assert not rep.passed
    assert {
        "VNE_EXCEEDED",
        "VFE_10_EXCEEDED",
        "VFE_30_EXCEEDED",
        "MAX_G_EXCEEDED",
        "MIN_G_EXCEEDED",
        "AERODYNAMIC_STALL",
    }.issubset(codes)


def test_examiner_flags_touchdown_precision_and_taxi_violations() -> None:
    kpao = load_airport("KPAO")
    rwy, thr, _ = kpao.get_runway_by_end("31")
    ex = _make_examiner()
    act = CockpitActuatorBus.cold_and_dark()

    # Climb above 50 ft AGL first
    t_air = SimTruthState(
        sim_time_s=10.0,
        weight_on_wheels=False,
        alt_agl_ft=120.0,
        vertical_speed_fpm=-310.0,
        heading_true_deg=thr.heading_true_deg + 5.5,
    )
    ex.update(t_air, act, 0.1, pilot_phase="ApproachAndLanding")

    # Bad touchdown: 320 m down runway (> first third 248 m), 4.5 m off centerline, 310 fpm, 5.5 deg crab
    e_td, n_td = rwy.enu_from_local("31", 320.0, 4.5, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat_td, lon_td = kpao.enu_to_latlon(e_td, n_td)
    t_td = SimTruthState(
        sim_time_s=10.1,
        lat_deg=lat_td,
        lon_deg=lon_td,
        weight_on_wheels=True,
        alt_agl_ft=4.4,
        vertical_speed_fpm=-310.0,
        heading_true_deg=thr.heading_true_deg + 5.5,
        ias_true_kt=58.0,
        groundspeed_kt=58.0,
    )
    ex.update(t_td, act, 0.1, pilot_phase="ApproachAndLanding")

    # Taxi overspeed (straight & turn) + off-centerline
    e_off, n_off = kpao.node_enu("A_2")
    lat_off, lon_off = kpao.enu_to_latlon(e_off + 3.0, n_off)
    t_tx = SimTruthState(
        sim_time_s=20.0,
        lat_deg=lat_off,
        lon_deg=lon_off,
        weight_on_wheels=True,
        groundspeed_kt=14.0,
        r_rad_s=0.0,
    )
    ex.update(t_tx, act, 0.1, pilot_phase="TaxiToParking")

    t_turn = SimTruthState(
        sim_time_s=21.0,
        lat_deg=lat_off,
        lon_deg=lon_off,
        weight_on_wheels=True,
        groundspeed_kt=7.5,
        r_rad_s=math.radians(12.0),
    )
    for k in range(5):
        t_turn.sim_time_s = 21.0 + k * 0.1
        ex.update(t_turn, act, 0.1, pilot_phase="TaxiToParking")

    rep = ex.finalize()
    codes = {v.code for v in rep.violations}
    assert not rep.passed
    assert {
        "TOUCHDOWN_ZONE_MISSED",
        "TOUCHDOWN_CENTERLINE_OFFSET",
        "TOUCHDOWN_CRAB_EXCESSIVE",
        "HARD_LANDING",
        "TAXI_STRAIGHT_OVERSPEED",
        "TAXI_TURN_OVERSPEED",
        "TAXI_CENTERLINE_DEVIATION",
    }.issubset(codes)


def test_examiner_flags_avionics_on_crank_oil_timeout_and_cruise_drift() -> None:
    ex = _make_examiner(require_gate_to_gate=True)
    act = CockpitActuatorBus.cold_and_dark()
    t = SimTruthState(
        sim_time_s=0.0,
        engine_running=True,
        oil_pressure_psi=5.0,
        avionics_on_during_crank_events=1,
        weight_on_wheels=True,
    )
    ex.update(t, act, 0.1)

    t.sim_time_s = 32.0
    ex.update(t, act, 0.1)

    # Cruise drift after 5 s stabilized (engine still running -> not shut down!)
    t_cr = SimTruthState(
        sim_time_s=50.0,
        engine_running=True,
        rpm=2200.0,
        weight_on_wheels=False,
        alt_msl_ft=1150.0,  # +146 ft > 100 ft
        alt_agl_ft=1146.0,
        ias_true_kt=105.0,  # +15 kt > 10 kt
        track_true_deg=170.0,  # +26 deg > 10 deg
    )
    ex.update(t_cr, act, 0.1, pilot_phase="CruiseNavigation")
    t_cr.sim_time_s = 56.0
    ex.update(t_cr, act, 0.1, pilot_phase="CruiseNavigation")

    rep = ex.finalize()
    codes = {v.code for v in rep.violations}
    assert not rep.passed
    assert {
        "AVIONICS_ON_DURING_START",
        "OIL_PRESSURE_TIMEOUT",
        "CRUISE_ALTITUDE_DEVIATION",
        "CRUISE_AIRSPEED_DEVIATION",
        "CRUISE_HEADING_DEVIATION",
        "RUNUP_INCOMPLETE",
        "NO_RUNWAY_LANDING",
        "NOT_SHUTDOWN_SECURED",
    }.issubset(codes)
    assert "Checkride FAIL" in rep.summary()


def test_examiner_flags_high_speed_rollout_excursion_and_missing_approach_carb_heat() -> None:
    kpao = load_airport("KPAO")
    rwy, thr, _ = kpao.get_runway_by_end("31")
    ex = _make_examiner(require_gate_to_gate=True)
    act = CockpitActuatorBus.cold_and_dark()
    act.carb_heat = False  # Never applied on approach

    # Airborne above 50 ft AGL
    t_air = SimTruthState(
        sim_time_s=100.0,
        weight_on_wheels=False,
        alt_agl_ft=120.0,
        ias_true_kt=65.0,
        vertical_speed_fpm=-150.0,
        heading_true_deg=thr.heading_true_deg,
    )
    ex.update(t_air, act, 0.1, pilot_phase="ApproachAndLanding")

    # Good touchdown on centerline
    e_td, n_td = rwy.enu_from_local("31", 150.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat_td, lon_td = kpao.enu_to_latlon(e_td, n_td)
    t_td = SimTruthState(
        sim_time_s=100.1,
        lat_deg=lat_td,
        lon_deg=lon_td,
        weight_on_wheels=True,
        alt_agl_ft=4.4,
        vertical_speed_fpm=-150.0,
        heading_true_deg=thr.heading_true_deg,
        ias_true_kt=55.0,
        groundspeed_kt=55.0,
    )
    ex.update(t_td, act, 0.1, pilot_phase="ApproachAndLanding")

    # Immediate high-speed lateral excursion off runway edge (15 m > 10.67 + 1.0 m) while still ApproachAndLanding
    e_exc, n_exc = rwy.enu_from_local("31", 210.0, 15.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat_exc, lon_exc = kpao.enu_to_latlon(e_exc, n_exc)
    t_exc = SimTruthState(
        sim_time_s=102.0,
        lat_deg=lat_exc,
        lon_deg=lon_exc,
        weight_on_wheels=True,
        alt_agl_ft=4.4,
        groundspeed_kt=45.0,
    )
    ex.update(t_exc, act, 0.1, pilot_phase="ApproachAndLanding")

    rep = ex.finalize()
    codes = {v.code for v in rep.violations}
    assert not rep.passed
    assert "RUNWAY_EXCURSION" in codes
    assert "CARB_HEAT_NOT_USED_APPROACH" in codes
