"""Phase 10 Unit Tests: Mountain Winds, Airframe Icing, Weight & Balance, Surfaces, Windmilling & v2.0 Schema."""

from __future__ import annotations

import math

import numpy as np
import pytest

from leftseat.core.airport import (
    NORCAL_AIRPORT_ICAOS,
    load_airport,
    load_norcal_airports,
    resolve_surface_friction,
)
from leftseat.core.bus import AvionicsSensorBus, FuelSelector, MagnetoPosition
from leftseat.core.telemetry import FlightTelemetryFrame
from leftseat.core.terrain import TerrainGrid, load_norcal_terrain
from leftseat.core.weight_balance import (
    AFT_CG_LIMIT_NORMAL_IN,
    MAX_BAGGAGE_LBS,
    MAX_GROSS_NORMAL_LBS,
    WeightAndBalanceConfig,
    forward_cg_limit_in,
)
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.estimator import (
    StateEstimator,
    c172p_clean_icing_polar_ias_kt,
)
from leftseat.pilot.executive.blackboard import PilotBlackboard
from leftseat.pilot.executive.emergencies import FuelBalanceSupervisor
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.pilot.planner import GlideFootprintSolver, build_flight_plan, plan_xc_route_3d
from leftseat.server.session import SimulationSession, build_world_data
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.truth import FaultConfig
from leftseat.sim.world import WeatherCell, WindModel, WorldModel


def _make_symmetric_ridge_terrain() -> TerrainGrid:
    """Create a clean north-south Gaussian ridge (peak 6,000 ft at lon=-120.5) for exact slope testing."""
    n_lat, n_lon = 41, 81
    lats = np.linspace(38.0, 39.0, n_lat)
    lons = np.linspace(-121.0, -120.0, n_lon)
    LON, _LAT = np.meshgrid(lons, lats)
    # Peak 6,000 ft at lon = -120.5, sigma = 0.08 deg (~7 km)
    elev = 1000.0 + 5000.0 * np.exp(-0.5 * ((LON - (-120.5)) / 0.08) ** 2)
    return TerrainGrid(
        lat_min_deg=38.0,
        lat_max_deg=39.0,
        lon_min_deg=-121.0,
        lon_max_deg=-120.0,
        elev_ft_grid=elev.astype(np.float32),
        water_mask=np.zeros((n_lat, n_lon), dtype=np.uint8),
        emergency_fields=(),
    )


def test_orographic_ridge_lift_lee_wave_amplification_rotor_and_ground_taper() -> None:
    ridge = _make_symmetric_ridge_terrain()
    # Strong pure westerly wind (from 270 deg -> blowing East)
    wind = WindModel(wind_from_true_deg=270.0, speed_kt=25.0, gust_kt=0.0, seed=10)
    kpao = load_airport("KPAO")
    world = WorldModel(airport=kpao, terrain=ridge, wind=wind, turbulence_intensity=0.0, seed=10)

    # Symmetric points: west (windward, lon=-120.58) vs east (leeward, lon=-120.42)
    z_west = ridge.elevation_ft(38.5, -120.58)
    z_east = ridge.elevation_ft(38.5, -120.42)
    assert z_west == pytest.approx(z_east, abs=5.0)

    dz_de_w, dz_dn_w = ridge.gradient_en(38.5, -120.58)
    dz_de_e, dz_dn_e = ridge.gradient_en(38.5, -120.42)
    assert dz_de_w > 0.05 and dz_de_e < -0.05
    assert abs(dz_de_w + dz_de_e) < 0.005
    assert abs(dz_dn_w) < 1e-4 and abs(dz_dn_e) < 1e-4

    # Sample at 800 ft AGL: windward lift (+), leeward 1.35x amplified downdraft (-) + lee rotor turbulence
    env_w = world.sample_env(1.0, 800.0, lat_deg=38.5, lon_deg=-120.58, alt_msl_ft=z_west + 800.0)
    env_e = world.sample_env(1.0, 800.0, lat_deg=38.5, lon_deg=-120.42, alt_msl_ft=z_east + 800.0)

    assert env_w.orographic_vertical_fpm > 150.0
    assert env_e.orographic_vertical_fpm < -200.0
    # 1.35x lee-wave downdraft amplification vs symmetric windward updraft
    ratio = abs(env_e.orographic_vertical_fpm) / env_w.orographic_vertical_fpm
    assert ratio == pytest.approx(1.35, rel=0.05)
    # Lee rotor turbulence injected below 2,500 ft AGL on lee slope, not on windward slope
    w_turb = [
        world.sample_env(k * 0.25, 800.0, lat_deg=38.5, lon_deg=-120.58, alt_msl_ft=z_west + 800.0).wind_down_fps
        for k in range(1, 41)
    ]
    e_turb = [
        world.sample_env(k * 0.25, 800.0, lat_deg=38.5, lon_deg=-120.42, alt_msl_ft=z_east + 800.0).wind_down_fps
        for k in range(1, 41)
    ]
    assert float(np.std(e_turb)) > float(np.std(w_turb)) + 0.5

    # Ground taper: at h_agl = 0, vertical orographic draft vanishes cleanly
    env_gnd_w = world.sample_env(1.0, 0.0, lat_deg=38.5, lon_deg=-120.58, alt_msl_ft=z_west)
    env_gnd_e = world.sample_env(1.0, 0.0, lat_deg=38.5, lon_deg=-120.42, alt_msl_ft=z_east)
    assert env_gnd_w.orographic_vertical_fpm == pytest.approx(0.0, abs=1e-3)
    assert env_gnd_e.orographic_vertical_fpm == pytest.approx(0.0, abs=1e-3)

    # Light-wind gate (<= 14 kt): must skip terrain.gradient_en() DEM lookups completely
    calls = {"n": 0}
    orig_grad = ridge.gradient_en

    def _counting_grad(lat_deg: float, lon_deg: float, span_m: float = 1000.0) -> tuple[float, float]:
        calls["n"] += 1
        return orig_grad(lat_deg, lon_deg, span_m=span_m)

    ridge.gradient_en = _counting_grad  # type: ignore[method-assign]
    light_world = WorldModel(
        airport=kpao,
        terrain=ridge,
        wind=WindModel(wind_from_true_deg=270.0, speed_kt=12.0, gust_kt=0.0, seed=10),
        turbulence_intensity=0.0,
        seed=10,
    )
    env_light = light_world.sample_env(1.0, 800.0, lat_deg=38.5, lon_deg=-120.58, alt_msl_ft=z_west + 800.0)
    assert env_light.orographic_vertical_fpm == pytest.approx(0.0, abs=1e-6)
    assert calls["n"] == 0


def test_wind_aware_astar_raises_mountain_clearance_in_strong_sierra_wind() -> None:
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    kgoo = airports["KGOO"]
    ktrk = airports["KTRK"]

    calm_plan = build_flight_plan(
        departure=kgoo,
        destination=ktrk,
        terrain=terrain,
        wind_east_mps=0.0,
        wind_north_mps=0.0,
    )
    windy_plan = build_flight_plan(
        departure=kgoo,
        destination=ktrk,
        terrain=terrain,
        wind_east_mps=15.0,  # ~29 kt westerly cross-Sierra wind
        wind_north_mps=0.0,
    )
    assert windy_plan.cruise_alt_msl_ft >= calm_plan.cruise_alt_msl_ft + 1000.0

    # Also confirm direct plan_xc_route_3d runs cleanly with wind gradient penalty
    wps = plan_xc_route_3d(
        start_lat_deg=kgoo.ref_lat_deg,
        start_lon_deg=kgoo.ref_lon_deg,
        start_alt_msl_ft=kgoo.elevation_ft + 1000.0,
        goal_lat_deg=ktrk.ref_lat_deg,
        goal_lon_deg=ktrk.ref_lon_deg,
        goal_alt_msl_ft=ktrk.elevation_ft + 1000.0,
        preferred_cruise_alt_ft=windy_plan.cruise_alt_msl_ft,
        terrain=terrain,
        wind_east_mps=15.0,
        wind_north_mps=0.0,
    )
    assert isinstance(wps, tuple)


def test_airframe_icing_ode_immunity_to_pitot_carb_heat_and_aerodynamic_degradation() -> None:
    kpao = load_airport("KPAO")
    # Freezing cloud cell: OAT = -6C at 5,000 ft MSL (sea-level OAT = +3.9C -> -6.0C at 5,000 ft)
    ice_cell = WeatherCell(
        name="TestFreezingCloud",
        center_lat_deg=kpao.ref_lat_deg,
        center_lon_deg=kpao.ref_lon_deg,
        radius_nm=30.0,
        oat_sl_c=3.9,
        dewpoint_sl_c=3.8,
        cloud_base_msl_ft=3000.0,
        cloud_top_msl_ft=9000.0,
        visibility_sm=1.0,
        precipitation=True,
    )
    world = WorldModel(airport=kpao, wind=WindModel.calm(), weather_cells=[ice_cell], oat_c=3.9)
    sim = C172PSimulation(world=world, seed=11, noise_scale=0.0)
    sim.reset_airborne(kpao.ref_lat_deg, kpao.ref_lon_deg, 5000.0, 90.0, 310.0, throttle=0.75)

    # Turn BOTH Pitot Heat AND Carb Heat ON: structural wing ice MUST still accrete!
    act = sim.actuators
    act.pitot_heat = True
    act.carb_heat = True
    for _ in range(60 * 30):
        sim.step_pilot_cycle(act)

    assert sim.env.oat_c < -2.0
    assert sim.truth.airframe_ice_fraction > 0.12
    acc_ice = sim.truth.airframe_ice_fraction

    # Now move into warm air (+8C at sea level, 1500 ft MSL -> +5C): ice must melt cleanly
    sim.world.weather_cells = []
    sim.world.oat_c = 12.0
    sim.reset_airborne(kpao.ref_lat_deg, kpao.ref_lon_deg, 1500.0, 90.0, 310.0, throttle=0.70)
    sim.airframe_ice_fraction = acc_ice
    for _ in range(60 * 25):
        sim.step_pilot_cycle(sim.actuators)
    assert sim.truth.airframe_ice_fraction < acc_ice - 0.05

    # Aerodynamic degradation check: compare steady-state cruise IAS & stall horn at ice=0.0 vs ice=0.60
    def _steady_ias_and_stall_horn(ice_frac: float) -> tuple[float, float]:
        sim_c = C172PSimulation(
            world=WorldModel(airport=kpao, wind=WindModel.calm(), oat_c=15.0),
            faults=FaultConfig(initial_airframe_ice=ice_frac),
            seed=22,
            noise_scale=0.0,
        )
        sim_c.reset_airborne(kpao.ref_lat_deg, kpao.ref_lon_deg, 3000.0, 95.0, 310.0, throttle=0.72)
        lat_ctrl = L1LateralController()
        est = StateEstimator(kpao)
        for _ in range(60 * 24):
            st = est.update(sim_c.sensors, 1.0 / 60.0)
            sim_c.airframe_ice_fraction = ice_frac
            sim_c.actuators.throttle = 0.72
            sim_c.actuators.mixture = 1.0
            lat_ctrl.apply_bank_and_yaw(st, sim_c.actuators, 1.0 / 60.0, 0.0)
            # Hold level altitude (VSI = 0) so iced wing must carry weight with higher AoA + CDice
            alt_err = 3000.0 - st.alt_msl_ft
            vs_tgt = max(-300.0, min(300.0, 2.5 * alt_err))
            pitch_tgt = max(-4.0, min(10.0, 1.5 + 0.008 * (vs_tgt - st.vsi_fpm)))
            sim_c.actuators.elevator = max(
                -0.45, min(0.65, 0.045 * (pitch_tgt - st.pitch_deg) - 0.018 * st.pitch_rate_dps)
            )
            sim_c.step_pilot_cycle(sim_c.actuators)
        cruise_ias = sim_c.truth.ias_true_kt

        # Decelerate gently at ~1.0 G (idle power, steadily pitching up) to measure true 1-G stall horn IAS
        horn_ias = 0.0
        for step_k in range(60 * 35):
            st = est.update(sim_c.sensors, 1.0 / 60.0)
            sim_c.airframe_ice_fraction = ice_frac
            sim_c.actuators.throttle = 0.0
            lat_ctrl.apply_bank_and_yaw(st, sim_c.actuators, 1.0 / 60.0, 0.0)
            pitch_tgt = min(14.0, 1.5 + 0.45 * (step_k / 60.0))
            sim_c.actuators.elevator = max(
                -0.35, min(0.85, 0.055 * (pitch_tgt - st.pitch_deg) - 0.025 * st.pitch_rate_dps)
            )
            sim_c.step_pilot_cycle(sim_c.actuators)
            if sim_c.sensors.stall_warning_horn and sim_c.truth.load_factor_g < 1.15:
                horn_ias = sim_c.truth.ias_true_kt
                break
        return cruise_ias, horn_ias

    ias_clean, horn_clean = _steady_ias_and_stall_horn(0.0)
    ias_iced, horn_iced = _steady_ias_and_stall_horn(0.60)
    assert ias_clean - ias_iced >= 6.0, f"Expected >=6 kt cruise IAS penalty from 60% ice, got {ias_clean:.1f} vs {ias_iced:.1f}"
    assert horn_iced - horn_clean >= 6.0, f"Expected >=6 kt higher stall horn speed under 60% ice, got {horn_clean:.1f} vs {horn_iced:.1f}"


def test_zero_cheat_airframe_icing_voter_no_false_positives() -> None:
    kpao = load_airport("KPAO")

    def _make_cruise_sensors(
        *,
        oat_c: float,
        ias_kt: float,
        rpm: float = 2400.0,
        vsi_fpm: float = 0.0,
        alt_ft: float = 6500.0,
        gps_gs_kt: float | None = None,
    ) -> AvionicsSensorBus:
        s = AvionicsSensorBus()
        s.oat_c = oat_c
        s.ias_kt = ias_kt
        s.altimeter_ft = alt_ft
        s.vsi_fpm = vsi_fpm
        s.tach_rpm = rpm
        s.engine_audible_firing = True
        s.weight_on_wheels = False
        s.radar_alt_valid = False
        s.radar_alt_agl_ft = 4000.0
        s.avionics_powered = True
        s.gps_valid = True
        s.bus_voltage_v = 28.0
        s.fuel_left_gal = 18.0
        s.fuel_right_gal = 18.0
        s.gps_lat_deg = kpao.ref_lat_deg
        s.gps_lon_deg = kpao.ref_lon_deg
        s.gps_alt_msl_ft = alt_ft
        s.gps_track_deg = 270.0
        s.dg_heading_deg = 270.0
        s.mag_compass_deg = 256.0
        s.vacuum_inhg = 5.0
        s.attitude_pitch_deg = 2.0
        s.attitude_roll_deg = 0.0
        # Match TAS = IAS / sqrt(sigma) at 6500 ft (~1.10)
        s.gps_groundspeed_kt = (ias_kt * 1.10) if gps_gs_kt is None else gps_gs_kt
        return s

    # Case 1: True structural wing ice deficit (OAT = -5C, high RPM 2420, level flight, IAS sagged to 72 kt)
    est_ice = StateEstimator(kpao)
    for k in range(60 * 10):
        s = _make_cruise_sensors(oat_c=-5.0, ias_kt=72.0, rpm=2420.0, vsi_fpm=-50.0)
        s.sim_time_s = k / 60.0
        st = est_ice.update(s, 1.0 / 60.0)
    assert st.airframe_icing_suspected is True
    assert st.estimated_drag_penalty_kt >= 10.0

    # Case 2: Warm air (+12C) with slow IAS must NEVER trigger structural icing
    est_warm = StateEstimator(kpao)
    for k in range(60 * 10):
        s = _make_cruise_sensors(oat_c=12.0, ias_kt=72.0, rpm=2420.0)
        s.sim_time_s = k / 60.0
        st_warm = est_warm.update(s, 1.0 / 60.0)
    assert st_warm.airframe_icing_suspected is False

    # Case 3: Carb ice (low RPM 1750) in cold air must NOT trigger wing icing
    est_carb = StateEstimator(kpao)
    for k in range(60 * 10):
        s = _make_cruise_sensors(oat_c=-4.0, ias_kt=74.0, rpm=1750.0)
        s.sim_time_s = k / 60.0
        st_carb = est_carb.update(s, 1.0 / 60.0)
    assert st_carb.airframe_icing_suspected is False

    # Case 4: Heavy gross weight (2,378 lb) in freezing clear air at nominal cruise IAS
    wb_heavy = WeightAndBalanceConfig(
        pilot_lbs=185.0,
        copilot_lbs=175.0,
        rear_left_pax_lbs=165.0,
        rear_right_pax_lbs=160.0,
        baggage_lbs=25.0,
    )
    est_heavy = StateEstimator(kpao, weight_balance=wb_heavy)
    s_w = wb_heavy.evaluate(18.0, 18.0).speed_scale_factor
    sigma_6500 = StateEstimator._air_density_ratio(6500.0, -5.0)
    expected_heavy_ias = c172p_clean_icing_polar_ias_kt(
        2400.0, 0.0, 0.0, sigma_6500, weight_scale_factor=s_w
    )
    for k in range(60 * 12):
        s = _make_cruise_sensors(oat_c=-5.0, ias_kt=expected_heavy_ias - 1.5, rpm=2400.0)
        s.sim_time_s = k / 60.0
        st_heavy = est_heavy.update(s, 1.0 / 60.0)
    assert st_heavy.pitot_blocked is False
    assert st_heavy.airframe_icing_suspected is False

    # Case 5: Structural icing during sustained CLIMB (+400 fpm) and DESCENT (-450 fpm) MUST detect
    est_climb = StateEstimator(kpao)
    for k in range(60 * 15):
        # Full power 2520 RPM climbing only +400 fpm at 74 kt -> large energy deficit in -5C
        s = _make_cruise_sensors(oat_c=-5.0, ias_kt=74.0, rpm=2520.0, vsi_fpm=400.0)
        s.sim_time_s = k / 60.0
        st_climb = est_climb.update(s, 1.0 / 60.0)
    assert st_climb.airframe_icing_suspected is True

    est_desc = StateEstimator(kpao)
    for k in range(60 * 15):
        # High power 2150 RPM yet descending -450 fpm at 82 kt -> large drag deficit in -5C
        s = _make_cruise_sensors(oat_c=-5.0, ias_kt=82.0, rpm=2150.0, vsi_fpm=-450.0)
        s.sim_time_s = k / 60.0
        st_desc = est_desc.update(s, 1.0 / 60.0)
    assert st_desc.airframe_icing_suspected is True

    # Case 6: Compound pitot_blocked + structural icing MUST still detect via GPS-wind IAS
    est_pitot_ice = StateEstimator(kpao)
    for k in range(60 * 18):
        # Pitot frozen at 115 kt while true GPS-minus-wind IAS has sagged to 72 kt at 2420 RPM
        s = _make_cruise_sensors(
            oat_c=-5.0, ias_kt=115.0, rpm=2420.0, vsi_fpm=0.0, gps_gs_kt=72.0 * 1.10
        )
        s.sim_time_s = k / 60.0
        st_pi = est_pitot_ice.update(s, 1.0 / 60.0)
    assert st_pi.pitot_blocked is True
    assert st_pi.airframe_icing_suspected is True


def test_fuel_balance_supervisor_single_tank_leak_isolation_and_chaos_ice_warm_melt() -> None:
    kpao = load_airport("KPAO")
    sup = FuelBalanceSupervisor()
    bb = PilotBlackboard(
        destination_icao="KPAO",
        destination_runway_id="31",
    )
    bb.phase = "CruiseNavigation"
    bb.actuators.fuel_selector = FuelSelector.BOTH

    est = StateEstimator(kpao).state
    est.weight_on_wheels = False
    est.engine_audible_firing = True
    est.avionics_powered = True
    est.radar_alt_valid = True
    est.wheel_agl_ft = 1800.0
    est.fuel_left_gal = 1.1
    est.fuel_right_gal = 14.5

    # Left tank critically low (< 1.5 gal) while right is healthy -> isolate RIGHT tank
    assert sup.update(est, bb) is True
    assert bb.actuators.fuel_selector == FuelSelector.RIGHT
    assert bb.fuel_balance_active is True
    assert "FUEL_LEAK_ISOLATED_RIGHT" in bb.events

    # Must preserve single-tank isolation even below 600 ft AGL / on ApproachAndLanding
    bb.phase = "ApproachAndLanding"
    est.wheel_agl_ft = 320.0
    assert sup.update(est, bb) is True
    assert bb.actuators.fuel_selector == FuelSelector.RIGHT

    # If BOTH tanks become critically low (< 1.5 gal), restore BOTH to use every remaining drop
    est.fuel_right_gal = 1.2
    assert sup.update(est, bb) is False
    assert bb.actuators.fuel_selector == FuelSelector.BOTH

    # Chaos airframe_ice must accrete in freezing air and MELT once in warm air (not stay pinned)
    sess = SimulationSession("airborne_bay_cruise")
    sess.sim.reset_airborne(37.48, -122.20, 4500.0, 95.0, 270.0, throttle=0.72, seed=42)
    sess.pilot._has_been_airborne = True
    sess.pilot.bb.phase = "CruiseNavigation"
    sess.inject_chaos("airframe_ice")
    peak_ice = 0.0
    for _ in range(60 * 220):
        act, done = sess.pilot.step(sess.sim.sensors, sess.sim.pilot_dt)
        sess.sim.step_pilot_cycle(act, examiner=sess.examiner, pilot_phase=sess.pilot.bb.phase)
        peak_ice = max(peak_ice, sess.sim.truth.airframe_ice_fraction)
        if done:
            break
    rep = sess.examiner.finalize()
    assert sess.pilot.bb.airframe_icing_detected is True
    assert peak_ice < 0.85, f"Chaos airframe_ice should be escaped before 85%, peaked at {peak_ice:.3f}"
    assert sess.sim.truth.airframe_ice_fraction < peak_ice - 0.15, "Chaos wing ice must melt in warm air"
    assert len(rep.violations) == 0, f"Unexpected violations during Chaos airframe_ice escape: {rep.violations}"


def test_weight_and_balance_envelope_matches_jsbsim_and_preflight_gate() -> None:
    # Forward CG limit piecewise linear verification (1982 C172P POH Section 6: 35.0" <=1950 -> 38.5" @2400)
    assert forward_cg_limit_in(1850.0) == pytest.approx(35.0, abs=1e-4)
    assert forward_cg_limit_in(1950.0) == pytest.approx(35.0, abs=1e-4)
    assert forward_cg_limit_in(2400.0) == pytest.approx(38.5, abs=1e-4)
    assert forward_cg_limit_in(2175.0) == pytest.approx(36.75, abs=1e-4)

    kpao = load_airport("KPAO")
    configs = [
        ("solo_light", WeightAndBalanceConfig(pilot_lbs=160.0), 15.0, 15.0, True, False),
        ("utility_fwd", WeightAndBalanceConfig(pilot_lbs=200.0, copilot_lbs=200.0), 5.0, 5.0, True, True),
        ("heavy_normal_4pax", WeightAndBalanceConfig(pilot_lbs=185.0, copilot_lbs=175.0, rear_left_pax_lbs=165.0, rear_right_pax_lbs=160.0, baggage_lbs=25.0), 19.0, 9.0, True, False),
        ("overweight_aft_cg", WeightAndBalanceConfig(pilot_lbs=170.0, copilot_lbs=170.0, rear_left_pax_lbs=220.0, rear_right_pax_lbs=220.0, baggage_lbs=110.0), 20.0, 20.0, False, False),
    ]
    for label, wb, fl, fr, expect_normal, expect_util in configs:
        rep = wb.evaluate(fl, fr)
        assert rep.within_normal_envelope is expect_normal, f"{label}: {rep}"
        assert rep.within_utility_envelope is expect_util, f"{label}: {rep}"
        assert rep.gross_weight_lbs <= MAX_GROSS_NORMAL_LBS if expect_normal else True

        # Verify exact match with JSBSim live inertia/weight-lbs, cg-x-in, cg-y-in
        sim = C172PSimulation(
            world=WorldModel(airport=kpao, wind=WindModel.calm()),
            fuel_left_gal=fl,
            fuel_right_gal=fr,
            weight_balance=wb,
            seed=42,
            noise_scale=0.0,
        )
        assert sim.truth.gross_weight_lbs == pytest.approx(rep.gross_weight_lbs, abs=0.25), label
        assert sim.truth.cg_x_in == pytest.approx(rep.cg_x_in, abs=0.05), label
        assert sim.truth.cg_y_in == pytest.approx(rep.cg_y_in, abs=0.05), label

    # Preflight POH W&B Gate rejects overweight / aft-CG loading cleanly before cranking starter
    overweight_wb = configs[-1][1]
    sim_bad = C172PSimulation(
        world=WorldModel(airport=kpao, wind=WindModel.calm()),
        fuel_left_gal=20.0,
        fuel_right_gal=20.0,
        weight_balance=overweight_wb,
        seed=42,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        weight_balance=overweight_wb,
        initial_fuel_left_gal=20.0,
        initial_fuel_right_gal=20.0,
        enforce_wb_gate=True,
    )
    act, done = pilot.step(sim_bad.sensors, 1.0 / 60.0)
    assert done is True
    assert pilot.bb.outcome == "PREFLIGHT_WB_REJECTED"
    assert pilot.bb.wb_within_envelope is False
    assert act.magneto_switch == MagnetoPosition.OFF

    # CheckrideExaminer catches POH baggage limit violation (>120 lb) even when gross weight & CG are in-envelope
    baggage_over_wb = WeightAndBalanceConfig(
        pilot_lbs=200.0,
        copilot_lbs=200.0,
        baggage_lbs=145.0,
    )
    bag_rep = baggage_over_wb.evaluate(15.0, 15.0)
    assert bag_rep.gross_weight_lbs < MAX_GROSS_NORMAL_LBS
    assert bag_rep.forward_limit_in <= bag_rep.cg_x_in <= bag_rep.aft_limit_in
    assert bag_rep.within_normal_envelope is False
    assert bag_rep.violation_reason is not None and "BAGGAGE_EXCEEDED" in bag_rep.violation_reason

    sim_bag = C172PSimulation(
        world=WorldModel(airport=kpao, wind=WindModel.calm()),
        fuel_left_gal=15.0,
        fuel_right_gal=15.0,
        weight_balance=baggage_over_wb,
        seed=42,
        noise_scale=0.0,
    )
    sim_bag.reset_airborne(
        kpao.ref_lat_deg,
        kpao.ref_lon_deg,
        2500.0,
        90.0,
        310.0,
        fuel_left_gal=15.0,
        fuel_right_gal=15.0,
        weight_balance=baggage_over_wb,
    )
    assert sim_bag.truth.baggage_lbs == pytest.approx(145.0)
    examiner_bag = CheckrideExaminer(airport=kpao, require_gate_to_gate=False)
    examiner_bag.update(sim_bag.truth, sim_bag.actuators, 1.0 / 60.0)
    bag_checkride = examiner_bag.finalize()
    assert bag_checkride.metrics.wb_within_envelope is False
    bag_viols = [v for v in bag_checkride.violations if v.code == "WEIGHT_BALANCE_ENVELOPE_EXCEEDED"]
    assert len(bag_viols) == 1
    assert bag_viols[0].measured == pytest.approx(145.0)
    assert bag_viols[0].limit == pytest.approx(MAX_BAGGAGE_LBS)

    # Simultaneous gross-weight + baggage excess reports primary gross-weight exceedance
    sim_bag.truth.gross_weight_lbs = 2500.0
    sim_bag.truth.baggage_lbs = 145.0
    sim_bag.truth.cg_x_in = 43.0
    examiner_both = CheckrideExaminer(airport=kpao, require_gate_to_gate=False)
    examiner_both.update(sim_bag.truth, sim_bag.actuators, 1.0 / 60.0)
    both_viols = [
        v for v in examiner_both.finalize().violations if v.code == "WEIGHT_BALANCE_ENVELOPE_EXCEEDED"
    ]
    assert len(both_viols) == 1
    assert both_viols[0].measured == pytest.approx(2500.0)
    assert both_viols[0].limit == pytest.approx(MAX_GROSS_NORMAL_LBS)

    # Pure aft-CG and pure forward-CG exceedances report CG vs breached CG limit
    sim_bag.truth.gross_weight_lbs = 2100.0
    sim_bag.truth.baggage_lbs = 60.0
    sim_bag.truth.cg_x_in = 48.0
    examiner_aft = CheckrideExaminer(airport=kpao, require_gate_to_gate=False)
    examiner_aft.update(sim_bag.truth, sim_bag.actuators, 1.0 / 60.0)
    aft_viols = [
        v for v in examiner_aft.finalize().violations if v.code == "WEIGHT_BALANCE_ENVELOPE_EXCEEDED"
    ]
    assert len(aft_viols) == 1
    assert aft_viols[0].measured == pytest.approx(48.0)
    assert aft_viols[0].limit == pytest.approx(AFT_CG_LIMIT_NORMAL_IN)

    sim_bag.truth.cg_x_in = 34.0
    examiner_fwd = CheckrideExaminer(airport=kpao, require_gate_to_gate=False)
    examiner_fwd.update(sim_bag.truth, sim_bag.actuators, 1.0 / 60.0)
    fwd_viols = [
        v for v in examiner_fwd.finalize().violations if v.code == "WEIGHT_BALANCE_ENVELOPE_EXCEEDED"
    ]
    assert len(fwd_viols) == 1
    assert fwd_viols[0].measured == pytest.approx(34.0)
    assert fwd_viols[0].limit == pytest.approx(forward_cg_limit_in(2100.0))


def test_25_airports_o22_dual_runways_1c9_turf_and_surface_friction() -> None:
    assert len(NORCAL_AIRPORT_ICAOS) == 25
    assert "O22" in NORCAL_AIRPORT_ICAOS and "1C9" in NORCAL_AIRPORT_ICAOS

    airports = load_norcal_airports()
    o22 = airports["O22"]
    frazier = airports["1C9"]

    assert "17/35" in o22.runways
    assert "17G/35G" in o22.runways
    assert o22.runways["17/35"].surface == "ASPHALT"
    assert o22.runways["17G/35G"].surface == "TURF"
    assert frazier.runways["23/05"].surface == "TURF"

    # Surface lookup resolves distinct surfaces on parallel O22 runways
    rwy_p, thr_p, _ = o22.get_runway_by_end("17")
    rwy_g, thr_g, _ = o22.get_runway_by_end("17G")
    assert o22.surface_at(thr_p.lat_deg, thr_p.lon_deg) == "ASPHALT"
    assert o22.surface_at(thr_g.lat_deg, thr_g.lon_deg) == "TURF"

    # Friction profiles
    dry_asph = resolve_surface_friction("ASPHALT", wet=False)
    wet_asph = resolve_surface_friction("ASPHALT", wet=True)
    dry_turf = resolve_surface_friction("TURF", wet=False)
    assert dry_turf.rolling_friction > dry_asph.rolling_friction * 2.5
    assert wet_asph.static_friction < dry_asph.static_friction * 0.65
    assert dry_turf.bumpiness > dry_asph.bumpiness

    # Live JSBSim gear friction update reflects turf & wet asphalt
    sim_wet = C172PSimulation(
        world=WorldModel.norcal("KPAO", surface_wet=True),
        seed=5,
        noise_scale=0.0,
    )
    sim_wet.step_pilot_cycle(sim_wet.actuators)
    assert sim_wet.truth.env.surface_wet is True
    assert sim_wet.truth.gear_static_friction == pytest.approx(wet_asph.static_friction, abs=0.02)

    sim_turf = C172PSimulation(
        world=WorldModel.norcal("1C9", surface_wet=False),
        seed=5,
        noise_scale=0.0,
    )
    # Place on 1C9 turf runway 23 threshold
    rwy_f, thr_f, _ = frazier.get_runway_by_end("23")
    sim_turf.reset(lat_deg=thr_f.lat_deg, lon_deg=thr_f.lon_deg, heading_true_deg=thr_f.heading_true_deg)
    sim_turf.step_pilot_cycle(sim_turf.actuators)
    assert sim_turf.truth.env.surface_type == "TURF"
    assert sim_turf.truth.gear_rolling_friction == pytest.approx(dry_turf.rolling_friction, abs=0.005)


def test_windmilling_vs_seized_prop_drag_and_glide_footprint_shrink() -> None:
    kpao = load_airport("KPAO")

    def _run_glide(seized: bool) -> tuple[float, float, float, bool]:
        faults = FaultConfig(engine_seized=seized)
        sim = C172PSimulation(
            world=WorldModel(airport=kpao, wind=WindModel.calm(), oat_c=15.0),
            faults=faults,
            fuel_left_gal=0.0 if not seized else 15.0,
            fuel_right_gal=0.0 if not seized else 15.0,
            seed=33,
            noise_scale=0.0,
        )
        sim.reset_airborne(
            kpao.ref_lat_deg,
            kpao.ref_lon_deg,
            3500.0,
            68.0,
            310.0,
            throttle=0.0,
            fuel_left_gal=0.0 if not seized else 15.0,
            fuel_right_gal=0.0 if not seized else 15.0,
        )
        lat_ctrl = L1LateralController()
        est = StateEstimator(kpao)
        for _ in range(60 * 14):
            st = est.update(sim.sensors, 1.0 / 60.0)
            sim.actuators.throttle = 0.0
            if not seized:
                sim.actuators.mixture = 0.0
            lat_ctrl.apply_bank_and_yaw(st, sim.actuators, 1.0 / 60.0, 0.0)
            # Hold 65 KIAS
            pitch_cmd = max(-10.0, min(4.0, -5.5 + 0.35 * (st.ias_kt - 65.0)))
            sim.actuators.elevator = max(-0.5, min(0.5, 0.04 * (pitch_cmd - st.pitch_deg) - 0.015 * st.pitch_rate_dps))
            sim.step_pilot_cycle(sim.actuators)
        return (
            sim.truth.rpm,
            sim.truth.prop_drag_lbs,
            sim.truth.vertical_speed_fpm,
            sim.truth.prop_windmilling,
        )

    rpm_s, drag_s, vs_s, wm_s = _run_glide(seized=True)
    rpm_w, drag_w, vs_w, wm_w = _run_glide(seized=False)

    assert wm_s is False and rpm_s < 5.0 and drag_s == pytest.approx(0.0, abs=0.1)
    assert wm_w is True and rpm_w > 700.0 and drag_w > 18.0
    # Windmilling prop sinks noticeably faster (~50-100 fpm steeper) than stopped prop
    assert vs_w < vs_s - 40.0

    # GlideFootprintSolver ring shrinks under windmilling prop and structural icing
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    solver = GlideFootprintSolver(airports, terrain)
    res_seized = solver.solve(
        sim_time_s=0.0,
        lat_deg=kpao.ref_lat_deg,
        lon_deg=kpao.ref_lon_deg,
        alt_msl_ft=3000.0,
        heading_true_deg=310.0,
        prop_windmilling=False,
        airframe_icing_suspected=False,
    )
    res_wm = solver.solve(
        sim_time_s=0.0,
        lat_deg=kpao.ref_lat_deg,
        lon_deg=kpao.ref_lon_deg,
        alt_msl_ft=3000.0,
        heading_true_deg=310.0,
        prop_windmilling=True,
        airframe_icing_suspected=False,
    )
    res_iced = solver.solve(
        sim_time_s=0.0,
        lat_deg=kpao.ref_lat_deg,
        lon_deg=kpao.ref_lon_deg,
        alt_msl_ft=3000.0,
        heading_true_deg=310.0,
        prop_windmilling=False,
        airframe_icing_suspected=True,
    )

    def _mean_radius_deg(ring: tuple[tuple[float, float], ...]) -> float:
        return float(np.mean([math.hypot(la - kpao.ref_lat_deg, lo - kpao.ref_lon_deg) for la, lo in ring]))

    assert _mean_radius_deg(res_wm.footprint_ring_latlon) < _mean_radius_deg(res_seized.footprint_ring_latlon) * 0.92
    assert _mean_radius_deg(res_iced.footprint_ring_latlon) < _mean_radius_deg(res_seized.footprint_ring_latlon) * 0.85


def test_v2_schema_cleanliness_and_asymmetric_fuel_leak() -> None:
    world = WorldModel.norcal("KPAO")
    fp = build_flight_plan(world.airports["KPAO"], world.airports["O22"], terrain=world.terrain)
    wd = build_world_data(world, fp, scenario_id="v2_check")

    assert len(wd["airports"]) == 25
    assert set(wd["terrain"].keys()) == {"emergency_fields", "patches"}
    assert "grid_size" not in wd["terrain"]
    assert "span_m" not in wd["terrain"]
    assert "elev_ft" not in wd["terrain"]

    # Telemetry frame v2.0 has no legacy top-level pilot_phase / active_checklist / active_node
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(fuel_leak_side="LEFT", fuel_leak_rate_gph=36.0),
        fuel_left_gal=18.0,
        fuel_right_gal=18.0,
        seed=7,
    )
    for _ in range(60 * 10):
        sim.step_pilot_cycle(sim.actuators)
    # 36 GPH = 0.01 gal/s -> 0.10 gal leaked from LEFT tank in 10 s while engine off
    assert sim.truth.fuel_left_gal < sim.truth.fuel_right_gal - 0.08

    frame = sim.telemetry_frame(pilot_phase="Cruise", active_checklist="Enroute", active_node="Cruise")
    dumped = frame.model_dump()
    assert "pilot_phase" not in dumped
    assert "active_checklist" not in dumped
    assert "active_node" not in dumped
    assert dumped["pilot"]["phase"] == "Cruise"
    assert "gross_weight_lbs" in dumped and "cg_x_in" in dumped
    assert "airframe_ice_fraction" in dumped and "orographic_vertical_fpm" in dumped
    assert FlightTelemetryFrame.model_validate(dumped) == frame
