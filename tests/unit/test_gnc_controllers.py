"""Closed-loop 120 Hz JSBSim unit tests for Phase 2 GNC controllers.

Tests:
- POH Crosswind Taxi aileron/elevator laws across all wind quadrants
- Stanley Ground Taxi centerline precision + 5 m Hold-Short stop
- TECS climb/altitude capture, hard 1.25*Vs stall protection, and Engine-Out best-glide mode
- L1 lateral centerline intercept in a 12 kt crosswind + coordinated slip-ball yaw damper
- Stabilized Approach Gate (200 ft AGL) Go-Around on unstable approach & ADS-B runway incursion
- Radar-Altimeter Crosswind De-Crab Flare in both right and left 12 kt gusty crosswinds
"""

from __future__ import annotations

from leftseat.core.airport import load_airport
from leftseat.core.bus import AdsbTarget, CockpitActuatorBus, FuelSelector, MagnetoPosition
from leftseat.core.geo import distance_m, heading_diff_deg
from leftseat.pilot.control.approach import ApproachAndLandingController
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.control.taxi import (
    StanleyTaxiController,
    compute_poh_crosswind_taxi_controls,
)
from leftseat.pilot.control.tecs import TECSController, stall_speed_kias
from leftseat.pilot.estimator import StateEstimator
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.world import WindModel, WorldModel


def test_poh_crosswind_taxi_control_quadrants() -> None:
    # Calm wind -> neutral controls
    assert compute_poh_crosswind_taxi_controls(324.0, 0.0, 0.5) == (0.0, 0.0)

    # Right quartering headwind (heading 000, wind FROM 045 @ 15 kt): aileron RIGHT (+), elevator neutral
    ail, ele = compute_poh_crosswind_taxi_controls(0.0, 45.0, 15.0)
    assert ail > 0.6 and abs(ele) < 1e-6

    # Left quartering headwind (heading 000, wind FROM 315 @ 15 kt): aileron LEFT (-), elevator neutral
    ail, ele = compute_poh_crosswind_taxi_controls(0.0, 315.0, 15.0)
    assert ail < -0.6 and abs(ele) < 1e-6

    # Right quartering tailwind (heading 000, wind FROM 135 @ 15 kt): "dive away" -> aileron LEFT (-), elevator DOWN (-)
    ail, ele = compute_poh_crosswind_taxi_controls(0.0, 135.0, 15.0)
    assert ail < -0.6 and ele < -0.2

    # Left quartering tailwind (heading 000, wind FROM 225 @ 15 kt): aileron RIGHT (+), elevator DOWN (-)
    ail, ele = compute_poh_crosswind_taxi_controls(0.0, 225.0, 15.0)
    assert ail > 0.6 and ele < -0.2


def test_stanley_taxi_centerline_and_hold_short_standoff() -> None:
    kpao = load_airport("KPAO")
    world = WorldModel(airport=kpao, wind=WindModel.calm())
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=11, noise_scale=1.0)
    # Start warmed & running at PARK_1 to isolate Stanley taxi test
    sim.engine.running = True
    sim.engine.rpm = 1000.0
    sim.engine._oil_gallery_prime = 1.0
    sim.engine.oil_pressure_psi = 65.0
    sim.instruments.vacuum_inhg = 5.0
    sim.instruments.gyro_spin_fraction = 1.0
    act = CockpitActuatorBus(
        parking_brake=False,
        throttle=0.16,
        mixture=1.0,
        fuel_selector=FuelSelector.BOTH,
        magneto_switch=MagnetoPosition.BOTH,
        master_bat=True,
        master_alt=True,
        avionics_master=True,
        taxi_light=True,
        kollsman_inhg=29.92,
    )
    sim.step_pilot_cycle(act)

    est = StateEstimator(kpao)
    route = kpao.route_a_star("PARK_1", "HOLD_31")
    taxi = StanleyTaxiController(kpao, route)  # Auto-applies 5.0 m Hold-Short standoff
    ex = CheckrideExaminer(kpao, target_runway_id="31", require_gate_to_gate=False)

    arrived = False
    for _ in range(60 * 320):
        st = est.update(sim.sensors, 1.0 / 60.0)
        tx = taxi.step(st, act, 1.0 / 60.0)
        sim.step_pilot_cycle(act, examiner=ex, pilot_phase="TaxiToRunup")
        if tx.arrived:
            arrived = True
            break

    rep = ex.finalize()
    assert arrived
    assert rep.passed, rep.summary()
    assert rep.metrics.taxi_centerline_rms_m < 1.5
    assert rep.metrics.taxi_max_straight_kt <= 12.0
    assert rep.metrics.taxi_max_turn_kt <= 6.0

    # Verify crisp stop ~5 m prior to HOLD_31 node
    hold = kpao.nodes["HOLD_31"]
    d_hold = distance_m(sim.truth.lat_deg, sim.truth.lon_deg, hold.lat_deg, hold.lon_deg)
    assert 3.0 <= d_hold <= 7.5
    assert sim.truth.groundspeed_kt < 0.6


def test_tecs_altitude_capture_low_speed_protection_and_engine_out_glide() -> None:
    kpao = load_airport("KPAO")
    sim = C172PSimulation(world=WorldModel(airport=kpao), seed=21, noise_scale=1.0)
    sim.reset_airborne(
        lat_deg=kpao.ref_lat_deg,
        lon_deg=kpao.ref_lon_deg,
        alt_msl_ft=1000.0,
        ias_kt=82.0,
        heading_true_deg=324.0,
        throttle=0.65,
        seed=21,
    )
    est = StateEstimator(kpao)
    tecs = TECSController()
    lat_c = L1LateralController()
    act = sim.actuators

    # 1) Climb & capture 1400 ft MSL @ 90 KIAS cleanly
    for _ in range(60 * 55):
        st = est.update(sim.sensors, 1.0 / 60.0)
        tecs.step(st, act, 1.0 / 60.0, target_ias_kt=90.0, target_alt_ft=1400.0)
        lat_c.track_heading(st, act, 1.0 / 60.0, 324.0)
        sim.step_pilot_cycle(act)

    assert abs(sim.truth.alt_msl_ft - 1400.0) < 25.0
    assert abs(sim.truth.ias_true_kt - 90.0) < 3.5

    # 2) Low-speed envelope protection: commanding dangerous 40 KIAS must clamp >= 1.25*Vs without stalling
    min_ias = 999.0
    max_alpha = 0.0
    for _ in range(60 * 15):
        st = est.update(sim.sensors, 1.0 / 60.0)
        out = tecs.step(st, act, 1.0 / 60.0, target_ias_kt=40.0, target_alt_ft=1400.0)
        lat_c.track_heading(st, act, 1.0 / 60.0, 324.0)
        sim.step_pilot_cycle(act)
        min_ias = min(min_ias, sim.truth.ias_true_kt)
        max_alpha = max(max_alpha, sim.truth.alpha_deg)
    assert out.effective_target_ias_kt >= 1.25 * stall_speed_kias(0.0) - 0.5
    assert min_ias >= 54.0
    assert max_alpha < 14.0

    # 3) Engine-Out Priority Mode (idle power-off glide -> TECS gives 100% elevator to best-glide 65 KIAS!)
    for _ in range(60 * 25):
        st = est.update(sim.sensors, 1.0 / 60.0)
        tecs.step(st, act, 1.0 / 60.0, target_ias_kt=65.0, target_alt_ft=1400.0, engine_out=True)
        lat_c.track_heading(st, act, 1.0 / 60.0, 324.0)
        sim.step_pilot_cycle(act)
    assert act.throttle == 0.0
    assert sim.truth.vertical_speed_fpm < -250.0  # Descending in glide (sacrificing altitude for speed)
    assert abs(sim.truth.ias_true_kt - 65.0) < 4.5
    assert sim.truth.alpha_deg < 13.0


def test_l1_lateral_crosswind_centerline_intercept_and_coordination() -> None:
    kpao = load_airport("KPAO")
    rwy, thr, opp = kpao.get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(thr.heading_true_deg, crosswind_kt=12.0, gust_kt=2.0, from_right=True, seed=31)
    sim = C172PSimulation(world=WorldModel(airport=kpao, wind=wind), seed=31, noise_scale=1.0)

    # Spawn 160 m left of Runway 31 extended centerline at 1000 ft MSL
    e0, n0 = rwy.enu_from_local("31", -3000.0, -160.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)
    sim.reset_airborne(
        lat_deg=lat0,
        lon_deg=lon0,
        alt_msl_ft=1000.0,
        ias_kt=85.0,
        heading_true_deg=thr.heading_true_deg,
        seed=31,
    )
    est = StateEstimator(kpao)
    tecs = TECSController()
    lat_c = L1LateralController()
    act = sim.actuators
    e1, n1 = kpao.latlon_to_enu(thr.lat_deg, thr.lon_deg)
    e2, n2 = kpao.latlon_to_enu(opp.lat_deg, opp.lon_deg)

    slip_samples: list[float] = []
    for i in range(60 * 45):
        st = est.update(sim.sensors, 1.0 / 60.0)
        tecs.step(st, act, 1.0 / 60.0, target_ias_kt=85.0, target_alt_ft=1000.0)
        lat_c.track_line(st, act, 1.0 / 60.0, e1, n1, e2, n2)
        sim.step_pilot_cycle(act)
        if i > 60 * 30:
            slip_samples.append(abs(sim.sensors.slip_ball_norm))

    _, final_cross_m = rwy.local_frame("31", sim.truth.lat_deg, sim.truth.lon_deg, kpao.ref_lat_deg, kpao.ref_lon_deg)
    assert abs(final_cross_m) < 4.0
    # Aircraft must naturally crab right (+heading > rwy_hdg) into right crosswind
    crab_signed = heading_diff_deg(sim.truth.heading_true_deg, thr.heading_true_deg)
    assert crab_signed > 5.0
    # Yaw damper keeps turn coordinated
    assert sum(slip_samples) / len(slip_samples) < 0.15


def test_stabilized_approach_gate_triggers_go_around_on_unstable_and_incursion() -> None:
    kpao = load_airport("KPAO")
    rwy, thr, _ = kpao.get_runway_by_end("31")

    # 1) Unstable approach: 95 m off-centerline just above 200 ft AGL -> automatic Go-Around!
    sim = C172PSimulation(world=WorldModel(airport=kpao), seed=41, noise_scale=1.0)
    e0, n0 = rwy.enu_from_local("31", -1100.0, 95.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)
    sim.reset_airborne(
        lat_deg=lat0,
        lon_deg=lon0,
        alt_msl_ft=218.0,
        ias_kt=65.0,
        heading_true_deg=thr.heading_true_deg,
        flaps_deg=30.0,
        throttle=0.25,
        seed=41,
    )
    est = StateEstimator(kpao)
    tecs = TECSController()
    lat_c = L1LateralController()
    app = ApproachAndLandingController(kpao, "31", tecs, lat_c)
    ex = CheckrideExaminer(kpao, target_runway_id="31", require_gate_to_gate=False)
    act = sim.actuators

    ga_triggered = False
    ga_done = False
    for _ in range(60 * 55):
        st = est.update(sim.sensors, 1.0 / 60.0)
        ast = app.step(st, act, 1.0 / 60.0, allow_go_around=True)
        if ast.subphase == "GO_AROUND":
            ga_triggered = True
            assert not act.carb_heat
        if ast.go_around_complete:
            ga_done = True
            break
        sim.step_pilot_cycle(act, examiner=ex, pilot_phase="GoAround" if ga_triggered else "ApproachAndLanding")

    rep = ex.finalize()
    assert ga_triggered
    assert ga_done
    assert rep.passed, rep.summary()  # Zero Vfe / stall / G exceedances during go-around!
    assert sim.truth.alt_agl_ft >= 440.0
    assert sim.truth.flaps_deg < 2.0

    # 2) ADS-B Runway Incursion on stabilized final -> automatic Go-Around!
    sim2 = C172PSimulation(world=WorldModel(airport=kpao), seed=42, noise_scale=1.0)
    e_in, n_in = rwy.enu_from_local("31", 150.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat_in, lon_in = kpao.enu_to_latlon(e_in, n_in)
    sim2.adsb_targets = (
        AdsbTarget(
            icao_hex="A12345",
            callsign="N999XX",
            lat_deg=lat_in,
            lon_deg=lon_in,
            alt_msl_ft=kpao.elevation_ft + 4.0,
            groundspeed_kt=5.0,
            track_deg=thr.heading_true_deg,
            vertical_rate_fpm=0.0,
            on_ground=True,
        ),
    )
    e1, n1 = rwy.enu_from_local("31", -1100.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat1, lon1 = kpao.enu_to_latlon(e1, n1)
    sim2.reset_airborne(
        lat_deg=lat1,
        lon_deg=lon1,
        alt_msl_ft=230.0,
        ias_kt=65.0,
        heading_true_deg=thr.heading_true_deg,
        flaps_deg=30.0,
        throttle=0.25,
        seed=42,
    )
    est2 = StateEstimator(kpao)
    app2 = ApproachAndLandingController(kpao, "31", TECSController(), L1LateralController())
    act2 = sim2.actuators
    ga_reason = None
    for _ in range(60 * 15):
        st2 = est2.update(sim2.sensors, 1.0 / 60.0)
        ast2 = app2.step(st2, act2, 1.0 / 60.0, adsb_targets=sim2.sensors.adsb_targets, allow_go_around=True)
        sim2.step_pilot_cycle(act2)
        if ast2.subphase == "GO_AROUND":
            ga_reason = ast2.go_around_reason
            break
    assert ga_reason == "RUNWAY_OCCUPIED_ADSB"


def test_crosswind_decrab_flare_both_directions() -> None:
    kpao = load_airport("KPAO")
    rwy, thr, _ = kpao.get_runway_by_end("31")

    for from_right, seed in [(True, 77), (False, 88)]:
        wind = WindModel.crosswind_for_runway(
            thr.heading_true_deg,
            crosswind_kt=12.0,
            gust_kt=4.0,
            from_right=from_right,
            headwind_kt=3.0,
            seed=seed,
        )
        sim = C172PSimulation(world=WorldModel(airport=kpao, wind=wind), seed=seed, noise_scale=1.0)
        e0, n0 = rwy.enu_from_local("31", -1200.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
        lat0, lon0 = kpao.enu_to_latlon(e0, n0)
        sim.reset_airborne(
            lat_deg=lat0,
            lon_deg=lon0,
            alt_msl_ft=230.0,
            ias_kt=69.0,
            heading_true_deg=thr.heading_true_deg,
            flaps_deg=10.0,
            throttle=0.25,
            seed=seed,
        )
        est = StateEstimator(kpao)
        app = ApproachAndLandingController(kpao, "31", TECSController(), L1LateralController())
        ex = CheckrideExaminer(kpao, target_runway_id="31", require_gate_to_gate=False)
        act = sim.actuators
        for _ in range(60 * 55):
            st = est.update(sim.sensors, 1.0 / 60.0)
            app.step(st, act, 1.0 / 60.0, allow_go_around=False)
            sim.step_pilot_cycle(act, examiner=ex, pilot_phase="ApproachAndLanding")
            if sim.truth.weight_on_wheels:
                break

        rep = ex.finalize()
        assert rep.passed, f"from_right={from_right}: {rep.summary()}"
        assert len(rep.metrics.touchdowns) == 1
        td = rep.metrics.touchdowns[0]
        assert 0.0 <= td.along_m <= rwy.length_m / 3.0
        assert abs(td.cross_m) < 3.0
        assert td.sink_rate_fpm < 250.0
        assert td.crab_deg < 3.0


def test_adsb_runway_incursion_never_suppressed_by_allow_go_around_false() -> None:
    """ADS-B runway occupancy must trigger go-around even if allow_go_around=False."""
    kpao = load_airport("KPAO")
    rwy, thr, _ = kpao.get_runway_by_end("31")
    sim = C172PSimulation(world=WorldModel(airport=kpao), seed=63, noise_scale=1.0)
    e_in, n_in = rwy.enu_from_local("31", 100.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat_in, lon_in = kpao.enu_to_latlon(e_in, n_in)
    sim.adsb_targets = (
        AdsbTarget(
            icao_hex="B00001",
            callsign="N888IN",
            lat_deg=lat_in,
            lon_deg=lon_in,
            alt_msl_ft=kpao.elevation_ft + 4.0,
            groundspeed_kt=0.0,
            track_deg=thr.heading_true_deg,
            vertical_rate_fpm=0.0,
            on_ground=True,
        ),
    )
    e0, n0 = rwy.enu_from_local("31", -850.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)
    sim.reset_airborne(
        lat_deg=lat0,
        lon_deg=lon0,
        alt_msl_ft=180.0,
        ias_kt=65.0,
        heading_true_deg=thr.heading_true_deg,
        flaps_deg=30.0,
        throttle=0.25,
        seed=63,
    )
    est = StateEstimator(kpao)
    app = ApproachAndLandingController(kpao, "31", TECSController(), L1LateralController())
    act = sim.actuators
    ga_reason = None
    for _ in range(60 * 10):
        st = est.update(sim.sensors, 1.0 / 60.0)
        ast = app.step(st, act, 1.0 / 60.0, adsb_targets=sim.sensors.adsb_targets, allow_go_around=False)
        sim.step_pilot_cycle(act)
        if ast.subphase == "GO_AROUND":
            ga_reason = ast.go_around_reason
            break
    assert ga_reason == "RUNWAY_OCCUPIED_ADSB"
    assert app.subphase == "GO_AROUND"
    assert not sim.truth.weight_on_wheels


def test_late_flare_adsb_incursion_below_10ft_triggers_balked_landing_go_around() -> None:
    """An ADS-B runway intruder appearing below 10 ft AGL in FLARE must still trigger Go-Around."""
    kpao = load_airport("KPAO")
    rwy, thr, _ = kpao.get_runway_by_end("31")
    sim = C172PSimulation(world=WorldModel(airport=kpao), seed=64, noise_scale=1.0)
    e_in, n_in = rwy.enu_from_local("31", 120.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat_in, lon_in = kpao.enu_to_latlon(e_in, n_in)
    intruder = AdsbTarget(
        icao_hex="B00002",
        callsign="N777LT",
        lat_deg=lat_in,
        lon_deg=lon_in,
        alt_msl_ft=kpao.elevation_ft + 4.0,
        groundspeed_kt=0.0,
        track_deg=thr.heading_true_deg,
        vertical_rate_fpm=0.0,
        on_ground=True,
    )
    e0, n0 = rwy.enu_from_local("31", -800.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)
    sim.reset_airborne(
        lat_deg=lat0,
        lon_deg=lon0,
        alt_msl_ft=160.0,
        ias_kt=65.0,
        heading_true_deg=thr.heading_true_deg,
        flaps_deg=30.0,
        throttle=0.25,
        seed=64,
    )
    est = StateEstimator(kpao)
    app = ApproachAndLandingController(kpao, "31", TECSController(), L1LateralController())
    ex = CheckrideExaminer(kpao, target_runway_id="31", require_gate_to_gate=False)
    act = sim.actuators

    ga_triggered = False
    ga_done = False
    for _ in range(60 * 75):
        st = est.update(sim.sensors, 1.0 / 60.0)
        if st.wheel_agl_ft <= 8.0:
            sim.adsb_targets = (intruder,)
        ast = app.step(st, act, 1.0 / 60.0, adsb_targets=sim.sensors.adsb_targets, allow_go_around=False)
        sim.step_pilot_cycle(
            act,
            examiner=ex,
            pilot_phase="GoAround" if ast.subphase == "GO_AROUND" else "ApproachAndLanding",
        )
        if ast.subphase == "GO_AROUND":
            ga_triggered = True
        if ast.go_around_complete:
            ga_done = True
            break

    rep = ex.finalize()
    assert ga_triggered
    assert ga_done
    assert not sim.truth.weight_on_wheels
    assert sim.truth.alt_agl_ft >= 440.0
    assert sim.truth.flaps_deg < 2.0
    assert len(rep.metrics.touchdowns) == 0
    assert rep.passed, rep.summary()


def test_flare_wind_225_12g4_and_monotonic_flaps() -> None:
    """WIND_225_12g4 and flap-boundary gusty crosswinds pass ACS limits with zero flap retractions."""
    kpao = load_airport("KPAO")
    rwy, thr, _ = kpao.get_runway_by_end("31")
    cases = [
        ("WIND_225_12g4_s13", WindModel(225.0, 12.0, 4.0, 6.0, 1.5, seed=13)),
        ("WIND_225_12g4_s42", WindModel(225.0, 12.0, 4.0, 6.0, 1.5, seed=42)),
        (
            "XWIND_9.5g4_BOUNDARY",
            WindModel.crosswind_for_runway(
                thr.heading_true_deg,
                crosswind_kt=9.5,
                gust_kt=4.0,
                from_right=False,
                headwind_kt=2.0,
                vertical_gust_fps=1.5,
                seed=42,
            ),
        ),
    ]
    for label, wind in cases:
        sim = C172PSimulation(world=WorldModel(airport=kpao, wind=wind), seed=42, noise_scale=1.0)
        e0, n0 = rwy.enu_from_local("31", -1250.0, 0.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
        lat0, lon0 = kpao.enu_to_latlon(e0, n0)
        sim.reset_airborne(
            lat_deg=lat0,
            lon_deg=lon0,
            alt_msl_ft=240.0,
            ias_kt=68.0,
            heading_true_deg=thr.heading_true_deg,
            flaps_deg=10.0,
            throttle=0.28,
            seed=42,
        )
        est = StateEstimator(kpao)
        app = ApproachAndLandingController(kpao, "31", TECSController(), L1LateralController())
        ex = CheckrideExaminer(kpao, target_runway_id="31", require_gate_to_gate=False)
        act = sim.actuators
        last_flap = act.flaps_detent_deg
        flap_retractions = 0
        for _ in range(60 * 65):
            st = est.update(sim.sensors, 1.0 / 60.0)
            app.step(st, act, 1.0 / 60.0, allow_go_around=False)
            if act.flaps_detent_deg < last_flap and app.subphase in ("FINAL", "FLARE"):
                flap_retractions += 1
            last_flap = act.flaps_detent_deg
            sim.step_pilot_cycle(act, examiner=ex, pilot_phase="ApproachAndLanding")
            if sim.truth.weight_on_wheels:
                break

        rep = ex.finalize()
        assert rep.passed, f"{label}: {rep.summary()}"
        assert flap_retractions == 0, f"{label}: unexpected flap retractions={flap_retractions}"
        td = rep.metrics.touchdowns[0]
        assert 0.0 <= td.along_m <= rwy.length_m / 3.0
        assert abs(td.cross_m) < 3.0
        assert td.sink_rate_fpm < 250.0
        assert td.crab_deg < 3.0
