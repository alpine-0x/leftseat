"""Unit tests for Phase 3 3D weather cells, Dryden turbulence, ATC, ADS-B traffic, LLM radio & mixture leaning."""

from __future__ import annotations

import time

import pytest

from leftseat.core.airport import load_airport
from leftseat.core.bus import CockpitActuatorBus, FuelSelector, MagnetoPosition
from leftseat.core.radio import RadioFacility, RadioIntent, RadioMessage
from leftseat.pilot.control.mixture import MixtureLeaningController, estimate_density_altitude_ft
from leftseat.pilot.radio import LLMRadioAdapter, RadioClient, parse_phraseology_intent
from leftseat.sim.atc_traffic import AtcEngine, TrafficAircraft, TrafficManager
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.truth import SimTruthState
from leftseat.sim.world import DrydenTurbulence, WeatherCell, WindModel, WorldModel


def test_3d_spatial_weather_cells_lapse_clouds_and_dryden_turbulence() -> None:
    kpao = load_airport("KPAO")
    khaf = load_airport("KHAF")

    fog_cell = WeatherCell(
        name="CoastalMarineFog",
        center_lat_deg=khaf.ref_lat_deg,
        center_lon_deg=khaf.ref_lon_deg,
        radius_nm=8.0,
        wind=WindModel(wind_from_true_deg=290.0, speed_kt=12.0, gust_kt=3.0),
        wind_aloft_from_deg=270.0,
        wind_aloft_speed_kt=24.0,
        turbulence_intensity=0.35,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.5,
        altimeter_inhg=30.08,
        cloud_base_msl_ft=300.0,
        cloud_top_msl_ft=1800.0,
        visibility_sm=0.75,
    )
    world = WorldModel.norcal("KPAO", weather_cells=[fog_cell], oat_c=20.0, altimeter_inhg=29.92)

    # At KPAO (~18 nm away from KHAF): clear VFR, warm, 29.92
    env_pao = world.sample_env(0.0, 500.0, lat_deg=kpao.ref_lat_deg, lon_deg=kpao.ref_lon_deg, alt_msl_ft=504.0)
    assert env_pao.visibility_sm > 8.0
    assert not env_pao.visible_moisture
    assert env_pao.static_pressure_inhg == pytest.approx(29.92, abs=0.02)

    # At KHAF inside marine layer (900 ft MSL, inside 300-1800 ft cloud deck): IMC & visible moisture!
    env_haf_cloud = world.sample_env(
        1.0, 834.0, lat_deg=khaf.ref_lat_deg, lon_deg=khaf.ref_lon_deg, alt_msl_ft=900.0, tas_kt=90.0
    )
    assert env_haf_cloud.visible_moisture is True
    assert env_haf_cloud.visibility_sm < 1.5
    assert env_haf_cloud.static_pressure_inhg == pytest.approx(30.08, abs=0.02)

    # Above marine layer (3,500 ft MSL): temperature lapsed cooler (~5 C)
    env_haf_hi = world.sample_env(
        2.0, 3434.0, lat_deg=khaf.ref_lat_deg, lon_deg=khaf.ref_lon_deg, alt_msl_ft=3500.0, tas_kt=95.0
    )
    assert env_haf_hi.oat_c < env_haf_cloud.oat_c - 4.0

    # METAR reflects local cell at KHAF vs clear at KPAO
    m_pao = world.metar("KPAO")
    m_haf = world.metar("KHAF")
    assert m_pao.visibility_sm >= 9.0
    assert m_haf.visibility_sm < 1.5
    assert m_haf.altimeter_inhg == pytest.approx(30.08, abs=0.02)

    # Dryden turbulence determinism & non-zero variance
    d1 = DrydenTurbulence(seed=55)
    d2 = DrydenTurbulence(seed=55)
    samples1 = [d1.sample(i * 0.05, intensity=0.5, tas_kt=90.0, alt_agl_ft=500.0) for i in range(40)]
    samples2 = [d2.sample(i * 0.05, intensity=0.5, tas_kt=90.0, alt_agl_ft=500.0) for i in range(40)]
    assert samples1 == samples2
    assert max(abs(x[0]) for x in samples1) > 0.5


def test_rule_based_atc_ground_tower_hold_short_extend_downwind_and_go_around() -> None:
    world = WorldModel.norcal("KSQL")
    ksql = world.airports["KSQL"]
    traffic = TrafficManager()
    atc = AtcEngine(world=world, traffic=traffic, player_callsign="N172LS")
    radio = RadioClient(callsign="N172LS")
    act = CockpitActuatorBus.cold_and_dark()
    truth = SimTruthState(lat_deg=ksql.ref_lat_deg, lon_deg=ksql.ref_lon_deg, alt_msl_ft=10.0)

    # 1. Ground taxi clearance
    tx = radio.transmit(act, 10.0, ksql, "GROUND", RadioIntent.REQ_TAXI, runway_id="30")
    assert tx is not None
    _, rx = atc.step(0.1, 10.0, truth, act.com_freq_mhz, True, tx)
    assert any(m.intent == RadioIntent.TAXI_CLEARANCE for m in rx)

    # 2. Tower takeoff request while traffic is on short final -> HOLD_SHORT, then proactive CLEARED_FOR_TAKEOFF
    intruder = TrafficAircraft.runway_intruder("A11111", "N202PA", ksql, "30", along_m=120.0, hold_duration_s=5.0)
    traffic.add(intruder)
    tx_to = radio.transmit(act, 20.0, ksql, "TOWER", RadioIntent.REQ_TAKEOFF, runway_id="30")
    _, rx2 = atc.step(0.1, 20.0, truth, act.com_freq_mhz, True, tx_to)
    assert any(m.intent == RadioIntent.HOLD_SHORT for m in rx2)

    # Advance until intruder clears runway -> Tower proactively clears takeoff!
    got_cleared = False
    for k in range(300):
        _, rx_k = atc.step(0.1, 20.1 + 0.1 * k, truth, act.com_freq_mhz, True, None)
        if any(m.intent == RadioIntent.CLEARED_FOR_TAKEOFF for m in rx_k):
            got_cleared = True
            break
    assert got_cleared

    # 3. Downwind spacing: traffic on final -> EXTEND_DOWNWIND, then proactive CLEARED_TO_LAND
    traffic.clear()
    pat_ac = TrafficAircraft.on_pattern(
        "A22222", "N303SR", ksql, "30", stage="FINAL", along_m=-500.0, touch_and_go=False
    )
    traffic.add(pat_ac)
    tx_dw = radio.transmit(act, 100.0, ksql, "TOWER", RadioIntent.REPORT_DOWNWIND, runway_id="30")
    _, rx3 = atc.step(0.1, 100.0, truth, act.com_freq_mhz, True, tx_dw)
    assert any(m.intent == RadioIntent.EXTEND_DOWNWIND for m in rx3)

    got_land = False
    for k in range(600):
        _, rx_k = atc.step(0.1, 100.1 + 0.1 * k, truth, act.com_freq_mhz, True, None)
        if any(m.intent == RadioIntent.CLEARED_TO_LAND for m in rx_k):
            got_land = True
            break
    assert got_land

    # 4. Proactive Tower GO-AROUND when player is on short final and runway becomes occupied
    traffic.clear()
    traffic.add(TrafficAircraft.runway_intruder("A33333", "N404XX", ksql, "30", along_m=150.0, hold_duration_s=30.0))
    rwy, thr30, _ = ksql.get_runway_by_end("30")
    ef, nf = rwy.enu_from_local("30", -900.0, 0.0, ksql.ref_lat_deg, ksql.ref_lon_deg)
    lat_f, lon_f = ksql.enu_to_latlon(ef, nf)
    truth_final = SimTruthState(
        lat_deg=lat_f,
        lon_deg=lon_f,
        alt_msl_ft=ksql.elevation_ft + 180.0,
        heading_true_deg=thr30.heading_true_deg,
        weight_on_wheels=False,
    )
    radio.tune_facility(act, ksql, "TOWER")
    _, rx_ga = atc.step(0.1, 200.0, truth_final, act.com_freq_mhz, True, None)
    assert any(m.intent == RadioIntent.GO_AROUND for m in rx_ga)


def test_non_blocking_llm_radio_adapter_and_phraseology_parser() -> None:
    calls: list[str] = []

    def fake_llm(prompt: str) -> str:
        calls.append(prompt)
        time.sleep(0.03)
        return "Skyhawk One Seven Two Lima Sierra, Palo Alto Tower, Runway Three One, cleared for takeoff."

    adapter = LLMRadioAdapter(transport_fn=fake_llm)
    radio = RadioClient(callsign="N172LS", llm_adapter=adapter)
    kpao = load_airport("KPAO")
    act = CockpitActuatorBus.cold_and_dark()

    t0 = time.perf_counter()
    msg = radio.transmit(act, 5.0, kpao, "TOWER", RadioIntent.REQ_TAKEOFF, runway_id="31")
    dt_call = time.perf_counter() - t0
    assert msg is not None
    # Must NEVER block the 60 Hz flight loop!
    assert dt_call < 0.015

    # Wait briefly for background worker, then poll via update()
    from leftseat.core.bus import AvionicsSensorBus

    for _ in range(30):
        radio.update(AvionicsSensorBus())
        if radio.log[0].llm_phraseology is not None:
            break
        time.sleep(0.01)

    adapter.stop()
    assert len(calls) == 1
    assert radio.log[0].llm_phraseology is not None
    assert "cleared for takeoff" in radio.log[0].llm_phraseology.lower()

    # Phraseology -> intent parser round-trip
    assert parse_phraseology_intent("N172LS, extend downwind, traffic on final") == RadioIntent.EXTEND_DOWNWIND
    assert parse_phraseology_intent("N172LS, go around! Traffic on Runway 31") == RadioIntent.GO_AROUND
    parsed = adapter.parse_incoming_text(
        "N172LS, San Jose Tower, Runway 30L, cleared to land, altimeter 30.12.",
        RadioMessage(
            sim_time_s=10.0,
            freq_mhz=124.0,
            sender="KSJC TOWER",
            recipient="N172LS",
            facility=RadioFacility.TOWER,
            intent=RadioIntent.TRAFFIC_ADVISORY,
        ),
    )
    assert parsed.intent == RadioIntent.CLEARED_TO_LAND
    assert parsed.runway_id == "30L"
    assert parsed.altimeter_inhg == pytest.approx(30.12)


def test_mixture_leaning_controller_ktvl_takeoff_and_cruise_peak_egt() -> None:
    # 1. Sea level (< 3000 ft DA) stays full rich
    assert estimate_density_altitude_ft(100.0, 29.92, 15.0) < 500.0
    assert estimate_density_altitude_ft(6268.0, 29.92, 18.0) > 8000.0

    # 2. Real Lycoming O-320 at KTVL (6,268 ft MSL, +18 C -> DA ~8,200 ft):
    # Static takeoff leaning increases RPM over full rich!
    world = WorldModel.norcal("KTVL", oat_c=18.0)
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=12, noise_scale=0.0, warm_start=True)
    sim.engine.running = True
    sim.engine.rpm = 2000.0
    sim.engine._oil_gallery_prime = 1.0
    sim.engine.oil_pressure_psi = 65.0
    act = CockpitActuatorBus(
        parking_brake=True,
        throttle=0.76,
        mixture=1.0,
        fuel_selector=FuelSelector.BOTH,
        magneto_switch=MagnetoPosition.BOTH,
        master_bat=True,
        master_alt=True,
        avionics_master=True,
        kollsman_inhg=29.92,
    )
    # Settle full-rich static RPM at KTVL
    for _ in range(60 * 6):
        sensors = sim.step_pilot_cycle(act)
    full_rich_rpm = sim.truth.rpm

    ctrl = MixtureLeaningController()
    done = False
    for _ in range(60 * 25):
        st, done = ctrl.step_takeoff_lean(sensors, act, 1.0 / 60.0)
        sensors = sim.step_pilot_cycle(act)
        if done:
            break
    assert done and st.leaned
    assert 0.50 <= act.mixture <= 0.85
    # Settle leaned RPM and confirm power recovery vs full rich at high DA!
    for _ in range(60 * 4):
        sim.step_pilot_cycle(act)
    leaned_rpm = sim.truth.rpm
    assert leaned_rpm > full_rich_rpm + 25.0

    # 3. Cruise Peak-EGT leaning at 5,500 ft MSL (held level via TECS) cuts fuel burn vs full rich
    from leftseat.pilot.control.lateral import L1LateralController
    from leftseat.pilot.control.tecs import TECSController
    from leftseat.pilot.estimator import StateEstimator

    world2 = WorldModel.norcal("KPAO", oat_c=18.0)
    sim2 = C172PSimulation(world=world2, seed=15, noise_scale=0.0)
    sensors2 = sim2.reset_airborne(
        lat_deg=37.48, lon_deg=-122.25, alt_msl_ft=5500.0, ias_kt=90.0, heading_true_deg=290.0, throttle=0.72
    )
    est2 = StateEstimator(world2.airport)
    tecs2 = TECSController()
    lat2 = L1LateralController()
    act2 = sim2.actuators
    act2.mixture = 1.0
    for _ in range(60 * 10):
        st2 = est2.update(sensors2, 1.0 / 60.0)
        tecs2.step(st2, act2, 1.0 / 60.0, target_ias_kt=90.0, target_alt_ft=5500.0)
        lat2.track_heading(st2, act2, 1.0 / 60.0, target_heading_true_deg=290.0)
        sensors2 = sim2.step_pilot_cycle(act2)
    rich_ff = sim2.truth.fuel_flow_gph
    rich_egt = sim2.truth.egt_f

    cruise_ctrl = MixtureLeaningController()
    for _ in range(60 * 40):
        st2 = est2.update(sensors2, 1.0 / 60.0)
        tecs2.step(st2, act2, 1.0 / 60.0, target_ias_kt=90.0, target_alt_ft=5500.0)
        lat2.track_heading(st2, act2, 1.0 / 60.0, target_heading_true_deg=290.0)
        st_c = cruise_ctrl.step_cruise_lean(sensors2, act2, 1.0 / 60.0)
        sensors2 = sim2.step_pilot_cycle(act2)
        if st_c.leaned:
            break
    assert st_c.leaned
    assert 0.52 <= act2.mixture <= 0.88
    for _ in range(60 * 6):
        st2 = est2.update(sensors2, 1.0 / 60.0)
        tecs2.step(st2, act2, 1.0 / 60.0, target_ias_kt=90.0, target_alt_ft=5500.0)
        lat2.track_heading(st2, act2, 1.0 / 60.0, target_heading_true_deg=290.0)
        sensors2 = sim2.step_pilot_cycle(act2)
    assert sim2.truth.fuel_flow_gph < rich_ff - 0.35
    assert sim2.truth.egt_f > rich_egt + 40.0


def test_avionics_power_and_frequency_gating_for_radio_ils_vor_and_high_da_examiner() -> None:
    from leftseat.core.geo import FT_PER_M, enu_to_latlon, heading_to_unit_en
    from leftseat.sim.examiner import CheckrideExaminer

    world = WorldModel.norcal("KSJC")
    ksjc = world.airports["KSJC"]
    _, thr30l, _ = ksjc.get_runway_by_end("30L")
    assert thr30l.ils is not None
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=21, noise_scale=0.0, atc=atc)

    # Place aircraft on 3 nm final for KSJC ILS 30L (110.90 MHz)
    ue, un = heading_to_unit_en(thr30l.ils.course_true_deg)
    lat_f, lon_f = enu_to_latlon(-5556.0 * ue, -5556.0 * un, thr30l.lat_deg, thr30l.lon_deg)
    alt_f = thr30l.elevation_ft + 5836.0 * 0.052408 * FT_PER_M
    sim.reset_airborne(lat_f, lon_f, alt_f, 75.0, thr30l.heading_true_deg)

    act = sim.actuators
    act.nav_freq_mhz = 110.90
    act.com_freq_mhz = ksjc.frequencies.tower_mhz or 124.0
    act.avionics_master = True
    s_on = sim.step_pilot_cycle(act)
    assert s_on.ils_valid and s_on.ils_ident == "ISJC"

    # Avionics OFF -> ILS, VOR, ADS-B, and radio_rx MUST be blanked!
    act.avionics_master = False
    s_off = sim.step_pilot_cycle(act)
    assert not s_off.ils_valid
    assert not s_off.vor_valid
    assert s_off.radio_rx == ()

    # Wrong COM1 frequency -> Tower ignores transmission & delivers no reply
    act.avionics_master = True
    act.com_freq_mhz = 121.50
    act.radio_tx = RadioMessage(
        sim_time_s=1.0,
        freq_mhz=121.50,
        sender="N172LS",
        recipient="KSJC TOWER",
        facility=RadioFacility.AIRCRAFT,
        intent=RadioIntent.REPORT_FINAL,
        airport_icao="KSJC",
        runway_id="30L",
        msg_id=999,
    )
    s_wrong_f = sim.step_pilot_cycle(act)
    assert s_wrong_f.radio_rx == ()

    # Examiner catches unleaned high-DA flight (> 45 s at > 3,200 ft DA with full rich mixture)
    ktvl = load_airport("KTVL")
    exam = CheckrideExaminer(airport=ktvl, target_runway_id="18", require_gate_to_gate=False, require_high_da_leaning=True)
    high_truth = SimTruthState(
        sim_time_s=0.0,
        lat_deg=ktvl.ref_lat_deg,
        lon_deg=ktvl.ref_lon_deg,
        alt_msl_ft=7500.0,
        alt_agl_ft=1232.0,
        ias_true_kt=85.0,
        air_density_slug_ft3=0.0023769 * 0.78,
        weight_on_wheels=False,
        engine_running=True,
        rpm=2350.0,
        oil_pressure_psi=60.0,
    )
    rich_act = CockpitActuatorBus(throttle=0.75, mixture=1.0, parking_brake=False)
    for k in range(60):
        high_truth.sim_time_s = float(k)
        exam.update(high_truth, rich_act, 1.0, pilot_phase="CruiseNavigation")
    rep = exam.finalize()
    assert not rep.passed
    assert any(v.code == "HIGH_DA_MIXTURE_NOT_LEANED" for v in rep.violations)


def test_vor_non_dme_distance_atc_off_freq_clearance_llm_http_and_mixture_descent() -> None:
    import json
    import threading
    from http.server import BaseHTTPRequestHandler, HTTPServer

    from leftseat.core.bus import AvionicsSensorBus
    from leftseat.core.nav import VorBeacon
    from leftseat.pilot.control.lateral import L1LateralController
    from leftseat.pilot.control.tecs import TECSController
    from leftseat.pilot.estimator import StateEstimator

    # 1. Co-frequency non-DME VOR (31 nm away) must NOT beat closer VOR-DME (1.5 nm away)
    v_far = VorBeacon("FAR", "Far Non-DME", 37.90, -122.10, 50.0, 114.10, has_dme=False, range_nm=60.0)
    v_near = VorBeacon("SJC", "Near SJC DME", 37.374722, -121.944722, 43.0, 114.10, has_dme=True, range_nm=60.0)
    w_vor = WorldModel(airport=load_airport("KPAO"), vors=(v_far, v_near))
    _, vrd = w_vor.sample_nav_aids(37.40, -121.95, 5000.0, nav_freq_mhz=114.10)
    assert vrd.valid and vrd.ident == "SJC"

    # 2. AtcEngine holds deferred takeoff clearance if player briefly switches to ATIS while traffic exits
    w_atc = WorldModel.norcal("KSQL")
    ksql = w_atc.airports["KSQL"]
    tm = TrafficManager([TrafficAircraft.runway_intruder("A1", "N1", ksql, "30", along_m=100.0, hold_duration_s=1.0)])
    atc = AtcEngine(world=w_atc, traffic=tm)
    rad = RadioClient()
    act = CockpitActuatorBus.cold_and_dark()
    tr = SimTruthState(lat_deg=ksql.ref_lat_deg, lon_deg=ksql.ref_lon_deg, alt_msl_ft=10.0)
    tx = rad.transmit(act, 1.0, ksql, "TOWER", RadioIntent.REQ_TAKEOFF, runway_id="30")
    _, rx0 = atc.step(0.1, 1.0, tr, act.com_freq_mhz, True, tx)
    assert any(m.intent == RadioIntent.HOLD_SHORT for m in rx0)
    # Tune off frequency (ATIS) while intruder clears
    for k in range(300):
        atc.step(0.1, 1.1 + 0.1 * k, tr, 125.90, True, None)
    # Return to Tower frequency -> deferred clearance is delivered
    got_cleared = False
    for k in range(20):
        _, rx_on = atc.step(0.1, 35.0 + 0.1 * k, tr, ksql.frequencies.tower_mhz or 119.0, True, None)
        if any(m.intent == RadioIntent.CLEARED_FOR_TAKEOFF for m in rx_on):
            got_cleared = True
            break
    assert got_cleared

    # 3. LLMRadioAdapter live HTTP endpoint path (non-blocking) + clean fallback on dead endpoint
    class _MockOpenAI(BaseHTTPRequestHandler):
        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length", "0"))
            _ = self.rfile.read(length)
            body = json.dumps(
                {
                    "choices": [
                        {
                            "message": {
                                "content": "Skyhawk One Seven Two Lima Sierra, San Carlos Tower, Runway Three Zero, cleared for takeoff."
                            }
                        }
                    ]
                }
            ).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, fmt: str, *args: object) -> None:
            pass

    srv = HTTPServer(("127.0.0.1", 0), _MockOpenAI)
    port = srv.server_address[1]
    srv_thread = threading.Thread(target=srv.serve_forever, daemon=True)
    srv_thread.start()
    try:
        adapter = LLMRadioAdapter(
            endpoint_url=f"http://127.0.0.1:{port}/v1/chat/completions",
            api_key="test-token",
            timeout_s=2.0,
        )
        rad_http = RadioClient(callsign="N172LS", llm_adapter=adapter)
        act_h = CockpitActuatorBus.cold_and_dark()
        t0 = time.perf_counter()
        rad_http.transmit(act_h, 5.0, ksql, "TOWER", RadioIntent.REQ_TAKEOFF, runway_id="30")
        assert (time.perf_counter() - t0) < 0.02
        for _ in range(50):
            rad_http.update(AvionicsSensorBus())
            if rad_http.log[0].llm_phraseology is not None:
                break
            time.sleep(0.01)
        adapter.stop()
        assert rad_http.log[0].llm_phraseology is not None
        assert "cleared for takeoff" in rad_http.log[0].llm_phraseology.lower()
    finally:
        srv.shutdown()

    # 4. Cruise mixture leaning at 9,500 ft -> descending to 4,500 ft enriches first and locks richer
    world_m = WorldModel.norcal("KPAO", oat_c=15.0)
    sim_m = C172PSimulation(world=world_m, seed=7, noise_scale=0.0)
    s_m = sim_m.reset_airborne(37.48, -122.25, 9500.0, 90.0, 290.0, throttle=0.80)
    est_m = StateEstimator(world_m.airport)
    tecs_m = TECSController()
    lat_m = L1LateralController()
    act_m = sim_m.actuators
    mctrl = MixtureLeaningController()
    for _ in range(60 * 35):
        e_s = est_m.update(s_m, 1.0 / 60.0)
        tecs_m.step(e_s, act_m, 1.0 / 60.0, target_ias_kt=88.0, target_alt_ft=9500.0)
        lat_m.track_heading(e_s, act_m, 1.0 / 60.0, target_heading_true_deg=290.0)
        st_hi = mctrl.step_cruise_lean(s_m, act_m, 1.0 / 60.0)
        s_m = sim_m.step_pilot_cycle(act_m)
        if st_hi.leaned:
            break
    mix_9500 = act_m.mixture
    assert 0.50 <= mix_9500 <= 0.72

    s_m = sim_m.reset_airborne(37.48, -122.25, 4500.0, 90.0, 290.0, throttle=0.72)
    est_m.reset()
    tecs_m.reset()
    lat_m.reset()
    act_m = sim_m.actuators
    act_m.mixture = mix_9500
    for _ in range(60 * 40):
        e_s = est_m.update(s_m, 1.0 / 60.0)
        tecs_m.step(e_s, act_m, 1.0 / 60.0, target_ias_kt=90.0, target_alt_ft=4500.0)
        lat_m.track_heading(e_s, act_m, 1.0 / 60.0, target_heading_true_deg=290.0)
        st_lo = mctrl.step_cruise_lean(s_m, act_m, 1.0 / 60.0)
        s_m = sim_m.step_pilot_cycle(act_m)
    assert st_lo.leaned
    assert act_m.mixture > mix_9500 + 0.04
