"""Phase 5 Unit & API Tests: FastAPI REST, Bidirectional WebSocket, Chaos & Edge Cases."""

from __future__ import annotations

from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from leftseat.core.telemetry import (
    ActiveFaultsSnapshot,
    FlightTelemetryFrame,
    PilotMindSnapshot,
    SensorVoterSnapshot,
)
from leftseat.server.app import create_app
from leftseat.server.session import SCENARIOS, SimulationSession


def test_rest_endpoints_world_scenarios_and_error_handling() -> None:
    app = create_app(initial_scenario="airborne_bay_cruise", auto_run=False)
    with TestClient(app) as client:
        r = client.get("/api/health")
        assert r.status_code == 200
        health = r.json()
        assert health["status"] == "ok"
        assert health["scenario_id"] == "airborne_bay_cruise"
        assert health["control_mode"] == "AUTONOMOUS"

        r = client.get("/api/scenarios")
        assert r.status_code == 200
        sc_data = r.json()
        ids = {s["id"] for s in sc_data["scenarios"]}
        assert {"airborne_bay_cruise", "kpao_gate_to_gate", "kpao_crosswind", "imc_ksjc_ils"} <= ids

        r = client.get("/api/world")
        assert r.status_code == 200
        world = r.json()
        assert len(world["airports"]) == 25
        for ap in world["airports"]:
            assert len(ap["runways"]) >= 1
            for rwy in ap["runways"]:
                assert rwy["id"]
                assert rwy["length_ft"] > 1000.0
                assert rwy["width_ft"] > 30.0
        assert world["terrain"] is not None
        assert "grid_size" not in world["terrain"]
        assert "span_m" not in world["terrain"]
        assert "elev_ft" not in world["terrain"]
        assert len(world["terrain"]["patches"]) >= 2
        assert len(world["terrain"]["emergency_fields"]) >= 1
        assert world["flight_plan"]["departure_icao"] == "KPAO"
        assert world["flight_plan"]["destination_icao"] == "KHAF"

        # State validates strictly as deterministic FlightTelemetryFrame
        r = client.get("/api/state")
        assert r.status_code == 200
        frame = FlightTelemetryFrame.model_validate(r.json())
        assert frame.scenario_id == "airborne_bay_cruise"
        assert frame.alt_msl_ft > 3000.0
        assert frame.instruments.avionics_powered is True

        # Non-mutating live checkride snapshot must not fail prematurely mid-flight
        r = client.get("/api/checkride")
        assert r.status_code == 200
        assert r.json()["passed"] is True
        assert r.json()["score"] >= 95.0

        # Invalid inputs return clean 400 errors
        assert client.post("/api/scenario", json={"scenario_id": "nonexistent"}).status_code == 400
        assert client.post("/api/control/mode", json={"mode": "INVALID"}).status_code == 400
        assert client.post("/api/chaos", json={"chaos_type": "meteor_strike"}).status_code == 400

        # Time warp & pause controls
        r = client.post("/api/control/time", json={"time_warp": 10.0, "paused": True})
        assert r.status_code == 200
        assert r.json() == {"time_warp": 10.0, "paused": True}

        # Deterministic step advances sim time even when paused
        t0 = client.get("/api/state").json()["sim_time_s"]
        r = client.post("/api/step", json={"steps": 30})
        assert r.status_code == 200
        t1 = r.json()["sim_time_s"]
        assert t1 > t0 + 0.45


def test_websocket_streaming_and_bidirectional_commands() -> None:
    app = create_app(initial_scenario="airborne_bay_cruise", auto_run=False)
    with TestClient(app) as client:
        with client.websocket_connect("/ws/telemetry") as ws:
            # Initial frame arrives immediately upon connect
            raw0 = ws.receive_text()
            f0 = FlightTelemetryFrame.model_validate_json(raw0)
            assert f0.pilot.control_mode == "AUTONOMOUS"

            # Set time warp via WebSocket
            ws.send_json({"type": "set_time_warp", "time_warp": 5.0})
            f1 = FlightTelemetryFrame.model_validate_json(ws.receive_text())
            assert f1.time_warp == 5.0

            # Switch to MANUAL via WebSocket and send yoke/switch input
            ws.send_json({"type": "set_mode", "mode": "MANUAL"})
            f2 = FlightTelemetryFrame.model_validate_json(ws.receive_text())
            assert f2.pilot.control_mode == "MANUAL"

            ws.send_json(
                {
                    "type": "manual_input",
                    "payload": {"aileron": 0.45, "flaps_detent_deg": 10, "pitot_heat": True},
                }
            )
            ws.receive_text()  # ack frame
            ws.send_json({"type": "step", "steps": 6})
            f3 = FlightTelemetryFrame.model_validate_json(ws.receive_text())
            assert abs(f3.actuators.aileron - 0.45) < 0.01
            assert f3.actuators.flaps_detent_deg == 10
            assert f3.actuators.pitot_heat is True

            # Inject & clear chaos via WebSocket
            ws.send_json({"type": "inject_chaos", "chaos_type": "block_pitot"})
            f4 = FlightTelemetryFrame.model_validate_json(ws.receive_text())
            assert f4.active_faults.pitot_blocked is True

            ws.send_json({"type": "inject_chaos", "chaos_type": "clear_faults"})
            f5 = FlightTelemetryFrame.model_validate_json(ws.receive_text())
            assert f5.active_faults.pitot_blocked is False

            # Unknown chaos command returns error packet without dropping socket
            ws.send_json({"type": "inject_chaos", "chaos_type": "bogus_fault"})
            err = ws.receive_json()
            assert err["type"] == "error"


def test_runway_incursion_chaos_injection_is_idempotent() -> None:
    """Repeated runway_incursion injections must refresh cleanly without duplicate ICAO keys."""
    app = create_app(initial_scenario="airborne_kpao_pattern", auto_run=False)
    with TestClient(app) as client:
        for _ in range(3):
            r = client.post("/api/chaos", json={"chaos_type": "runway_incursion"})
            assert r.status_code == 200
            assert r.json()["active_faults"]["runway_incursion"] is True

        state = FlightTelemetryFrame.model_validate(client.get("/api/state").json())
        intruders = [t for t in state.adsb_targets if t.icao_hex == "A99999"]
        assert len(intruders) == 1
        assert intruders[0].callsign == "N911RW"
        icao_hexes = [t.icao_hex for t in state.adsb_targets]
        assert len(icao_hexes) == len(set(icao_hexes))

        # Even after intruder transitions past hold_duration_s (35s) to EXITING, re-injecting stays unique
        r_step = client.post("/api/step", json={"steps": 36 * 60})
        assert r_step.status_code == 200
        r_re = client.post("/api/chaos", json={"chaos_type": "runway_incursion"})
        assert r_re.status_code == 200
        state_after = FlightTelemetryFrame.model_validate(client.get("/api/state").json())
        intruders_after = [t for t in state_after.adsb_targets if t.icao_hex == "A99999"]
        assert len(intruders_after) == 1

        # Switching target airport (e.g. diversion) replaces A99999 cleanly on the new runway without duplicates
        app.state.session.pilot.bb.diversion_airport_icao = "KSJC"
        app.state.session.pilot.bb.diversion_runway_id = None  # mismatched destination runway "31" falls back cleanly
        r_div = client.post("/api/chaos", json={"chaos_type": "runway_incursion"})
        assert r_div.status_code == 200
        state_div = FlightTelemetryFrame.model_validate(client.get("/api/state").json())
        intruders_div = [t for t in state_div.adsb_targets if t.icao_hex == "A99999"]
        assert len(intruders_div) == 1
        assert abs(intruders_div[0].lat_deg - app.state.session.world.airports["KSJC"].ref_lat_deg) < 0.03

        # Clearing faults removes the runway intruder cleanly
        r_clear = client.post("/api/chaos", json={"chaos_type": "clear_faults"})
        assert r_clear.status_code == 200
        assert r_clear.json()["active_faults"]["runway_incursion"] is False
        state_cleared = FlightTelemetryFrame.model_validate(client.get("/api/state").json())
        assert not any(t.icao_hex == "A99999" for t in state_cleared.adsb_targets)


def test_built_frontend_served_if_dist_present() -> None:
    web_dist = Path(__file__).resolve().parents[2] / "web" / "dist"
    app = create_app(initial_scenario="airborne_bay_cruise", auto_run=False)
    if (web_dist / "index.html").is_file():
        with TestClient(app) as client:
            r = client.get("/")
            assert r.status_code == 200
            assert "LeftSeat" in r.text


EXPECTED_24_SCENARIOS = {
    # Existing 7
    "airborne_bay_cruise",
    "kpao_gate_to_gate",
    "kpao_crosswind",
    "airborne_kpao_pattern",
    "imc_ksjc_ils",
    "kpao_to_khaf_xc",
    "ktvl_high_da",
    # Phase 7 (13)
    "efato_kpao_350ft",
    "dead_stick_ksjc_glide",
    "pacific_water_ditching",
    "triple_fault_kmry_ils",
    "double_diversion_fog_gauntlet",
    "static_port_blocked_xc",
    "inoperable_flaps_kpao",
    "stuck_flaps_30_vfe_cap",
    "microburst_final_kpao",
    "gust_go_around_wind_diversion",
    "deep_stall_recovery_bay",
    "extreme_15kt_crosswind_kpao",
    "oil_loss_precautionary_diversion",
    # Phase 8 (4)
    "ksfo_to_ktvl_sierra_xc",
    "ktvl_tahoe_offshore_ditch",
    "ridge_shadow_efato_kgoo",
    "ksjc_downtown_skyline_ils",
    # Phase 9 (5)
    "echo_summit_pass_astar_xc",
    "bravo_denied_and_restricted_astar",
    "ktvl_rnav_lpv_18_mountain_imc",
    "kccr_vor_dme_19r_gps_denied",
    "khaf_rnav_missed_approach_hold",
    # Phase 10 (5)
    "sierra_mountain_wave_escape_xc",
    "freezing_imc_structural_icing_escape",
    "o22_columbia_soft_field_turf_gate_to_gate",
    "heavy_gross_weight_short_field_fuel_balance",
    "windmilling_vs_seized_wet_runway_landing",
    # Phase 11 (5)
    "tracon_multi_sector_vectors_ils_ksjc",
    "enroute_far91113_headon_and_crossing_xc",
    "explicit_taxi_clearance_and_ground_yield_ksjc",
    "untowered_ctaf_overtake_and_ground_khaf",
    "sierra_zoa_center_handoff_to_reno_krno",
}


def test_all_24_scenarios_load_step_and_serialize_cleanly() -> None:
    """Every one of the 34 SCENARIOS loads, steps 60 cycles, and serializes FlightTelemetryFrame cleanly."""
    assert set(SCENARIOS.keys()) == EXPECTED_24_SCENARIOS

    app = create_app(initial_scenario="airborne_bay_cruise", auto_run=False)
    with TestClient(app) as client:
        r = client.get("/api/scenarios")
        assert r.status_code == 200
        api_ids = {s["id"] for s in r.json()["scenarios"]}
        assert api_ids == EXPECTED_24_SCENARIOS

    sess = SimulationSession(initial_scenario="airborne_bay_cruise")
    for sid, spec in SCENARIOS.items():
        res = sess.load_scenario(sid)
        assert res["status"] == "ok"
        assert res["scenario_id"] == sid
        # Step 1.0 s (or 4.0 s for timed_trigger sim_time_s scenarios)
        steps = 240 if (spec.timed_trigger and spec.timed_trigger.get("type") == "sim_time_s") else 60
        sess.step_n(steps)
        frame = FlightTelemetryFrame.model_validate_json(sess.telemetry_frame().model_dump_json())
        assert frame.scenario_id == sid
        assert frame.sim_time_s > 0.5
        assert frame.checkride.passed is True, f"Scenario {sid} failed on initial step: {frame.checkride.violations}"


def test_all_12_chaos_triggers_and_clear_faults_restore_state() -> None:
    """All 12 inject_chaos() triggers + clear_faults update faults, weather/wind, and telemetry cleanly."""
    sess = SimulationSession(initial_scenario="airborne_bay_cruise")
    base_wind_dir = sess._base_wind.wind_from_true_deg
    base_wind_spd = sess._base_wind.speed_kt

    chaos_assertions = [
        ("carb_ice", lambda f: f.active_faults.carb_ice is True and f.active_faults.carb_ice_fraction >= 0.45),
        ("block_pitot", lambda f: f.active_faults.pitot_blocked is True),
        ("fail_vacuum", lambda f: f.active_faults.vacuum_pump_failed is True),
        ("fail_alternator", lambda f: f.active_faults.alternator_failed is True),
        ("kill_engine", lambda f: f.active_faults.engine_seized is True),
        ("coastal_fog", lambda f: f.active_faults.coastal_fog is True and any(c.name == "ChaosCoastalFog" for c in f.weather_clouds)),
        ("runway_incursion", lambda f: f.active_faults.runway_incursion is True and any(t.icao_hex == "A99999" for t in f.adsb_targets)),
        ("block_static", lambda f: f.active_faults.static_port_blocked is True),
        ("fail_oil_pump", lambda f: f.active_faults.oil_pump_failed is True),
        ("jam_flaps", lambda f: f.active_faults.flaps_inoperable is True),
        ("microburst", lambda f: f.active_faults.microburst_active is True and any(c.name == "ChaosMicroburst" for c in f.weather_clouds)),
        ("crosswind_gale", lambda f: f.active_faults.crosswind_gale is True and sess.world.wind.speed_kt >= 20.0),
        ("airframe_ice", lambda f: f.active_faults.airframe_ice_active is True and f.airframe_ice_fraction >= 0.20),
        ("fuel_leak_left", lambda f: f.active_faults.fuel_leak_active is True),
        ("wet_runway", lambda f: f.active_faults.wet_runway_active is True and f.surface_wet is True),
        ("enroute_traffic_conflict", lambda f: f.active_faults.enroute_traffic_conflict is True and any(t.icao_hex == "A88888" for t in f.adsb_targets)),
        ("atc_radar_vector", lambda f: f.active_faults.atc_radar_vector_active is True and f.pilot.vector_heading_mag_deg is not None),
        ("ground_taxi_conflict", lambda f: f.active_faults.ground_taxi_conflict is True and any(t.icao_hex == "A77777" for t in f.adsb_targets)),
    ]
    assert len(chaos_assertions) == 18

    for chaos_key, predicate in chaos_assertions:
        sess.load_scenario("airborne_bay_cruise")
        sess.step_n(30)
        res = sess.inject_chaos(chaos_key)
        assert res["status"] == "ok"
        assert res["chaos_type"] == chaos_key
        sess.step_n(15)
        frame = FlightTelemetryFrame.model_validate_json(sess.telemetry_frame().model_dump_json())
        assert predicate(frame), f"Chaos trigger {chaos_key} did not satisfy expected telemetry state"

        # clear_faults restores clean baseline
        clr = sess.inject_chaos("clear_faults")
        assert clr["status"] == "ok"
        f_clr = sess.telemetry_frame()
        assert not f_clr.active_faults.carb_ice
        assert not f_clr.active_faults.pitot_blocked
        assert not f_clr.active_faults.vacuum_pump_failed
        assert not f_clr.active_faults.alternator_failed
        assert not f_clr.active_faults.engine_seized
        assert not f_clr.active_faults.coastal_fog
        assert not f_clr.active_faults.runway_incursion
        assert not f_clr.active_faults.static_port_blocked
        assert not f_clr.active_faults.oil_pump_failed
        assert not f_clr.active_faults.flaps_inoperable
        assert not f_clr.active_faults.microburst_active
        assert not f_clr.active_faults.crosswind_gale
        assert not f_clr.active_faults.airframe_ice_active
        assert not f_clr.active_faults.fuel_leak_active
        assert not f_clr.active_faults.wet_runway_active
        assert not f_clr.active_faults.enroute_traffic_conflict
        assert not f_clr.active_faults.atc_radar_vector_active
        assert not f_clr.active_faults.ground_taxi_conflict
        assert not any(c.name in ("ChaosCoastalFog", "ChaosMicroburst", "ChaosFreezingCloud") for c in sess.world.weather_cells)
        assert not any(t.icao_hex in ("A99999", "A88888", "A77777") for t in f_clr.adsb_targets)
        assert sess.world.wind.wind_from_true_deg == pytest.approx(base_wind_dir)
        assert sess.world.wind.speed_kt == pytest.approx(base_wind_spd)


def test_new_telemetry_snapshot_fields_default_false_and_serialize() -> None:
    """New Phase 7 snapshot fields default to False for backwards compatibility and round-trip cleanly."""
    # Backwards-compatible legacy JSON without any new fields validates cleanly
    legacy = FlightTelemetryFrame.model_validate({"scenario_id": "kpao_gate_to_gate"})
    assert legacy.pilot.voter.static_port_blocked is False
    assert legacy.pilot.static_port_fault_detected is False
    assert legacy.pilot.low_oil_pressure_inflight_detected is False
    assert legacy.pilot.flaps_inoperable_detected is False
    assert legacy.pilot.water_ditching_active is False
    assert legacy.pilot.electrical_blackout_detected is False
    assert legacy.active_faults.static_port_blocked is False
    assert legacy.active_faults.oil_pump_failed is False
    assert legacy.active_faults.flaps_inoperable is False
    assert legacy.active_faults.microburst_active is False
    assert legacy.active_faults.crosswind_gale is False

    # Round-trip serialization when all new flags are True
    frame = FlightTelemetryFrame(
        pilot=PilotMindSnapshot(
            static_port_fault_detected=True,
            low_oil_pressure_inflight_detected=True,
            flaps_inoperable_detected=True,
            water_ditching_active=True,
            electrical_blackout_detected=True,
            voter=SensorVoterSnapshot(static_port_blocked=True),
        ),
        active_faults=ActiveFaultsSnapshot(
            static_port_blocked=True,
            oil_pump_failed=True,
            flaps_inoperable=True,
            microburst_active=True,
            crosswind_gale=True,
        ),
    )
    decoded = FlightTelemetryFrame.model_validate_json(frame.model_dump_json())
    assert decoded.pilot.voter.static_port_blocked is True
    assert decoded.pilot.static_port_fault_detected is True
    assert decoded.pilot.low_oil_pressure_inflight_detected is True
    assert decoded.pilot.flaps_inoperable_detected is True
    assert decoded.pilot.water_ditching_active is True
    assert decoded.pilot.electrical_blackout_detected is True
    assert decoded.active_faults.static_port_blocked is True
    assert decoded.active_faults.oil_pump_failed is True
    assert decoded.active_faults.flaps_inoperable is True
    assert decoded.active_faults.microburst_active is True
    assert decoded.active_faults.crosswind_gale is True
