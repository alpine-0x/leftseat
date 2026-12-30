"""Phase 5 Unit & API Tests: FastAPI REST, Bidirectional WebSocket, Chaos & Edge Cases."""

from __future__ import annotations

from pathlib import Path

from fastapi.testclient import TestClient

from leftseat.core.telemetry import FlightTelemetryFrame
from leftseat.server.app import create_app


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
        assert len(world["airports"]) == 7
        for ap in world["airports"]:
            assert len(ap["runways"]) >= 1
            for rwy in ap["runways"]:
                assert rwy["id"]
                assert rwy["length_ft"] > 1000.0
                assert rwy["width_ft"] > 30.0
        assert world["terrain"] is not None
        assert world["terrain"]["grid_size"] == 72
        assert len(world["terrain"]["elev_ft"]) == 72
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
