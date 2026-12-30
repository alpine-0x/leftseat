"""Phase 5 End-to-End Checkrides: Live Flight, Chaos Injection & Unusual-Attitude Recovery.

All runs execute 120 Hz JSBSim 6-DOF physics + 60 Hz Zero-Cheat LeftSeat autonomy
through `SimulationSession` / FastAPI server.
"""

from __future__ import annotations

import pytest
from fastapi.testclient import TestClient

from leftseat.server.app import create_app
from leftseat.server.session import SimulationSession


def test_live_server_cold_start_and_airborne_telemetry_progression() -> None:
    """End-to-end live flight check on KPAO cold-and-dark -> engine start + airborne cruise."""
    session = SimulationSession(initial_scenario="kpao_gate_to_gate")

    # Step 25s sim time -> LeftSeat completes Cold-and-Dark startup & oil pressure check
    session.step_n(25 * 60)
    f_gnd = session.telemetry_frame()
    assert f_gnd.checkride.started_cold_and_dark is True
    assert f_gnd.checkride.engine_started is True
    assert f_gnd.rpm > 650.0
    assert f_gnd.checkride.passed is True
    assert len(f_gnd.pilot.bt_active_path) >= 2

    # Switch to airborne pattern scenario and confirm glide ring + ADS-B traffic + smooth flight
    session.load_scenario("airborne_kpao_pattern")
    session.step_n(15 * 60)
    f_air = session.telemetry_frame()
    assert f_air.alt_agl_ft > 300.0
    assert len(f_air.glide_footprint_ring) >= 12
    assert len(f_air.adsb_targets) >= 1
    assert f_air.checkride.passed is True


def test_live_chaos_injection_all_seven_triggers_and_autonomy_responses() -> None:
    """Verifies every Chaos Panel trigger produces physical fault AND LeftSeat response."""
    # 1. Pitot Blockage -> Fault Voter switches to synthetic IAS + turns Pitot Heat ON
    sess = SimulationSession(initial_scenario="airborne_bay_cruise")
    sess.step_n(3 * 60)
    sess.inject_chaos("block_pitot")
    sess.step_n(12 * 60)
    f_pitot = sess.telemetry_frame()
    assert f_pitot.active_faults.pitot_blocked is True
    assert f_pitot.pilot.voter.pitot_blocked is True
    assert f_pitot.actuators.pitot_heat is True
    assert abs(f_pitot.roll_deg) < 25.0
    assert f_pitot.checkride.passed is True

    # 2. Vacuum Pump Failure -> Vacuum drops, Partial-Panel activates, controlled flight maintained
    sess = SimulationSession(initial_scenario="airborne_bay_cruise")
    sess.step_n(2 * 60)
    sess.inject_chaos("fail_vacuum")
    sess.step_n(10 * 60)
    f_vac = sess.telemetry_frame()
    assert f_vac.active_faults.vacuum_pump_failed is True
    assert f_vac.instruments.vacuum_inhg < 1.0
    assert f_vac.pilot.partial_panel_active is True
    assert abs(f_vac.roll_deg) < 28.0
    assert f_vac.alt_agl_ft > 1500.0

    # 3. Alternator Failure -> Battery Discharge (< 26V, negative ammeter) & Electrical Load Shedding
    sess = SimulationSession(initial_scenario="airborne_bay_cruise")
    sess.step_n(2 * 60)
    sess.inject_chaos("fail_alternator")
    sess.step_n(18 * 60)
    f_alt = sess.telemetry_frame()
    assert f_alt.active_faults.alternator_failed is True
    assert f_alt.instruments.ammeter_a < -4.0
    assert f_alt.instruments.bus_voltage_v < 26.0
    assert f_alt.pilot.alternator_failed_detected is True
    assert f_alt.pilot.electrical_load_shed_active is True
    assert f_alt.actuators.nav_lights is False
    assert f_alt.actuators.strobe_lights is False
    assert f_alt.actuators.landing_light is False

    # 4. Carburetor Icing -> RPM/roughness spike -> LeftSeat applies Carb Heat & clears ice!
    sess = SimulationSession(initial_scenario="airborne_bay_cruise")
    sess.step_n(2 * 60)
    sess.inject_chaos("carb_ice")
    ice_peak = sess.sim.engine.carb_ice_fraction
    assert ice_peak >= 0.45
    sess.step_n(15 * 60)
    f_ice = sess.telemetry_frame()
    assert f_ice.pilot.inflight_carb_ice_detected is True
    assert sess.sim.engine.carb_ice_fraction < ice_peak - 0.25

    # 5. Roll In 200ft Coastal Fog on KPAO->KHAF -> VFR-into-IMC diversion to KSJC ILS!
    sess = SimulationSession(initial_scenario="airborne_bay_cruise")
    sess.step_n(2 * 60)
    sess.inject_chaos("coastal_fog")
    # Fly toward KHAF (or step until FIS-B METAR reflects KHAF coastal fog)
    # Place aircraft closer to KHAF coastal zone so nearest METAR station is KHAF
    khaf = sess.world.airports["KHAF"]
    sess.sim.reset_airborne(
        lat_deg=khaf.ref_lat_deg + 0.01,
        lon_deg=khaf.ref_lon_deg + 0.06,
        alt_msl_ft=3200.0,
        ias_kt=90.0,
        heading_true_deg=260.0,
        seed=501,
    )
    sess.step_n(6 * 60)
    f_fog = sess.telemetry_frame()
    assert f_fog.active_faults.coastal_fog is True
    assert any(c.name == "ChaosCoastalFog" for c in f_fog.weather_clouds)
    assert f_fog.pilot.weather_diversion_active is True
    assert f_fog.pilot.diversion_airport_icao is not None
    assert f_fog.pilot.diversion_airport_icao != "KHAF"

    # 6. Spawn Runway Incursion -> Intruder N911RW appears on ADS-B & forces a Go-Around on approach
    sess = SimulationSession(initial_scenario="airborne_kpao_pattern")
    incursion_injected = False
    go_around_triggered = False
    for _ in range(180):
        sess.step_n(60)
        f_inc = sess.telemetry_frame()
        if (not incursion_injected) and f_inc.pilot.phase == "ApproachAndLanding" and 280.0 < f_inc.alt_agl_ft < 620.0:
            sess.inject_chaos("runway_incursion")
            incursion_injected = True
            f_after = sess.telemetry_frame()
            assert f_after.active_faults.runway_incursion is True
            assert any(t.callsign == "N911RW" for t in f_after.adsb_targets)
        if incursion_injected and f_inc.pilot.go_around_count >= 1:
            go_around_triggered = True
            break
    assert incursion_injected is True, "Pattern never reached final approach to test runway incursion"
    assert go_around_triggered is True, "LeftSeat failed to execute go-around for runway intruder N911RW"

    # 7. Kill Engine Now -> Engine-Out Emergency + Restart Attempt + Glide Ring Active!
    sess = SimulationSession(initial_scenario="airborne_bay_cruise")
    sess.step_n(2 * 60)
    sess.inject_chaos("kill_engine")
    sess.step_n(8 * 60)
    f_eng = sess.telemetry_frame()
    assert f_eng.active_faults.engine_seized is True
    assert f_eng.pilot.engine_failure_detected is True
    assert f_eng.pilot.engine_restart_attempted is True
    assert len(f_eng.glide_footprint_ring) >= 12


@pytest.mark.parametrize(
    "upset_kind,manual_inputs,hold_seconds",
    [
        (
            "nose_low_steep_right_spiral",
            {"aileron": 0.72, "elevator": -0.55, "rudder": 0.25, "throttle": 0.95},
            2.6,
        ),
        (
            "nose_high_slow_left_bank",
            {"aileron": -0.65, "elevator": 0.65, "rudder": -0.15, "throttle": 0.05},
            2.4,
        ),
    ],
)
def test_manual_unusual_attitude_to_engage_leftseat_recovery(
    upset_kind: str,
    manual_inputs: dict[str, float],
    hold_seconds: float,
) -> None:
    """End-to-end API test: Manual Takeover -> Severe Unusual Attitude -> Engage LeftSeat Recovery."""
    app = create_app(initial_scenario="airborne_bay_cruise", auto_run=False)
    with TestClient(app) as client:
        # 1. Start in AUTONOMOUS cruise for 2 seconds
        assert client.post("/api/step", json={"steps": 120}).status_code == 200

        # 2. Engage MANUAL Takeover via API
        r = client.post("/api/control/mode", json={"mode": "MANUAL"})
        assert r.status_code == 200
        assert r.json()["control_mode"] == "MANUAL"

        # 3. Deliberately fly into a severe unusual attitude
        r = client.post("/api/control/manual", json=manual_inputs)
        assert r.status_code == 200
        r = client.post("/api/step", json={"steps": int(hold_seconds * 60)})
        assert r.status_code == 200
        upset_frame = r.json()

        # Verify we truly achieved an unusual attitude on ground-truth 6-DOF kinematics
        assert (
            abs(upset_frame["roll_deg"]) >= 28.0
            or abs(upset_frame["pitch_deg"]) >= 12.0
        ), f"[{upset_kind}] Failed to reach upset: roll={upset_frame['roll_deg']}, pitch={upset_frame['pitch_deg']}"

        # 4. Hit "ENGAGE LEFTSEAT" recovery button!
        r = client.post("/api/control/mode", json={"mode": "AUTONOMOUS"})
        assert r.status_code == 200
        engage_res = r.json()
        assert engage_res["control_mode"] == "AUTONOMOUS"
        assert engage_res["ua_recovery_armed"] is True

        # 5. Advance up to 22 seconds (0.25s steps) verifying wings-level recovery & cruise resume
        saw_wings_level = False
        recovered = False
        last_frame = upset_frame
        for _ in range(22 * 4):
            r = client.post("/api/step", json={"steps": 15})
            assert r.status_code == 200
            last_frame = r.json()
            if abs(last_frame["roll_deg"]) < 8.5:
                saw_wings_level = True
            if (
                not last_frame["pilot"]["unusual_attitude_recovery_active"]
                and saw_wings_level
                and abs(last_frame["roll_deg"]) <= 26.0
                and -6.0 <= last_frame["pitch_deg"] <= 12.0
                and 65.0 <= last_frame["ias_kt"] <= 118.0
            ):
                recovered = True
                break

        assert saw_wings_level, f"[{upset_kind}] Never rolled wings level during recovery!"
        assert recovered, (
            f"[{upset_kind}] LeftSeat failed to recover cleanly! "
            f"roll={last_frame['roll_deg']}, pitch={last_frame['pitch_deg']}, "
            f"ias={last_frame['ias_kt']}, phase={last_frame['pilot']['phase']}, "
            f"ua_active={last_frame['pilot']['unusual_attitude_recovery_active']}"
        )
        assert "UNUSUAL_ATTITUDE_RECOVERED" in last_frame["events"]
        assert last_frame["alt_agl_ft"] > 1200.0
        assert last_frame["checkride"]["max_ias_kt"] < 158.0
        assert last_frame["checkride"]["max_load_factor_g"] <= 3.80
        assert last_frame["checkride"]["min_load_factor_g"] >= -1.52


def test_ground_to_air_manual_takeover_engage_leftseat_fast_forwards_airborne_bt() -> None:
    """Starting Cold-and-Dark, flying manually into the air, and clicking Engage LeftSeat
    must fast-forward the mission BT to airborne cruise/pattern instead of running ground checklists."""
    sess = SimulationSession(initial_scenario="kpao_gate_to_gate")
    sess.set_control_mode("MANUAL")
    kpao = sess.world.airports["KPAO"]
    sess.sim.reset_airborne(
        lat_deg=kpao.ref_lat_deg + 0.01,
        lon_deg=kpao.ref_lon_deg - 0.01,
        alt_msl_ft=1040.0,
        ias_kt=85.0,
        heading_true_deg=310.0,
        seed=42,
    )
    sess.manual_actuators = sess.sim.actuators
    sess.step_n(60)  # 1s manual flight

    res = sess.set_control_mode("AUTONOMOUS")
    assert res["control_mode"] == "AUTONOMOUS"
    sess.step_n(8 * 60)
    f = sess.telemetry_frame()

    ground_phases = {"ColdAndDark", "EngineStart", "PostStartCheck", "TaxiToRunup", "RunupDiagnostics", "HoldShort"}
    assert f.pilot.phase not in ground_phases
    assert "FAST_FORWARD_AIRBORNE_MISSION" in f.events
    assert f.actuators.throttle > 0.35
    assert f.rpm > 1700.0
    assert f.alt_agl_ft > 900.0
    assert f.checkride.passed is True


def test_extreme_inverted_and_vacuum_out_unusual_attitude_recovery() -> None:
    """Verifies safe G-limited, stall-free recovery from truly inverted (>150 deg roll),
    inverted-slow, and partial-panel (vacuum failed) unusual attitudes."""
    # 1. Truly inverted (>160 deg) dive -> unload & roll upright first, stay inside [-1.52G, +3.80G]
    sess = SimulationSession(initial_scenario="airborne_bay_cruise")
    sess.step_n(60)
    sess.set_control_mode("MANUAL")
    sess.apply_manual_input({"aileron": 1.0, "elevator": 0.0, "throttle": 0.75})
    for _ in range(8 * 60):
        sess.step_once()
        if abs(sess.sim.truth.roll_deg) >= 162.0:
            break
    assert abs(sess.sim.truth.roll_deg) >= 150.0
    res = sess.set_control_mode("AUTONOMOUS")
    assert res["ua_recovery_armed"] is True

    saw_wings_level = False
    for _ in range(25 * 60):
        sess.step_once()
        if abs(sess.sim.truth.roll_deg) < 10.0:
            saw_wings_level = True
    f_inv = sess.telemetry_frame()
    assert saw_wings_level is True
    assert f_inv.pilot.unusual_attitude_recovery_active is False
    assert "UNUSUAL_ATTITUDE_RECOVERED" in f_inv.events
    assert f_inv.alt_agl_ft > 1500.0
    assert f_inv.checkride.max_load_factor_g <= 3.80
    assert f_inv.checkride.min_load_factor_g >= -1.52
    assert f_inv.checkride.max_ias_kt < 158.0

    # 2. Inverted + Slow (155 deg roll, 54 kt) -> roll upright without stalling
    sess2 = SimulationSession(initial_scenario="airborne_bay_cruise")
    sess2.sim.reset_airborne(
        lat_deg=37.45,
        lon_deg=-122.15,
        alt_msl_ft=3500.0,
        ias_kt=54.0,
        heading_true_deg=250.0,
        pitch_deg=12.0,
        roll_deg=155.0,
        throttle=0.25,
        seed=501,
    )
    sess2.set_control_mode("MANUAL")
    sess2.step_n(12)
    res2 = sess2.set_control_mode("AUTONOMOUS")
    assert res2["ua_recovery_armed"] is True
    sess2.step_n(20 * 60)
    f_inv_slow = sess2.telemetry_frame()
    assert f_inv_slow.pilot.unusual_attitude_recovery_active is False
    assert abs(f_inv_slow.roll_deg) < 25.0
    assert f_inv_slow.alt_agl_ft > 1500.0
    assert not any(v.code == "AERODYNAMIC_STALL" for v in f_inv_slow.checkride.violations)
    assert f_inv_slow.checkride.max_load_factor_g <= 3.80

    # 3. Compound Vacuum Pump Failure + Steep Unusual Attitude -> Partial-Panel Recovery
    sess3 = SimulationSession(initial_scenario="airborne_bay_cruise")
    sess3.step_n(2 * 60)
    sess3.inject_chaos("fail_vacuum")
    sess3.step_n(8 * 60)
    sess3.set_control_mode("MANUAL")
    sess3.apply_manual_input({"aileron": 0.65, "elevator": -0.45, "throttle": 0.90})
    sess3.step_n(int(2.2 * 60))
    res3 = sess3.set_control_mode("AUTONOMOUS")
    assert res3["ua_recovery_armed"] is True
    sess3.step_n(18 * 60)
    f_vac_ua = sess3.telemetry_frame()
    assert f_vac_ua.pilot.partial_panel_active is True
    assert f_vac_ua.pilot.unusual_attitude_recovery_active is False
    assert abs(f_vac_ua.roll_deg) < 28.0
    assert f_vac_ua.alt_agl_ft > 1500.0
    assert f_vac_ua.checkride.max_load_factor_g <= 3.80
    assert f_vac_ua.checkride.max_ias_kt < 158.0
