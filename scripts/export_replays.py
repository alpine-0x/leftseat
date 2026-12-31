#!/usr/bin/env python3
"""Headless curated `.flightreplay.json.gz` exporter for LeftSeat Static 3D Replay Showcase.

Runs the full 120 Hz JSBSim + Study Subsystems + 60 Hz `GateToGatePilot` executive
strictly across the Zero-Cheat Hardware Boundary (`AvionicsSensorBus` / `CockpitActuatorBus`),
audits each flight with the independent ground-truth `CheckrideExaminer`, and writes
deterministic gzipped `.flightreplay.json.gz` archives + `manifest.json`.

Usage:
    python scripts/export_replays.py
    python scripts/export_replays.py --output-dir web/public/replays
    python scripts/export_replays.py --scenarios efato_kpao_save imc_vacuum_out_ksjc_ils
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import sys
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable

from leftseat.core.geo import enu_to_latlon, heading_to_unit_en
from leftseat.core.replay import (
    FlightReplayArchive,
    ReplayHighlight,
    ReplayManifest,
    ReplayManifestEntry,
    ReplayMetadata,
    write_replay_gz,
)
from leftseat.core.telemetry import FlightTelemetryFrame
from leftseat.pilot.executive.bt import Status
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.server.session import build_telemetry_frame, build_world_data
from leftseat.sim.atc_traffic import AtcEngine, TrafficAircraft, TrafficManager
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.truth import FaultConfig
from leftseat.sim.world import WeatherCell, WindModel, WorldModel


@dataclass(frozen=True)
class CuratedReplaySpec:
    """Declarative specification for a curated headless showcase replay."""

    id: str
    title: str
    subtitle: str
    description: str
    category: str
    sample_hz: float
    runner: Callable[[float], FlightReplayArchive]


def _extract_highlights(
    frames: list[FlightTelemetryFrame],
    custom_marks: list[ReplayHighlight] | None = None,
) -> list[ReplayHighlight]:
    """Derive clean, chronologically ordered narrative bookmarks from recorded telemetry."""
    marks: list[ReplayHighlight] = list(custom_marks or [])
    seen_keys: set[str] = {m.label for m in marks}

    def _add_once(key: str, sim_time_s: float, label: str, kind: str) -> None:
        if key not in seen_keys:
            seen_keys.add(key)
            marks.append(ReplayHighlight(sim_time_s=round(sim_time_s, 1), label=label, kind=kind))

    prev_wow: bool | None = None
    ever_on_ground = False
    started_cold_and_dark = bool(frames and frames[0].checkride.started_cold_and_dark)
    has_lifted_off = False
    has_touched_down = False
    prev_td_count = 0

    has_custom_efato = any("EFATO" in m.label or "Seized" in m.label for m in marks)
    divert_count = 0
    ua_rec_count = 0
    ua_episode_open = False

    for fr in frames:
        t = fr.sim_time_s
        evs = set(fr.events)

        if fr.weight_on_wheels:
            ever_on_ground = True

        if started_cold_and_dark and t > 0.5 and fr.checkride.engine_started and fr.rpm > 650.0:
            _add_once("engine_start", t, "Engine Start", "milestone")

        if "CARB_ICE_DETECTED_CLEARING" in evs or "CRUISE_CARB_ICE_DETECTED_HEAT_ON" in evs:
            _add_once("carb_ice", t, "Carb Ice Detected", "warning")

        if "CARB_ICE_CLEARED_HEAT_OFF" in evs:
            _add_once("carb_ice_clear", t, "Carb Ice Cleared", "recovery")

        if "PLUG_BURNOFF_STARTED" in evs or fr.pilot.phase == "PlugBurnoff":
            _add_once("plug_burnoff", t, "Fouled Plug Burnoff", "warning")

        if "MAG_CHECK_PASSED" in evs and "plug_burnoff" in seen_keys:
            _add_once("mag_retest_pass", t, "Mag Re-Test Passed", "recovery")

        if "RUNUP_PASSED" in evs:
            _add_once("runup_pass", t, "Run-Up Passed", "milestone")

        if fr.pilot.phase == "TakeoffRoll":
            _add_once("takeoff_roll", t, "Takeoff Roll", "milestone")

        if (
            ever_on_ground
            and (not has_lifted_off)
            and (not fr.weight_on_wheels)
            and fr.alt_agl_ft > 3.0
        ):
            has_lifted_off = True
            _add_once("liftoff", t, "Liftoff", "milestone")

        if (
            (fr.pilot.vacuum_fault_detected or fr.pilot.partial_panel_active)
            and not fr.pilot.efato_triggered
            and not fr.active_faults.engine_seized
        ):
            label = "Partial-Panel IMC" if fr.visibility_sm < 3.0 else "Vacuum Lost (Partial-Panel)"
            _add_once("partial_panel", t, label, "emergency")

        if fr.pilot.pitot_fault_detected:
            _add_once("pitot_fault", t, "Pitot Fault (Synth IAS)", "warning")

        if fr.pilot.static_port_fault_detected or "STATIC_PORT_BLOCKED_GPS_ALT_ACTIVE" in evs:
            _add_once("static_port_fault", t, "Static Port Blocked (GPS Alt)", "warning")

        if "STATIC_PORT_BLOCKED_RECOVERED" in evs:
            _add_once("static_port_recovered", t, "Static Port Cleared", "recovery")

        if fr.pilot.alternator_failed_detected or "ALTERNATOR_LOW_VOLTS_RESET_ATTEMPT" in evs:
            _add_once("alt_failed", t, "Alternator Failed (Reset)", "warning")

        if fr.pilot.electrical_load_shed_active or "ALTERNATOR_FAILED_LOAD_SHED_ACTIVE" in evs:
            _add_once("alt_load_shed", t, "Alternator Load Shed", "emergency")

        if fr.pilot.electrical_blackout_detected or "ELECTRICAL_BLACKOUT_STEAM_GAUGES_ONLY" in evs:
            _add_once("elec_blackout", t, "Electrical Blackout (Steam Gauges)", "emergency")

        if fr.pilot.flaps_inoperable_detected or any(
            e.startswith("FLAPS_INOPERABLE_DETECTED_") for e in evs
        ):
            _add_once("flaps_inop", t, "Flaps Inoperable (No-Flap Mode)", "warning")

        if fr.pilot.low_oil_pressure_inflight_detected or "INFLIGHT_LOW_OIL_PRESSURE_PRECAUTIONARY_DIVERSION" in evs:
            _add_once("low_oil_diversion", t, "Low Oil Pressure Diversion", "emergency")

        if (
            ("AUTO_STALL_UPSET_RECOVERY_ENGAGED" in evs)
            or (fr.pilot.unusual_attitude_recovery_active and "ENGAGE_LEFTSEAT_UA_RECOVERY" not in evs)
        ) and "ua_engage" not in seen_keys:
            _add_once("ua_engage", t, "Stall / UA Recovery Engaged", "emergency")
            ua_episode_open = True

        if "ENGAGE_LEFTSEAT_UA_RECOVERY" in evs and "ua_inverted" not in seen_keys:
            _add_once("ua_inverted", t, "Inverted Upset Recovery", "emergency")
            ua_episode_open = True

        if fr.pilot.unusual_attitude_recovery_active:
            ua_episode_open = True

        if (
            ua_episode_open
            and (not fr.pilot.unusual_attitude_recovery_active)
            and "UNUSUAL_ATTITUDE_RECOVERED" in evs
        ):
            ua_episode_open = False
            ua_rec_count += 1
            rec_key = f"ua_recovered_{ua_rec_count}"
            rec_label = (
                "Stall Recovered" if ua_rec_count == 1 else f"Upset Recovered (#{ua_rec_count})"
            )
            _add_once(rec_key, t, rec_label, "recovery")

        if fr.pilot.efato_triggered and not has_custom_efato:
            _add_once("efato", t, "EFATO Engine Loss", "emergency")

        if (
            fr.pilot.engine_failure_detected
            and not fr.pilot.efato_triggered
            and not fr.pilot.water_ditching_active
            and not has_custom_efato
        ):
            _add_once("engine_out", t, "Engine Failure (Dead-Stick Glide)", "emergency")

        if "ENGINE_RESTART_FAILED_COMMITTING_DEAD_STICK" in evs:
            _add_once("dead_stick_commit", t, "Restart Failed (Dead-Stick)", "warning")

        if fr.pilot.water_ditching_active or fr.pilot.phase == "WaterDitching":
            _add_once("water_ditching", t, "Water Ditching Initiated", "emergency")

        if fr.pilot.efato_turnback_rejected:
            _add_once("turnback_rejected", t, "180° Turnback Rejected", "recovery")

        if any(e.startswith("VFR_INTO_IMC_ABORTING_") for e in evs):
            _add_once("vfr_imc_abort", t, "VFR-into-IMC Escape", "emergency")

        if any(e.startswith("DIVERSION_ALTERNATE_BELOW_ILS_MINIMUMS_") for e in evs):
            _add_once("alt_below_mins", t, "Alternate Below Minimums", "warning")

        for e in sorted(evs):
            if e.startswith("DIVERTING_TO_") and divert_count < 2:
                parts = e.split("_")
                if len(parts) >= 3:
                    icao = parts[2]
                    key = f"divert_{icao}"
                    if key not in seen_keys:
                        divert_count += 1
                        _add_once(key, t, f"Diverting → {icao}", "milestone")
            elif e.startswith("WIND_DIVERSION_TO_"):
                parts = e.split("_")
                if len(parts) >= 4:
                    _add_once("wind_diversion", t, f"Wind Diversion → {parts[3]}", "recovery")

        if "GO_AROUND_WIND_SHEAR_ESCAPE" in evs:
            _add_once("windshear_escape", t, "Wind-Shear Escape", "emergency")
        elif fr.pilot.phase == "GoAround" or any(
            e.startswith("GO_AROUND_") and e not in ("GO_AROUND_RESEQUENCING_PATTERN", "GO_AROUND_WIND_SHEAR_ESCAPE")
            for e in evs
        ):
            _add_once("go_around", t, "Missed Approach Go-Around", "warning")

        if fr.pilot.cruise_mixture_leaned:
            _add_once("cruise_lean", t, "Peak-EGT Cruise Lean", "milestone")

        if fr.pilot.ils_loc_captured:
            _add_once("ils_loc", t, "ILS Localizer Captured", "milestone")

        if fr.pilot.ils_gs_captured:
            _add_once("ils_gs", t, "ILS Glideslope Captured", "milestone")

        if "ATC_BRAVO_DENIED_REROUTING_AROUND_SHELF" in evs or fr.pilot.airspace_reroute_active:
            _add_once("bravo_reroute", t, "Class B Denied → 3D A* Reroute", "warning")

        if "LPV_DOWNGRADED_TO_LNAV" in evs or fr.pilot.lpv_downgraded_to_lnav:
            _add_once("lpv_downgrade", t, "WAAS Degraded (LPV → LNAV)", "warning")

        if any(e.startswith("MISSED_APPROACH_") and not e.startswith("MISSED_APPROACH_HOLD_") for e in evs):
            _add_once("missed_approach", t, "Missed Approach Executed", "warning")

        if (
            any(e.startswith("MISSED_APPROACH_HOLD_ESTABLISHED_") for e in evs)
            or (
                fr.pilot.missed_approach_hold_active
                and (fr.pilot.holding_entry_type or "").upper() in ("DIRECT", "TEARDROP", "PARALLEL")
            )
        ):
            _add_once("missed_hold_est", t, "Published Hold Established", "milestone")

        if any(e.startswith("MISSED_HOLD_CIRCUIT_COMPLETE_") for e in evs):
            _add_once("missed_hold_done", t, "Hold Circuit Complete", "success")

        if any("PATTERN_RIGHT_DOWNWIND" in e for e in evs):
            _add_once("right_traffic", t, "Right Traffic Downwind", "milestone")

        if "STRUCTURAL_AIRFRAME_ICING_DETECTED" in evs or fr.pilot.airframe_icing_detected:
            _add_once("airframe_ice_det", t, "Structural Wing Ice Detected", "emergency")

        if "AIRFRAME_ICING_ESCAPED_WARM_AIR" in evs:
            _add_once("airframe_ice_clear", t, "Warm-Air Escape (Ice Shed)", "recovery")

        if "MOUNTAIN_LEE_DOWNDRAFT_ESCAPE" in evs or fr.pilot.mountain_wave_escape_active:
            _add_once("mtn_wave_escape", t, "Mountain Lee-Wave Escape", "warning")

        if fr.pilot.fuel_balance_active:
            _add_once("fuel_balance", t, "Active Fuel Tank Balancing", "milestone")

        if "SOFT_FIELD_GROUND_EFFECT_ACCEL" in evs:
            _add_once("soft_field_ge", t, "Soft-Field Ground Effect", "milestone")

        if fr.pilot.active_tracon_sector and fr.actuators.squawk_code != 1200:
            _add_once(
                "tracon_radar_contact",
                t,
                f"Radar Contact (Squawk {fr.actuators.squawk_code:04d})",
                "milestone",
            )

        for e in sorted(evs):
            if e.startswith("ATC_HANDOFF_"):
                parts = e.split("_")
                lbl = " ".join(parts[2:]) if len(parts) >= 3 else e
                _add_once(f"handoff_{e}", t, f"ATC Handoff → {lbl}", "milestone")
            elif e.startswith("FAR91113_AVOID_"):
                geom = e.replace("FAR91113_AVOID_", "").replace("_", " ").title()
                _add_once(f"far91113_{e}", t, f"FAR 91.113 Avoid ({geom})", "warning")
            elif e.startswith("GROUND_TRAFFIC_REROUTE_AVOID_"):
                _add_once("ground_reroute", t, "Dynamic Parallel Taxiway Reroute", "recovery")
            elif e.startswith("GROUND_TRAFFIC_YIELD_"):
                _add_once("ground_yield", t, "Ground Traffic Yield Standoff", "warning")

        if fr.pilot.phase == "RadarVectors" or fr.pilot.vector_heading_mag_deg is not None:
            _add_once("tracon_vectors", t, "TRACON MVA Radar Vectors", "milestone")

        if fr.pilot.assigned_taxi_route and "ATC_TAXI_CLEARED_" in " ".join(evs):
            rt_str = " → ".join(fr.pilot.assigned_taxi_route)
            _add_once("explicit_taxi_clr", t, f"Explicit Taxi Clearance ({rt_str})", "milestone")

        td_count = len(fr.checkride.touchdowns)
        if td_count > prev_td_count:
            td = fr.checkride.touchdowns[-1]
            if td.runway_end_id == "WATER_DITCHING":
                td_label = f"Water Ditching Touchdown ({td.sink_rate_fpm:.0f} fpm)"
            elif td.runway_end_id == "OFF_FIELD":
                td_label = f"Off-Field Touchdown ({td.sink_rate_fpm:.0f} fpm)"
            else:
                td_label = f"Touchdown RWY {td.runway_end_id} ({td.sink_rate_fpm:.0f} fpm)"
            _add_once(f"td_{td_count}", td.sim_time_s, td_label, "success")
            has_touched_down = True
        elif has_lifted_off and (not has_touched_down) and prev_wow is False and fr.weight_on_wheels:
            _add_once("touchdown_generic", t, "Touchdown", "success")
            has_touched_down = True

        if fr.checkride.shutdown_secured or "SHUTDOWN_COMPLETE" in evs:
            _add_once("shutdown", t, "Shutdown & Secured", "success")

        prev_wow = fr.weight_on_wheels
        prev_td_count = td_count

    marks.sort(key=lambda m: m.sim_time_s)
    return marks


def _record_flight(
    *,
    spec_id: str,
    title: str,
    subtitle: str,
    description: str,
    category: str,
    seed: int,
    sim: C172PSimulation,
    pilot: GateToGatePilot,
    examiner: CheckrideExaminer,
    world: WorldModel,
    atc: AtcEngine | None,
    max_sim_seconds: float,
    sample_hz: float,
    step_hook: Callable[[C172PSimulation, GateToGatePilot, list[str]], None] | None = None,
    control_override_fn: Callable[[C172PSimulation, GateToGatePilot, CheckrideExaminer, list[str]], bool] | None = None,
    boost_hz_fn: Callable[[C172PSimulation, GateToGatePilot], float | None] | None = None,
    custom_marks: list[ReplayHighlight] | None = None,
) -> FlightReplayArchive:
    """Execute one headless flight at 120 Hz/60 Hz and capture deterministic replay frames."""
    frames: list[FlightTelemetryFrame] = []
    server_events: list[str] = [f"REPLAY_EXPORT_{spec_id.upper()}"]

    # Always capture frame 0
    examiner.update(sim.truth, sim.actuators, 0.0, pilot_phase=pilot.bb.phase)
    frames.append(
        build_telemetry_frame(
            sim=sim,
            pilot=pilot,
            examiner=examiner,
            world=world,
            scenario_id=spec_id,
            atc=atc,
            server_events=server_events,
        )
    )

    last_sample_t = sim.truth.sim_time_s
    last_phase = pilot.bb.phase
    last_td_count = len(examiner.metrics.touchdowns)
    max_cycles = int(round(max_sim_seconds / sim.pilot_dt))

    for _ in range(max_cycles):
        if step_hook is not None:
            step_hook(sim, pilot, server_events)

        if control_override_fn is not None and control_override_fn(sim, pilot, examiner, server_events):
            done = False
        else:
            actuators, done = pilot.step(sim.sensors, sim.pilot_dt)
            sim.step_pilot_cycle(actuators, examiner=examiner, pilot_phase=pilot.bb.phase)

        cur_t = sim.truth.sim_time_s
        eff_hz = (boost_hz_fn(sim, pilot) if boost_hz_fn is not None else None) or sample_hz
        sample_dt = 1.0 / max(0.5, eff_hz)

        phase_changed = pilot.bb.phase != last_phase
        td_added = len(examiner.metrics.touchdowns) > last_td_count

        if done or phase_changed or td_added or (cur_t - last_sample_t >= sample_dt - 1e-6):
            if not done:
                frames.append(
                    build_telemetry_frame(
                        sim=sim,
                        pilot=pilot,
                        examiner=examiner,
                        world=world,
                        scenario_id=spec_id,
                        atc=atc,
                        server_events=server_events,
                    )
                )
                last_sample_t = cur_t
                last_phase = pilot.bb.phase
                last_td_count = len(examiner.metrics.touchdowns)

        if done:
            break

    report = examiner.finalize()

    # Always append the exact finalized frame carrying the final Checkride Report Card
    final_frame = build_telemetry_frame(
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        scenario_id=spec_id,
        atc=atc,
        server_events=server_events,
        final_checkride_report=report,
    )
    if frames and abs(frames[-1].sim_time_s - final_frame.sim_time_s) < 1e-3:
        frames[-1] = final_frame
    else:
        frames.append(final_frame)

    highlights = _extract_highlights(frames, custom_marks=custom_marks)
    world_dict = build_world_data(
        world=world,
        flight_plan=pilot.flight_plan,
        scenario_id=spec_id,
        procedure=pilot.approach_procedure,
    )

    fp = pilot.flight_plan
    meta = ReplayMetadata(
        id=spec_id,
        title=title,
        subtitle=subtitle,
        description=description,
        category=category,
        departure_icao=fp.departure.icao,
        destination_icao=fp.destination.icao,
        departure_runway=fp.departure_runway_id,
        destination_runway=fp.destination_runway_id,
        duration_s=round(frames[-1].sim_time_s, 2),
        sample_hz=round(sample_hz, 2),
        frame_count=len(frames),
        seed=seed,
        outcome=pilot.bb.outcome,
        checkride_passed=bool(report.passed),
        checkride_score=round(report.score, 1),
        highlights=highlights,
    )
    return FlightReplayArchive(
        format_version="3.0",
        meta=meta,
        world=world_dict,
        frames=frames,
    )


def _export_nominal_kpao_khaf_xc(sample_hz: float) -> FlightReplayArchive:
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=18.0, altimeter_inhg=29.96)
    kpao = world.airports["KPAO"]
    khaf = world.airports["KHAF"]

    traffic = TrafficManager(
        [
            TrafficAircraft.on_pattern(
                "A44101", "N441HF", khaf, "30", stage="CROSSWIND", touch_and_go=True
            )
        ]
    )
    atc = AtcEngine(world=world, traffic=traffic, player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        seed=301,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=khaf,
        destination_runway_id="30",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=4500.0,
        cruise_ias_kt=92.0,
        terrain=world.terrain,
        use_atc=True,
        mission_timeout_s=2600.0,
        max_go_arounds=3,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        destination_airport=khaf,
        destination_runway_id="30",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=4500.0,
        cruise_ias_kt=92.0,
        cruise_heading_true_deg=None,
        require_gate_to_gate=True,
        require_high_da_leaning=True,
    )

    archive = _record_flight(
        spec_id="nominal_kpao_khaf_xc",
        title="Nominal Cross-Country (KPAO → KHAF)",
        subtitle="Cold & Dark Ramp-to-Ramp · Santa Cruz Ridge · Peak-EGT Lean · CTAF + ADS-B Traffic",
        description=(
            "Complete autonomous ramp-to-ramp flight from Palo Alto (KPAO RWY 31) across the "
            "Santa Cruz Mountains at 4,500 ft MSL to non-towered Half Moon Bay (KHAF RWY 30) "
            "with Peak-EGT cruise leaning, Tower/CTAF radio coordination, active ADS-B traffic, "
            "stabilized landing, taxi to parking, and shutdown."
        ),
        category="Nominal",
        seed=301,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=2850.0,
        sample_hz=sample_hz,
    )

    assert pilot.last_status == Status.SUCCESS, f"KPAO->KHAF failed: {pilot.bb.phase}"
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert pilot.bb.cruise_mixture_leaned
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_efato_kpao_save(sample_hz: float) -> FlightReplayArchive:
    base_world = WorldModel.norcal("KPAO")
    _, thr31, _ = base_world.airports["KPAO"].get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(
        thr31.heading_true_deg,
        crosswind_kt=8.0,
        gust_kt=2.0,
        from_right=True,
        headwind_kt=2.0,
        seed=412,
    )
    world = WorldModel.norcal("KPAO", wind=wind, oat_c=15.0, seed=412)
    kpao = world.airports["KPAO"]
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        seed=412,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    injected = False
    custom_marks: list[ReplayHighlight] = []

    def _inject_efato(s: C172PSimulation, _p: GateToGatePilot, evs: list[str]) -> None:
        nonlocal injected
        if (not injected) and (not s.truth.weight_on_wheels) and s.truth.alt_agl_ft >= 350.0:
            injected = True
            s.faults.engine_seized = True
            evs.append("FAULT_INJECTED_ENGINE_SEIZURE_350FT_AGL")
            custom_marks.append(
                ReplayHighlight(
                    sim_time_s=round(s.truth.sim_time_s, 1),
                    label="Engine Seized @ 350 ft AGL",
                    kind="emergency",
                )
            )

    def _boost_hz(s: C172PSimulation, _p: GateToGatePilot) -> float | None:
        # Higher frame rate during takeoff & EFATO forced-landing sequence for crisp 3D motion
        return max(sample_hz, 4.0) if not s.truth.weight_on_wheels else None

    archive = _record_flight(
        spec_id="efato_kpao_save",
        title="EFATO Impossible-Turn Save (KPAO RWY 31)",
        subtitle="Engine Seizure @ 350 ft AGL · 8 kt Crosswind · Zero-Stall Off-Field Forced Landing",
        description=(
            "Total Lycoming O-320 engine seizure injected at 350 ft AGL climbing out of Palo Alto "
            "RWY 31 in an 8 kt gusting crosswind. LeftSeat's 2 Hz glide-footprint solver rejects "
            "the fatal 180° impossible turnback, holds 65 KIAS best glide, attempts the POH restart "
            "checklist, secures Mixture ICO / Fuel OFF / Mags OFF / Flaps 30° / Master OFF, and "
            "touches down safely in the forward sector with zero stall."
        ),
        category="Emergency",
        seed=412,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=450.0,
        sample_hz=sample_hz,
        step_hook=_inject_efato,
        boost_hz_fn=_boost_hz,
        custom_marks=custom_marks,
    )

    assert injected, "EFATO was never triggered"
    assert pilot.last_status == Status.SUCCESS, f"EFATO failed: {pilot.bb.phase}"
    assert pilot.bb.outcome == "EFATO_LANDING_SAFE"
    assert pilot.bb.efato_triggered and pilot.bb.efato_turnback_rejected
    assert archive.meta.checkride_passed, f"EFATO checkride failed: {archive.frames[-1].checkride.violations}"
    return archive


def _export_imc_vacuum_out_ksjc_ils(sample_hz: float) -> FlightReplayArchive:
    world_ref = WorldModel.norcal("KSJC")
    ksjc_ref = world_ref.airports["KSJC"]
    imc_cell = WeatherCell(
        name="SanJoseImcOvercast",
        center_lat_deg=ksjc_ref.ref_lat_deg,
        center_lon_deg=ksjc_ref.ref_lon_deg,
        radius_nm=18.0,
        oat_sl_c=13.0,
        dewpoint_sl_c=12.6,
        cloud_base_msl_ft=ksjc_ref.elevation_ft + 400.0,
        cloud_top_msl_ft=5500.0,
        visibility_sm=1.5,
    )
    world = WorldModel.norcal("KSJC", weather_cells=[imc_cell], oat_c=13.0, seed=441)
    ksjc = world.airports["KSJC"]
    rwy, thr, _ = ksjc.get_runway_by_end("30L")
    e0, n0 = rwy.enu_from_local("30L", -13500.0, 1400.0, ksjc.ref_lat_deg, ksjc.ref_lon_deg)
    lat0, lon0 = ksjc.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(vacuum_pump_failed=True),
        seed=441,
        noise_scale=1.0,
        atc=atc,
    )
    init_hdg = (thr.heading_true_deg - 20.0) % 360.0
    sim.reset_airborne(lat0, lon0, 2100.0, 88.0, init_hdg, throttle=0.62)

    pilot = GateToGatePilot(
        airport=ksjc,
        runway_end_id="30L",
        destination_airport=ksjc,
        destination_runway_id="30L",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        force_ils_approach=True,
    )
    examiner = CheckrideExaminer(
        airport=ksjc,
        target_runway_id="30L",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
    )

    archive = _record_flight(
        spec_id="imc_vacuum_out_ksjc_ils",
        title="IMC Vacuum-Out ILS Autoland (KSJC 30L)",
        subtitle="Failed Dry Vacuum Pump · Tumbling Gyros · 28V Electric Turn Coordinator Partial-Panel",
        description=(
            "Approaching San Jose International (KSJC ILS 30L) in 400 ft IMC overcast with a "
            "failed engine dry vacuum pump causing the Attitude Indicator and Directional Gyro "
            "to tumble. LeftSeat's zero-cheat fault voter isolates the gyro failure, switches to "
            "28V electric Turn Coordinator partial-panel estimation, captures the localizer and "
            "3.0° glideslope, and executes a precision centerline touchdown."
        ),
        category="IMC / Partial-Panel",
        seed=441,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=560.0,
        sample_hz=sample_hz,
    )

    assert pilot.last_status == Status.SUCCESS, f"IMC ILS failed: {pilot.bb.phase}"
    assert pilot.bb.vacuum_fault_detected and pilot.bb.partial_panel_active
    assert pilot.bb.ils_loc_captured and pilot.bb.ils_gs_captured
    assert archive.meta.checkride_passed, f"IMC ILS checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_carb_ice_fouled_mag_runbook(sample_hz: float) -> FlightReplayArchive:
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=10.0, dewpoint_c=8.0, seed=604)
    kpao = world.airports["KPAO"]
    _, thr31, _ = kpao.get_runway_by_end("31")
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        faults=FaultConfig(initial_carb_ice=0.70, initial_fouling_right=0.80),
        seed=604,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        mission_timeout_s=1500.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        cruise_alt_msl_ft=kpao.elevation_ft + 1000.0,
        cruise_ias_kt=90.0,
        cruise_heading_true_deg=(thr31.heading_true_deg + 180.0) % 360.0,
        require_gate_to_gate=True,
    )

    archive = _record_flight(
        spec_id="carb_ice_fouled_mag_runbook",
        title="Carb-Ice & Fouled-Mag Run-Up Runbook (KPAO)",
        subtitle="1700 RPM Diagnostics · Carb-Heat Melt · 2100 RPM Peak-EGT Plug Burnoff · Full Pattern",
        description=(
            "Cold-and-dark departure at Palo Alto (KPAO) with simultaneous carburetor venturi "
            "icing (70%) and lead-fouled right-magneto spark plugs (80%). At the KPAO run-up pad, "
            "LeftSeat detects RPM sag on carb heat, holds heat until melted, detects excessive "
            "right-magneto drop (>125 RPM), performs the POH 2100 RPM leaned peak-EGT burnoff, "
            "passes the magneto re-test, and completes the full traffic pattern to shutdown."
        ),
        category="Ground Runbook",
        seed=604,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=1500.0,
        sample_hz=sample_hz,
    )

    assert pilot.last_status == Status.SUCCESS, f"Runbook failed: {pilot.bb.phase}, events={pilot.bb.events[-10:]}"
    assert pilot.bb.carb_ice_detected, "Expected carb ice detection during run-up"
    assert pilot.bb.burnoff_attempts >= 1, "Expected fouled plug burnoff during run-up"
    assert pilot.bb.runup_passed, "Expected run-up pass after clearing faults"
    assert archive.meta.checkride_passed, f"Runbook checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_dead_stick_ksjc_runway(sample_hz: float) -> FlightReplayArchive:
    world = WorldModel.norcal("KSJC", wind=WindModel.calm(), oat_c=15.0, seed=420)
    ksjc = world.airports["KSJC"]
    rwy, thr, _ = ksjc.get_runway_by_end("30L")
    e0, n0 = rwy.enu_from_local("30L", -6500.0, -350.0, ksjc.ref_lat_deg, ksjc.ref_lon_deg)
    lat0, lon0 = ksjc.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=420, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, 3200.0, 90.0, thr.heading_true_deg, throttle=0.65)

    pilot = GateToGatePilot(
        airport=ksjc,
        runway_end_id="30L",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=ksjc,
        target_runway_id="30L",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
    )

    injected = False
    custom_marks: list[ReplayHighlight] = []

    def _inject_engine_out(s: C172PSimulation, _p: GateToGatePilot, evs: list[str]) -> None:
        nonlocal injected
        if (not injected) and s.truth.sim_time_s >= 3.0:
            injected = True
            s.faults.engine_seized = True
            evs.append("FAULT_INJECTED_ENGINE_SEIZURE_3200FT")
            custom_marks.append(
                ReplayHighlight(
                    sim_time_s=round(s.truth.sim_time_s, 1),
                    label="Engine Seized @ 3,200 ft",
                    kind="emergency",
                )
            )

    def _boost_hz(s: C172PSimulation, _p: GateToGatePilot) -> float | None:
        return max(sample_hz, 3.0) if not s.truth.weight_on_wheels else None

    archive = _record_flight(
        spec_id="dead_stick_ksjc_runway",
        title="Dead-Stick Glide to Runway (KSJC 30L)",
        subtitle="3,200 ft Engine Seizure · 2 Hz Glide Solver · S-Turns & Forward Slip to Paved Runway",
        description=(
            "Complete O-320 engine seizure at 3,200 ft MSL approaching San Jose International "
            "(KSJC RWY 30L). LeftSeat executes the POH restart checklist, computes the 2 Hz "
            "wind-adjusted glide footprint, performs high-key S-turns and a steep forward slip "
            "with Flaps 30° to dissipate excess altitude, and lands dead-stick on centerline."
        ),
        category="Emergency",
        seed=420,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=450.0,
        sample_hz=sample_hz,
        step_hook=_inject_engine_out,
        boost_hz_fn=_boost_hz,
        custom_marks=custom_marks,
    )

    assert injected
    assert pilot.last_status == Status.SUCCESS, f"Dead-stick KSJC failed: {pilot.bb.phase}"
    assert pilot.bb.outcome == "DEAD_STICK_LANDING_SAFE"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_pacific_water_ditching(sample_hz: float) -> FlightReplayArchive:
    base_world = WorldModel.norcal("KHAF")
    _, thr30, _ = base_world.airports["KHAF"].get_runway_by_end("30")
    wind = WindModel.crosswind_for_runway(
        thr30.heading_true_deg,
        crosswind_kt=10.0,
        gust_kt=2.0,
        from_right=True,
        headwind_kt=2.0,
        seed=701,
    )
    world = WorldModel.norcal("KHAF", wind=wind, oat_c=14.0, seed=701)
    khaf = world.airports["KHAF"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(engine_seized=True),
        seed=701,
        noise_scale=1.0,
        atc=atc,
    )
    sim.reset_airborne(37.5134, -122.6512, 1800.0, 85.0, 270.0, throttle=0.0)

    pilot = GateToGatePilot(
        airport=khaf,
        runway_end_id="30",
        destination_airport=khaf,
        destination_runway_id="30",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=khaf,
        target_runway_id="30",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
    )

    def _boost_hz(s: C172PSimulation, _p: GateToGatePilot) -> float | None:
        return max(sample_hz, 3.0) if s.truth.alt_agl_ft < 350.0 else None

    archive = _record_flight(
        spec_id="pacific_water_ditching",
        title="Pacific Ocean Water Ditching (Offshore KHAF)",
        subtitle="Engine Loss Beyond Land Glide · Into-Wind Alignment · POH Ditching Checklist",
        description=(
            "Engine failure offshore west of Half Moon Bay beyond land glide range. LeftSeat's "
            "terrain-aware glide solver confirms water beneath the forward sector, aligns into the "
            "surface wind, transmits Mayday, executes the C172P POH ditching sequence (Flaps 30°, "
            "Mixture ICO, Fuel/Mags OFF, Master OFF), and completes a low-sink tail-low splashdown."
        ),
        category="Emergency",
        seed=701,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=360.0,
        sample_hz=sample_hz,
        boost_hz_fn=_boost_hz,
    )

    assert pilot.last_status == Status.SUCCESS, f"Water ditching failed: {pilot.bb.phase}"
    assert pilot.bb.outcome == "WATER_DITCHING_SAFE"
    assert pilot.bb.water_ditching_active
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_triple_fault_kmry_ils(sample_hz: float) -> FlightReplayArchive:
    world_ref = WorldModel.norcal("KMRY")
    kmry_ref = world_ref.airports["KMRY"]
    _, thr_ref, _ = kmry_ref.get_runway_by_end("10R")
    wind = WindModel.crosswind_for_runway(
        thr_ref.heading_true_deg,
        crosswind_kt=4.0,
        gust_kt=1.0,
        from_right=True,
        headwind_kt=6.0,
        seed=703,
    )
    imc_cell = WeatherCell(
        name="MontereyMarineLayer",
        center_lat_deg=kmry_ref.ref_lat_deg,
        center_lon_deg=kmry_ref.ref_lon_deg,
        radius_nm=20.0,
        wind=wind,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.5,
        cloud_base_msl_ft=kmry_ref.elevation_ft + 350.0,
        cloud_top_msl_ft=4500.0,
        visibility_sm=1.2,
    )
    world = WorldModel.norcal(
        "KMRY",
        wind=wind,
        weather_cells=[imc_cell],
        oat_c=12.0,
        turbulence_intensity=0.10,
        seed=703,
    )
    kmry = world.airports["KMRY"]
    rwy, thr, _ = kmry.get_runway_by_end("10R")
    e0, n0 = rwy.enu_from_local("10R", -13500.0, 600.0, kmry.ref_lat_deg, kmry.ref_lon_deg)
    lat0, lon0 = kmry.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(
            vacuum_pump_failed=True,
            pitot_blocked=True,
            alternator_failed=True,
        ),
        seed=703,
        noise_scale=1.0,
        atc=atc,
    )
    sim.reset_airborne(lat0, lon0, 2500.0, 88.0, thr.heading_true_deg, throttle=0.65)

    pilot = GateToGatePilot(
        airport=kmry,
        runway_end_id="10R",
        destination_airport=kmry,
        destination_runway_id="10R",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        force_ils_approach=True,
    )
    examiner = CheckrideExaminer(
        airport=kmry,
        target_runway_id="10R",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
    )

    archive = _record_flight(
        spec_id="triple_fault_kmry_ils",
        title="Triple-Fault IMC ILS Autoland (KMRY 10R)",
        subtitle="Vacuum + Pitot + Alternator Failures · Partial-Panel + Synth IAS + Load Shedding",
        description=(
            "Precision ILS RWY 10R approach into Monterey (KMRY) in 350 ft IMC marine layer "
            "with simultaneous dry vacuum pump failure, blocked pitot tube, and failed alternator. "
            "LeftSeat isolates all three faults across the zero-cheat sensor bus, sheds "
            "non-essential electrical loads, and flies partial-panel synthetic-IAS ILS to touchdown."
        ),
        category="IMC / Compound",
        seed=703,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=600.0,
        sample_hz=sample_hz,
    )

    assert pilot.last_status == Status.SUCCESS, f"KMRY triple fault failed: {pilot.bb.phase}"
    assert pilot.bb.vacuum_fault_detected and pilot.bb.pitot_fault_detected
    assert pilot.bb.electrical_load_shed_active
    assert pilot.bb.ils_loc_captured and pilot.bb.ils_gs_captured
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_double_diversion_fog_klvk(sample_hz: float) -> FlightReplayArchive:
    world_ref = WorldModel.norcal("KPAO")
    khaf_r = world_ref.airports["KHAF"]
    ksjc_r = world_ref.airports["KSJC"]
    fog_khaf = WeatherCell(
        name="CoastalMarineFogKHAF",
        center_lat_deg=khaf_r.ref_lat_deg,
        center_lon_deg=khaf_r.ref_lon_deg,
        radius_nm=10.0,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.8,
        cloud_base_msl_ft=khaf_r.elevation_ft + 200.0,
        cloud_top_msl_ft=2500.0,
        visibility_sm=0.5,
    )
    fog_ksjc = WeatherCell(
        name="DenseFogKSJC",
        center_lat_deg=ksjc_r.ref_lat_deg,
        center_lon_deg=ksjc_r.ref_lon_deg,
        radius_nm=12.0,
        oat_sl_c=11.0,
        dewpoint_sl_c=10.9,
        cloud_base_msl_ft=ksjc_r.elevation_ft + 100.0,
        cloud_top_msl_ft=2200.0,
        visibility_sm=0.25,
    )
    world = WorldModel.norcal("KPAO", weather_cells=[fog_khaf, fog_ksjc], oat_c=15.0, seed=719)
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=719, noise_scale=1.0, atc=atc)
    sim.reset_airborne(37.45, -122.28, 3500.0, 92.0, 290.0, throttle=0.68)

    pilot = GateToGatePilot(
        airport=world.airports["KPAO"],
        runway_end_id="31",
        destination_airport=world.airports["KHAF"],
        destination_runway_id="30",
        cruise_alt_msl_ft=3500.0,
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=world.airports["KPAO"],
        target_runway_id="31",
        destination_airport=world.airports["KHAF"],
        destination_runway_id="30",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
    )

    archive = _record_flight(
        spec_id="double_diversion_fog_klvk",
        title="Double Diversion Fog Gauntlet (KHAF → KSJC → KLVK)",
        subtitle="VFR-into-IMC Escape · Primary Alternate Below Cat I Minimums · KLVK ILS 25R",
        description=(
            "Cross-country toward Half Moon Bay encounters 200 ft / 0.5 SM coastal fog, forcing "
            "an initial VFR-into-IMC diversion to San Jose (KSJC). When San Jose FIS-B METAR "
            "drops below Cat I ILS minimums (100 ft / 0.25 SM), LeftSeat executes a secondary "
            "diversion across the East Bay hills to Livermore (KLVK ILS RWY 25R)."
        ),
        category="IMC / Diversion",
        seed=719,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=2300.0,
        sample_hz=sample_hz,
    )

    assert pilot.last_status == Status.SUCCESS, f"Double diversion failed: {pilot.bb.phase}"
    assert pilot.bb.outcome == "DIVERSION_LANDING_SAFE"
    assert pilot.bb.diversion_airport_icao == "KLVK"
    assert any(e.startswith("DIVERSION_ALTERNATE_BELOW_ILS_MINIMUMS_") for e in pilot.bb.events)
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_static_port_blocked_recovery(sample_hz: float) -> FlightReplayArchive:
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=704)
    kpao = world.airports["KPAO"]
    rwy, thr, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", -2000.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(static_port_blocked=True),
        seed=704,
        noise_scale=1.0,
    )
    sim.reset_airborne(lat0, lon0, 1400.0, 86.0, (thr.heading_true_deg + 180.0) % 360.0, throttle=0.65)

    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=False,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        terrain=world.terrain,
    )

    def _thaw_static_port(s: C172PSimulation, p: GateToGatePilot, evs: list[str]) -> None:
        if (
            p.bb.static_port_fault_detected
            and s.faults.static_port_blocked
            and s.truth.sim_time_s > 60.0
            and p.bb.phase == "ApproachAndLanding"
        ):
            s.faults.static_port_blocked = False
            evs.append("STATIC_PORT_ICE_CLEARED")

    archive = _record_flight(
        spec_id="static_port_blocked_recovery",
        title="Blocked Static Port & Recovery (KPAO)",
        subtitle="Frozen Static Line · WAAS GPS Alt/VSI & Synth IAS Voter · Thaw & Clean Landing",
        description=(
            "Pattern descent and approach at Palo Alto (KPAO RWY 31) with a frozen static port "
            "causing trapped barometric altitude and false pitot airspeed. LeftSeat's Static Port "
            "Voter isolates the divergence against 10 Hz WAAS GPS altitude, switches to GPS alt/VSI "
            "plus synthetic IAS, cleanly handles port clearing, and lands on centerline."
        ),
        category="Sensor Fault",
        seed=704,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=None,
        max_sim_seconds=650.0,
        sample_hz=sample_hz,
        step_hook=_thaw_static_port,
    )

    assert pilot.last_status == Status.SUCCESS, f"Static port recovery failed: {pilot.bb.phase}"
    assert pilot.bb.static_port_fault_detected
    assert "STATIC_PORT_BLOCKED_RECOVERED" in pilot.bb.events
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_inoperable_flaps_kpao(sample_hz: float) -> FlightReplayArchive:
    base_world = WorldModel.norcal("KPAO")
    _, thr31, _ = base_world.airports["KPAO"].get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(
        thr31.heading_true_deg,
        crosswind_kt=8.0,
        gust_kt=2.0,
        from_right=True,
        headwind_kt=2.0,
        seed=705,
    )
    world = WorldModel.norcal("KPAO", wind=wind, oat_c=15.0, seed=705)
    kpao = world.airports["KPAO"]
    rwy, thr, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", 250.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(flaps_inoperable=True),
        seed=705,
        noise_scale=1.0,
        atc=atc,
    )
    sim.reset_airborne(lat0, lon0, kpao.elevation_ft + 1000.0, 86.0, (thr.heading_true_deg + 180.0) % 360.0, throttle=0.68)

    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
    )

    archive = _record_flight(
        spec_id="inoperable_flaps_kpao",
        title="No-Flap Crosswind Landing (KPAO RWY 31)",
        subtitle="Tripped Flap Motor Breaker · 8 kt Gusting Crosswind · +7 kt Final & Flatter Flare",
        description=(
            "Flap actuator failure leaves wing flaps jammed retracted at 0° on downwind at Palo Alto "
            "(KPAO RWY 31) in an 8 kt gusting crosswind. LeftSeat detects the command/position "
            "mismatch, adds +7 KIAS to final approach speed, executes a flatter no-flap flare with "
            "firmer rollout braking, and taxis cleanly to ramp shutdown."
        ),
        category="Mechanical Fault",
        seed=705,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=500.0,
        sample_hz=sample_hz,
    )

    assert pilot.last_status == Status.SUCCESS, f"No-flap landing failed: {pilot.bb.phase}"
    assert pilot.bb.flaps_inoperable_detected
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_microburst_windshear_escape(sample_hz: float) -> FlightReplayArchive:
    base_world = WorldModel.norcal("KPAO")
    kpao_ref = base_world.airports["KPAO"]
    rwy_ref, thr_ref, _ = kpao_ref.get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(
        thr_ref.heading_true_deg,
        crosswind_kt=6.0,
        gust_kt=2.0,
        from_right=True,
        headwind_kt=2.0,
        seed=708,
    )
    e_mb, n_mb = rwy_ref.enu_from_local("31", -820.0, 0.0, kpao_ref.ref_lat_deg, kpao_ref.ref_lon_deg)
    lat_mb, lon_mb = kpao_ref.enu_to_latlon(e_mb, n_mb)
    mb_cell = WeatherCell(
        name="FinalMicroburstKPAO",
        center_lat_deg=lat_mb,
        center_lon_deg=lon_mb,
        radius_nm=0.60,
        wind=WindModel(
            wind_from_true_deg=(thr_ref.heading_true_deg + 180.0) % 360.0,
            speed_kt=16.0,
            gust_kt=6.0,
            seed=708,
        ),
        oat_sl_c=18.0,
        dewpoint_sl_c=16.5,
        cloud_base_msl_ft=kpao_ref.elevation_ft + 1200.0,
        cloud_top_msl_ft=kpao_ref.elevation_ft + 5000.0,
        visibility_sm=3.0,
        turbulence_intensity=0.70,
        precipitation=True,
        downdraft_fpm=1150.0,
    )
    world = WorldModel.norcal("KPAO", wind=wind, weather_cells=[mb_cell], oat_c=18.0, seed=708)
    kpao = world.airports["KPAO"]
    rwy, thr, _ = kpao.get_runway_by_end("31")
    e_dw, n_dw = rwy.enu_from_local("31", 250.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat_dw, lon_dw = kpao.enu_to_latlon(e_dw, n_dw)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=708, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat_dw, lon_dw, kpao.elevation_ft + 1000.0, 86.0, (thr.heading_true_deg + 180.0) % 360.0, throttle=0.68)

    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
    )

    escape_t: float | None = None

    def _dissipate_microburst(s: C172PSimulation, p: GateToGatePilot, evs: list[str]) -> None:
        nonlocal escape_t
        if p.bb.wind_shear_escape_triggered and escape_t is None:
            escape_t = s.truth.sim_time_s
        if escape_t is not None and (s.truth.sim_time_s - escape_t) > 20.0 and world.weather_cells:
            world.weather_cells.clear()
            evs.append("MICROBURST_DISSIPATED")

    def _boost_hz(_s: C172PSimulation, p: GateToGatePilot) -> float | None:
        return max(sample_hz, 3.0) if p.bb.phase == "GoAround" else None

    archive = _record_flight(
        spec_id="microburst_windshear_escape",
        title="Microburst Wind-Shear Escape (KPAO 31)",
        subtitle="1,150 fpm Downdraft + 16 kt Tailwind Shear · Full-Power Escape & Re-Sequenced Landing",
        description=(
            "Severe 1,150 fpm microburst downdraft and tailwind shear on short final to Palo Alto "
            "(KPAO RWY 31). LeftSeat detects severe sink/airspeed loss, triggers WIND_SHEAR_ESCAPE "
            "go-around with staged flap retraction, re-sequences around the pattern after cell "
            "dissipation, and completes a precision landing and shutdown."
        ),
        category="Wind Shear",
        seed=708,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=800.0,
        sample_hz=sample_hz,
        step_hook=_dissipate_microburst,
        boost_hz_fn=_boost_hz,
    )

    assert pilot.last_status == Status.SUCCESS, f"Microburst escape failed: {pilot.bb.phase}"
    assert pilot.bb.wind_shear_escape_triggered
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_gust_go_around_wind_diversion(sample_hz: float) -> FlightReplayArchive:
    wind = WindModel(wind_from_true_deg=82.0, speed_kt=24.0, gust_kt=2.0, seed=710)
    world = WorldModel.norcal("KPAO", wind=wind, oat_c=16.0, seed=710)
    kpao = world.airports["KPAO"]
    rwy, thr, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", 250.0, -1150.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=710, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, kpao.elevation_ft + 1000.0, 86.0, (thr.heading_true_deg + 180.0) % 360.0, throttle=0.68)

    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
    )

    archive = _record_flight(
        spec_id="gust_go_around_wind_diversion",
        title="24 kt Crosswind Go-Around & Wind Diversion (KPAO → KLVK)",
        subtitle="18+ kt Crosswind Limit Exceeded · Balked Landing · Wind-Aligned KLVK RWY 07L",
        description=(
            "A 24 kt gale from 082° places an 18+ kt crosswind component across Palo Alto RWY 31, "
            "exceeding C172P limits at the 200 ft stabilized gate. LeftSeat aborts the approach, "
            "runs `select_wind_diversion_alternate` to pick wind-aligned Livermore RWY 07L (088°), "
            "and executes a precision headwind landing."
        ),
        category="Wind Shear",
        seed=710,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=1800.0,
        sample_hz=sample_hz,
    )

    assert pilot.last_status == Status.SUCCESS, f"Wind diversion failed: {pilot.bb.phase}"
    assert pilot.bb.outcome == "DIVERSION_LANDING_SAFE"
    assert pilot.bb.diversion_airport_icao == "KLVK"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_deep_stall_and_inverted_recovery(sample_hz: float) -> FlightReplayArchive:
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0, seed=707)
    kpao = world.airports["KPAO"]
    khaf = world.airports["KHAF"]
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=707, noise_scale=1.0, atc=atc)
    sim.reset_airborne(37.46, -122.15, 3800.0, 44.0, 250.0, pitch_deg=23.0, roll_deg=25.0, throttle=0.0)

    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=khaf,
        destination_runway_id="30",
        cruise_alt_msl_ft=3800.0,
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        destination_airport=khaf,
        destination_runway_id="30",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
        ignore_initial_stall_s=5.0,
    )

    inv_stage = "WAIT"  # WAIT -> ROLLING -> DONE
    max_roll_deg = 0.0

    def _manual_inverted_upset(
        s: C172PSimulation, p: GateToGatePilot, ex: CheckrideExaminer, evs: list[str]
    ) -> bool:
        nonlocal inv_stage, max_roll_deg
        if inv_stage == "WAIT" and s.truth.sim_time_s >= 35.0 and not p.unusual_attitude_recovery_active:
            inv_stage = "ROLLING"
            evs.append("MANUAL_INVERTED_UPSET_INJECTED")
        if inv_stage == "ROLLING":
            upset_act = copy.copy(s.actuators)
            upset_act.aileron = 0.95
            upset_act.elevator = -0.05
            upset_act.rudder = 0.05
            upset_act.throttle = 0.25
            p.step_manual_shadow(s.sensors, upset_act, s.pilot_dt)
            s.step_pilot_cycle(upset_act, examiner=ex, pilot_phase="ManualTakeover")
            max_roll_deg = max(max_roll_deg, abs(s.truth.roll_deg))
            if abs(s.truth.roll_deg) >= 160.0:
                p.engage_from_manual(s.sensors, upset_act)
                inv_stage = "DONE"
                evs.append("ENGAGE_LEFTSEAT_UA_RECOVERY")
            return True
        return False

    def _boost_hz(s: C172PSimulation, p: GateToGatePilot) -> float | None:
        if inv_stage == "ROLLING" or p.unusual_attitude_recovery_active or s.truth.sim_time_s < 25.0:
            return max(sample_hz, 4.0)
        return None

    archive = _record_flight(
        spec_id="deep_stall_and_inverted_recovery",
        title="Deep Stall & 160° Inverted Upset Recovery (KPAO → KHAF)",
        subtitle="44 kt Banked Stall + 160° Inverted Roll Upset · Zero-G-Violation POH Recovery",
        description=(
            "Initialized in a deep 44 KIAS nose-high banked stall over SF Bay, LeftSeat unloads "
            "the wing, levels roll, and restores airspeed. Once stabilized, a manual 160° inverted "
            "roll upset is induced and handed back to LeftSeat, which rolls upright, pulls out "
            "within the C172P +3.8G envelope, and continues across the ridge to land at Half Moon Bay."
        ),
        category="Upset Recovery",
        seed=707,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=1650.0,
        sample_hz=sample_hz,
        control_override_fn=_manual_inverted_upset,
        boost_hz_fn=_boost_hz,
    )

    assert max_roll_deg >= 155.0
    assert pilot.last_status == Status.SUCCESS, f"Stall/inverted recovery failed: {pilot.bb.phase}"
    assert "AUTO_STALL_UPSET_RECOVERY_ENGAGED" in pilot.bb.events
    assert "ENGAGE_LEFTSEAT_UA_RECOVERY" in pilot.bb.events
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_extreme_crosswind_15kt_kpao(sample_hz: float) -> FlightReplayArchive:
    base_world = WorldModel.norcal("KPAO")
    _, thr31, _ = base_world.airports["KPAO"].get_runway_by_end("31")
    wind = WindModel.crosswind_for_runway(
        thr31.heading_true_deg,
        crosswind_kt=15.0,
        gust_kt=0.0,
        from_right=True,
        headwind_kt=5.0,
        seed=714,
    )
    world = WorldModel.norcal("KPAO", wind=wind, oat_c=17.0, turbulence_intensity=0.15, seed=714)
    kpao = world.airports["KPAO"]
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        seed=714,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        require_gate_to_gate=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
    )

    archive = _record_flight(
        spec_id="extreme_crosswind_15kt_kpao",
        title="POH Limit 15 kt Crosswind Gate-to-Gate (KPAO)",
        subtitle="Cold & Dark Ramp-to-Ramp · 15 kt POH Max Demonstrated Crosswind + Turbulence",
        description=(
            "Full cold-and-dark gate-to-gate flight at Palo Alto (KPAO RWY 31) at the Cessna 172P "
            "15 kt POH maximum demonstrated crosswind limit with Dryden turbulence: POH crosswind "
            "taxi aileron correction, crabbed pattern & final, wing-low rudder de-crab flare, "
            "and ramp shutdown."
        ),
        category="Crosswind",
        seed=714,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=1200.0,
        sample_hz=sample_hz,
    )

    assert pilot.last_status == Status.SUCCESS, f"15kt crosswind failed: {pilot.bb.phase}"
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_oil_loss_to_dead_stick_save(sample_hz: float) -> FlightReplayArchive:
    world = WorldModel.norcal("KSJC", wind=WindModel.calm(), oat_c=15.0, seed=718)
    ksjc = world.airports["KSJC"]
    rwy, thr, _ = ksjc.get_runway_by_end("30L")
    e0, n0 = rwy.enu_from_local("30L", -8000.0, -400.0, ksjc.ref_lat_deg, ksjc.ref_lon_deg)
    lat0, lon0 = ksjc.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=718, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, 3400.0, 90.0, thr.heading_true_deg, throttle=0.65)

    pilot = GateToGatePilot(
        airport=ksjc,
        runway_end_id="30L",
        destination_airport=world.airports["KHAF"],
        destination_runway_id="30",
        cruise_alt_msl_ft=3400.0,
        terrain=world.terrain,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
    )
    examiner = CheckrideExaminer(
        airport=ksjc,
        target_runway_id="30L",
        destination_airport=world.airports["KHAF"],
        destination_runway_id="30",
        require_gate_to_gate=False,
        emergency_mode=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
    )

    oil_inj = False
    seiz_inj = False
    custom_marks: list[ReplayHighlight] = []

    def _cascade_oil_to_seizure(s: C172PSimulation, p: GateToGatePilot, evs: list[str]) -> None:
        nonlocal oil_inj, seiz_inj
        if (not oil_inj) and s.truth.sim_time_s >= 3.0:
            oil_inj = True
            s.faults.oil_pump_failed = True
            evs.append("FAULT_INJECTED_OIL_PUMP_FAILED")
        if p.bb.low_oil_pressure_inflight_detected and (not seiz_inj) and s.truth.sim_time_s >= 22.0:
            seiz_inj = True
            s.faults.engine_seized = True
            evs.append("FAULT_INJECTED_ENGINE_SEIZURE_OIL_STARVATION")
            custom_marks.append(
                ReplayHighlight(
                    sim_time_s=round(s.truth.sim_time_s, 1),
                    label="Engine Seized (Oil Starvation)",
                    kind="emergency",
                )
            )

    def _boost_hz(s: C172PSimulation, _p: GateToGatePilot) -> float | None:
        return max(sample_hz, 3.0) if not s.truth.weight_on_wheels else None

    archive = _record_flight(
        spec_id="oil_loss_to_dead_stick_save",
        title="Oil Pressure Loss → Dead-Stick Save (KSJC 30L)",
        subtitle="In-Flight Oil Pump Failure · Precautionary Diversion · Seizure Cascade to Paved Runway",
        description=(
            "Oil pump failure drops oil pressure below 25 psi in flight, prompting LeftSeat to "
            "initiate a precautionary diversion toward San Jose (KSJC RWY 30L). When oil starvation "
            "seizes the engine 19 seconds later, EngineOutEmergencyNode cleanly preempts the "
            "diversion and lands dead-stick on KSJC RWY 30L."
        ),
        category="Emergency",
        seed=718,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=600.0,
        sample_hz=sample_hz,
        step_hook=_cascade_oil_to_seizure,
        boost_hz_fn=_boost_hz,
        custom_marks=custom_marks,
    )

    assert oil_inj and seiz_inj
    assert pilot.last_status == Status.SUCCESS, f"Oil loss cascade failed: {pilot.bb.phase}"
    assert pilot.bb.low_oil_pressure_inflight_detected
    assert pilot.bb.outcome == "DEAD_STICK_LANDING_SAFE"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_sierra_crossing_kpvf_to_ktvl(sample_hz: float) -> FlightReplayArchive:
    world = WorldModel.norcal("KPVF", wind=WindModel.calm(), oat_c=10.0, seed=813)
    kpvf = world.airports["KPVF"]
    ktvl = world.airports["KTVL"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        seed=813,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=kpvf,
        runway_end_id="23",
        destination_airport=ktvl,
        destination_runway_id="18",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=10500.0,
        cruise_ias_kt=88.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        use_atc=True,
        mission_timeout_s=3600.0,
    )
    examiner = CheckrideExaminer(
        airport=kpvf,
        target_runway_id="23",
        parking_node_id="PARK_1",
        destination_airport=ktvl,
        destination_runway_id="18",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=pilot.flight_plan.cruise_alt_msl_ft,
        cruise_ias_kt=88.0,
        require_gate_to_gate=True,
        require_high_da_leaning=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
    )

    archive = _record_flight(
        spec_id="sierra_crossing_kpvf_to_ktvl",
        title="Sierra Crest Cross-Country (KPVF → KTVL)",
        subtitle="Real SRTM Sierra DEM · Vx Obstacle Departure · 10,500 ft Peak-EGT · Alpine Lake Tahoe",
        description=(
            "Complete ramp-to-ramp Sierra Nevada crossing departing Placerville foothill mesa "
            "(KPVF 2,585 ft) with Vx=60 KIAS departure-tree obstacle clearance, climbing to "
            "10,500 ft MSL across the real SRTM Desolation Crest with Peak-EGT mixture leaning, "
            "TAWS terrain-cleared descent into Lake Tahoe (KTVL 6,268 ft RWY 18), taxi to parking, "
            "and shutdown with zero CFIT or obstacle violations."
        ),
        category="Sierra / Theater",
        seed=813,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=3500.0,
        sample_hz=sample_hz,
    )

    assert pilot.last_status == Status.SUCCESS, f"KPVF->KTVL failed: {pilot.bb.phase}"
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_tahoe_alpine_water_ditching(sample_hz: float) -> FlightReplayArchive:
    wind = WindModel(wind_from_true_deg=240.0, speed_kt=9.0, gust_kt=2.0, seed=814)
    world = WorldModel.norcal("KTVL", wind=wind, oat_c=12.0, seed=814)
    ktvl = world.airports["KTVL"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(engine_seized=True),
        seed=814,
        noise_scale=1.0,
        atc=atc,
    )
    sim.reset_airborne(
        lat_deg=39.09,
        lon_deg=-120.04,
        alt_msl_ft=7600.0,
        ias_kt=80.0,
        heading_true_deg=10.0,
        throttle=0.0,
    )
    pilot = GateToGatePilot(
        airport=ktvl,
        runway_end_id="36",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        enable_emergencies=True,
    )
    examiner = CheckrideExaminer(
        airport=ktvl,
        target_runway_id="36",
        require_gate_to_gate=False,
        require_high_da_leaning=False,
        emergency_mode=True,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
    )

    custom_marks = [
        ReplayHighlight(
            sim_time_s=0.0,
            label="Engine Seized Over Lake Tahoe (7,600 ft)",
            kind="emergency",
        )
    ]

    def _boost_hz(s: C172PSimulation, _p: GateToGatePilot) -> float | None:
        return max(sample_hz, 3.0) if s.truth.alt_agl_ft < 300.0 else None

    archive = _record_flight(
        spec_id="tahoe_alpine_water_ditching",
        title="Lake Tahoe (6,225 ft) Alpine Water Ditching",
        subtitle="Real DEM Alpine Water Mask · 36-Azimuth Ridge-Occluded Glide Ring · Into-Wind Ditch",
        description=(
            "Engine seizure offshore over Lake Tahoe at 7,600 ft MSL beyond shore glide range. "
            "LeftSeat's 36-azimuth ray-marched glide-footprint solver deforms realistically against "
            "the Carson Range and Sierra slopes, recognizes Lake Tahoe's 6,225 ft MSL alpine water "
            "mask, turns into wind, executes the POH securing checklist, and ditches safely."
        ),
        category="Emergency",
        seed=814,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=360.0,
        sample_hz=sample_hz,
        boost_hz_fn=_boost_hz,
        custom_marks=custom_marks,
    )

    assert pilot.last_status == Status.SUCCESS, f"Tahoe ditch failed: {pilot.bb.phase}"
    assert pilot.bb.outcome == "WATER_DITCHING_SAFE"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _dest_pt(lat_deg: float, lon_deg: float, bearing_true_deg: float, dist_m: float) -> tuple[float, float]:
    ue, un = heading_to_unit_en(bearing_true_deg)
    return enu_to_latlon(ue * dist_m, un * dist_m, lat_deg, lon_deg)


def _export_echo_summit_pass_right_teardrop(sample_hz: float) -> FlightReplayArchive:
    """3D A* Sierra Pass (KPVF -> Echo Summit -> KTVL) + Right-Traffic Overhead Teardrop onto RWY 36."""
    world = WorldModel.norcal("KPVF", wind=WindModel.calm(), oat_c=10.0, seed=901)
    kpvf = world.airports["KPVF"]
    ktvl = world.airports["KTVL"]
    lat0, lon0 = _dest_pt(kpvf.ref_lat_deg, kpvf.ref_lon_deg, 82.0, 22000.0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=901, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, 8200.0, 86.0, 80.0, throttle=0.82)

    pilot = GateToGatePilot(
        airport=kpvf,
        runway_end_id="23",
        destination_airport=ktvl,
        destination_runway_id="36",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=9000.0,
        cruise_ias_kt=88.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        use_atc=True,
        start_airborne=True,
        pattern_entry_mode="OVERHEAD_TEARDROP",
        mission_timeout_s=2400.0,
    )
    examiner = CheckrideExaminer(
        airport=kpvf,
        target_runway_id="23",
        destination_airport=ktvl,
        destination_runway_id="36",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=pilot.flight_plan.cruise_alt_msl_ft,
        cruise_ias_kt=88.0,
        require_gate_to_gate=False,
        require_high_da_leaning=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    def _boost_hz(s: C172PSimulation, p: GateToGatePilot) -> float | None:
        return max(sample_hz, 2.5) if p.bb.phase in ("ApproachAndLanding", "RolloutAndExit") else None

    archive = _record_flight(
        spec_id="echo_summit_pass_right_teardrop",
        title="Echo Summit 3D A* Pass & Right-Traffic Teardrop (KTVL 36)",
        subtitle="3D Terrain-Pass A* (Echo Summit 7,366 ft) · +500 ft Midfield Teardrop · Right Traffic RWY 36",
        description=(
            "Vectorized 3D terrain-pass A* discovers the low-energy Echo Summit Sierra saddle purely from "
            "real SRTM DEM data, then executes a +500 ft midfield overhead teardrop into KTVL's FAA Right "
            "Traffic pattern onto Runway 36 keeping clear of Mt. Tallac."
        ),
        category="IFR & Airspace",
        seed=901,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=2200.0,
        sample_hz=sample_hz,
        boost_hz_fn=_boost_hz,
        custom_marks=[ReplayHighlight(sim_time_s=0.0, label="3D A* Echo Summit Sierra Pass", kind="milestone")],
    )
    assert pilot.last_status == Status.SUCCESS, f"Echo Summit failed: {pilot.bb.phase}"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_ktvl_rnav_lpv_to_lnav_downgrade(sample_hz: float) -> FlightReplayArchive:
    """Lake Tahoe Mountain IMC RNAV (GPS) RWY 18 LPV with Live Mid-Approach WAAS Downgrade to LNAV."""
    world_ref = WorldModel.norcal("KTVL")
    ktvl_ref = world_ref.airports["KTVL"]
    proc = world_ref.procedures.get("KTVL_RNAV_18")
    assert proc is not None

    imc_cell = WeatherCell(
        name="TahoeBasinStratus",
        center_lat_deg=ktvl_ref.ref_lat_deg,
        center_lon_deg=ktvl_ref.ref_lon_deg,
        radius_nm=20.0,
        oat_sl_c=12.0,
        dewpoint_sl_c=11.0,
        cloud_base_msl_ft=ktvl_ref.elevation_ft + 850.0,
        cloud_top_msl_ft=11500.0,
        visibility_sm=2.0,
    )
    world = WorldModel.norcal("KTVL", wind=WindModel.calm(), weather_cells=[imc_cell], oat_c=8.0, seed=904)
    ktvl = world.airports["KTVL"]
    iaf = proc.iaf_fixes[0]
    faf = proc.fix_by_role("FAF")
    map_fix = proc.fix_by_role("MAP")
    assert faf is not None and map_fix is not None
    lat0, lon0 = _dest_pt(iaf.lat_deg, iaf.lon_deg, (proc.final_course_true_deg + 180.0) % 360.0, 2200.0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=904, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, iaf.min_alt_msl_ft, 88.0, proc.final_course_true_deg, throttle=0.72)

    pilot = GateToGatePilot(
        airport=ktvl,
        runway_end_id="18",
        destination_airport=ktvl,
        destination_runway_id="18",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        approach_procedure_id="KTVL_RNAV_18",
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=1100.0,
    )
    examiner = CheckrideExaminer(
        airport=ktvl,
        target_runway_id="18",
        require_gate_to_gate=False,
        require_high_da_leaning=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    waas_injected = {"done": False}

    def _hook(s: C172PSimulation, p: GateToGatePilot, evs: list[str]) -> None:
        if (not waas_injected["done"]) and p.bb.active_waypoint in (faf.name, map_fix.name):
            waas_injected["done"] = True
            s.faults = FaultConfig(waas_lpv_degraded=True)
            evs.append("CHAOS_WAAS_LPV_DEGRADED")

    archive = _record_flight(
        spec_id="ktvl_rnav_lpv_to_lnav_downgrade",
        title="Lake Tahoe RNAV (GPS) RWY 18 — Live LPV → LNAV Downgrade",
        subtitle="6,268 ft Mountain IMC · WAAS Vertical Integrity Loss · Stepdown MDA & Visual Handoff",
        description=(
            "Full 120 Hz mountain IMC RNAV (GPS) RWY 18 approach over Lake Tahoe. Mid-approach WAAS vertical "
            "degradation forces an automatic LPV-to-LNAV downgrade, honoring published stepdown MDA until "
            "zero-cheat visual runway acquisition."
        ),
        category="IFR & Airspace",
        seed=904,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=1000.0,
        sample_hz=sample_hz,
        step_hook=_hook,
    )
    assert pilot.last_status == Status.SUCCESS, f"KTVL RNAV failed: {pilot.bb.phase}"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_kccr_gps_denied_vor_dme_19r(sample_hz: float) -> FlightReplayArchive:
    """GPS-Denied Raw VOR/DME RWY 19R IMC Approach at Concord (KCCR) via CCR (117.00)."""
    world_ref = WorldModel.norcal("KCCR")
    kccr_ref = world_ref.airports["KCCR"]
    proc = world_ref.procedures.get("KCCR_VOR_DME_19R")
    assert proc is not None

    imc_cell = WeatherCell(
        name="DiabloValleyMarine",
        center_lat_deg=kccr_ref.ref_lat_deg,
        center_lon_deg=kccr_ref.ref_lon_deg,
        radius_nm=18.0,
        oat_sl_c=14.0,
        dewpoint_sl_c=13.2,
        cloud_base_msl_ft=kccr_ref.elevation_ft + 850.0,
        cloud_top_msl_ft=4800.0,
        visibility_sm=2.0,
    )
    world = WorldModel.norcal("KCCR", wind=WindModel.calm(), weather_cells=[imc_cell], oat_c=14.0, seed=905)
    kccr = world.airports["KCCR"]
    iaf = proc.iaf_fixes[0]
    lat0, lon0 = _dest_pt(iaf.lat_deg, iaf.lon_deg, (proc.final_course_true_deg + 180.0) % 360.0, 2000.0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        faults=FaultConfig(gps_failed=True),
        seed=905,
        noise_scale=1.0,
        atc=atc,
    )
    sim.reset_airborne(lat0, lon0, iaf.min_alt_msl_ft, 88.0, proc.final_course_true_deg, throttle=0.65)

    pilot = GateToGatePilot(
        airport=kccr,
        runway_end_id="19R",
        destination_airport=kccr,
        destination_runway_id="19R",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        approach_procedure_id="KCCR_VOR_DME_19R",
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=1000.0,
    )
    examiner = CheckrideExaminer(
        airport=kccr,
        target_runway_id="19R",
        require_gate_to_gate=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    archive = _record_flight(
        spec_id="kccr_gps_denied_vor_dme_19r",
        title="GPS-Denied Raw VOR/DME RWY 19R IMC (KCCR)",
        subtitle="Total GPS Outage · Raw CCR (117.00 MHz) Radial + Cone of Confusion · DME Stepdowns",
        description=(
            "Total WAAS GPS failure in Diablo Valley IMC. LeftSeat's zero-cheat estimator fuses raw VHF "
            "CCR (117.00) VOR radial + DME slant range, tracks outbound radial through cone of confusion "
            "with DME stepdowns, breaks out at MDA, and lands on KCCR RWY 19R."
        ),
        category="IFR & Airspace",
        seed=905,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=950.0,
        sample_hz=sample_hz,
        custom_marks=[ReplayHighlight(sim_time_s=0.0, label="GPS Failed — Raw VOR/DME Mode", kind="emergency")],
    )
    assert pilot.last_status == Status.SUCCESS, f"KCCR VOR/DME failed: {pilot.bb.phase}"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_khaf_rnav_missed_approach_hold(sample_hz: float) -> FlightReplayArchive:
    """Below-Minimums Coastal Fog KHAF RNAV (GPS) RWY 30 -> Missed Approach -> Published Wind-Corrected Hold."""
    world_ref = WorldModel.norcal("KHAF")
    khaf_ref = world_ref.airports["KHAF"]
    proc = world_ref.procedures.get("KHAF_RNAV_30")
    assert proc is not None

    fog_cell = WeatherCell(
        name="HalfMoonBayZeroZeroFog",
        center_lat_deg=khaf_ref.ref_lat_deg,
        center_lon_deg=khaf_ref.ref_lon_deg,
        radius_nm=22.0,
        oat_sl_c=11.0,
        dewpoint_sl_c=11.0,
        cloud_base_msl_ft=khaf_ref.elevation_ft + 100.0,
        cloud_top_msl_ft=2400.0,
        visibility_sm=0.25,
    )
    wind = WindModel(wind_from_true_deg=240.0, speed_kt=12.0, gust_kt=2.0, seed=906)
    world = WorldModel.norcal("KHAF", wind=wind, weather_cells=[fog_cell], oat_c=11.0, seed=906)
    khaf = world.airports["KHAF"]

    if_fix = proc.fix_by_role("IF")
    faf = proc.fix_by_role("FAF")
    assert if_fix is not None and faf is not None
    lat0, lon0 = _dest_pt(faf.lat_deg, faf.lon_deg, (proc.final_course_true_deg + 180.0) % 360.0, 4500.0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=906, noise_scale=1.0, atc=atc)
    sim.reset_airborne(lat0, lon0, if_fix.min_alt_msl_ft, 85.0, proc.final_course_true_deg, throttle=0.65)

    pilot = GateToGatePilot(
        airport=khaf,
        runway_end_id="30",
        destination_airport=khaf,
        destination_runway_id="30",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        approach_procedure_id="KHAF_RNAV_30",
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=1300.0,
    )
    examiner = CheckrideExaminer(
        airport=khaf,
        target_runway_id="30",
        require_gate_to_gate=False,
        alternate_airports=world.airports,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    archive = _record_flight(
        spec_id="khaf_rnav_missed_approach_hold",
        title="Below-Minimums Missed Approach → Published Hold (KHAF 30)",
        subtitle="100 ft / 0.25 SM Fog + 12 kt Wind · Zero-Cheat DA Missed Approach · AIM 5-3-8 Racetrack",
        description=(
            "KHAF RNAV (GPS) RWY 30 flown into 100 ft / 0.25 SM zero-zero coastal fog with 12 kt wind. "
            "At Decision Altitude with runway not in sight, LeftSeat executes the published missed approach "
            "to MAHAF and flies a wind-corrected FAA AIM 5-3-8 holding circuit cleanly below KSFO Class B."
        ),
        category="IFR & Airspace",
        seed=906,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=1200.0,
        sample_hz=sample_hz,
    )
    assert pilot.last_status == Status.SUCCESS, f"KHAF missed hold failed: {pilot.bb.phase}"
    assert pilot.bb.outcome == "MISSED_APPROACH_HOLD_ESTABLISHED"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_sierra_lee_wave_and_ridge_lift(sample_hz: float) -> FlightReplayArchive:
    wind = WindModel(wind_from_true_deg=270.0, speed_kt=26.0, gust_kt=4.0, seed=1001)
    to_rad = math.radians((wind.wind_from_true_deg + 180.0) % 360.0)
    spd_mps = wind.speed_kt * 0.514444
    we, wn = spd_mps * math.sin(to_rad), spd_mps * math.cos(to_rad)
    world = WorldModel.norcal("KTVL", wind=wind, oat_c=8.0, seed=1001)
    ktvl = world.airports["KTVL"]
    ktrk = world.airports["KTRK"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=1001, noise_scale=1.0, atc=atc)
    sim.reset_airborne(
        lat_deg=39.08,
        lon_deg=-120.08,
        alt_msl_ft=9500.0,
        ias_kt=88.0,
        heading_true_deg=345.0,
        throttle=0.78,
        seed=1001,
    )
    pilot = GateToGatePilot(
        airport=ktvl,
        runway_end_id="36",
        destination_airport=ktrk,
        destination_runway_id="29",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=9500.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        use_atc=True,
        start_airborne=True,
        wind_east_mps=we,
        wind_north_mps=wn,
        mission_timeout_s=2400.0,
    )
    examiner = CheckrideExaminer(
        airport=ktvl,
        target_runway_id="36",
        destination_airport=ktrk,
        destination_runway_id="29",
        require_gate_to_gate=False,
        terrain=world.terrain,
        obstacles=world.obstacles,
        alternate_airports=world.airports,
        airspace=world.airspace,
        atc=atc,
    )
    archive = _record_flight(
        spec_id="sierra_lee_wave_and_ridge_lift",
        title="Sierra Lee-Wave & Ridge Lift Crossing (KTVL → KTRK 29)",
        subtitle="26 kt Cross-Sierra Wind · DEM Orographic Lift & 1.35x Lee Downdrafts · Wind-Aligned KTRK 29",
        description=(
            "High-wind Sierra crossing from Lake Tahoe to Truckee in a 26 kt westerly flow generating "
            "continuous DEM-gradient ridge lift, 1.35x lee-wave downdrafts, and lee-rotor Dryden turbulence, "
            "terminating in a crisp headwind landing on KTRK Runway 29."
        ),
        category="Study Physics",
        seed=1001,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=2350.0,
        sample_hz=sample_hz,
    )
    assert pilot.last_status == Status.SUCCESS, f"Sierra wave replay failed: {pilot.bb.phase}"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_freezing_imc_structural_icing_escape(sample_hz: float) -> FlightReplayArchive:
    base_world = WorldModel.norcal("KPVF")
    kpvf_ref = base_world.airports["KPVF"]
    wind = WindModel(wind_from_true_deg=240.0, speed_kt=6.0, gust_kt=1.5, seed=1002)
    ice_cell = WeatherCell(
        name="SierraFreezingStratusIcing",
        center_lat_deg=kpvf_ref.ref_lat_deg,
        center_lon_deg=kpvf_ref.ref_lon_deg,
        radius_nm=24.0,
        wind=wind,
        oat_sl_c=9.5,
        dewpoint_sl_c=9.1,
        cloud_base_msl_ft=5200.0,
        cloud_top_msl_ft=9600.0,
        visibility_sm=1.4,
        precipitation=True,
    )
    world = WorldModel.norcal("KPVF", wind=wind, weather_cells=[ice_cell], oat_c=9.5, seed=1002)
    kpvf = world.airports["KPVF"]
    ksac = world.airports["KSAC"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=1002, noise_scale=1.0, atc=atc)
    sim.reset_airborne(
        lat_deg=38.72,
        lon_deg=-120.78,
        alt_msl_ft=7500.0,
        ias_kt=88.0,
        heading_true_deg=255.0,
        throttle=0.75,
        seed=1002,
    )
    pilot = GateToGatePilot(
        airport=kpvf,
        runway_end_id="23",
        destination_airport=ksac,
        destination_runway_id="20",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=7500.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        use_atc=True,
        start_airborne=True,
        stop_after_diversion_landing=True,
        mission_timeout_s=2900.0,
    )
    examiner = CheckrideExaminer(
        airport=kpvf,
        target_runway_id="23",
        destination_airport=ksac,
        destination_runway_id="20",
        require_gate_to_gate=False,
        emergency_mode=True,
        terrain=world.terrain,
        obstacles=world.obstacles,
        alternate_airports=world.airports,
        airspace=world.airspace,
        atc=atc,
    )
    archive = _record_flight(
        spec_id="freezing_imc_structural_icing_escape",
        title="Supercooled IMC Structural Icing → Warm-Valley Escape (KPVF → KSAC)",
        subtitle="-5°C Supercooled Cloud · Zero-Cheat Performance-Deficit Detector · <=10° Flaps · Ice Shed",
        description=(
            "Sierra foothills cruise entering a -5°C supercooled cloud deck that accretes structural wing ice "
            "unaffected by pitot/carb heat. LeftSeat infers wing ice purely from cockpit performance deficit, "
            "caps flaps <= 10°, executes an expeditious descent into warm Sacramento Valley air to shed ice, "
            "and lands cleanly at KSAC Runway 20 with zero stalls."
        ),
        category="Study Physics",
        seed=1002,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=2850.0,
        sample_hz=sample_hz,
    )
    assert pilot.last_status == Status.SUCCESS, f"Icing escape replay failed: {pilot.bb.phase}"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_o22_columbia_soft_field_turf(sample_hz: float) -> FlightReplayArchive:
    wind = WindModel(wind_from_true_deg=180.0, speed_kt=4.0, gust_kt=1.0, seed=1003)
    world = WorldModel.norcal("O22", wind=wind, oat_c=16.0, seed=1003)
    o22 = world.airports["O22"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", seed=1003, noise_scale=1.0, atc=atc)
    pilot = GateToGatePilot(
        airport=o22,
        runway_end_id="17G",
        destination_airport=o22,
        destination_runway_id="17G",
        parking_node_id="PARK_1",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        use_atc=True,
        field_ops_mode="AUTO",
        mission_timeout_s=1950.0,
    )
    examiner = CheckrideExaminer(
        airport=o22,
        target_runway_id="17G",
        destination_airport=o22,
        destination_runway_id="17G",
        parking_node_id="PARK_1",
        destination_parking_id="PARK_1",
        require_gate_to_gate=True,
        terrain=world.terrain,
        obstacles=world.obstacles,
        alternate_airports=world.airports,
        airspace=world.airspace,
        atc=atc,
    )
    archive = _record_flight(
        spec_id="o22_columbia_soft_field_turf",
        title="Columbia (O22) Grass Runway 17G Soft-Field Gate-to-Gate",
        subtitle="Real Sierra Foothills Turf Strip (2,600 ft) · Aft-Stick Turf Taxi · Ground-Effect Liftoff",
        description=(
            "Complete cold-and-dark gate-to-gate POH Soft-Field operation on Columbia Airport's real turf "
            "runway 17G (2,600x100 ft, 2,121 ft MSL): elevated turf rolling resistance, aft-stick taxi, "
            "early nosewheel lift & ground-effect acceleration, high-DA pattern leaning, and power-cushioned turf touchdown."
        ),
        category="Study Physics",
        seed=1003,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=1900.0,
        sample_hz=sample_hz,
    )
    assert pilot.last_status == Status.SUCCESS, f"O22 turf replay failed: {pilot.bb.phase}"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    assert len(archive.frames[-1].checkride.violations) == 0
    return archive


def _export_tracon_multi_sector_vectors_ksjc_ils(sample_hz: float) -> FlightReplayArchive:
    world = WorldModel.norcal(
        primary_icao="KCCR",
        wind=WindModel.crosswind_for_runway(320.0, crosswind_kt=5.0, gust_kt=1.5, seed=1101),
        oat_c=15.0,
        seed=1101,
    )
    kccr = world.airports["KCCR"]
    ksjc = world.airports["KSJC"]

    atc = AtcEngine(
        world=world,
        traffic=TrafficManager(),
        player_callsign="N172LS",
        radar_vectors_arrival=True,
        destination_icao="KSJC",
        destination_runway_id="30L",
    )
    sim = C172PSimulation(world=world, atc=atc, seed=1101)
    pilot = GateToGatePilot(
        airport=kccr,
        destination_airport=ksjc,
        runway_end_id="19R",
        destination_runway_id="30L",
        cruise_alt_msl_ft=4500.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        procedures=world.procedures,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=2400.0,
    )
    sim.reset_airborne(
        lat_deg=37.8200,
        lon_deg=-121.9800,
        alt_msl_ft=4500.0,
        ias_kt=92.0,
        heading_true_deg=172.0,
        throttle=0.72,
        seed=1101,
    )
    examiner = CheckrideExaminer(
        airport=kccr,
        target_runway_id="19R",
        destination_airport=ksjc,
        destination_runway_id="30L",
        require_gate_to_gate=False,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )
    archive = _record_flight(
        spec_id="tracon_multi_sector_vectors_ksjc_ils",
        title="Multi-Sector NorCal TRACON Handoffs & Vectors → KSJC ILS 30L",
        subtitle="NCT East Bay → NCT South Bay (120.10) · Discrete Squawk · MVA Vectors · KSJC Tower (124.00)",
        description=(
            "Full multi-sector NorCal TRACON radar flight from Concord (KCCR) to San Jose (KSJC): "
            "receives discrete Mode C squawk, executes live sector handoff from NCT East Bay (125.35) "
            "to NCT South Bay (120.10), flies MVA-safe downwind/base/30° final radar vectors onto "
            "KSJC ILS Runway 30L, and transfers to KSJC Tower (124.00) for touchdown and ramp parking."
        ),
        category="TRACON & Traffic",
        seed=1101,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=2400.0,
        sample_hz=sample_hz,
    )
    assert pilot.last_status == Status.SUCCESS, f"TRACON vectors replay failed: {pilot.bb.phase}"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    return archive


def _export_far91113_enroute_cpa_collision_avoidance(sample_hz: float) -> FlightReplayArchive:
    world = WorldModel.norcal(
        primary_icao="KLVK",
        wind=WindModel(wind_from_true_deg=300.0, speed_kt=4.0, gust_kt=1.0, seed=1102),
        oat_c=17.0,
        seed=1102,
    )
    klvk = world.airports["KLVK"]
    kmod = world.airports["KMOD"]

    traffic = TrafficManager(
        [
            TrafficAircraft.enroute(
                icao_hex="A11001",
                callsign="N913HO",
                waypoints=[
                    (37.6700, -121.3503, 3500.0),
                    (37.6870, -121.4870, 3500.0),
                    (37.6955, -121.5554, 3500.0),
                ],
                speed_kt=100.0,
                cooperative_far91113=False,
            ),
            TrafficAircraft.enroute(
                icao_hex="A11002",
                callsign="N913CR",
                waypoints=[
                    (37.5080, -121.2900, 3500.0),
                    (37.8200, -121.2900, 3500.0),
                ],
                speed_kt=95.0,
                cooperative_far91113=False,
            ),
        ]
    )
    atc = AtcEngine(
        world=world,
        traffic=traffic,
        player_callsign="N172LS",
        destination_icao="KMOD",
        destination_runway_id="28R",
    )
    sim = C172PSimulation(world=world, atc=atc, seed=1102)
    pilot = GateToGatePilot(
        airport=klvk,
        destination_airport=kmod,
        runway_end_id="25R",
        destination_runway_id="28R",
        cruise_alt_msl_ft=3500.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=2400.0,
    )
    sim.reset_airborne(
        lat_deg=37.6870,
        lon_deg=-121.4870,
        alt_msl_ft=3500.0,
        ias_kt=92.0,
        heading_true_deg=105.0,
        throttle=0.72,
        seed=1102,
    )
    examiner = CheckrideExaminer(
        airport=klvk,
        target_runway_id="25R",
        destination_airport=kmod,
        destination_runway_id="28R",
        require_gate_to_gate=False,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
    )
    archive = _record_flight(
        spec_id="far91113_enroute_cpa_collision_avoidance",
        title="FAR 91.113 Enroute 3D CPA Collision Avoidance Gauntlet (KLVK → KMOD)",
        subtitle="Zero-Cheat ADS-B CPA · Head-On §91.113(e) + Right-Crossing §91.113(d) · Auto Re-Intercept",
        description=(
            "Central Valley cruise from Livermore (KLVK) to Modesto (KMOD) encountering two non-cooperative "
            "ADS-B intruders: a head-on reciprocal target (§91.113(e)) followed by a converging aircraft from "
            "the right (§91.113(d)). LeftSeat computes 3D CPA purely from ADS-B vectors, executes right-hand "
            "evasive offsets with >= 0.45 nm separation, re-intercepts the airway, and lands cleanly at KMOD 28R."
        ),
        category="TRACON & Traffic",
        seed=1102,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=2200.0,
        sample_hz=sample_hz,
    )
    assert pilot.last_status == Status.SUCCESS, f"FAR 91.113 gauntlet replay failed: {pilot.bb.phase}"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    return archive


def _export_ground_taxi_clearance_and_traffic_yield(sample_hz: float) -> FlightReplayArchive:
    world = WorldModel.norcal(
        primary_icao="KSJC",
        wind=WindModel(wind_from_true_deg=310.0, speed_kt=4.0, gust_kt=1.0, seed=1103),
        oat_c=16.0,
        seed=1103,
    )
    ksjc = world.airports["KSJC"]

    alpha_route = ksjc.route_a_star("A_END", "A_RAMP_S", allow_runway=False)
    lead_route = ksjc.route_a_star("D_2", "HOLD_30L", allow_runway=False)
    traffic = TrafficManager(
        [
            TrafficAircraft.on_ground_taxi(
                icao_hex="A11010",
                callsign="N412AL",
                airport=ksjc,
                route_nodes=alpha_route,
                speed_kt=5.0,
                hold_at_index=1,
                hold_duration_s=160.0,
            ),
            TrafficAircraft.on_ground_taxi(
                icao_hex="A11011",
                callsign="N618LD",
                airport=ksjc,
                route_nodes=lead_route,
                speed_kt=3.4,
                hold_at_index=len(lead_route) - 2,
                hold_duration_s=45.0,
                depart_runway_id="30L",
            ),
        ]
    )
    atc = AtcEngine(
        world=world,
        traffic=traffic,
        player_callsign="N172LS",
        assigned_departure_taxiways=("D", "A1"),
        destination_icao="KSJC",
        destination_runway_id="30L",
    )
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", atc=atc, seed=1103)
    pilot = GateToGatePilot(
        airport=ksjc,
        destination_airport=ksjc,
        runway_end_id="30L",
        destination_runway_id="30L",
        parking_node_id="PARK_1",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        airports_catalog=world.airports,
        use_atc=True,
        mission_timeout_s=1600.0,
    )
    examiner = CheckrideExaminer(
        airport=ksjc,
        target_runway_id="30L",
        parking_node_id="PARK_1",
        require_gate_to_gate=True,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
    )
    archive = _record_flight(
        spec_id="ground_taxi_clearance_and_traffic_yield",
        title="Explicit Taxiway Clearance (Delta) & Ground Traffic Queue Yield (KSJC)",
        subtitle="AIM 4-3-18 Readback · Parallel Taxilane Delta · 24 m Progressive Braking Standoff · Ramp-to-Ramp",
        description=(
            "Cold-and-dark gate-to-gate flight at San Jose (KSJC): with Taxiway Alpha busy, Ground assigns "
            "outer Taxilane Delta ('taxi via Delta, Alpha-1') with mandatory AIM 4-3-18 readback. LeftSeat "
            "follows the glowing cyan Delta clearance, yields smoothly behind lead traffic N618LD with >= 20 m "
            "standoff until N618LD departs RWY 30L, then completes the full circuit and ramp shutdown."
        ),
        category="TRACON & Traffic",
        seed=1103,
        sim=sim,
        pilot=pilot,
        examiner=examiner,
        world=world,
        atc=atc,
        max_sim_seconds=1600.0,
        sample_hz=sample_hz,
    )
    assert pilot.last_status == Status.SUCCESS, f"KSJC ground taxi yield replay failed: {pilot.bb.phase}"
    assert archive.meta.checkride_passed, f"Checkride failed: {archive.frames[-1].checkride.violations}"
    return archive


CURATED_REPLAYS: dict[str, CuratedReplaySpec] = {
    "nominal_kpao_khaf_xc": CuratedReplaySpec(
        id="nominal_kpao_khaf_xc",
        title="Nominal Cross-Country (KPAO → KHAF)",
        subtitle="Cold & Dark Ramp-to-Ramp · Santa Cruz Ridge · Peak-EGT Lean · CTAF + ADS-B Traffic",
        description="Full ramp-to-ramp NorCal cross-country from Palo Alto to Half Moon Bay.",
        category="Nominal",
        sample_hz=1.5,
        runner=_export_nominal_kpao_khaf_xc,
    ),
    "efato_kpao_save": CuratedReplaySpec(
        id="efato_kpao_save",
        title="EFATO Impossible-Turn Save (KPAO RWY 31)",
        subtitle="Engine Seizure @ 350 ft AGL · 8 kt Crosswind · Zero-Stall Off-Field Forced Landing",
        description="Engine failure after takeoff at 350 ft AGL with zero-stall turnback rejection.",
        category="Emergency",
        sample_hz=2.0,
        runner=_export_efato_kpao_save,
    ),
    "imc_vacuum_out_ksjc_ils": CuratedReplaySpec(
        id="imc_vacuum_out_ksjc_ils",
        title="IMC Vacuum-Out ILS Autoland (KSJC 30L)",
        subtitle="Failed Dry Vacuum Pump · Tumbling Gyros · 28V Electric Turn Coordinator Partial-Panel",
        description="Partial-panel precision ILS 30L autoland into San Jose in 400 ft IMC overcast.",
        category="IMC / Partial-Panel",
        sample_hz=2.5,
        runner=_export_imc_vacuum_out_ksjc_ils,
    ),
    "carb_ice_fouled_mag_runbook": CuratedReplaySpec(
        id="carb_ice_fouled_mag_runbook",
        title="Carb-Ice & Fouled-Mag Run-Up Runbook (KPAO)",
        subtitle="1700 RPM Diagnostics · Carb-Heat Melt · 2100 RPM Peak-EGT Plug Burnoff · Full Pattern",
        description="Simultaneous carb ice clearing and leaned peak-EGT spark-plug burnoff runbook.",
        category="Ground Runbook",
        sample_hz=2.0,
        runner=_export_carb_ice_fouled_mag_runbook,
    ),
    "dead_stick_ksjc_runway": CuratedReplaySpec(
        id="dead_stick_ksjc_runway",
        title="Dead-Stick Glide to Runway (KSJC 30L)",
        subtitle="3,200 ft Engine Seizure · 2 Hz Glide Solver · S-Turns & Forward Slip to Paved Runway",
        description="High-altitude engine failure glided via S-turns and forward slip onto KSJC RWY 30L.",
        category="Emergency",
        sample_hz=2.0,
        runner=_export_dead_stick_ksjc_runway,
    ),
    "pacific_water_ditching": CuratedReplaySpec(
        id="pacific_water_ditching",
        title="Pacific Ocean Water Ditching (Offshore KHAF)",
        subtitle="Engine Loss Beyond Land Glide · Into-Wind Alignment · POH Ditching Checklist",
        description="Offshore engine failure beyond land reach executing POH into-wind water ditching.",
        category="Emergency",
        sample_hz=2.5,
        runner=_export_pacific_water_ditching,
    ),
    "triple_fault_kmry_ils": CuratedReplaySpec(
        id="triple_fault_kmry_ils",
        title="Triple-Fault IMC ILS Autoland (KMRY 10R)",
        subtitle="Vacuum + Pitot + Alternator Failures · Partial-Panel + Synth IAS + Load Shedding",
        description="Monterey ILS 10R approach in IMC surviving simultaneous vacuum, pitot, and alternator failures.",
        category="IMC / Compound",
        sample_hz=2.5,
        runner=_export_triple_fault_kmry_ils,
    ),
    "double_diversion_fog_klvk": CuratedReplaySpec(
        id="double_diversion_fog_klvk",
        title="Double Diversion Fog Gauntlet (KHAF → KSJC → KLVK)",
        subtitle="VFR-into-IMC Escape · Primary Alternate Below Cat I Minimums · KLVK ILS 25R",
        description="KHAF coastal fog escape to KSJC followed by below-minimums re-diversion to KLVK ILS 25R.",
        category="IMC / Diversion",
        sample_hz=1.5,
        runner=_export_double_diversion_fog_klvk,
    ),
    "static_port_blocked_recovery": CuratedReplaySpec(
        id="static_port_blocked_recovery",
        title="Blocked Static Port & Recovery (KPAO)",
        subtitle="Frozen Static Line · WAAS GPS Alt/VSI & Synth IAS Voter · Thaw & Clean Landing",
        description="Static port blockage isolated via WAAS GPS altitude/VSI voter with clean thaw recovery.",
        category="Sensor Fault",
        sample_hz=2.0,
        runner=_export_static_port_blocked_recovery,
    ),
    "inoperable_flaps_kpao": CuratedReplaySpec(
        id="inoperable_flaps_kpao",
        title="No-Flap Crosswind Landing (KPAO RWY 31)",
        subtitle="Tripped Flap Motor Breaker · 8 kt Gusting Crosswind · +7 kt Final & Flatter Flare",
        description="Flaps jammed retracted at 0° in 8 kt crosswind with adapted +7 kt final and no-flap flare.",
        category="Mechanical Fault",
        sample_hz=2.0,
        runner=_export_inoperable_flaps_kpao,
    ),
    "microburst_windshear_escape": CuratedReplaySpec(
        id="microburst_windshear_escape",
        title="Microburst Wind-Shear Escape (KPAO 31)",
        subtitle="1,150 fpm Downdraft + 16 kt Tailwind Shear · Full-Power Escape & Re-Sequenced Landing",
        description="Severe final microburst wind-shear escape go-around and re-sequenced KPAO landing.",
        category="Wind Shear",
        sample_hz=2.0,
        runner=_export_microburst_windshear_escape,
    ),
    "gust_go_around_wind_diversion": CuratedReplaySpec(
        id="gust_go_around_wind_diversion",
        title="24 kt Crosswind Go-Around & Wind Diversion (KPAO → KLVK)",
        subtitle="18+ kt Crosswind Limit Exceeded · Balked Landing · Wind-Aligned KLVK RWY 07L",
        description="Excessive crosswind go-around at KPAO followed by wind-aligned diversion to KLVK RWY 07L.",
        category="Wind Shear",
        sample_hz=1.5,
        runner=_export_gust_go_around_wind_diversion,
    ),
    "deep_stall_and_inverted_recovery": CuratedReplaySpec(
        id="deep_stall_and_inverted_recovery",
        title="Deep Stall & 160° Inverted Upset Recovery (KPAO → KHAF)",
        subtitle="44 kt Banked Stall + 160° Inverted Roll Upset · Zero-G-Violation POH Recovery",
        description="Autonomous deep-stall recovery followed by 160° inverted roll upset recovery and landing.",
        category="Upset Recovery",
        sample_hz=1.5,
        runner=_export_deep_stall_and_inverted_recovery,
    ),
    "extreme_crosswind_15kt_kpao": CuratedReplaySpec(
        id="extreme_crosswind_15kt_kpao",
        title="POH Limit 15 kt Crosswind Gate-to-Gate (KPAO)",
        subtitle="Cold & Dark Ramp-to-Ramp · 15 kt POH Max Demonstrated Crosswind + Turbulence",
        description="Full ramp-to-ramp KPAO flight at the 15 kt POH demonstrated crosswind limit.",
        category="Crosswind",
        sample_hz=1.5,
        runner=_export_extreme_crosswind_15kt_kpao,
    ),
    "oil_loss_to_dead_stick_save": CuratedReplaySpec(
        id="oil_loss_to_dead_stick_save",
        title="Oil Pressure Loss → Dead-Stick Save (KSJC 30L)",
        subtitle="In-Flight Oil Pump Failure · Precautionary Diversion · Seizure Cascade to Paved Runway",
        description="In-flight oil pressure loss diversion escalating to engine seizure and dead-stick KSJC landing.",
        category="Emergency",
        sample_hz=2.0,
        runner=_export_oil_loss_to_dead_stick_save,
    ),
    "sierra_crossing_kpvf_to_ktvl": CuratedReplaySpec(
        id="sierra_crossing_kpvf_to_ktvl",
        title="Sierra Crest Cross-Country (KPVF → KTVL)",
        subtitle="Real SRTM Sierra DEM · Vx Obstacle Departure · 10,500 ft Peak-EGT · Alpine Lake Tahoe",
        description="Full ramp-to-ramp Sierra crossing from Placerville mesa over 9,500 ft crest to Lake Tahoe.",
        category="Sierra / Theater",
        sample_hz=1.0,
        runner=_export_sierra_crossing_kpvf_to_ktvl,
    ),
    "tahoe_alpine_water_ditching": CuratedReplaySpec(
        id="tahoe_alpine_water_ditching",
        title="Lake Tahoe (6,225 ft) Alpine Water Ditching",
        subtitle="Real DEM Alpine Water Mask · 36-Azimuth Ridge-Occluded Glide Ring · Into-Wind Ditch",
        description="Engine seizure over 6,225 ft MSL Lake Tahoe demonstrating alpine water ditching & ridge-occluded glide ring.",
        category="Emergency",
        sample_hz=2.0,
        runner=_export_tahoe_alpine_water_ditching,
    ),
    "echo_summit_pass_right_teardrop": CuratedReplaySpec(
        id="echo_summit_pass_right_teardrop",
        title="Echo Summit 3D A* Pass & Right-Traffic Teardrop (KTVL 36)",
        subtitle="3D Terrain-Pass A* (Echo Summit 7,366 ft) · +500 ft Midfield Teardrop · Right Traffic RWY 36",
        description="3D A* Sierra pass crossing into Lake Tahoe's Right-Traffic overhead teardrop pattern.",
        category="IFR & Airspace",
        sample_hz=1.2,
        runner=_export_echo_summit_pass_right_teardrop,
    ),
    "ktvl_rnav_lpv_to_lnav_downgrade": CuratedReplaySpec(
        id="ktvl_rnav_lpv_to_lnav_downgrade",
        title="Lake Tahoe RNAV (GPS) RWY 18 — Live LPV → LNAV Downgrade",
        subtitle="6,268 ft Mountain IMC · WAAS Vertical Integrity Loss · Stepdown MDA & Visual Handoff",
        description="Lake Tahoe mountain IMC RNAV LPV approach surviving mid-approach WAAS downgrade to LNAV.",
        category="IFR & Airspace",
        sample_hz=2.0,
        runner=_export_ktvl_rnav_lpv_to_lnav_downgrade,
    ),
    "kccr_gps_denied_vor_dme_19r": CuratedReplaySpec(
        id="kccr_gps_denied_vor_dme_19r",
        title="GPS-Denied Raw VOR/DME RWY 19R IMC (KCCR)",
        subtitle="Total GPS Outage · Raw CCR (117.00 MHz) Radial + Cone of Confusion · DME Stepdowns",
        description="Total WAAS GPS failure IMC approach flown strictly on raw CCR VOR/DME radial & stepdowns.",
        category="IFR & Airspace",
        sample_hz=2.0,
        runner=_export_kccr_gps_denied_vor_dme_19r,
    ),
    "khaf_rnav_missed_approach_hold": CuratedReplaySpec(
        id="khaf_rnav_missed_approach_hold",
        title="Below-Minimums Missed Approach → Published Hold (KHAF 30)",
        subtitle="100 ft / 0.25 SM Fog + 12 kt Wind · Zero-Cheat DA Missed Approach · AIM 5-3-8 Racetrack",
        description="Zero-zero fog RNAV missed approach climbing to MAHAF for a wind-corrected AIM 5-3-8 hold.",
        category="IFR & Airspace",
        sample_hz=2.0,
        runner=_export_khaf_rnav_missed_approach_hold,
    ),
    # Phase 10: Study Physics, Mountain Winds, Airframe Icing & Turf Soft-Field Operations
    "sierra_lee_wave_and_ridge_lift": CuratedReplaySpec(
        id="sierra_lee_wave_and_ridge_lift",
        title="Sierra Lee-Wave & Ridge Lift Crossing (KTVL → KTRK 29)",
        subtitle="26 kt Cross-Sierra Wind · DEM Orographic Lift & 1.35x Lee Downdrafts · Wind-Aligned KTRK 29",
        description="High-wind Sierra crossing experiencing real DEM-gradient ridge lift, lee-wave downdrafts & rotor turbulence.",
        category="Study Physics",
        sample_hz=1.0,
        runner=_export_sierra_lee_wave_and_ridge_lift,
    ),
    "freezing_imc_structural_icing_escape": CuratedReplaySpec(
        id="freezing_imc_structural_icing_escape",
        title="Supercooled IMC Structural Icing → Warm-Valley Escape (KPVF → KSAC)",
        subtitle="-5°C Supercooled Cloud · Zero-Cheat Performance-Deficit Detector · <=10° Flaps · Ice Shed",
        description="Foothills cruise in -5°C supercooled stratus executing zero-cheat wing icing detection & warm-valley escape.",
        category="Study Physics",
        sample_hz=1.0,
        runner=_export_freezing_imc_structural_icing_escape,
    ),
    "o22_columbia_soft_field_turf": CuratedReplaySpec(
        id="o22_columbia_soft_field_turf",
        title="Columbia (O22) Grass Runway 17G Soft-Field Gate-to-Gate",
        subtitle="Real Sierra Foothills Turf Strip (2,600 ft) · Aft-Stick Turf Taxi · Ground-Effect Liftoff",
        description="Cold-and-dark gate-to-gate POH Soft-Field operations on Columbia Airport's real turf runway 17G.",
        category="Study Physics",
        sample_hz=1.2,
        runner=_export_o22_columbia_soft_field_turf,
    ),
    # Phase 11: Multi-Sector TRACON ATC, Terminal Radar Vectors, Explicit Taxi & Reactive Traffic
    "tracon_multi_sector_vectors_ksjc_ils": CuratedReplaySpec(
        id="tracon_multi_sector_vectors_ksjc_ils",
        title="Multi-Sector NorCal TRACON Handoffs & Vectors → KSJC ILS 30L",
        subtitle="NCT East Bay → NCT South Bay (120.10) · Discrete Squawk · MVA Vectors · KSJC Tower (124.00)",
        description="Multi-sector NorCal TRACON flight with discrete squawk, sector handoffs & MVA-safe radar vectors onto KSJC ILS 30L.",
        category="TRACON & Traffic",
        sample_hz=1.0,
        runner=_export_tracon_multi_sector_vectors_ksjc_ils,
    ),
    "far91113_enroute_cpa_collision_avoidance": CuratedReplaySpec(
        id="far91113_enroute_cpa_collision_avoidance",
        title="FAR 91.113 Enroute 3D CPA Collision Avoidance Gauntlet (KLVK → KMOD)",
        subtitle="Zero-Cheat ADS-B CPA · Head-On §91.113(e) + Right-Crossing §91.113(d) · Auto Re-Intercept",
        description="Central Valley cruise executing zero-cheat 3D ADS-B CPA avoidance against head-on and right-crossing intruders.",
        category="TRACON & Traffic",
        sample_hz=1.2,
        runner=_export_far91113_enroute_cpa_collision_avoidance,
    ),
    "ground_taxi_clearance_and_traffic_yield": CuratedReplaySpec(
        id="ground_taxi_clearance_and_traffic_yield",
        title="Explicit Taxiway Clearance (Delta) & Ground Traffic Queue Yield (KSJC)",
        subtitle="AIM 4-3-18 Readback · Parallel Taxilane Delta · 24 m Progressive Braking Standoff · Ramp-to-Ramp",
        description="KSJC ramp-to-ramp flight following explicit Taxilane Delta clearance while yielding behind queued surface traffic.",
        category="TRACON & Traffic",
        sample_hz=1.2,
        runner=_export_ground_taxi_clearance_and_traffic_yield,
    ),
}


def export_replays(
    output_dir: Path,
    scenario_ids: list[str] | None = None,
    sample_hz_override: float | None = None,
    merge_manifest: bool = False,
) -> ReplayManifest:
    """Export selected (or all) curated replays to `.flightreplay.json.gz` + `manifest.json`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    selected_ids = scenario_ids or list(CURATED_REPLAYS.keys())
    for sid in selected_ids:
        if sid not in CURATED_REPLAYS:
            raise ValueError(f"Unknown replay scenario '{sid}'. Valid: {list(CURATED_REPLAYS)}")

    entries_by_id: dict[str, ReplayManifestEntry] = {}
    manifest_path = output_dir / "manifest.json"
    if merge_manifest and manifest_path.is_file():
        prev = ReplayManifest.model_validate_json(manifest_path.read_text(encoding="utf-8"))
        for ent in prev.replays:
            entries_by_id[ent.id] = ent

    for sid in selected_ids:
        spec = CURATED_REPLAYS[sid]
        hz = sample_hz_override if sample_hz_override is not None else spec.sample_hz
        t0 = time.perf_counter()
        print(f"[export_replays] Simulating {spec.id} ({spec.title}) @ {hz:.1f} Hz...", flush=True)
        archive = spec.runner(hz)
        filename = f"{spec.id}.flightreplay.json.gz"
        out_path = output_dir / filename
        size_bytes = write_replay_gz(archive, out_path)
        wall_s = time.perf_counter() - t0
        print(
            f"[export_replays]   -> {out_path.name}: {archive.meta.frame_count} frames, "
            f"{archive.meta.duration_s:.1f}s sim ({archive.meta.duration_s / max(wall_s, 1e-3):.1f}x RT), "
            f"{size_bytes / 1024.0:.1f} KiB, score={archive.meta.checkride_score:.0f}/100 "
            f"({'PASS' if archive.meta.checkride_passed else 'FAIL'}), "
            f"highlights={len(archive.meta.highlights)}",
            flush=True,
        )
        entries_by_id[archive.meta.id] = ReplayManifestEntry(
            id=archive.meta.id,
            title=archive.meta.title,
            subtitle=archive.meta.subtitle,
            description=archive.meta.description,
            category=archive.meta.category,
            file=filename,
            size_bytes=size_bytes,
            duration_s=archive.meta.duration_s,
            frame_count=archive.meta.frame_count,
            departure_icao=archive.meta.departure_icao,
            destination_icao=archive.meta.destination_icao,
            outcome=archive.meta.outcome,
            checkride_passed=archive.meta.checkride_passed,
            checkride_score=archive.meta.checkride_score,
        )

    ordered_ids = [sid for sid in CURATED_REPLAYS if sid in entries_by_id]
    for sid in entries_by_id:
        if sid not in ordered_ids:
            ordered_ids.append(sid)
    entries = [entries_by_id[sid] for sid in ordered_ids]

    manifest = ReplayManifest(
        format_version="3.0",
        generated_at_utc=datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        replays=entries,
    )
    manifest_path.write_text(
        json.dumps(manifest.model_dump(mode="json"), indent=2) + "\n",
        encoding="utf-8",
    )
    print(f"[export_replays] Wrote manifest -> {manifest_path} ({len(entries)} replays)", flush=True)
    return manifest


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Generate curated `.flightreplay.json.gz` files for LeftSeat Static Replay Mode."
    )
    repo_root = Path(__file__).resolve().parents[1]
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=repo_root / "web" / "public" / "replays",
        help="Destination directory for `.flightreplay.json.gz` files and `manifest.json`.",
    )
    parser.add_argument(
        "--scenarios",
        nargs="*",
        choices=list(CURATED_REPLAYS.keys()),
        default=None,
        help="Optional subset of replay scenario IDs to export (defaults to all 15).",
    )
    parser.add_argument(
        "--sample-hz",
        type=float,
        default=None,
        help="Optional telemetry sampling frequency override in Hz.",
    )
    parser.add_argument(
        "--merge-manifest",
        action="store_true",
        help="Merge newly exported scenarios into existing manifest.json instead of replacing it.",
    )
    args = parser.parse_args(argv)
    export_replays(
        output_dir=args.output_dir,
        scenario_ids=args.scenarios,
        sample_hz_override=args.sample_hz,
        merge_manifest=args.merge_manifest,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
