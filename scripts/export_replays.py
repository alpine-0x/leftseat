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
import json
import sys
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable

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

        if "PLUG_BURNOFF_STARTED" in evs or fr.pilot_phase == "PlugBurnoff":
            _add_once("plug_burnoff", t, "Fouled Plug Burnoff", "warning")

        if "MAG_CHECK_PASSED" in evs and "plug_burnoff" in seen_keys:
            _add_once("mag_retest_pass", t, "Mag Re-Test Passed", "recovery")

        if "RUNUP_PASSED" in evs:
            _add_once("runup_pass", t, "Run-Up Passed", "milestone")

        if fr.pilot_phase == "TakeoffRoll":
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

        if fr.pilot.efato_triggered and not has_custom_efato:
            _add_once("efato", t, "EFATO Engine Loss", "emergency")

        if fr.pilot.efato_turnback_rejected:
            _add_once("turnback_rejected", t, "180° Turnback Rejected", "recovery")

        if fr.pilot.cruise_mixture_leaned:
            _add_once("cruise_lean", t, "Peak-EGT Cruise Lean", "milestone")

        if fr.pilot.ils_loc_captured:
            _add_once("ils_loc", t, "ILS Localizer Captured", "milestone")

        if fr.pilot.ils_gs_captured:
            _add_once("ils_gs", t, "ILS Glideslope Captured", "milestone")

        td_count = len(fr.checkride.touchdowns)
        if td_count > prev_td_count:
            td = fr.checkride.touchdowns[-1]
            td_label = (
                f"Off-Field Touchdown ({td.sink_rate_fpm:.0f} fpm)"
                if td.runway_end_id == "OFF_FIELD"
                else f"Touchdown RWY {td.runway_end_id} ({td.sink_rate_fpm:.0f} fpm)"
            )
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
    world_dict = build_world_data(world=world, flight_plan=pilot.flight_plan, scenario_id=spec_id)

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
        format_version="1.0",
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
        max_sim_seconds=2500.0,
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
}


def export_replays(
    output_dir: Path,
    scenario_ids: list[str] | None = None,
    sample_hz_override: float | None = None,
) -> ReplayManifest:
    """Export selected (or all) curated replays to `.flightreplay.json.gz` + `manifest.json`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    selected_ids = scenario_ids or list(CURATED_REPLAYS.keys())
    for sid in selected_ids:
        if sid not in CURATED_REPLAYS:
            raise ValueError(f"Unknown replay scenario '{sid}'. Valid: {list(CURATED_REPLAYS)}")

    entries: list[ReplayManifestEntry] = []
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
        entries.append(
            ReplayManifestEntry(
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
        )

    manifest = ReplayManifest(
        format_version="1.0",
        generated_at_utc=datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        replays=entries,
    )
    manifest_path = output_dir / "manifest.json"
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
        help="Optional subset of replay scenario IDs to export (defaults to all 4).",
    )
    parser.add_argument(
        "--sample-hz",
        type=float,
        default=None,
        help="Optional telemetry sampling frequency override in Hz.",
    )
    args = parser.parse_args(argv)
    export_replays(
        output_dir=args.output_dir,
        scenario_ids=args.scenarios,
        sample_hz_override=args.sample_hz,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
