"""Phase 6 Tests: Curated `.flightreplay.json.gz` Exports, Schema Integrity & Static Serving."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from leftseat.core.replay import (
    FlightReplayArchive,
    ReplayManifest,
    read_replay_gz,
    write_replay_gz,
)
from leftseat.server.app import create_app

REPO_ROOT = Path(__file__).resolve().parents[2]
REPLAYS_DIR = REPLAYS_DIR_DEFAULT = REPO_ROOT / "web" / "public" / "replays"
EXPORT_SCRIPT = REPO_ROOT / "scripts" / "export_replays.py"

EXPECTED_REPLAY_IDS = {
    # Existing 4
    "nominal_kpao_khaf_xc",
    "efato_kpao_save",
    "imc_vacuum_out_ksjc_ils",
    "carb_ice_fouled_mag_runbook",
    # Phase 7 (11)
    "dead_stick_ksjc_runway",
    "pacific_water_ditching",
    "triple_fault_kmry_ils",
    "double_diversion_fog_klvk",
    "static_port_blocked_recovery",
    "inoperable_flaps_kpao",
    "microburst_windshear_escape",
    "gust_go_around_wind_diversion",
    "deep_stall_and_inverted_recovery",
    "extreme_crosswind_15kt_kpao",
    "oil_loss_to_dead_stick_save",
    # Phase 8 (2)
    "sierra_crossing_kpvf_to_ktvl",
    "tahoe_alpine_water_ditching",
    # Phase 9 (4)
    "echo_summit_pass_right_teardrop",
    "ktvl_rnav_lpv_to_lnav_downgrade",
    "kccr_gps_denied_vor_dme_19r",
    "khaf_rnav_missed_approach_hold",
    # Phase 10 (3)
    "sierra_lee_wave_and_ridge_lift",
    "freezing_imc_structural_icing_escape",
    "o22_columbia_soft_field_turf",
}

LEGACY_4_REPLAY_IDS = {
    "nominal_kpao_khaf_xc",
    "efato_kpao_save",
    "imc_vacuum_out_ksjc_ils",
    "carb_ice_fouled_mag_runbook",
}


def _load_export_module():
    spec = importlib.util.spec_from_file_location("export_replays", EXPORT_SCRIPT)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def test_committed_curated_replays_manifest_and_archives_valid() -> None:
    manifest_path = REPLAYS_DIR / "manifest.json"
    assert manifest_path.is_file(), f"Missing replay manifest at {manifest_path}"

    manifest = ReplayManifest.model_validate_json(manifest_path.read_text(encoding="utf-8"))
    assert manifest.format_version == "2.0"
    found_ids = {entry.id for entry in manifest.replays}
    assert found_ids == EXPECTED_REPLAY_IDS

    archives: dict[str, FlightReplayArchive] = {}
    for entry in manifest.replays:
        gz_path = REPLAYS_DIR / entry.file
        assert gz_path.is_file(), f"Missing replay file {gz_path}"
        raw = gz_path.read_bytes()
        assert raw[:2] == b"\x1f\x8b", f"{gz_path.name} is not gzip-compressed"
        assert entry.size_bytes == len(raw)

        arc = read_replay_gz(gz_path)
        archives[entry.id] = arc

        assert arc.meta.id == entry.id
        assert arc.meta.frame_count == len(arc.frames) == entry.frame_count
        min_frames = 100 if entry.id in LEGACY_4_REPLAY_IDS else 30
        assert len(arc.frames) >= min_frames
        assert arc.meta.checkride_passed is True
        assert entry.checkride_passed is True
        assert len(arc.frames[-1].checkride.violations) == 0

        # Timestamps must be strictly non-decreasing and cover the duration
        times = [f.sim_time_s for f in arc.frames]
        assert all(times[i] <= times[i + 1] for i in range(len(times) - 1))
        assert arc.meta.duration_s == pytest.approx(times[-1], abs=0.05)

        # Embedded static world must use clean v2.0 schema: 25 NorCal airports, Dual-LOD terrain patches & 3D obstacles
        assert arc.format_version == "2.0"
        assert len(arc.world["airports"]) == 25
        assert arc.world["terrain"] is not None
        assert "grid_size" not in arc.world["terrain"]
        assert "span_m" not in arc.world["terrain"]
        assert "elev_ft" not in arc.world["terrain"]
        assert len(arc.world["terrain"]["patches"]) >= 2
        assert len(arc.world.get("obstacles", [])) > 100

        # Highlights must be sorted and within replay duration
        hl_times = [h.sim_time_s for h in arc.meta.highlights]
        assert hl_times == sorted(hl_times)
        min_highlights = 3 if entry.id in LEGACY_4_REPLAY_IDS else 2
        assert len(arc.meta.highlights) >= min_highlights
        assert all(0.0 <= t <= arc.meta.duration_s + 0.5 for t in hl_times)

    # Scenario-specific verification against real recorded telemetry
    nom = archives["nominal_kpao_khaf_xc"]
    assert nom.meta.departure_icao == "KPAO" and nom.meta.destination_icao == "KHAF"
    assert nom.meta.outcome == "FLIGHT_COMPLETE"
    assert any(f.pilot.cruise_mixture_leaned for f in nom.frames)
    assert nom.frames[-1].checkride.touchdowns[0].runway_end_id == "30"
    assert nom.frames[-1].checkride.shutdown_secured is True
    nom_labels = {h.label for h in nom.meta.highlights}
    assert "Engine Start" in nom_labels
    assert "Liftoff" in nom_labels

    efato = archives["efato_kpao_save"]
    assert efato.meta.outcome == "EFATO_LANDING_SAFE"
    assert efato.meta.checkride_score >= 95.0  # Off-field landing must not incur runway CL penalty
    assert any(f.pilot.efato_triggered for f in efato.frames)
    assert any(f.pilot.efato_turnback_rejected for f in efato.frames)
    assert efato.frames[-1].actuators.fuel_selector == "OFF"
    assert efato.frames[-1].actuators.magneto_switch == "OFF"
    assert efato.frames[-1].actuators.flaps_detent_deg == 30
    efato_labels = {h.label for h in efato.meta.highlights}
    assert "Engine Start" in efato_labels
    assert "Liftoff" in efato_labels

    imc = archives["imc_vacuum_out_ksjc_ils"]
    assert imc.meta.destination_icao == "KSJC"
    assert any(f.pilot.vacuum_fault_detected for f in imc.frames)
    assert any(f.pilot.partial_panel_active for f in imc.frames)
    assert any(f.pilot.ils_loc_captured for f in imc.frames)
    assert any(f.pilot.ils_gs_captured for f in imc.frames)
    assert imc.frames[-1].checkride.touchdowns[0].runway_end_id == "30L"
    imc_labels = {h.label for h in imc.meta.highlights}
    assert "Engine Start" not in imc_labels  # Airborne start must not emit bogus Engine Start

    runbook = archives["carb_ice_fouled_mag_runbook"]
    assert runbook.meta.outcome == "FLIGHT_COMPLETE"
    assert any("CARB_ICE_CLEARED_HEAT_OFF" in f.events for f in runbook.frames)
    assert any("PLUG_BURNOFF_STARTED" in f.events for f in runbook.frames)
    assert runbook.frames[-1].checkride.shutdown_secured is True
    runbook_labels = {h.label for h in runbook.meta.highlights}
    assert "Engine Start" in runbook_labels
    assert "Liftoff" in runbook_labels

    # New 11 Phase 7 showcase replays
    ds = archives["dead_stick_ksjc_runway"]
    assert ds.meta.outcome == "DEAD_STICK_LANDING_SAFE"
    assert any(f.pilot.engine_failure_detected for f in ds.frames)
    assert ds.frames[-1].checkride.landed_on_runway is True
    assert len(ds.frames[-1].checkride.touchdowns) >= 1

    ditch = archives["pacific_water_ditching"]
    assert ditch.meta.outcome == "WATER_DITCHING_SAFE"
    assert any(f.pilot.water_ditching_active for f in ditch.frames)
    assert ditch.frames[-1].checkride.touchdowns[0].runway_end_id == "WATER_DITCHING"
    assert ditch.frames[-1].actuators.fuel_selector == "OFF"
    assert ditch.frames[-1].actuators.magneto_switch == "OFF"

    kmry = archives["triple_fault_kmry_ils"]
    assert kmry.meta.destination_icao == "KMRY"
    assert any(f.pilot.vacuum_fault_detected for f in kmry.frames)
    assert any(f.pilot.pitot_fault_detected for f in kmry.frames)
    assert any(f.pilot.alternator_failed_detected for f in kmry.frames)
    assert any(f.pilot.ils_loc_captured for f in kmry.frames)
    assert kmry.frames[-1].checkride.touchdowns[0].runway_end_id == "10R"

    ddiv = archives["double_diversion_fog_klvk"]
    assert any(f.pilot.weather_diversion_active for f in ddiv.frames)
    assert any(f.pilot.diversion_airport_icao == "KLVK" for f in ddiv.frames)
    assert ddiv.frames[-1].checkride.landed_on_runway is True

    stat = archives["static_port_blocked_recovery"]
    assert any(f.pilot.static_port_fault_detected for f in stat.frames)
    assert any(f.pilot.voter.static_port_blocked for f in stat.frames)
    assert stat.frames[-1].checkride.landed_on_runway is True

    flaps_inop = archives["inoperable_flaps_kpao"]
    assert any(f.pilot.flaps_inoperable_detected for f in flaps_inop.frames)
    assert flaps_inop.frames[-1].checkride.landed_on_runway is True

    mb = archives["microburst_windshear_escape"]
    assert any(f.pilot.go_around_count >= 1 for f in mb.frames)
    assert any(f.active_faults.microburst_active for f in mb.frames) or any(
        "WIND_SHEAR" in ev for f in mb.frames for ev in f.events
    )
    assert mb.frames[-1].checkride.landed_on_runway is True

    wind_div = archives["gust_go_around_wind_diversion"]
    assert any(f.pilot.go_around_count >= 1 for f in wind_div.frames)
    assert any(f.pilot.diversion_airport_icao is not None for f in wind_div.frames)
    assert wind_div.frames[-1].checkride.landed_on_runway is True

    stall = archives["deep_stall_and_inverted_recovery"]
    assert any(f.pilot.unusual_attitude_recovery_active for f in stall.frames)
    assert any("UNUSUAL_ATTITUDE_RECOVERED" in f.events for f in stall.frames)

    xw15 = archives["extreme_crosswind_15kt_kpao"]
    assert xw15.meta.departure_icao == "KPAO" and xw15.meta.destination_icao == "KPAO"
    assert xw15.meta.outcome == "FLIGHT_COMPLETE"
    assert xw15.frames[-1].checkride.landed_on_runway is True
    assert xw15.frames[-1].checkride.shutdown_secured is True

    oil = archives["oil_loss_to_dead_stick_save"]
    assert any(f.pilot.low_oil_pressure_inflight_detected for f in oil.frames)
    assert any(f.pilot.engine_failure_detected for f in oil.frames)
    assert oil.meta.outcome in ("DEAD_STICK_LANDING_SAFE", "EFATO_LANDING_SAFE")

    # Phase 8 showcase replays: Sierra crossing & Lake Tahoe alpine water ditching
    sierra = archives["sierra_crossing_kpvf_to_ktvl"]
    assert sierra.meta.departure_icao == "KPVF" and sierra.meta.destination_icao == "KTVL"
    assert sierra.meta.outcome == "FLIGHT_COMPLETE"
    assert sierra.frames[-1].checkride.touchdowns[0].runway_end_id == "18"
    assert sierra.frames[-1].checkride.shutdown_secured is True

    tahoe = archives["tahoe_alpine_water_ditching"]
    assert tahoe.meta.departure_icao == "KTVL"
    assert tahoe.meta.outcome == "WATER_DITCHING_SAFE"
    assert any(f.pilot.water_ditching_active for f in tahoe.frames)
    assert tahoe.frames[-1].checkride.touchdowns[0].runway_end_id == "WATER_DITCHING"
    assert tahoe.frames[-1].alt_msl_ft >= 6200.0

    # Phase 10 showcase replays: Sierra mountain wave, structural icing escape & O22 turf soft-field
    wave = archives["sierra_lee_wave_and_ridge_lift"]
    assert wave.meta.departure_icao == "KTVL" and wave.meta.destination_icao == "KTRK"
    assert any(abs(f.orographic_vertical_fpm) >= 60.0 for f in wave.frames)
    assert wave.frames[-1].checkride.touchdowns[0].runway_end_id == "29"

    ice = archives["freezing_imc_structural_icing_escape"]
    assert ice.meta.departure_icao == "KPVF" and ice.meta.destination_icao == "KSAC"
    assert max(f.airframe_ice_fraction for f in ice.frames) >= 0.15
    assert any(f.pilot.airframe_icing_detected for f in ice.frames)
    assert ice.frames[-1].airframe_ice_fraction < max(f.airframe_ice_fraction for f in ice.frames)

    turf = archives["o22_columbia_soft_field_turf"]
    assert turf.meta.departure_icao == "O22" and turf.meta.destination_icao == "O22"
    assert any(f.runway_surface == "TURF" for f in turf.frames)
    assert any(f.pilot.field_ops_mode == "SOFT_FIELD" for f in turf.frames)
    assert turf.frames[-1].checkride.touchdowns[0].runway_end_id == "17G"
    assert turf.frames[-1].checkride.shutdown_secured is True


def test_write_and_read_replay_gz_deterministic_and_plain_json_fallback(tmp_path: Path) -> None:
    src = read_replay_gz(REPLAYS_DIR / "imc_vacuum_out_ksjc_ils.flightreplay.json.gz")
    out1 = tmp_path / "a.flightreplay.json.gz"
    out2 = tmp_path / "b.flightreplay.json.gz"
    s1 = write_replay_gz(src, out1)
    s2 = write_replay_gz(src, out2)
    assert s1 == s2
    assert out1.read_bytes() == out2.read_bytes()  # Deterministic mtime=0 gzip output

    # Also verifies read_replay_gz handles uncompressed JSON gracefully
    plain_path = tmp_path / "plain.flightreplay.json"
    plain_path.write_text(src.model_dump_json(), encoding="utf-8")
    loaded_plain = read_replay_gz(plain_path)
    assert loaded_plain.meta.id == src.meta.id
    assert len(loaded_plain.frames) == len(src.frames)


def test_export_replays_cli_subset_and_invalid_scenario_error(tmp_path: Path) -> None:
    mod = _load_export_module()
    manifest = mod.export_replays(
        output_dir=tmp_path,
        scenario_ids=["imc_vacuum_out_ksjc_ils"],
        sample_hz_override=1.0,
    )
    assert len(manifest.replays) == 1
    assert manifest.replays[0].id == "imc_vacuum_out_ksjc_ils"
    assert manifest.replays[0].checkride_passed is True
    assert (tmp_path / "manifest.json").is_file()
    assert (tmp_path / "imc_vacuum_out_ksjc_ils.flightreplay.json.gz").is_file()

    with pytest.raises(ValueError, match="Unknown replay scenario"):
        mod.export_replays(output_dir=tmp_path, scenario_ids=["nonexistent_scenario"])


def test_fastapi_serves_static_replays_manifest_and_archives() -> None:
    app = create_app(initial_scenario="airborne_bay_cruise", auto_run=False)
    with TestClient(app) as client:
        r = client.get("/replays/manifest.json")
        assert r.status_code == 200
        man = ReplayManifest.model_validate(r.json())
        assert {e.id for e in man.replays} == EXPECTED_REPLAY_IDS

        first_file = man.replays[0].file
        r_gz = client.get(f"/replays/{first_file}")
        assert r_gz.status_code == 200
        assert len(r_gz.content) > 1000
