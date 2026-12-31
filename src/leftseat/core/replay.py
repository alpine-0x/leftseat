"""Serializable `.flightreplay.json.gz` archive & manifest schemas for static 3D Replay Mode."""

from __future__ import annotations

import gzip
import json
from pathlib import Path
from typing import Any

from pydantic import BaseModel, Field

from leftseat.core.telemetry import FlightTelemetryFrame


class ReplayHighlight(BaseModel):
    """Timestamped narrative bookmark displayed on the Replay timeline scrubber."""

    sim_time_s: float
    label: str
    kind: str = "milestone"  # "milestone" | "warning" | "emergency" | "recovery" | "success"


class ReplayMetadata(BaseModel):
    """Curated flight summary stored inside each `.flightreplay.json.gz` archive."""

    id: str
    title: str
    subtitle: str
    description: str
    category: str = "Nominal"
    departure_icao: str
    destination_icao: str
    departure_runway: str
    destination_runway: str
    duration_s: float
    sample_hz: float
    frame_count: int
    seed: int
    outcome: str
    checkride_passed: bool
    checkride_score: float
    highlights: list[ReplayHighlight] = Field(default_factory=list)


class FlightReplayArchive(BaseModel):
    """Self-contained static replay payload consumed by the GitHub Pages 3D Replay Player."""

    format_version: str = "2.0"
    meta: ReplayMetadata
    world: dict[str, Any]
    frames: list[FlightTelemetryFrame] = Field(default_factory=list)


class ReplayManifestEntry(BaseModel):
    """Index entry in `replays/manifest.json` for fast replay catalog browsing."""

    id: str
    title: str
    subtitle: str
    description: str
    category: str
    file: str
    size_bytes: int
    duration_s: float
    frame_count: int
    departure_icao: str
    destination_icao: str
    outcome: str
    checkride_passed: bool
    checkride_score: float


class ReplayManifest(BaseModel):
    """Static catalog listing all exported `.flightreplay.json.gz` recordings."""

    format_version: str = "2.0"
    generated_at_utc: str
    replays: list[ReplayManifestEntry] = Field(default_factory=list)


def write_replay_gz(archive: FlightReplayArchive, output_path: Path, compresslevel: int = 9) -> int:
    """Serialize `archive` to a deterministic gzipped `.flightreplay.json.gz` file."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    # Compact JSON (no extraneous whitespace) maximizes gzip compression ratio
    raw_bytes = json.dumps(
        archive.model_dump(mode="json"),
        separators=(",", ":"),
        ensure_ascii=False,
    ).encode("utf-8")
    with output_path.open("wb") as fh:
        with gzip.GzipFile(
            filename="",
            mode="wb",
            fileobj=fh,
            compresslevel=compresslevel,
            mtime=0,
        ) as gz:
            gz.write(raw_bytes)
    return output_path.stat().st_size


def read_replay_gz(input_path: Path) -> FlightReplayArchive:
    """Load and validate a `.flightreplay.json.gz` (or plain `.json`) replay archive."""
    raw = input_path.read_bytes()
    if len(raw) >= 2 and raw[0] == 0x1F and raw[1] == 0x8B:
        text = gzip.decompress(raw).decode("utf-8")
    else:
        text = raw.decode("utf-8")
    return FlightReplayArchive.model_validate_json(text)
