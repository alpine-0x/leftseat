import type { FlightTelemetryFrame, MissionOutcome, WorldData } from "./telemetry";

export const REPLAY_HIGHLIGHT_KINDS = [
  "milestone",
  "warning",
  "emergency",
  "recovery",
  "success",
] as const;
export type ReplayHighlightKind = (typeof REPLAY_HIGHLIGHT_KINDS)[number];

export interface ReplayHighlight {
  sim_time_s: number;
  label: string;
  kind: ReplayHighlightKind;
}

export interface ReplayMetadata {
  id: string;
  title: string;
  subtitle: string;
  description: string;
  category: string;
  departure_icao: string;
  destination_icao: string;
  departure_runway: string;
  destination_runway: string;
  duration_s: number;
  sample_hz: number;
  frame_count: number;
  seed: number;
  outcome: MissionOutcome;
  checkride_passed: boolean;
  checkride_score: number;
  highlights: ReplayHighlight[];
}

export interface FlightReplayArchive {
  format_version: string;
  meta: ReplayMetadata;
  world: WorldData;
  frames: FlightTelemetryFrame[];
  /** Keyframe carry-forward index mapping frame index -> latest frame index with TLV tail */
  keyframeIndex?: Int32Array;
}

export interface ReplayManifestEntry {
  id: string;
  title: string;
  subtitle: string;
  description: string;
  category: string;
  file: string;
  size_bytes: number;
  duration_s: number;
  frame_count: number;
  departure_icao: string;
  destination_icao: string;
  outcome: MissionOutcome;
  checkride_passed: boolean;
  checkride_score: number;
}

export interface ReplayManifest {
  format_version: string;
  generated_at_utc: string;
  generated_epoch_s?: number;
  replays: ReplayManifestEntry[];
}
