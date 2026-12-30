import type { FlightReplayArchive, ReplayManifest } from "../types/replay";

/**
 * Join Vite `BASE_URL` (e.g. "./", "/", or "/leftseat/") with a relative asset path cleanly.
 */
export function resolveReplayAssetUrl(relativePath: string, baseUrl?: string): string {
  const rawBase = baseUrl ?? import.meta.env.BASE_URL ?? "./";
  const normalizedBase = rawBase.endsWith("/") ? rawBase : `${rawBase}/`;
  const cleanRel = relativePath.replace(/^\/+/, "");
  return `${normalizedBase}${cleanRel}`;
}

/**
 * Decompress (if gzip magic bytes `0x1f 0x8b` are present) and validate a `.flightreplay.json.gz`
 * or plain `.flightreplay.json` buffer. Handles both raw gzipped responses (e.g. GitHub Pages)
 * and transparently auto-decompressed HTTP responses.
 */
export async function decodeReplayArrayBuffer(buffer: ArrayBuffer): Promise<FlightReplayArchive> {
  const bytes = new Uint8Array(buffer);
  if (bytes.byteLength === 0) {
    throw new Error("Replay file is empty.");
  }

  let jsonText: string;
  const isGzip = bytes.byteLength >= 2 && bytes[0] === 0x1f && bytes[1] === 0x8b;
  if (isGzip) {
    if (typeof DecompressionStream === "undefined") {
      throw new Error("Browser does not support DecompressionStream('gzip') for .flightreplay.json.gz.");
    }
    const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
    jsonText = await new Response(stream).text();
  } else {
    jsonText = new TextDecoder("utf-8").decode(bytes);
  }

  let parsed: unknown;
  try {
    parsed = JSON.parse(jsonText);
  } catch (err) {
    throw new Error(`Invalid replay JSON: ${err instanceof Error ? err.message : String(err)}`);
  }

  if (
    !parsed ||
    typeof parsed !== "object" ||
    !("meta" in parsed) ||
    !("world" in parsed) ||
    !("frames" in parsed) ||
    !Array.isArray((parsed as FlightReplayArchive).frames)
  ) {
    throw new Error("Invalid FlightReplayArchive structure (missing meta, world, or frames).");
  }

  const candidate = parsed as Record<string, unknown>;
  const meta = candidate.meta as Record<string, unknown> | null;
  const world = candidate.world as Record<string, unknown> | null;
  const frames = candidate.frames as unknown[];

  if (!meta || typeof meta !== "object" || typeof meta.id !== "string" || !meta.id) {
    throw new Error("Invalid FlightReplayArchive metadata (missing meta.id).");
  }
  if (
    !world ||
    typeof world !== "object" ||
    !world.origin ||
    typeof world.origin !== "object" ||
    !Array.isArray(world.airports) ||
    !world.flight_plan ||
    typeof world.flight_plan !== "object"
  ) {
    throw new Error("Invalid FlightReplayArchive world payload (missing origin, airports, or flight_plan).");
  }
  if (frames.length === 0) {
    throw new Error("FlightReplayArchive contains zero telemetry frames.");
  }

  const firstFrame = frames[0] as Record<string, unknown> | null;
  if (
    !firstFrame ||
    typeof firstFrame !== "object" ||
    typeof firstFrame.sim_time_s !== "number" ||
    !firstFrame.instruments ||
    typeof firstFrame.instruments !== "object" ||
    !firstFrame.actuators ||
    typeof firstFrame.actuators !== "object" ||
    !firstFrame.pilot ||
    typeof firstFrame.pilot !== "object" ||
    !firstFrame.checkride ||
    typeof firstFrame.checkride !== "object" ||
    !firstFrame.active_faults ||
    typeof firstFrame.active_faults !== "object"
  ) {
    throw new Error("Invalid FlightReplayArchive telemetry frame structure.");
  }

  if (!Array.isArray(meta.highlights)) {
    meta.highlights = [];
  }

  return parsed as FlightReplayArchive;
}

export async function fetchReplayManifest(baseUrl?: string): Promise<ReplayManifest> {
  const url = resolveReplayAssetUrl("replays/manifest.json", baseUrl);
  const res = await fetch(url);
  if (!res.ok) {
    throw new Error(`Failed to fetch replay manifest (${res.status} ${res.statusText})`);
  }
  const data = (await res.json()) as ReplayManifest;
  if (!data || !Array.isArray(data.replays)) {
    throw new Error("Malformed replay manifest.json");
  }
  return data;
}

export async function fetchReplayArchive(
  fileName: string,
  baseUrl?: string
): Promise<FlightReplayArchive> {
  const url = resolveReplayAssetUrl(`replays/${fileName}`, baseUrl);
  const res = await fetch(url);
  if (!res.ok) {
    throw new Error(`Failed to fetch replay '${fileName}' (${res.status} ${res.statusText})`);
  }
  const buf = await res.arrayBuffer();
  return decodeReplayArrayBuffer(buf);
}
