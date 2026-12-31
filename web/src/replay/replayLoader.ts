import {
  decodeLsmnManifest,
  decodeLsrbArchive,
} from "../protocol/binaryCodec";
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
 * Decompress (if gzip magic bytes `0x1f 0x8b` are present) and decode an `LSRB` v4
 * `.flightreplay.bin.gz` binary replay archive with keyframe carry-forward.
 */
export async function decodeReplayArrayBuffer(buffer: ArrayBuffer): Promise<FlightReplayArchive> {
  if (buffer.byteLength === 0) {
    throw new Error("Replay file is empty.");
  }
  return decodeLsrbArchive(buffer);
}

export async function fetchReplayManifest(baseUrl?: string): Promise<ReplayManifest> {
  const url = resolveReplayAssetUrl("replays/manifest.bin", baseUrl);
  const res = await fetch(url);
  if (!res.ok) {
    throw new Error(`Failed to fetch replay manifest (${res.status} ${res.statusText})`);
  }
  const buf = await res.arrayBuffer();
  return decodeLsmnManifest(buf);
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
