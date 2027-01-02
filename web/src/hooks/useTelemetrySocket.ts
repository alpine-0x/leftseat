import { useLiveTransport, type LiveTransportMode } from "./useLiveTransport";

export type { LiveTransportKind, LiveTransportMode, LiveTransportState } from "./useLiveTransport";
export type TelemetrySocketMode = "enabled" | "disabled";

export function useTelemetrySocket(mode: TelemetrySocketMode = "enabled") {
  const transportMode: LiveTransportMode = mode === "enabled" ? "live" : "disabled";
  return useLiveTransport(transportMode, "server");
}
