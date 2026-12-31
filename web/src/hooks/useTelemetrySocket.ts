import { useLiveTransport } from "./useLiveTransport";

export type { LiveTransportKind, LiveTransportState } from "./useLiveTransport";

export function useTelemetrySocket(enabled = true) {
  return useLiveTransport(enabled, "server");
}
