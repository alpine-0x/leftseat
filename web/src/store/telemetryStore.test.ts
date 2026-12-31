import { describe, expect, it, vi } from "vitest";
import { LSFB_HEADER_BYTES, LSRB_PROTOCOL_VERSION, decodeLsfbFrame } from "../protocol/binaryCodec";
import { MAX_TRAIL_POINTS, S, TelemetryStore, U } from "./telemetryStore";

function makeMinimalLsfb(simTimeS: number, scenarioIndex = 0, faultsMask = 0): Uint8Array {
  const buf = new Uint8Array(LSFB_HEADER_BYTES);
  const v = new DataView(buf.buffer);
  buf[0] = 0x4c;
  buf[1] = 0x53;
  buf[2] = 0x46;
  buf[3] = 0x42;
  v.setUint16(0x004, LSRB_PROTOCOL_VERSION, true);
  v.setFloat64(0x008, simTimeS, true);
  v.setFloat64(0x010, 37.46 + simTimeS * 0.0001, true);
  v.setFloat64(0x018, -122.11, true);
  v.setFloat32(0x020, 1000 + simTimeS, true);
  v.setUint32(0x0a4, faultsMask, true);
  v.setUint16(0x1b8, scenarioIndex, true);
  return buf;
}

describe("TelemetryStore (Zero-GC)", () => {
  it("reuses typed arrays & liveFrame identity across 500 frames without growing unbounded trail", () => {
    const store = new TelemetryStore();
    const initialFrameRef = store.liveFrame;
    const initialInstRef = store.liveFrame.instruments;
    const initialPilotRef = store.liveFrame.pilot;

    for (let i = 0; i < MAX_TRAIL_POINTS + 250; i++) {
      const pkt = makeMinimalLsfb(i * 0.5, 0, 0);
      decodeLsfbFrame(pkt, store, 0, true);
      store.commitBinaryFrame(i * 16);
    }

    expect(store.liveFrame).toBe(initialFrameRef);
    expect(store.liveFrame.instruments).toBe(initialInstRef);
    expect(store.liveFrame.pilot).toBe(initialPilotRef);
    expect(store.trailCount).toBe(MAX_TRAIL_POINTS);
    expect(store.trailHead).toBe(250);
    expect(store.scalars[S.SIM_TIME_S]).toBeCloseTo((MAX_TRAIL_POINTS + 249) * 0.5, 4);
  });

  it("throttles continuous React panel notifications while firing immediately on discrete fault/scenario changes", () => {
    const store = new TelemetryStore();
    const listener = vi.fn();
    store.subscribePanel(listener);

    // Frame 0 at t=0ms -> initial notify
    decodeLsfbFrame(makeMinimalLsfb(0.0, 0, 0), store, 0, true);
    store.commitBinaryFrame(100);
    expect(listener).toHaveBeenCalledTimes(1);

    // Continuous frames within 80 ms throttle window -> suppressed
    decodeLsfbFrame(makeMinimalLsfb(0.5, 0, 0), store, 0, true);
    store.commitBinaryFrame(116);
    decodeLsfbFrame(makeMinimalLsfb(1.0, 0, 0), store, 0, true);
    store.commitBinaryFrame(132);
    expect(listener).toHaveBeenCalledTimes(1);

    // Beyond 80 ms window -> fires
    decodeLsfbFrame(makeMinimalLsfb(1.5, 0, 0), store, 0, true);
    store.commitBinaryFrame(190);
    expect(listener).toHaveBeenCalledTimes(2);

    // Discrete fault change within 16ms -> fires immediately
    decodeLsfbFrame(makeMinimalLsfb(1.6, 0, 1 << 21), store, 0, true);
    store.commitBinaryFrame(206);
    expect(listener).toHaveBeenCalledTimes(3);
    expect(store.uints[U.ACTIVE_FAULTS_MASK]).toBe(1 << 21);

    // Scenario index change resets trail and fires immediately
    decodeLsfbFrame(makeMinimalLsfb(0.0, 1, 0), store, 0, true);
    store.commitBinaryFrame(220);
    expect(listener).toHaveBeenCalledTimes(4);
    expect(store.trailCount).toBe(1);
  });
});
