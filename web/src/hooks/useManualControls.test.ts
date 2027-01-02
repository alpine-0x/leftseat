import { describe, expect, it } from "vitest";
import { LSCB_PACKET_BYTES, encodeLscbCommand } from "../protocol/binaryCodec";
import { manualPayloadToLscb } from "./useLiveTransport";
import { applyDeadzone } from "./useManualControls";

describe("applyDeadzone & manual LSCB mapping", () => {
  it("zeroes inputs inside deadzone and rescales smoothly to +-1", () => {
    expect(applyDeadzone(0.03, 0.06)).toBe(0);
    expect(applyDeadzone(-0.06, 0.06)).toBe(0);
    expect(applyDeadzone(1.0, 0.06)).toBeCloseTo(1.0, 6);
    expect(applyDeadzone(-1.0, 0.06)).toBeCloseTo(-1.0, 6);
    expect(applyDeadzone(0.53, 0.06)).toBeCloseTo(0.5, 5);
  });

  it("maps manual cockpit payloads into exact 64-byte LSCB packets", () => {
    const cmd = manualPayloadToLscb({
      takeover: true,
      aileron: -0.5,
      throttle: 0.75,
      flaps_detent_deg: 20,
      parking_brake: false,
      esp_enabled: true,
      fuel_selector: "LEFT",
      magneto_switch: "BOTH",
    });
    const pkt = encodeLscbCommand(cmd);
    expect(pkt.byteLength).toBe(LSCB_PACKET_BYTES);
    const view = new DataView(pkt.buffer);
    expect(view.getInt16(0x10, true)).toBe(-5000);
    expect(view.getUint16(0x1c, true)).toBe(7500);
    expect(pkt[0x30]).toBe(20);
    expect(pkt[0x31]).toBe(1); // LEFT
    expect(pkt[0x32]).toBe(3); // BOTH
    expect(pkt[0x34]).toBe(1); // takeover_flag
    expect(pkt[0x07]).toBe(1); // esp_enabled
  });
});
