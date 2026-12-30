import { describe, expect, it } from "vitest";
import { applyDeadzone } from "./useManualControls";

describe("applyDeadzone", () => {
  it("zeroes inputs inside deadzone and rescales smoothly to +-1", () => {
    expect(applyDeadzone(0.03, 0.06)).toBe(0);
    expect(applyDeadzone(-0.06, 0.06)).toBe(0);
    expect(applyDeadzone(1.0, 0.06)).toBeCloseTo(1.0, 6);
    expect(applyDeadzone(-1.0, 0.06)).toBeCloseTo(-1.0, 6);
    expect(applyDeadzone(0.53, 0.06)).toBeCloseTo(0.5, 5);
  });
});
