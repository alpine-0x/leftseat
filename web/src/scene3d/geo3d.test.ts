import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { M_PER_FT, attitudeToEulerYXZ, geoToScenePos } from "./geo3d";

describe("geo3d coordinate and attitude transforms", () => {
  const origin = { lat_deg: 37.4611, lon_deg: -122.115 };

  it("maps origin at sea level to (0, 0, 0)", () => {
    const [x, y, z] = geoToScenePos(origin.lat_deg, origin.lon_deg, 0, origin);
    expect(x).toBeCloseTo(0, 6);
    expect(y).toBeCloseTo(0, 6);
    expect(z).toBeCloseTo(0, 6);
  });

  it("maps north to -Z, east to +X, and altitude ft to +Y meters", () => {
    const [x, y, z] = geoToScenePos(origin.lat_deg + 0.01, origin.lon_deg + 0.01, 1000, origin);
    expect(x).toBeGreaterThan(800);
    expect(x).toBeLessThan(950);
    expect(z).toBeLessThan(-1050);
    expect(z).toBeGreaterThan(-1150);
    expect(y).toBeCloseTo(1000 * M_PER_FT, 3);
  });

  it("orients nose (-Z) along true heading, nose-up +pitch, and right-wing-down +roll", () => {
    // Heading 090 (East) -> nose (0,0,-1) points along +X
    const [rxE, ryE, rzE] = attitudeToEulerYXZ(90, 0, 0);
    const noseE = new THREE.Vector3(0, 0, -1).applyEuler(new THREE.Euler(rxE, ryE, rzE, "YXZ"));
    expect(noseE.x).toBeCloseTo(1, 5);
    expect(noseE.y).toBeCloseTo(0, 5);
    expect(noseE.z).toBeCloseTo(0, 5);

    // Pitch +15 deg facing North -> nose tilts UP (+Y)
    const [rxP, ryP, rzP] = attitudeToEulerYXZ(0, 15, 0);
    const noseP = new THREE.Vector3(0, 0, -1).applyEuler(new THREE.Euler(rxP, ryP, rzP, "YXZ"));
    expect(noseP.y).toBeGreaterThan(0.25);

    // Roll +30 deg (right bank) facing North -> right wing (+X) tilts DOWN (-Y)
    const [rxR, ryR, rzR] = attitudeToEulerYXZ(0, 0, 30);
    const rightWing = new THREE.Vector3(1, 0, 0).applyEuler(new THREE.Euler(rxR, ryR, rzR, "YXZ"));
    expect(rightWing.y).toBeCloseTo(-0.5, 4);
  });
});
