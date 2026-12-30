/**
 * Geodetic <-> Three.js local ENU coordinate transforms.
 * Three.js frame: X = East (m), Y = Up (m), Z = -North (m).
 */

export const M_PER_FT = 0.3048;
export const M_PER_NM = 1852.0;
const EARTH_RADIUS_M = 6378137.0;

export interface GeoOrigin {
  lat_deg: number;
  lon_deg: number;
}

export function degToRad(deg: number): number {
  return (deg * Math.PI) / 180.0;
}

/** Convert (lat, lon, alt_msl_ft) to Three.js [x=East, y=Up, z=-North] in meters. */
export function geoToScenePos(
  latDeg: number,
  lonDeg: number,
  altMslFt: number,
  origin: GeoOrigin
): [number, number, number] {
  const dLat = degToRad(latDeg - origin.lat_deg);
  const dLon = degToRad(lonDeg - origin.lon_deg);
  const cosLat = Math.cos(degToRad(origin.lat_deg));
  const eastM = dLon * EARTH_RADIUS_M * cosLat;
  const northM = dLat * EARTH_RADIUS_M;
  const upM = altMslFt * M_PER_FT;
  return [eastM, upM, -northM];
}

/**
 * Convert aircraft aviation attitude (true heading, pitch, roll in degrees)
 * to Three.js Euler angles [rx, ry, rz] with rotation order "YXZ" for a model
 * whose nose points along -Z, right wing along +X, and dorsal up along +Y.
 */
export function attitudeToEulerYXZ(
  headingTrueDeg: number,
  pitchDeg: number,
  rollDeg: number
): [number, number, number] {
  return [degToRad(pitchDeg), -degToRad(headingTrueDeg), -degToRad(rollDeg)];
}
