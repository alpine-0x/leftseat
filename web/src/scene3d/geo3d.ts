/**
 * Geodetic <-> Three.js local ENU coordinate transforms and Phase 8 terrain/obstacle helpers.
 * Three.js frame: X = East (m), Y = Up (m), Z = -North (m).
 */

import {
  OBSTACLE_KINDS,
  type AirportData,
  type AirspaceShelfData,
  type CameraMode,
  type HoldingPatternData,
  type ObstacleKind,
  type TerrainPatchData,
  type VerticalObstacleData,
} from "../types/telemetry";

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

/** Zero-GC variant writing [x, y, z] into a Float32Array at `offset`. */
export function geoToScenePosInto(
  latDeg: number,
  lonDeg: number,
  altMslFt: number,
  origin: GeoOrigin,
  out: Float32Array,
  offset: number
): void {
  const dLat = degToRad(latDeg - origin.lat_deg);
  const dLon = degToRad(lonDeg - origin.lon_deg);
  const cosLat = Math.cos(degToRad(origin.lat_deg));
  out[offset] = dLon * EARTH_RADIUS_M * cosLat;
  out[offset + 1] = altMslFt * M_PER_FT;
  out[offset + 2] = -(dLat * EARTH_RADIUS_M);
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

/** Read elevation (ft MSL) for `(row, col)` of a `TerrainPatchData` (supports flat Int16Array & nested arrays). */
export function getPatchCellElevationFt(
  patch: TerrainPatchData,
  row: number,
  col: number
): number {
  if (patch.elev_ft_flat && patch.elev_ft_flat.length > 0) {
    return patch.elev_ft_flat[row * patch.n_lon + col] ?? 0;
  }
  return patch.elev_ft[row]?.[col] ?? 0;
}

/** Decode water occupancy for `(row, col)` of a `TerrainPatchData`. */
export function isPatchCellWater(
  patch: TerrainPatchData,
  row: number,
  col: number
): boolean {
  if (patch.water_mask_bits && patch.water_mask_bits.length > 0) {
    const idx = row * patch.n_lon + col;
    const byteVal = patch.water_mask_bits[idx >>> 3] ?? 0;
    return (byteVal & (0x80 >>> (idx & 7))) !== 0;
  }
  const maskRow = patch.water_mask_rows?.[row];
  if (maskRow && col < maskRow.length) {
    return maskRow.charCodeAt(col) === 49; // '1'
  }
  const elev = getPatchCellElevationFt(patch, row, col);
  return elev <= 0.5;
}

/** Bilinearly sample terrain elevation (ft MSL) from a `TerrainPatchData` at `(latDeg, lonDeg)`. */
export function samplePatchElevationFt(
  patch: TerrainPatchData,
  latDeg: number,
  lonDeg: number
): number {
  const nLat = patch.n_lat;
  const nLon = patch.n_lon;
  if (nLat < 2 || nLon < 2) {
    return getPatchCellElevationFt(patch, 0, 0);
  }
  const latSpan = patch.lat_max_deg - patch.lat_min_deg;
  const lonSpan = patch.lon_max_deg - patch.lon_min_deg;
  const u =
    latSpan > 1e-9
      ? Math.max(0, Math.min(nLat - 1, ((latDeg - patch.lat_min_deg) / latSpan) * (nLat - 1)))
      : 0;
  const v =
    lonSpan > 1e-9
      ? Math.max(0, Math.min(nLon - 1, ((lonDeg - patch.lon_min_deg) / lonSpan) * (nLon - 1)))
      : 0;
  const i0 = Math.floor(u);
  const j0 = Math.floor(v);
  const i1 = Math.min(nLat - 1, i0 + 1);
  const j1 = Math.min(nLon - 1, j0 + 1);
  const fu = u - i0;
  const fv = v - j0;
  const z00 = getPatchCellElevationFt(patch, i0, j0);
  const z01 = getPatchCellElevationFt(patch, i0, j1);
  const z10 = getPatchCellElevationFt(patch, i1, j0);
  const z11 = getPatchCellElevationFt(patch, i1, j1);
  return (
    z00 * (1 - fu) * (1 - fv) +
    z01 * (1 - fu) * fv +
    z10 * fu * (1 - fv) +
    z11 * fu * fv
  );
}

export interface LatLonBox {
  latMinDeg: number;
  latMaxDeg: number;
  lonMinDeg: number;
  lonMaxDeg: number;
}

/**
 * Return true if a regional terrain quad `bounds` lies strictly
 * inside the high-resolution interior of any local LOD patch (inset by `insetCells`).
 */
export function isRegionalQuadCoveredByLocalPatches(
  bounds: LatLonBox,
  localPatches: TerrainPatchData[],
  insetCells: number = 2
): boolean {
  for (const lp of localPatches) {
    const dLat = (lp.lat_max_deg - lp.lat_min_deg) / Math.max(1, lp.n_lat - 1);
    const dLon = (lp.lon_max_deg - lp.lon_min_deg) / Math.max(1, lp.n_lon - 1);
    const padLat = dLat * insetCells;
    const padLon = dLon * insetCells;
    if (
      bounds.latMinDeg >= lp.lat_min_deg + padLat &&
      bounds.latMaxDeg <= lp.lat_max_deg - padLat &&
      bounds.lonMinDeg >= lp.lon_min_deg + padLon &&
      bounds.lonMaxDeg <= lp.lon_max_deg - padLon
    ) {
      return true;
    }
  }
  return false;
}

export type TerrainVertexSurface = "LAND" | "WATER";

/**
 * Water-mask and slope-aware biome RGB color in [0..1] for Phase 8 real DEM rendering.
 * Renders alpine lakes (Lake Tahoe at 6,225 ft MSL) in deep sapphire blue, Pacific/Bay in
 * marine blue, dry Delta/valley floors in fertile green, and steep Sierra cliffs in granite/snow.
 */
export function terrainVertexColor(
  elevFt: number,
  surface: TerrainVertexSurface,
  slopeRad: number = 0
): [number, number, number] {
  if (surface === "WATER") {
    // High-altitude alpine lake (Lake Tahoe ~6,225 ft) vs coastal ocean/bay
    if (elevFt > 1000.0) {
      return [0.06, 0.28, 0.52];
    }
    if (elevFt > 100.0) {
      return [0.08, 0.30, 0.48];
    }
    return [0.07, 0.22, 0.36];
  }

  let r: number;
  let g: number;
  let b: number;
  if (elevFt <= 120.0) {
    // Bayshore, Delta agricultural islands, Central Valley floor
    r = 0.23;
    g = 0.38;
    b = 0.22;
  } else if (elevFt <= 900.0) {
    // Coastal & Sierra lower foothills
    r = 0.31;
    g = 0.43;
    b = 0.25;
  } else if (elevFt <= 2600.0) {
    // Santa Cruz ridges, Diablo Range, chaparral
    r = 0.36;
    g = 0.40;
    b = 0.25;
  } else if (elevFt <= 5600.0) {
    // Sierra timber & pine belt
    r = 0.28;
    g = 0.36;
    b = 0.26;
  } else if (elevFt <= 7800.0) {
    // Sub-alpine granite & timberline (Tahoe rim)
    r = 0.46;
    g = 0.46;
    b = 0.44;
  } else {
    // High Sierra crest & snowfields (> 7,800 ft)
    r = 0.72;
    g = 0.75;
    b = 0.80;
  }

  // Blend exposed granite rock on steep slopes (> 16 deg)
  const steepBlend = Math.max(0, Math.min(1, (slopeRad - 0.28) / 0.38));
  if (steepBlend > 0) {
    const rockR = elevFt > 6500 ? 0.56 : 0.45;
    const rockG = elevFt > 6500 ? 0.55 : 0.43;
    const rockB = elevFt > 6500 ? 0.54 : 0.39;
    r = r * (1 - steepBlend) + rockR * steepBlend;
    g = g * (1 - steepBlend) + rockG * steepBlend;
    b = b * (1 - steepBlend) + rockB * steepBlend;
  }

  return [r, g, b];
}

/**
 * Compute dynamic 3D Tower Camera eye-point from the nearest airport's Control Tower cab
 * (or CTAF pattern viewpoint at non-towered fields).
 */
export function selectNearestTowerEyePos(
  aircraftPos: [number, number, number],
  airports: AirportData[],
  obstacles: VerticalObstacleData[],
  origin: GeoOrigin,
  fallbackElevFt: number = 0
): [number, number, number] {
  const [ax, , az] = aircraftPos;
  let nearestAp: AirportData | null = null;
  let bestDist2 = Infinity;

  for (const ap of airports) {
    const [px, , pz] = geoToScenePos(ap.ref_lat_deg, ap.ref_lon_deg, ap.elevation_ft, origin);
    const dx = px - ax;
    const dz = pz - az;
    const d2 = dx * dx + dz * dz;
    if (d2 < bestDist2) {
      bestDist2 = d2;
      nearestAp = ap;
    }
  }

  if (nearestAp) {
    const tower = obstacles.find(
      (o) =>
        o.kind === "TOWER" &&
        o.airport_icao?.toUpperCase() === nearestAp!.icao.toUpperCase()
    );
    if (tower) {
      // Place camera eye cleanly above the tower cab & roof obstruction beacon (+16 ft)
      const cabAltFt = tower.base_elev_ft + tower.height_agl_ft + 16.0;
      return geoToScenePos(tower.lat_deg, tower.lon_deg, cabAltFt, origin);
    }
    // Non-towered CTAF airport: elevated viewpoint abeam midfield ramp
    const [rx, ry, rz] = geoToScenePos(
      nearestAp.ref_lat_deg,
      nearestAp.ref_lon_deg,
      nearestAp.elevation_ft,
      origin
    );
    return [rx + 140, ry + 32, rz - 80];
  }

  return [160, fallbackElevFt * M_PER_FT + 35.0, -90];
}

/** Partition charted 3D obstacles by `kind` for GPU-instanced rendering. */
export function groupObstaclesByKind(
  obstacles: VerticalObstacleData[]
): Record<ObstacleKind, VerticalObstacleData[]> {
  const groups = {} as Record<ObstacleKind, VerticalObstacleData[]>;
  for (const kind of OBSTACLE_KINDS) {
    groups[kind] = [];
  }
  for (const obs of obstacles) {
    groups[obs.kind].push(obs);
  }
  return groups;
}

export type AirportBadgeRole = "DESTINATION" | "DIVERSION" | "DEPARTURE" | "NEARBY";

export interface AirportBadgeVisibilityOptions {
  airportPos: [number, number, number];
  aircraftPos: [number, number, number];
  role?: AirportBadgeRole;
  cameraMode?: CameraMode;
  nearbyRadiusM?: number;
  activeRadiusM?: number;
}

/**
 * Decide whether to render an airport ICAO screen-space badge based on horizontal distance
 * from the aircraft. Keeps nearby fields and active departure/destination/diversion airports
 * labeled while culling far-away non-active airports so mountain horizons stay unobstructed.
 * In `orbit` mode, expands culling radii so theater-wide Bay/Sierra panoramas show regional labels.
 */
export function shouldShowAirportBadge(opts: AirportBadgeVisibilityOptions): boolean {
  const {
    airportPos,
    aircraftPos,
    role = "NEARBY",
    cameraMode = "chase",
    nearbyRadiusM = 14000,
    activeRadiusM = 45000,
  } = opts;
  const horizDistM = Math.hypot(
    airportPos[0] - aircraftPos[0],
    airportPos[2] - aircraftPos[2]
  );
  const effectiveNearbyM = cameraMode === "orbit" ? nearbyRadiusM * 2.25 : nearbyRadiusM;
  const effectiveActiveM = cameraMode === "orbit" ? activeRadiusM * 2.0 : activeRadiusM;
  if (role !== "NEARBY") {
    return horizDistM <= effectiveActiveM;
  }
  return horizDistM <= effectiveNearbyM;
}

export type TrafficBadgePriority = "INTRUDER" | "NORMAL";

export interface TrafficBadgeVisibilityOptions {
  targetPos: [number, number, number];
  aircraftPos: [number, number, number];
  priority?: TrafficBadgePriority;
  maxRadiusM?: number;
}

/**
 * Decide whether to render an ADS-B traffic callsign `<Html>` badge.
 * Runway intruders are always labeled; normal airborne traffic is culled beyond `maxRadiusM`
 * so distant traffic across the 400 km theater does not clutter the horizon.
 */
export function shouldShowTrafficBadge(opts: TrafficBadgeVisibilityOptions): boolean {
  const {
    targetPos,
    aircraftPos,
    priority = "NORMAL",
    maxRadiusM = 25000,
  } = opts;
  if (priority === "INTRUDER") return true;
  const horizDistM = Math.hypot(
    targetPos[0] - aircraftPos[0],
    targetPos[2] - aircraftPos[2]
  );
  return horizDistM <= maxRadiusM;
}

/**
 * Compute elevation (ft MSL) for rendering the 3D reachable glide-footprint ring cleanly
 * above the aircraft's local terrain (works from sea-level KPAO to 10,500 ft Sierra passes
 * without burying the ring underground on cross-country mountain arrivals).
 */
export function computeGlideRingElevFt(
  localGroundElevFt: number,
  aircraftAltMslFt: number
): number {
  const minRingFt = localGroundElevFt + 65;
  return Math.max(minRingFt, Math.min(localGroundElevFt + 280, aircraftAltMslFt - 120));
}

export interface AirspaceShelfGeometryXZ {
  /** Closed outer boundary loop `[x, z][]` (last point equals first point). */
  outerLoop: [number, number][];
  /** Optional closed inner cutout loop `[x, z][]` for full-360° annular rings. */
  innerLoop: [number, number][] | null;
}

/**
 * Build scene-space `[x=East, z=-North]` horizontal perimeter rings for a 3D charted airspace shelf
 * (geodetic polygon, full cylinder/annulus, or azimuth wedge sector with 0°/360° wraparound).
 */
export function buildAirspaceShelfGeometryXZ(
  shelf: AirspaceShelfData,
  origin: GeoOrigin,
  arcSteps: number = 48
): AirspaceShelfGeometryXZ {
  if (shelf.polygon_latlon && shelf.polygon_latlon.length >= 3) {
    const pts: [number, number][] = shelf.polygon_latlon.map(([lat, lon]) => {
      const [x, , z] = geoToScenePos(lat, lon, 0, origin);
      return [x, z];
    });
    pts.push([pts[0][0], pts[0][1]]);
    return { outerLoop: pts, innerLoop: null };
  }

  const [cx, , cz] = geoToScenePos(shelf.center_lat_deg, shelf.center_lon_deg, 0, origin);
  const rOutM = Math.max(100, shelf.outer_radius_nm * M_PER_NM);
  const rInM = Math.max(0, shelf.inner_radius_nm * M_PER_NM);

  const hasAz =
    shelf.azimuth_start_deg !== null &&
    shelf.azimuth_start_deg !== undefined &&
    shelf.azimuth_end_deg !== null &&
    shelf.azimuth_end_deg !== undefined;

  if (!hasAz) {
    // Full 360° cylinder or concentric annular ring
    const steps = Math.max(16, arcSteps);
    const outerLoop: [number, number][] = [];
    for (let i = 0; i <= steps; i++) {
      const brg = degToRad((i / steps) * 360.0);
      outerLoop.push([cx + Math.sin(brg) * rOutM, cz - Math.cos(brg) * rOutM]);
    }
    let innerLoop: [number, number][] | null = null;
    if (rInM > 50.0) {
      innerLoop = [];
      for (let i = 0; i <= steps; i++) {
        const brg = degToRad((i / steps) * 360.0);
        innerLoop.push([cx + Math.sin(brg) * rInM, cz - Math.cos(brg) * rInM]);
      }
    }
    return { outerLoop, innerLoop };
  }

  // Azimuth sector wedge from azimuth_start_deg clockwise to azimuth_end_deg (handles wraparound)
  const startDeg = ((shelf.azimuth_start_deg! % 360) + 360) % 360;
  const endDeg = ((shelf.azimuth_end_deg! % 360) + 360) % 360;
  let spanDeg = endDeg - startDeg;
  if (spanDeg <= 0) spanDeg += 360.0;
  const steps = Math.max(8, Math.round((spanDeg / 360.0) * Math.max(24, arcSteps)));

  const loop: [number, number][] = [];
  // Outer arc clockwise
  for (let i = 0; i <= steps; i++) {
    const brg = degToRad(startDeg + (i / steps) * spanDeg);
    loop.push([cx + Math.sin(brg) * rOutM, cz - Math.cos(brg) * rOutM]);
  }
  if (rInM > 50.0) {
    // Inner arc counter-clockwise back to start
    for (let i = steps; i >= 0; i--) {
      const brg = degToRad(startDeg + (i / steps) * spanDeg);
      loop.push([cx + Math.sin(brg) * rInM, cz - Math.cos(brg) * rInM]);
    }
  } else {
    loop.push([cx, cz]);
  }
  loop.push([loop[0][0], loop[0][1]]);
  return { outerLoop: loop, innerLoop: null };
}

/**
 * Build a closed 3D scene-space racetrack `[x, y, z][]` for a published FAA AIM 5-3-8
 * standard (RIGHT) or non-standard (LEFT) holding pattern at `hold.min_alt_msl_ft`.
 */
export function buildHoldingRacetrackPoints(
  hold: HoldingPatternData,
  origin: GeoOrigin,
  tasKt: number = 90.0
): [number, number, number][] {
  const [fx, fy, fz] = geoToScenePos(
    hold.fix_lat_deg,
    hold.fix_lon_deg,
    hold.min_alt_msl_ft,
    origin
  );
  const inRad = degToRad(hold.inbound_course_true_deg);
  // Inbound unit vector in Three.js XZ (East=+X, North=-Z)
  const inX = Math.sin(inRad);
  const inZ = -Math.cos(inRad);
  // Right-hand perpendicular to inbound course
  const rightX = Math.cos(inRad);
  const rightZ = Math.sin(inRad);
  const turnSign = hold.turn_direction === "LEFT" ? -1.0 : 1.0;

  const tasMps = Math.max(30.0, tasKt * 0.514444);
  // Standard-rate 3 deg/s turn radius R = v / omega
  const turnRadiusM = tasMps / degToRad(3.0);
  const legLenM =
    hold.leg_length_nm && hold.leg_length_nm > 0.2
      ? hold.leg_length_nm * M_PER_NM
      : Math.max(1500.0, tasMps * Math.max(30.0, hold.leg_time_s));

  // Holding fix is at the end of the inbound leg; outbound turn center is offset perpendicular by R
  const fixTurnCx = fx + turnSign * turnRadiusM * rightX;
  const fixTurnCz = fz + turnSign * turnRadiusM * rightZ;
  const farTurnCx = fixTurnCx - legLenM * inX;
  const farTurnCz = fixTurnCz - legLenM * inZ;

  const pts: [number, number, number][] = [];
  const arcN = 18;
  // 1. Outbound turn semicircle around fixTurnC (from fix side -> outbound side)
  for (let i = 0; i <= arcN; i++) {
    const th = (i / arcN) * Math.PI;
    const dx = -turnSign * Math.cos(th) * turnRadiusM * rightX + Math.sin(th) * turnRadiusM * inX;
    const dz = -turnSign * Math.cos(th) * turnRadiusM * rightZ + Math.sin(th) * turnRadiusM * inZ;
    pts.push([fixTurnCx + dx, fy, fixTurnCz + dz]);
  }
  // 2. Inbound turn semicircle around farTurnC (from outbound side -> inbound side)
  for (let i = 0; i <= arcN; i++) {
    const th = (i / arcN) * Math.PI;
    const dx = turnSign * Math.cos(th) * turnRadiusM * rightX - Math.sin(th) * turnRadiusM * inX;
    const dz = turnSign * Math.cos(th) * turnRadiusM * rightZ - Math.sin(th) * turnRadiusM * inZ;
    pts.push([farTurnCx + dx, fy, farTurnCz + dz]);
  }
  // Close racetrack back to holding fix
  pts.push([pts[0][0], fy, pts[0][2]]);
  return pts;
}
