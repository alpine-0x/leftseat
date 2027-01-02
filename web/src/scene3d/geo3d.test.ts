import { describe, expect, it } from "vitest";
import * as THREE from "three";
import type {
  AirportData,
  AirspaceShelfData,
  HoldingPatternData,
  TerrainPatchData,
  VerticalObstacleData,
} from "../types/telemetry";
import { buildAirportsBatchData } from "./AirportsLayer";
import {
  M_PER_FT,
  M_PER_NM,
  attitudeToEulerYXZ,
  buildAirspaceShelfGeometryXZ,
  buildHoldingRacetrackPoints,
  computeGlideRingElevFt,
  geoToScenePos,
  groupObstaclesByKind,
  isPatchCellWater,
  isRegionalQuadCoveredByLocalPatches,
  samplePatchElevationFt,
  selectNearestTowerEyePos,
  shouldShowAirportBadge,
  shouldShowTrafficBadge,
  terrainVertexColor,
} from "./geo3d";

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

  it("decodes Dual-LOD terrain water masks and shades alpine lakes, dry Delta, and Sierra cliffs", () => {
    const patch: TerrainPatchData = {
      id: "local_ktvl",
      lod: "local",
      lat_min_deg: 38.8,
      lat_max_deg: 39.2,
      lon_min_deg: -120.2,
      lon_max_deg: -119.8,
      n_lat: 2,
      n_lon: 2,
      elev_ft: [
        [-15, 6225],
        [3500, 9200],
      ],
      water_mask_rows: ["01", "00"],
    };

    // Sub-sea-level Delta farmland (-15 ft) with mask '0' stays DRY; Lake Tahoe (6,225 ft) with mask '1' is WATER!
    expect(isPatchCellWater(patch, 0, 0)).toBe(false);
    expect(isPatchCellWater(patch, 0, 1)).toBe(true);
    expect(isPatchCellWater(patch, 1, 1)).toBe(false);

    // Legacy fallback without water_mask_rows falls back to <= 0.5 ft
    const legacyPatch: TerrainPatchData = { ...patch, water_mask_rows: undefined };
    expect(isPatchCellWater(legacyPatch, 0, 0)).toBe(true);
    expect(isPatchCellWater(legacyPatch, 0, 1)).toBe(false);

    // Alpine lake (Lake Tahoe) is vibrant deep blue (b > r, b > g)
    const [tr, tg, tb] = terrainVertexColor(6225, "WATER", 0);
    expect(tb).toBeGreaterThan(tg);
    expect(tb).toBeGreaterThan(tr);

    // Dry valley floor is green (g > r, g > b)
    const [dr, dg, db] = terrainVertexColor(-15, "LAND", 0);
    expect(dg).toBeGreaterThan(dr);
    expect(dg).toBeGreaterThan(db);

    // Steep Sierra cliff blends granite rock color
    const [fr, fg, fb] = terrainVertexColor(8500, "LAND", 0);
    const [sr, sg, sb] = terrainVertexColor(8500, "LAND", 0.75);
    expect(sr).toBeLessThan(fr);
    expect(sg).toBeLessThan(fg);
    expect(sb).toBeLessThan(fb);
  });

  it("tracks dynamic tower camera from nearest airport 3D Control Tower cab or CTAF fallback", () => {
    const airports: AirportData[] = [
      {
        icao: "KPAO",
        name: "Palo Alto",
        ref_lat_deg: 37.4611,
        ref_lon_deg: -122.115,
        elevation_ft: 4,
        nodes: [],
        edges: [],
        runways: [],
      },
      {
        icao: "KSFO",
        name: "San Francisco",
        ref_lat_deg: 37.6188,
        ref_lon_deg: -122.3754,
        elevation_ft: 13,
        nodes: [],
        edges: [],
        runways: [],
      },
      {
        icao: "KTVL",
        name: "Lake Tahoe",
        ref_lat_deg: 38.8939,
        ref_lon_deg: -119.9953,
        elevation_ft: 6268,
        nodes: [],
        edges: [],
        runways: [],
      },
    ];
    const obstacles: VerticalObstacleData[] = [
      {
        id: "KSFO_TOWER",
        kind: "TOWER",
        name: "KSFO Control Tower",
        lat_deg: 37.6195,
        lon_deg: -122.376,
        base_elev_ft: 13,
        height_agl_ft: 190,
        width_m: 14,
        depth_m: 14,
        heading_true_deg: 298,
        lit_beacon: true,
        airport_icao: "KSFO",
      },
      {
        id: "SF_SALESFORCE",
        kind: "SKYSCRAPER",
        name: "Salesforce Tower",
        lat_deg: 37.7897,
        lon_deg: -122.3969,
        base_elev_ft: 30,
        height_agl_ft: 1070,
        width_m: 56,
        depth_m: 56,
        heading_true_deg: 0,
        lit_beacon: true,
      },
    ];

    // Aircraft near KSFO -> snaps above KSFO Control Tower cab & beacon (~219 ft MSL)
    const sfoAc = geoToScenePos(37.62, -122.375, 500, origin);
    const sfoEye = selectNearestTowerEyePos(sfoAc, airports, obstacles, origin, 4);
    expect(sfoEye[1]).toBeCloseTo((13 + 190 + 16) * M_PER_FT, 1);

    // Aircraft near non-towered KTVL -> uses elevated CTAF viewpoint above 6,268 ft MSL
    const tvlAc = geoToScenePos(38.895, -119.995, 7000, origin);
    const tvlEye = selectNearestTowerEyePos(tvlAc, airports, obstacles, origin, 4);
    expect(tvlEye[1]).toBeCloseTo(6268 * M_PER_FT + 32, 1);

    const grouped = groupObstaclesByKind(obstacles);
    expect(grouped.TOWER.length).toBe(1);
    expect(grouped.SKYSCRAPER.length).toBe(1);
    expect(grouped.BRIDGE.length).toBe(0);
  });

  it("samples Dual-LOD patch elevation bilinearly and masks covered regional quads to prevent valley burial", () => {
    const localKtvl: TerrainPatchData = {
      id: "local_ktvl",
      lod: "local",
      lat_min_deg: 38.75,
      lat_max_deg: 39.03,
      lon_min_deg: -120.16,
      lon_max_deg: -119.84,
      n_lat: 11,
      n_lon: 11,
      elev_ft: Array.from({ length: 11 }, (_, r) =>
        Array.from({ length: 11 }, (_, c) => 6000 + r * 20 + c * 10)
      ),
    };

    // Exact midpoint bilinear interpolation: r=5, c=5 -> 6000 + 100 + 50 = 6150 ft
    expect(samplePatchElevationFt(localKtvl, 38.89, -120.0)).toBeCloseTo(6150, 3);

    // Coarse regional quad strictly inside local_ktvl interior -> MUST be masked out!
    expect(
      isRegionalQuadCoveredByLocalPatches(
        { latMinDeg: 38.84, latMaxDeg: 38.87, lonMinDeg: -120.02, lonMaxDeg: -119.98 },
        [localKtvl],
        2
      )
    ).toBe(true);

    // Coarse regional quad straddling the outer border or outside -> MUST NOT be masked out!
    expect(
      isRegionalQuadCoveredByLocalPatches(
        { latMinDeg: 38.74, latMaxDeg: 38.78, lonMinDeg: -120.02, lonMaxDeg: -119.98 },
        [localKtvl],
        2
      )
    ).toBe(false);
    expect(
      isRegionalQuadCoveredByLocalPatches(
        { latMinDeg: 37.45, latMaxDeg: 37.48, lonMinDeg: -122.15, lonMaxDeg: -122.10 },
        [localKtvl],
        2
      )
    ).toBe(false);
  });

  it("culls far-away non-active airport badges while keeping nearby, active route, and orbit-panorama badges visible", () => {
    const acPos: [number, number, number] = [0, 1900, 0];

    // Parked / close to local airport (< 14 km): visible
    expect(shouldShowAirportBadge({ airportPos: [150, 780, -80], aircraftPos: acPos })).toBe(true);
    expect(shouldShowAirportBadge({ airportPos: [12000, 0, 0], aircraftPos: acPos })).toBe(true);

    // Distant non-active airports (e.g. KTRK ~35 km or KRNO ~55 km from Tahoe): culled cleanly in chase
    expect(shouldShowAirportBadge({ airportPos: [0, 1800, -35000], aircraftPos: acPos })).toBe(false);
    expect(shouldShowAirportBadge({ airportPos: [20000, 1345, -52000], aircraftPos: acPos })).toBe(false);

    // Approaching active destination, diversion, or recent departure (e.g. KSFO 22.7 km away): visible
    expect(
      shouldShowAirportBadge({ airportPos: [0, 1910, -38000], aircraftPos: acPos, role: "DESTINATION" })
    ).toBe(true);
    expect(
      shouldShowAirportBadge({ airportPos: [30000, 100, -25000], aircraftPos: acPos, role: "DIVERSION" })
    ).toBe(true);
    expect(
      shouldShowAirportBadge({ airportPos: [-20000, 4, 11000], aircraftPos: acPos, role: "DEPARTURE" })
    ).toBe(true);

    // Cross-state departure/destination > 45 km away in chase: culled until closer to keep horizon clean
    expect(
      shouldShowAirportBadge({ airportPos: [150000, 1910, -160000], aircraftPos: acPos, role: "DESTINATION" })
    ).toBe(false);
    expect(
      shouldShowAirportBadge({
        airportPos: [-75000, 780, 0],
        aircraftPos: acPos,
        role: "DEPARTURE",
        cameraMode: "chase",
      })
    ).toBe(false);

    // Orbit mode widens regional panorama range (e.g. 26 km Bay Area airport visible in orbit, > 40 km still culled)
    expect(
      shouldShowAirportBadge({
        airportPos: [26000, 10, 0],
        aircraftPos: acPos,
        role: "NEARBY",
        cameraMode: "orbit",
      })
    ).toBe(true);
    expect(
      shouldShowAirportBadge({
        airportPos: [40000, 10, 0],
        aircraftPos: acPos,
        role: "NEARBY",
        cameraMode: "orbit",
      })
    ).toBe(false);
  });

  it("culls distant non-intruder ADS-B traffic badges while always labeling runway intruders", () => {
    const acPos: [number, number, number] = [0, 300, 0];

    // Nearby traffic (< 25 km): visible
    expect(
      shouldShowTrafficBadge({ targetPos: [8000, 300, -4000], aircraftPos: acPos, priority: "NORMAL" })
    ).toBe(true);
    // Distant traffic across theater (> 25 km): culled
    expect(
      shouldShowTrafficBadge({ targetPos: [32000, 1500, -12000], aircraftPos: acPos, priority: "NORMAL" })
    ).toBe(false);
    // Runway intruder: always visible even at extreme distances
    expect(
      shouldShowTrafficBadge({ targetPos: [60000, 10, 0], aircraftPos: acPos, priority: "INTRUDER" })
    ).toBe(true);
    expect(
      shouldShowTrafficBadge({ targetPos: [50, 2, -20], aircraftPos: acPos, priority: "INTRUDER" })
    ).toBe(true);
  });

  it("computes 3D glide-footprint ring elevation above local terrain across sea-level and Sierra passes", () => {
    // Sea-level Bay cruise at 3,500 ft over 4 ft terrain -> floats 280 ft above ground
    expect(computeGlideRingElevFt(4, 3500)).toBeCloseTo(284, 3);
    // Cross-country KSFO (13 ft origin) arriving over 7,000 ft Sierra crest at 10,500 ft -> floats at 7,280 ft, NOT buried underground!
    expect(computeGlideRingElevFt(7000, 10500)).toBeCloseTo(7280, 3);
    // Lake Tahoe water ditching at 7,600 ft over 6,225 ft lake -> floats at 6,505 ft
    expect(computeGlideRingElevFt(6225, 7600)).toBeCloseTo(6505, 3);
    // Low final at 6,350 ft over 6,268 ft KTVL -> clamped at localGround + 65 ft (6,333 ft)
    expect(computeGlideRingElevFt(6268, 6350)).toBeCloseTo(6333, 3);
  });

  it("builds closed 3D airspace perimeter rings for full annuli, wraparound sectors, and polygons", () => {
    const annular: AirspaceShelfData = {
      id: "SFO_B_4000_OUTER",
      name: "SFO Outer",
      airspace_class: "B",
      floor_msl_ft: 4000,
      ceiling_msl_ft: 10000,
      center_lat_deg: origin.lat_deg,
      center_lon_deg: origin.lon_deg,
      inner_radius_nm: 15,
      outer_radius_nm: 20,
    };
    const annGeo = buildAirspaceShelfGeometryXZ(annular, origin, 32);
    expect(annGeo.outerLoop.length).toBe(33);
    expect(annGeo.innerLoop?.length).toBe(33);
    // First and last points match (closed loop) and sit at 20 nm / 15 nm radius
    expect(Math.hypot(annGeo.outerLoop[0][0], annGeo.outerLoop[0][1])).toBeCloseTo(20 * M_PER_NM, 0);
    expect(Math.hypot(annGeo.innerLoop![0][0], annGeo.innerLoop![0][1])).toBeCloseTo(15 * M_PER_NM, 0);
    expect(annGeo.outerLoop[0][0]).toBeCloseTo(annGeo.outerLoop[annGeo.outerLoop.length - 1][0], 3);

    const wrapSector: AirspaceShelfData = {
      id: "SFO_B_1500_BAY_N",
      name: "Bay North",
      airspace_class: "B",
      floor_msl_ft: 1500,
      ceiling_msl_ft: 10000,
      center_lat_deg: origin.lat_deg,
      center_lon_deg: origin.lon_deg,
      inner_radius_nm: 7,
      outer_radius_nm: 10,
      azimuth_start_deg: 270,
      azimuth_end_deg: 115,
    };
    const secGeo = buildAirspaceShelfGeometryXZ(wrapSector, origin, 36);
    expect(secGeo.innerLoop).toBeNull();
    expect(secGeo.outerLoop.length).toBeGreaterThan(20);
    expect(secGeo.outerLoop[0][0]).toBeCloseTo(secGeo.outerLoop[secGeo.outerLoop.length - 1][0], 3);

    const poly: AirspaceShelfData = {
      id: "R-2531",
      name: "Restricted",
      airspace_class: "RESTRICTED",
      floor_msl_ft: 0,
      ceiling_msl_ft: 6000,
      center_lat_deg: 37.638,
      center_lon_deg: -121.503,
      inner_radius_nm: 0,
      outer_radius_nm: 0,
      polygon_latlon: [
        [37.61, -121.54],
        [37.67, -121.54],
        [37.67, -121.46],
        [37.61, -121.46],
      ],
    };
    const polyGeo = buildAirspaceShelfGeometryXZ(poly, origin);
    expect(polyGeo.outerLoop.length).toBe(5);
    expect(polyGeo.outerLoop[0][0]).toBeCloseTo(polyGeo.outerLoop[4][0], 5);
  });

  it("builds symmetric RIGHT vs LEFT FAA holding pattern 3D racetracks at published holding altitude", () => {
    const rightHold: HoldingPatternData = {
      fix_name: "MAHAF",
      fix_lat_deg: origin.lat_deg,
      fix_lon_deg: origin.lon_deg,
      inbound_course_true_deg: 360,
      inbound_course_mag_deg: 347,
      turn_direction: "RIGHT",
      leg_time_s: 60,
      min_alt_msl_ft: 3000,
      nav_source: "GPS",
    };
    const leftHold: HoldingPatternData = { ...rightHold, turn_direction: "LEFT" };
    const rPts = buildHoldingRacetrackPoints(rightHold, origin, 90);
    const lPts = buildHoldingRacetrackPoints(leftHold, origin, 90);

    expect(rPts.length).toBeGreaterThan(30);
    // Closed loop at exact 3,000 ft MSL altitude
    expect(rPts[0][1]).toBeCloseTo(3000 * M_PER_FT, 2);
    expect(rPts[0][0]).toBeCloseTo(rPts[rPts.length - 1][0], 3);
    expect(rPts[0][2]).toBeCloseTo(rPts[rPts.length - 1][2], 3);

    // RIGHT hold on 360 inbound extends East (+X); LEFT hold extends West (-X)
    const maxRightX = Math.max(...rPts.map((p) => p[0]));
    const minLeftX = Math.min(...lPts.map((p) => p[0]));
    expect(maxRightX).toBeGreaterThan(1000);
    expect(minLeftX).toBeLessThan(-1000);
    expect(maxRightX).toBeCloseTo(-minLeftX, 2);
  });

  it("reads binary LSWB flat Int16Array terrain & MSB-first bitmask and batches 25 airports into <= 5 draw calls", () => {
    const flatPatch: TerrainPatchData = {
      id: "binary_ktvl",
      lod: "local",
      lat_min_deg: 38.8,
      lat_max_deg: 39.2,
      lon_min_deg: -120.2,
      lon_max_deg: -119.8,
      n_lat: 2,
      n_lon: 2,
      elev_ft: [],
      elev_ft_flat: new Int16Array([-15, 6225, 3500, 9200]),
      water_mask_bits: new Uint8Array([0b01000000]),
    };
    expect(isPatchCellWater(flatPatch, 0, 0)).toBe(false);
    expect(isPatchCellWater(flatPatch, 0, 1)).toBe(true);
    expect(samplePatchElevationFt(flatPatch, 39.0, -120.0)).toBeCloseTo(4727.5, 2);

    const syntheticAirports: AirportData[] = Array.from({ length: 25 }, (_, idx) => ({
      icao: `AP${String(idx).padStart(2, "0")}`,
      name: `Airport ${idx}`,
      ref_lat_deg: 37.4 + idx * 0.05,
      ref_lon_deg: -122.1,
      elevation_ft: 10,
      nodes: [
        { id: "N1", node_type: "TAXIWAY", lat_deg: 37.4, lon_deg: -122.1, heading_deg: null, name: "A", runway_id: null },
        { id: "N2", node_type: "TAXIWAY", lat_deg: 37.401, lon_deg: -122.101, heading_deg: null, name: "A", runway_id: null },
      ],
      edges: [{ u: "N1", v: "N2", name: "A", width_m: 12, is_runway: false }],
      runways: [
        {
          id: "13/31",
          length_ft: 2500,
          width_ft: 70,
          surface: idx % 3 === 0 ? "TURF" : "ASPHALT",
          end_a: {
            id: "13",
            lat_deg: 37.402,
            lon_deg: -122.102,
            elevation_ft: 10,
            heading_true_deg: 143,
            heading_mag_deg: 130,
            papi: { lat_deg: 37.4018, lon_deg: -122.1018, glidepath_deg: 3.0 },
          },
          end_b: {
            id: "31",
            lat_deg: 37.398,
            lon_deg: -122.098,
            elevation_ft: 10,
            heading_true_deg: 323,
            heading_mag_deg: 310,
            ils: { ident: "IPAO", freq_mhz: 110.9, course_true_deg: 323, glideslope_deg: 3.0 },
          },
        },
      ],
    }));

    const batch = buildAirportsBatchData(
      syntheticAirports,
      [
        {
          id: "EF1",
          name: "Field 1",
          lat_deg: 37.5,
          lon_deg: -122.2,
          elevation_ft: 5,
          heading_true_deg: 310,
          length_ft: 2000,
          width_ft: 100,
          surface: "TURF",
        },
      ],
      origin,
      "AP00",
      "AP01",
      null
    );

    expect(batch.drawCallCount).toBe(5);
    expect(batch.runways.length).toBe(25);
    expect(batch.lights.length).toBeGreaterThan(100);
    expect(batch.linePositions.length).toBeGreaterThan(0);
  });
});
