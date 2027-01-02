import { memo, useEffect, useMemo, useRef } from "react";
import { Html, Line } from "@react-three/drei";
import * as THREE from "three";
import type {
  AirportData,
  CameraMode,
  EmergencyFieldData,
  SurfaceContamination,
  SurfaceType,
} from "../types/telemetry";
import {
  M_PER_FT,
  degToRad,
  geoToScenePos,
  shouldShowAirportBadge,
  type AirportBadgeRole,
  type GeoOrigin,
} from "./geo3d";

interface AirportsLayerProps {
  airports: AirportData[];
  emergencyFields: EmergencyFieldData[];
  origin: GeoOrigin;
  aircraftPos: [number, number, number];
  departureIcao: string;
  activeDestinationIcao: string;
  diversionIcao: string | null;
  cameraMode: CameraMode;
  activeTaxiRoute: string[];
  isTaxiPhase: boolean;
  surfaceContamination?: SurfaceContamination;
}

export interface AirportBoxInstance {
  x: number;
  y: number;
  z: number;
  sx: number;
  sy: number;
  sz: number;
  rotY: number;
  colorHex: number;
}

export interface AirportLightInstance {
  x: number;
  y: number;
  z: number;
  radius: number;
  colorHex: number;
}

export interface AirportsBatchData {
  runways: AirportBoxInstance[];
  markings: AirportBoxInstance[];
  lights: AirportLightInstance[];
  emergencyFields: AirportBoxInstance[];
  /** Interleaved [x0, y0, z0, x1, y1, z1, ...] pairs for a single merged LineSegments draw call */
  linePositions: Float32Array;
  /** Interleaved RGB [0..1] colors matching `linePositions` */
  lineColors: Float32Array;
  drawCallCount: number;
}

function runwaySurfaceStyle(
  surface: SurfaceType,
  contam: SurfaceContamination = "DRY"
): { colorHex: number; isTurf: boolean } {
  const isTurf =
    surface === "TURF" ||
    surface === "GRASS" ||
    surface === "GRAVEL" ||
    surface === "DIRT" ||
    surface === "DIRT_LEVEE" ||
    surface === "MEADOW" ||
    surface === "PASTURE" ||
    surface === "AG_FIELD";
  if (contam === "DRY_SNOW" || contam === "COMPACTED_SNOW") {
    return { colorHex: contam === "DRY_SNOW" ? 0xe2e8f0 : 0xcbd5e1, isTurf };
  }
  if (contam === "ICE" || contam === "WET_ICE") {
    return { colorHex: contam === "WET_ICE" ? 0x475569 : 0x64748b, isTurf };
  }
  if (contam === "SLUSH") {
    return { colorHex: 0x475569, isTurf };
  }
  if (contam === "STANDING_WATER" && !isTurf) {
    return { colorHex: 0x0f172a, isTurf: false };
  }
  if (contam === "WET" && !isTurf) {
    return { colorHex: 0x111827, isTurf: false };
  }
  switch (surface) {
    case "TURF":
    case "GRASS":
    case "MEADOW":
    case "PASTURE":
    case "AG_FIELD":
      return { colorHex: 0x166534, isTurf: true };
    case "GRAVEL":
    case "DIRT":
    case "DIRT_LEVEE":
      return { colorHex: 0x785c3a, isTurf: true };
    case "CONCRETE":
      return { colorHex: 0x334155, isTurf: false };
    case "WATER":
      return { colorHex: 0x0d2f4b, isTurf: false };
    case "ASPHALT":
    case "HIGHWAY":
      return { colorHex: 0x1f2937, isTurf: false };
  }
}

/**
 * Pure geometry batcher consolidating all 25 NorCal airports (runways, centerline/edge markings,
 * threshold beacons & PAPI lights, taxiway network, active ILS glideslope corridors, and
 * emergency landing fields) into at most 5 WebGL draw calls (4 InstancedMesh + 1 LineSegments).
 */
export function buildAirportsBatchData(
  airports: AirportData[],
  emergencyFields: EmergencyFieldData[],
  origin: GeoOrigin,
  departureIcao: string,
  activeDestinationIcao: string,
  diversionIcao: string | null,
  surfaceContamination: SurfaceContamination = "DRY"
): AirportsBatchData {
  const runways: AirportBoxInstance[] = [];
  const markings: AirportBoxInstance[] = [];
  const lights: AirportLightInstance[] = [];
  const fieldBoxes: AirportBoxInstance[] = [];
  const linePosArr: number[] = [];
  const lineColArr: number[] = [];

  const pushSegment = (
    x0: number,
    y0: number,
    z0: number,
    x1: number,
    y1: number,
    z1: number,
    r: number,
    g: number,
    b: number
  ) => {
    linePosArr.push(x0, y0, z0, x1, y1, z1);
    lineColArr.push(r, g, b, r, g, b);
  };

  for (const ap of airports) {
    const nodeMap = new Map(ap.nodes.map((n) => [n.id, n]));
    const isDiversion = diversionIcao === ap.icao;
    const isDest = activeDestinationIcao === ap.icao;
    const isDeparture = departureIcao === ap.icao;
    const showIls = isDiversion || isDest || isDeparture;

    for (const rwy of ap.runways) {
      const pA = geoToScenePos(rwy.end_a.lat_deg, rwy.end_a.lon_deg, rwy.end_a.elevation_ft, origin);
      const pB = geoToScenePos(rwy.end_b.lat_deg, rwy.end_b.lon_deg, rwy.end_b.elevation_ft, origin);
      const cx = (pA[0] + pB[0]) * 0.5;
      const cy = (pA[1] + pB[1]) * 0.5 + 0.12;
      const cz = (pA[2] + pB[2]) * 0.5;
      const dx = pB[0] - pA[0];
      const dz = pB[2] - pA[2];
      const fallbackLenM = Number.isFinite(rwy.length_ft) ? rwy.length_ft * M_PER_FT : 750;
      const length = Math.hypot(dx, dz) || fallbackLenM;
      const rawWidthM = Number.isFinite(rwy.width_ft) ? rwy.width_ft * M_PER_FT : 22;
      const width = Math.max(16, Number.isFinite(rawWidthM) ? rawWidthM : 22);
      const rotY = Math.atan2(dx, dz);
      const localContam = showIls ? surfaceContamination : "DRY";
      const surfStyle = runwaySurfaceStyle(rwy.surface, localContam);

      runways.push({
        x: cx,
        y: cy,
        z: cz,
        sx: width,
        sy: 0.3,
        sz: length,
        rotY,
        colorHex: surfStyle.colorHex,
      });

      if (!surfStyle.isTurf) {
        markings.push({
          x: cx,
          y: cy + 0.18,
          z: cz,
          sx: 0.9,
          sy: 0.05,
          sz: length * 0.94,
          rotY,
          colorHex: 0xe2e8f0,
        });
      } else {
        const cosR = Math.cos(rotY);
        const sinR = Math.sin(rotY);
        const halfW = width * 0.48;
        markings.push(
          {
            x: cx - halfW * cosR,
            y: cy + 0.18,
            z: cz + halfW * sinR,
            sx: 0.6,
            sy: 0.06,
            sz: length * 0.96,
            rotY,
            colorHex: 0xf8fafc,
          },
          {
            x: cx + halfW * cosR,
            y: cy + 0.18,
            z: cz - halfW * sinR,
            sx: 0.6,
            sy: 0.06,
            sz: length * 0.96,
            rotY,
            colorHex: 0xf8fafc,
          }
        );
      }

      // Threshold beacons
      lights.push(
        { x: pA[0], y: pA[1] + 0.6, z: pA[2], radius: 2.2, colorHex: 0x34d399 },
        { x: pB[0], y: pB[1] + 0.6, z: pB[2], radius: 2.2, colorHex: 0x34d399 }
      );

      // PAPI 4-light bars & active ILS glideslope corridor rays
      for (const end of [rwy.end_a, rwy.end_b]) {
        if (end.papi) {
          const pPapi = geoToScenePos(end.papi.lat_deg, end.papi.lon_deg, end.elevation_ft, origin);
          const hdgRad = degToRad(end.heading_true_deg);
          const rightE = Math.cos(hdgRad);
          const rightN = -Math.sin(hdgRad);
          for (let k = 0; k < 4; k++) {
            const off = (k - 1.5) * 3.2;
            lights.push({
              x: pPapi[0] + rightE * off,
              y: pPapi[1] + 0.8,
              z: pPapi[2] - rightN * off,
              radius: 1.1,
              colorHex: k < 2 ? 0xfef08a : 0xef4444,
            });
          }
        }
        if (showIls && end.ils) {
          const pThr = geoToScenePos(end.lat_deg, end.lon_deg, end.elevation_ft, origin);
          const hdgRad = degToRad(end.heading_true_deg);
          const distM = 9000;
          const oppEast = -Math.sin(hdgRad) * distM;
          const oppNorth = -Math.cos(hdgRad) * distM;
          const gsDeg = end.ils.glideslope_deg || 3.0;
          const topUp = distM * Math.tan(degToRad(gsDeg));
          // Diversion ILS amber (#fbbf24), active route ILS cyan (#38bdf8)
          const rCol = isDiversion ? 0.984 : 0.22;
          const gCol = isDiversion ? 0.749 : 0.741;
          const bCol = isDiversion ? 0.141 : 0.973;
          // Dashed beam segments (approx 220 m pitch)
          const dashCount = 36;
          for (let d = 0; d < dashCount; d++) {
            if (d % 2 === 1) continue;
            const t0 = d / dashCount;
            const t1 = (d + 0.7) / dashCount;
            pushSegment(
              pThr[0] + oppEast * t0,
              pThr[1] + 6 + topUp * t0,
              pThr[2] - oppNorth * t0,
              pThr[0] + oppEast * t1,
              pThr[1] + 6 + topUp * t1,
              pThr[2] - oppNorth * t1,
              rCol,
              gCol,
              bCol
            );
          }
        }
      }
    }

    // Taxiway yellow centerlines merged into single LineSegments batch
    for (const edge of ap.edges) {
      if (edge.is_runway) continue;
      const nu = nodeMap.get(edge.u);
      const nv = nodeMap.get(edge.v);
      if (!nu || !nv) continue;
      const pu = geoToScenePos(nu.lat_deg, nu.lon_deg, ap.elevation_ft, origin);
      const pv = geoToScenePos(nv.lat_deg, nv.lon_deg, ap.elevation_ft, origin);
      pushSegment(pu[0], pu[1] + 0.25, pu[2], pv[0], pv[1] + 0.25, pv[2], 0.918, 0.702, 0.031);
    }
  }

  for (const ef of emergencyFields) {
    const pos = geoToScenePos(ef.lat_deg, ef.lon_deg, ef.elevation_ft, origin);
    fieldBoxes.push({
      x: pos[0],
      y: pos[1] + 0.2,
      z: pos[2],
      sx: Math.max(30, ef.width_ft * M_PER_FT),
      sy: 0.15,
      sz: ef.length_ft * M_PER_FT,
      rotY: -degToRad(ef.heading_true_deg),
      colorHex: 0x15803d,
    });
  }

  const drawCallCount =
    (runways.length > 0 ? 1 : 0) +
    (markings.length > 0 ? 1 : 0) +
    (lights.length > 0 ? 1 : 0) +
    (fieldBoxes.length > 0 ? 1 : 0) +
    (linePosArr.length > 0 ? 1 : 0);

  return {
    runways,
    markings,
    lights,
    emergencyFields: fieldBoxes,
    linePositions: new Float32Array(linePosArr),
    lineColors: new Float32Array(lineColArr),
    drawCallCount,
  };
}

function BoxInstancedBatch({
  geometry,
  material,
  items,
}: {
  geometry: THREE.BufferGeometry;
  material: THREE.Material;
  items: AirportBoxInstance[];
}) {
  const meshRef = useRef<THREE.InstancedMesh | null>(null);

  useEffect(() => {
    const mesh = meshRef.current;
    if (!mesh || items.length === 0) return;
    const dummy = new THREE.Object3D();
    const color = new THREE.Color();

    for (let i = 0; i < items.length; i++) {
      const it = items[i];
      dummy.position.set(it.x, it.y, it.z);
      dummy.rotation.set(0, it.rotY, 0);
      dummy.scale.set(it.sx, it.sy, it.sz);
      dummy.updateMatrix();
      mesh.setMatrixAt(i, dummy.matrix);
      color.setHex(it.colorHex);
      mesh.setColorAt(i, color);
    }
    mesh.instanceMatrix.needsUpdate = true;
    if (mesh.instanceColor) {
      mesh.instanceColor.needsUpdate = true;
    }
    mesh.computeBoundingSphere();
  }, [items]);

  if (items.length === 0) return null;
  return (
    <instancedMesh
      key={items.length}
      ref={meshRef}
      args={[geometry, material, items.length]}
      receiveShadow
      frustumCulled={false}
    />
  );
}

function LightInstancedBatch({
  geometry,
  material,
  items,
}: {
  geometry: THREE.BufferGeometry;
  material: THREE.Material;
  items: AirportLightInstance[];
}) {
  const meshRef = useRef<THREE.InstancedMesh | null>(null);

  useEffect(() => {
    const mesh = meshRef.current;
    if (!mesh || items.length === 0) return;
    const dummy = new THREE.Object3D();
    const color = new THREE.Color();

    for (let i = 0; i < items.length; i++) {
      const it = items[i];
      dummy.position.set(it.x, it.y, it.z);
      dummy.rotation.set(0, 0, 0);
      dummy.scale.set(it.radius, it.radius, it.radius);
      dummy.updateMatrix();
      mesh.setMatrixAt(i, dummy.matrix);
      color.setHex(it.colorHex);
      mesh.setColorAt(i, color);
    }
    mesh.instanceMatrix.needsUpdate = true;
    if (mesh.instanceColor) {
      mesh.instanceColor.needsUpdate = true;
    }
    mesh.computeBoundingSphere();
  }, [items]);

  if (items.length === 0) return null;
  return (
    <instancedMesh
      key={items.length}
      ref={meshRef}
      args={[geometry, material, items.length]}
      frustumCulled={false}
    />
  );
}

interface StaticAirportsGeometryProps {
  airports: AirportData[];
  emergencyFields: EmergencyFieldData[];
  origin: GeoOrigin;
  departureIcao: string;
  activeDestinationIcao: string;
  diversionIcao: string | null;
  surfaceContamination: SurfaceContamination;
}

const StaticAirportsGeometry = memo(function StaticAirportsGeometry({
  airports,
  emergencyFields,
  origin,
  departureIcao,
  activeDestinationIcao,
  diversionIcao,
  surfaceContamination,
}: StaticAirportsGeometryProps) {
  const geometries = useMemo(() => {
    return {
      unitBox: new THREE.BoxGeometry(1, 1, 1),
      unitSphere: new THREE.SphereGeometry(1, 8, 8),
    };
  }, []);

  const materials = useMemo(() => {
    return {
      runway: new THREE.MeshStandardMaterial({ color: "#ffffff", roughness: 0.86 }),
      marking: new THREE.MeshBasicMaterial({ color: "#ffffff" }),
      light: new THREE.MeshBasicMaterial({ color: "#ffffff" }),
      field: new THREE.MeshStandardMaterial({
        color: "#ffffff",
        emissive: "#14532d",
        emissiveIntensity: 0.4,
        transparent: true,
        opacity: 0.65,
      }),
      lines: new THREE.LineBasicMaterial({
        vertexColors: true,
        transparent: true,
        opacity: 0.78,
        fog: true,
      }),
    };
  }, []);

  useEffect(() => {
    const slick =
      surfaceContamination === "WET" ||
      surfaceContamination === "STANDING_WATER" ||
      surfaceContamination === "ICE" ||
      surfaceContamination === "WET_ICE";
    materials.runway.roughness = slick ? 0.22 : 0.86;
    materials.runway.needsUpdate = true;
  }, [materials, surfaceContamination]);

  const batches = useMemo(() => {
    return buildAirportsBatchData(
      airports,
      emergencyFields,
      origin,
      departureIcao,
      activeDestinationIcao,
      diversionIcao,
      surfaceContamination
    );
  }, [
    airports,
    emergencyFields,
    origin,
    departureIcao,
    activeDestinationIcao,
    diversionIcao,
    surfaceContamination,
  ]);

  const lineGeometry = useMemo(() => {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.BufferAttribute(batches.linePositions, 3));
    geo.setAttribute("color", new THREE.BufferAttribute(batches.lineColors, 3));
    geo.computeBoundingSphere();
    return geo;
  }, [batches]);

  useEffect(() => {
    return () => {
      lineGeometry.dispose();
    };
  }, [lineGeometry]);

  useEffect(() => {
    return () => {
      geometries.unitBox.dispose();
      geometries.unitSphere.dispose();
      materials.runway.dispose();
      materials.marking.dispose();
      materials.light.dispose();
      materials.field.dispose();
      materials.lines.dispose();
    };
  }, [geometries, materials]);

  return (
    <group name="airports-batched-layer">
      <BoxInstancedBatch
        geometry={geometries.unitBox}
        material={materials.runway}
        items={batches.runways}
      />
      <BoxInstancedBatch
        geometry={geometries.unitBox}
        material={materials.marking}
        items={batches.markings}
      />
      <LightInstancedBatch
        geometry={geometries.unitSphere}
        material={materials.light}
        items={batches.lights}
      />
      <BoxInstancedBatch
        geometry={geometries.unitBox}
        material={materials.field}
        items={batches.emergencyFields}
      />
      {batches.linePositions.length > 0 && (
        <lineSegments geometry={lineGeometry} material={materials.lines} frustumCulled={false} />
      )}
    </group>
  );
});

export function AirportsLayer({
  airports,
  emergencyFields,
  origin,
  aircraftPos,
  departureIcao,
  activeDestinationIcao,
  diversionIcao,
  cameraMode,
  activeTaxiRoute,
  isTaxiPhase,
  surfaceContamination = "DRY",
}: AirportsLayerProps) {
  const airportCenters = useMemo(() => {
    return airports.map((ap) => ({
      icao: ap.icao,
      apCenter: geoToScenePos(ap.ref_lat_deg, ap.ref_lon_deg, ap.elevation_ft, origin),
    }));
  }, [airports, origin]);

  const taxiRouteKey = isTaxiPhase ? activeTaxiRoute.join("|") : "";
  const clearedTaxiRibbonPts = useMemo(() => {
    if (!isTaxiPhase || activeTaxiRoute.length < 2) return null;
    let nearestIcao = "";
    let nearestD2 = Infinity;
    for (const { icao, apCenter } of airportCenters) {
      const dx = apCenter[0] - aircraftPos[0];
      const dz = apCenter[2] - aircraftPos[2];
      const d2 = dx * dx + dz * dz;
      if (d2 < nearestD2) {
        nearestD2 = d2;
        nearestIcao = icao;
      }
    }
    const candidateIcaos = [
      nearestIcao,
      diversionIcao,
      activeDestinationIcao,
      departureIcao,
    ].filter((v, idx, arr): v is string => Boolean(v) && arr.indexOf(v) === idx);
    for (const icao of candidateIcaos) {
      const ap = airports.find((a) => a.icao === icao);
      if (!ap) continue;
      const nodeMap = new Map(ap.nodes.map((n) => [n.id, n]));
      const pts: [number, number, number][] = [];
      for (const nid of activeTaxiRoute) {
        const node = nodeMap.get(nid);
        if (!node) continue;
        const p = geoToScenePos(node.lat_deg, node.lon_deg, ap.elevation_ft, origin);
        pts.push([p[0], p[1] + 0.55, p[2]]);
      }
      if (pts.length >= 2) return pts;
    }
    return null;
  }, [
    isTaxiPhase,
    taxiRouteKey,
    activeTaxiRoute,
    airportCenters,
    aircraftPos,
    airports,
    departureIcao,
    activeDestinationIcao,
    diversionIcao,
    origin,
  ]);

  return (
    <group>
      <StaticAirportsGeometry
        airports={airports}
        emergencyFields={emergencyFields}
        origin={origin}
        departureIcao={departureIcao}
        activeDestinationIcao={activeDestinationIcao}
        diversionIcao={diversionIcao}
        surfaceContamination={surfaceContamination}
      />

      {clearedTaxiRibbonPts && (
        <Line
          points={clearedTaxiRibbonPts}
          color="#22d3ee"
          lineWidth={4.0}
          transparent
          opacity={0.95}
        />
      )}

      {airportCenters.map(({ icao, apCenter }) => {
        const isDiversion = diversionIcao === icao;
        const isDest = activeDestinationIcao === icao;
        const isDeparture = departureIcao === icao;
        const role: AirportBadgeRole = isDiversion
          ? "DIVERSION"
          : isDest
            ? "DESTINATION"
            : isDeparture
              ? "DEPARTURE"
              : "NEARBY";
        if (
          !shouldShowAirportBadge({
            airportPos: apCenter,
            aircraftPos,
            role,
            cameraMode,
          })
        ) {
          return null;
        }
        const badgeColor = isDiversion ? "#f59e0b" : isDest ? "#22d3ee" : "#94a3b8";

        return (
          <Html
            key={`${icao}-badge`}
            position={[apCenter[0], apCenter[1] + 85, apCenter[2]]}
            center
            zIndexRange={[10, 0]}
          >
            <div
              style={{
                background: "rgba(10, 15, 28, 0.78)",
                border: `1px solid ${badgeColor}`,
                color: badgeColor,
                padding: "1px 5px",
                borderRadius: 4,
                fontSize: 10,
                lineHeight: "14px",
                fontFamily: "monospace",
                fontWeight: 700,
                whiteSpace: "nowrap",
                pointerEvents: "none",
                userSelect: "none",
                boxShadow: "0 1px 4px rgba(0, 0, 0, 0.45)",
              }}
            >
              {icao}
              {isDiversion ? " (DIV)" : isDest ? " (DST)" : ""}
            </div>
          </Html>
        );
      })}
    </group>
  );
}
