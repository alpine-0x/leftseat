import { memo, useMemo } from "react";
import { Html, Line } from "@react-three/drei";
import type { AirportData, CameraMode, EmergencyFieldData } from "../types/telemetry";
import {
  M_PER_FT,
  degToRad,
  geoToScenePos,
  shouldShowAirportBadge,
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
}

interface StaticAirportsGeometryProps {
  airports: AirportData[];
  emergencyFields: EmergencyFieldData[];
  origin: GeoOrigin;
  departureIcao: string;
  activeDestinationIcao: string;
  diversionIcao: string | null;
}

/**
 * Memoized static 3D geometry for all 25 airports (runways color-coded by surface type,
 * centerlines/boundary markers, thresholds, active ILS corridors, taxiways, and surveyed
 * emergency fields). Isolated from `aircraftPos` so 60 Hz telemetry updates never
 * re-reconcile hundreds of runway/taxiway meshes and lines.
 */
function runwaySurfaceStyle(surface: string): { color: string; roughness: number; isTurf: boolean } {
  const s = surface.toUpperCase();
  if (s === "TURF" || s === "GRASS") {
    return { color: "#166534", roughness: 0.96, isTurf: true };
  }
  if (s === "GRAVEL" || s === "DIRT") {
    return { color: "#785c3a", roughness: 0.94, isTurf: true };
  }
  if (s === "CONCRETE") {
    return { color: "#334155", roughness: 0.82, isTurf: false };
  }
  return { color: "#1f2937", roughness: 0.85, isTurf: false };
}
const StaticAirportsGeometry = memo(function StaticAirportsGeometry({
  airports,
  emergencyFields,
  origin,
  departureIcao,
  activeDestinationIcao,
  diversionIcao,
}: StaticAirportsGeometryProps) {
  const airportMeshes = useMemo(() => {
    return airports.map((ap) => {
      const nodeMap = new Map(ap.nodes.map((n) => [n.id, n]));

      const runways = ap.runways.map((rwy) => {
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
        // Align runway box Z-axis along A->B
        const rotY = Math.atan2(dx, dz);
        const surfStyle = runwaySurfaceStyle(rwy.surface);

        const ilsBeams: { key: string; pts: [number, number, number][] }[] = [];
        for (const end of [rwy.end_a, rwy.end_b]) {
          if (end.ils) {
            const pThr = geoToScenePos(end.lat_deg, end.lon_deg, end.elevation_ft, origin);
            const hdgRad = degToRad(end.heading_true_deg);
            // Back out 9,000 m along reciprocal of approach course rising at glideslope angle
            const distM = 9000;
            const oppEast = -Math.sin(hdgRad) * distM;
            const oppNorth = -Math.cos(hdgRad) * distM;
            const gsDeg = end.ils.glideslope_deg || 3.0;
            const topUp = distM * Math.tan(degToRad(gsDeg));
            ilsBeams.push({
              key: `${ap.icao}-${end.id}-ils`,
              pts: [
                [pThr[0], pThr[1] + 6, pThr[2]],
                [pThr[0] + oppEast, pThr[1] + topUp + 6, pThr[2] - oppNorth],
              ],
            });
          }
        }

        return {
          key: `${ap.icao}-${rwy.id}`,
          center: [cx, cy, cz] as [number, number, number],
          length,
          width,
          rotY,
          surfColor: surfStyle.color,
          surfRoughness: surfStyle.roughness,
          isTurf: surfStyle.isTurf,
          endA: pA,
          endB: pB,
          ilsBeams,
        };
      });

      const taxiSegments = ap.edges
        .filter((e) => !e.is_runway)
        .map((edge, i) => {
          const nu = nodeMap.get(edge.u);
          const nv = nodeMap.get(edge.v);
          if (!nu || !nv) return null;
          const pu = geoToScenePos(nu.lat_deg, nu.lon_deg, ap.elevation_ft, origin);
          const pv = geoToScenePos(nv.lat_deg, nv.lon_deg, ap.elevation_ft, origin);
          return {
            key: `${ap.icao}-twy-${i}`,
            pts: [
              [pu[0], pu[1] + 0.25, pu[2]] as [number, number, number],
              [pv[0], pv[1] + 0.25, pv[2]] as [number, number, number],
            ],
          };
        })
        .filter(Boolean) as { key: string; pts: [number, number, number][] }[];

      return { ap, runways, taxiSegments };
    });
  }, [airports, origin]);

  const fieldMeshes = useMemo(() => {
    return emergencyFields.map((ef) => {
      const pos = geoToScenePos(ef.lat_deg, ef.lon_deg, ef.elevation_ft, origin);
      return {
        ef,
        pos: [pos[0], pos[1] + 0.2, pos[2]] as [number, number, number],
        lengthM: ef.length_ft * M_PER_FT,
        widthM: Math.max(30, ef.width_ft * M_PER_FT),
        rotY: -degToRad(ef.heading_true_deg),
      };
    });
  }, [emergencyFields, origin]);

  return (
    <group>
      {airportMeshes.map(({ ap, runways, taxiSegments }) => {
        const isDiversion = diversionIcao === ap.icao;
        const isDest = activeDestinationIcao === ap.icao;
        const isDeparture = departureIcao === ap.icao;
        const showIls = isDiversion || isDest || isDeparture;

        return (
          <group key={ap.icao}>
            {runways.map((rwy) => (
              <group key={rwy.key}>
                {/* Surface-coded runway mesh (ASPHALT / CONCRETE / TURF / GRAVEL / DIRT) */}
                <mesh position={rwy.center} rotation={[0, rwy.rotY, 0]}>
                  <boxGeometry args={[rwy.width, 0.3, rwy.length]} />
                  <meshStandardMaterial color={rwy.surfColor} roughness={rwy.surfRoughness} />
                </mesh>
                {/* Painted centerline on paved runways, white edge boundary markers on turf/gravel */}
                {!rwy.isTurf ? (
                  <mesh
                    position={[rwy.center[0], rwy.center[1] + 0.18, rwy.center[2]]}
                    rotation={[0, rwy.rotY, 0]}
                  >
                    <boxGeometry args={[0.9, 0.05, rwy.length * 0.94]} />
                    <meshBasicMaterial color="#e2e8f0" />
                  </mesh>
                ) : (
                  <group position={rwy.center} rotation={[0, rwy.rotY, 0]}>
                    <mesh position={[-rwy.width * 0.48, 0.18, 0]}>
                      <boxGeometry args={[0.6, 0.06, rwy.length * 0.96]} />
                      <meshBasicMaterial color="#f8fafc" />
                    </mesh>
                    <mesh position={[rwy.width * 0.48, 0.18, 0]}>
                      <boxGeometry args={[0.6, 0.06, rwy.length * 0.96]} />
                      <meshBasicMaterial color="#f8fafc" />
                    </mesh>
                  </group>
                )}
                {/* Threshold glow beacons */}
                <mesh position={[rwy.endA[0], rwy.endA[1] + 0.6, rwy.endA[2]]}>
                  <sphereGeometry args={[2.2, 8, 8]} />
                  <meshBasicMaterial color="#34d399" />
                </mesh>
                <mesh position={[rwy.endB[0], rwy.endB[1] + 0.6, rwy.endB[2]]}>
                  <sphereGeometry args={[2.2, 8, 8]} />
                  <meshBasicMaterial color="#34d399" />
                </mesh>
                {/* Active airport ILS glideslope corridor beams (fog-aware, culled for non-active airports) */}
                {showIls &&
                  rwy.ilsBeams.map((beam) => (
                    <Line
                      key={beam.key}
                      points={beam.pts}
                      color={isDiversion ? "#fbbf24" : "#38bdf8"}
                      lineWidth={2}
                      dashed
                      dashSize={140}
                      gapSize={80}
                      transparent
                      opacity={0.7}
                      fog
                    />
                  ))}
              </group>
            ))}

            {taxiSegments.map((seg) => (
              <Line
                key={seg.key}
                points={seg.pts}
                color="#eab308"
                lineWidth={1.5}
                transparent
                opacity={0.75}
                fog
              />
            ))}
          </group>
        );
      })}

      {/* Tagged off-airport emergency landing fields */}
      {fieldMeshes.map(({ ef, pos, lengthM, widthM, rotY }) => (
        <mesh key={ef.id} position={pos} rotation={[0, rotY, 0]}>
          <boxGeometry args={[widthM, 0.15, lengthM]} />
          <meshStandardMaterial
            color="#15803d"
            emissive="#14532d"
            emissiveIntensity={0.4}
            transparent
            opacity={0.65}
          />
        </mesh>
      ))}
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
}: AirportsLayerProps) {
  const airportCenters = useMemo(() => {
    return airports.map((ap) => ({
      icao: ap.icao,
      apCenter: geoToScenePos(ap.ref_lat_deg, ap.ref_lon_deg, ap.elevation_ft, origin),
    }));
  }, [airports, origin]);

  // Phase 11: Glowing cyan 3D cleared taxiway ribbon over the airport the aircraft is currently on
  const clearedTaxiRibbonPts = useMemo(() => {
    if (!isTaxiPhase || activeTaxiRoute.length < 2) return null;
    // Order airports by proximity to aircraftPos so XC arrival / diversion TaxiToParking
    // never matches the departure airport (all 25 airports share standard node IDs like A_2, PARK_1).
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
  }, [isTaxiPhase, activeTaxiRoute, airportCenters, aircraftPos, airports, departureIcao, activeDestinationIcao, diversionIcao, origin]);

  return (
    <group>
      <StaticAirportsGeometry
        airports={airports}
        emergencyFields={emergencyFields}
        origin={origin}
        departureIcao={departureIcao}
        activeDestinationIcao={activeDestinationIcao}
        diversionIcao={diversionIcao}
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

      {/* Lightweight distance-culled screen-space airport ICAO badges (no runaway distanceFactor scaling) */}
      {airportCenters.map(({ icao, apCenter }) => {
        const isDiversion = diversionIcao === icao;
        const isDest = activeDestinationIcao === icao;
        const isDeparture = departureIcao === icao;
        if (
          !shouldShowAirportBadge(
            apCenter,
            aircraftPos,
            isDest,
            isDiversion,
            isDeparture,
            cameraMode
          )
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
