import { useMemo } from "react";
import { Html, Line } from "@react-three/drei";
import type { AirportData, EmergencyFieldData } from "../types/telemetry";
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
  activeDestinationIcao: string;
  diversionIcao: string | null;
}

export function AirportsLayer({
  airports,
  emergencyFields,
  origin,
  aircraftPos,
  activeDestinationIcao,
  diversionIcao,
}: AirportsLayerProps) {
  const airportMeshes = useMemo(() => {
    return airports.map((ap) => {
      const apCenter = geoToScenePos(ap.ref_lat_deg, ap.ref_lon_deg, ap.elevation_ft, origin);
      const nodeMap = new Map(ap.nodes.map((n) => [n.id, n]));

      const runways = ap.runways.map((rwy) => {
        const pA = geoToScenePos(rwy.end_a.lat_deg, rwy.end_a.lon_deg, rwy.end_a.elevation_ft, origin);
        const pB = geoToScenePos(rwy.end_b.lat_deg, rwy.end_b.lon_deg, rwy.end_b.elevation_ft, origin);
        const cx = (pA[0] + pB[0]) * 0.5;
        const cy = (pA[1] + pB[1]) * 0.5 + 0.12;
        const cz = (pA[2] + pB[2]) * 0.5;
        const dx = pB[0] - pA[0];
        const dz = pB[2] - pA[2];
        const fallbackLenM =
          rwy.length_m ?? (Number.isFinite(rwy.length_ft) ? rwy.length_ft * M_PER_FT : 750);
        const length = Math.hypot(dx, dz) || fallbackLenM;
        const rawWidthM =
          rwy.width_m ?? (Number.isFinite(rwy.width_ft) ? rwy.width_ft * M_PER_FT : 22);
        const width = Math.max(16, Number.isFinite(rawWidthM) ? rawWidthM : 22);
        // Align runway box Z-axis along A->B
        const rotY = Math.atan2(dx, dz);

        const ilsBeams: { key: string; pts: [number, number, number][] }[] = [];
        for (const end of [rwy.end_a, rwy.end_b]) {
          if (end.ils) {
            const pThr = geoToScenePos(end.lat_deg, end.lon_deg, end.elevation_ft, origin);
            const hdgRad = degToRad(end.heading_true_deg);
            // Back out 9,000 m along reciprocal of approach course rising at glideslope angle
            const distM = 9000;
            const oppEast = -Math.sin(hdgRad) * distM;
            const oppNorth = -Math.cos(hdgRad) * distM;
            const gsDeg = end.ils.glideslope_deg ?? end.ils.gs_deg ?? 3.0;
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
          key: `${ap.icao}-${rwy.id || rwy.name || `${rwy.end_a.id}-${rwy.end_b.id}`}`,
          center: [cx, cy, cz] as [number, number, number],
          length,
          width,
          rotY,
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

      return { ap, apCenter, runways, taxiSegments };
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
      {airportMeshes.map(({ ap, apCenter, runways, taxiSegments }) => {
        const isDiversion = diversionIcao === ap.icao;
        const isDest = activeDestinationIcao === ap.icao;
        const badgeColor = isDiversion ? "#f59e0b" : isDest ? "#22d3ee" : "#94a3b8";
        const showBadge = shouldShowAirportBadge(apCenter, aircraftPos, isDest, isDiversion);

        return (
          <group key={ap.icao}>
            {runways.map((rwy) => (
              <group key={rwy.key}>
                {/* Asphalt runway surface */}
                <mesh position={rwy.center} rotation={[0, rwy.rotY, 0]}>
                  <boxGeometry args={[rwy.width, 0.3, rwy.length]} />
                  <meshStandardMaterial color="#1f2937" roughness={0.85} />
                </mesh>
                {/* White centerline */}
                <mesh
                  position={[rwy.center[0], rwy.center[1] + 0.18, rwy.center[2]]}
                  rotation={[0, rwy.rotY, 0]}
                >
                  <boxGeometry args={[0.9, 0.05, rwy.length * 0.94]} />
                  <meshBasicMaterial color="#e2e8f0" />
                </mesh>
                {/* Threshold glow beacons */}
                <mesh position={[rwy.endA[0], rwy.endA[1] + 0.6, rwy.endA[2]]}>
                  <sphereGeometry args={[2.2, 8, 8]} />
                  <meshBasicMaterial color="#34d399" />
                </mesh>
                <mesh position={[rwy.endB[0], rwy.endB[1] + 0.6, rwy.endB[2]]}>
                  <sphereGeometry args={[2.2, 8, 8]} />
                  <meshBasicMaterial color="#34d399" />
                </mesh>
                {/* ILS glideslope corridor beams */}
                {rwy.ilsBeams.map((beam) => (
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
              />
            ))}

            {/* Compact screen-space airport ICAO badge (culled beyond range, no runaway distanceFactor scaling) */}
            {showBadge && (
              <Html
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
                  {ap.icao}
                  {isDiversion ? " (DIV)" : isDest ? " (DST)" : ""}
                </div>
              </Html>
            )}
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
}
