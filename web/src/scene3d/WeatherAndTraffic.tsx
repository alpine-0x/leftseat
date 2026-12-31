import { Html } from "@react-three/drei";
import * as THREE from "three";
import type { AdsbTargetSnapshot, WeatherCloudSnapshot } from "../types/telemetry";
import {
  M_PER_FT,
  M_PER_NM,
  attitudeToEulerYXZ,
  geoToScenePos,
  shouldShowTrafficBadge,
  type GeoOrigin,
} from "./geo3d";

interface WeatherAndTrafficProps {
  origin: GeoOrigin;
  aircraftPos: [number, number, number];
  clouds: WeatherCloudSnapshot[];
  adsbTargets: AdsbTargetSnapshot[];
}

export function WeatherAndTraffic({
  origin,
  aircraftPos,
  clouds,
  adsbTargets,
}: WeatherAndTrafficProps) {
  return (
    <group>
      {/* 3D Weather Cells & Coastal Fog Decks */}
      {clouds.map((cell) => {
        const radiusM = Math.max(800, cell.radius_nm * M_PER_NM * 0.55);
        const thicknessM = Math.max(
          120,
          (cell.cloud_top_msl_ft - cell.cloud_base_msl_ft) * M_PER_FT
        );
        const midAltFt = 0.5 * (cell.cloud_base_msl_ft + cell.cloud_top_msl_ft);
        const pos = geoToScenePos(cell.center_lat_deg, cell.center_lon_deg, midAltFt, origin);
        const isLowFog = cell.visibility_sm <= 2.0;

        return (
          <group key={cell.name} position={pos}>
            <mesh>
              <cylinderGeometry args={[radiusM, radiusM * 1.05, thicknessM, 32]} />
              <meshStandardMaterial
                color={isLowFog ? "#cbd5e1" : "#e2e8f0"}
                transparent
                opacity={isLowFog ? 0.42 : 0.28}
                roughness={1.0}
                depthWrite={false}
                side={THREE.DoubleSide}
              />
            </mesh>
          </group>
        );
      })}

      {/* Kinematic ADS-B Pattern Traffic & Runway Intruder Aircraft */}
      {adsbTargets.map((tgt) => {
        const pos = geoToScenePos(tgt.lat_deg, tgt.lon_deg, tgt.alt_msl_ft, origin);
        const pitchEst = Math.max(-8, Math.min(10, tgt.vertical_rate_fpm / 110));
        const [rx, ry, rz] = attitudeToEulerYXZ(tgt.track_deg, pitchEst, 0);
        const isIntruder = tgt.callsign === "N911RW" || tgt.icao_hex === "A99999";
        const bodyColor = isIntruder ? "#ef4444" : "#f59e0b";

        return (
          <group key={tgt.icao_hex} position={pos}>
            <group rotation={[rx, ry, rz, "YXZ"] as unknown as THREE.Euler}>
              <mesh>
                <boxGeometry args={[1.4, 1.1, 7.2]} />
                <meshStandardMaterial
                  color={bodyColor}
                  emissive={bodyColor}
                  emissiveIntensity={0.35}
                />
              </mesh>
              <mesh position={[0, 0.7, -0.4]}>
                <boxGeometry args={[11.2, 0.22, 1.5]} />
                <meshStandardMaterial color="#f8fafc" />
              </mesh>
              <mesh position={[0, 1.1, 3.1]}>
                <boxGeometry args={[0.18, 1.6, 1.1]} />
                <meshStandardMaterial color={bodyColor} />
              </mesh>
            </group>
            {shouldShowTrafficBadge(pos, aircraftPos, isIntruder) && (
              <Html position={[0, 14, 0]} center zIndexRange={[15, 0]}>
                <div
                  style={{
                    background: isIntruder ? "rgba(185, 28, 28, 0.9)" : "rgba(15, 23, 42, 0.85)",
                    border: `1px solid ${bodyColor}`,
                    color: "#f8fafc",
                    padding: "2px 6px",
                    borderRadius: 4,
                    fontSize: 10,
                    lineHeight: "14px",
                    fontFamily: "monospace",
                    whiteSpace: "nowrap",
                    pointerEvents: "none",
                    userSelect: "none",
                    boxShadow: "0 1px 4px rgba(0, 0, 0, 0.45)",
                  }}
                >
                  {tgt.callsign} {Math.round(tgt.alt_msl_ft)}ft {Math.round(tgt.groundspeed_kt)}kt
                  {isIntruder ? " ⚠ INTRUDER" : ""}
                </div>
              </Html>
            )}
          </group>
        );
      })}
    </group>
  );
}
