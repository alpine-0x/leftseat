import { Html, Line } from "@react-three/drei";
import * as THREE from "three";
import type { AdsbTargetSnapshot, WeatherCloudSnapshot } from "../types/telemetry";
import {
  M_PER_FT,
  M_PER_NM,
  attitudeToEulerYXZ,
  degToRad,
  geoToScenePos,
  shouldShowTrafficBadge,
  type GeoOrigin,
} from "./geo3d";

interface WeatherAndTrafficProps {
  origin: GeoOrigin;
  aircraftPos: [number, number, number];
  clouds: WeatherCloudSnapshot[];
  adsbTargets: AdsbTargetSnapshot[];
  trafficCpaNm?: number | null;
  trafficThreatCallsign?: string;
}

export function WeatherAndTraffic({
  origin,
  aircraftPos,
  clouds,
  adsbTargets,
  trafficCpaNm = null,
  trafficThreatCallsign = "",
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

      {/* Threat-Coded Kinematic ADS-B Traffic & 45-Second Projected Velocity Vectors */}
      {adsbTargets.map((tgt) => {
        const pos = geoToScenePos(tgt.lat_deg, tgt.lon_deg, tgt.alt_msl_ft, origin);
        const pitchEst = Math.max(-8, Math.min(10, tgt.vertical_rate_fpm / 110));
        const [rx, ry, rz] = attitudeToEulerYXZ(tgt.track_deg, pitchEst, 0);
        const isIntruder = tgt.callsign === "N911RW" || tgt.icao_hex === "A99999";
        const threat = isIntruder ? "RA" : (tgt.threat_level || "NONE");
        const isRa = threat === "RA";
        const isTa = threat === "TA";
        const isProx = threat === "PROXIMITY";
        const bodyColor = isRa
          ? "#ef4444"
          : isTa
            ? "#f59e0b"
            : isProx
              ? "#38bdf8"
              : "#eab308";

        // 45-second projected 3D velocity track vector for RA / TA threats
        const showVec = (isRa || isTa) && tgt.groundspeed_kt > 1.5;
        const projM = tgt.groundspeed_kt * 0.514444 * 45.0;
        const trkRad = degToRad(tgt.track_deg);
        const vecEnd: [number, number, number] = [
          Math.sin(trkRad) * projM,
          (tgt.vertical_rate_fpm / 60.0) * 45.0 * M_PER_FT,
          -Math.cos(trkRad) * projM,
        ];
        const showCpa =
          (isRa || isTa) &&
          trafficCpaNm !== null &&
          trafficThreatCallsign === tgt.callsign;

        return (
          <group key={tgt.icao_hex} position={pos}>
            <group rotation={[rx, ry, rz, "YXZ"] as unknown as THREE.Euler}>
              <mesh>
                <boxGeometry args={[1.4, 1.1, 7.2]} />
                <meshStandardMaterial
                  color={bodyColor}
                  emissive={bodyColor}
                  emissiveIntensity={isRa ? 0.65 : 0.35}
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
            {showVec && (
              <Line
                points={[[0, 0.5, 0], vecEnd]}
                color={bodyColor}
                lineWidth={isRa ? 2.8 : 2.0}
                dashed
                dashSize={90}
                gapSize={55}
                transparent
                opacity={0.9}
              />
            )}
            {shouldShowTrafficBadge(pos, aircraftPos, isRa || isTa) && (
              <Html position={[0, 14, 0]} center zIndexRange={[15, 0]}>
                <div
                  style={{
                    background: isRa
                      ? "rgba(185, 28, 28, 0.92)"
                      : isTa
                        ? "rgba(180, 83, 9, 0.90)"
                        : "rgba(15, 23, 42, 0.85)",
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
                  {tgt.callsign} {tgt.on_ground ? "GND" : `${Math.round(tgt.alt_msl_ft)}ft`}{" "}
                  {Math.round(tgt.groundspeed_kt)}kt
                  {isIntruder ? " ⚠ INTRUDER" : isRa ? " ⚠ RA" : isTa ? " · TA" : ""}
                  {showCpa ? ` (CPA ${trafficCpaNm.toFixed(2)}nm)` : ""}
                </div>
              </Html>
            )}
          </group>
        );
      })}
    </group>
  );
}
