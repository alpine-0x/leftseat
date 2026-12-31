import { useMemo } from "react";
import { Line } from "@react-three/drei";
import type { ProcedureData } from "../types/telemetry";
import {
  M_PER_FT,
  M_PER_NM,
  buildHoldingRacetrackPoints,
  computeGlideRingElevFt,
  degToRad,
  geoToScenePos,
  type GeoOrigin,
} from "./geo3d";

interface TrajectoryAndGlideProps {
  origin: GeoOrigin;
  localGroundElevFt: number;
  trail: [number, number, number][];
  waypoints: { name: string; lat_deg: number; lon_deg: number; alt_msl_ft: number }[];
  glideRingLatLon: [number, number][];
  aircraftPos: [number, number, number];
  aircraftAltMslFt: number;
  aircraftAltAglFt: number;
  engineOut: boolean;
  procedure?: ProcedureData | null;
  holdingActive?: boolean;
  missedHoldActive?: boolean;
  radarVectorsActive?: boolean;
  vectorHeadingMagDeg?: number | null;
  vectorAltMslFt?: number | null;
}

export function TrajectoryAndGlide({
  origin,
  localGroundElevFt,
  trail,
  waypoints,
  glideRingLatLon,
  aircraftPos,
  aircraftAltMslFt,
  aircraftAltAglFt,
  engineOut,
  procedure,
  holdingActive = false,
  missedHoldActive = false,
  radarVectorsActive = false,
  vectorHeadingMagDeg = null,
  vectorAltMslFt = null,
}: TrajectoryAndGlideProps) {
  const trailPoints = useMemo(() => {
    if (trail.length < 2) return null;
    return trail.map(([lat, lon, alt]) => geoToScenePos(lat, lon, alt, origin));
  }, [trail, origin]);

  const routePoints = useMemo(() => {
    if (waypoints.length < 2) return null;
    return waypoints.map((wp) => geoToScenePos(wp.lat_deg, wp.lon_deg, wp.alt_msl_ft, origin));
  }, [waypoints, origin]);

  const glidePoints = useMemo(() => {
    if (glideRingLatLon.length < 3) return null;
    if (!engineOut && aircraftAltAglFt < 25) return null;
    // Project glide footprint ring above local terrain beneath the aircraft (works from sea-level to 10,500 ft Sierra passes)
    const baseElevFt = computeGlideRingElevFt(localGroundElevFt, aircraftAltMslFt);
    const pts = glideRingLatLon.map(([lat, lon]) => geoToScenePos(lat, lon, baseElevFt, origin));
    pts.push(pts[0]);
    return pts;
  }, [glideRingLatLon, aircraftAltMslFt, aircraftAltAglFt, localGroundElevFt, engineOut, origin]);

  const procFinalPoints = useMemo(() => {
    if (!procedure || procedure.final_legs.length < 2) return null;
    return procedure.final_legs.map((fx) =>
      geoToScenePos(fx.lat_deg, fx.lon_deg, fx.min_alt_msl_ft, origin)
    );
  }, [procedure, origin]);

  const procTransitionLines = useMemo(() => {
    if (!procedure || procedure.iaf_fixes.length === 0 || procedure.final_legs.length === 0) {
      return [];
    }
    const ifFix = procedure.final_legs[0];
    const ifPt = geoToScenePos(ifFix.lat_deg, ifFix.lon_deg, ifFix.min_alt_msl_ft, origin);
    return procedure.iaf_fixes.map((iaf) => ({
      name: iaf.name,
      pts: [geoToScenePos(iaf.lat_deg, iaf.lon_deg, iaf.min_alt_msl_ft, origin), ifPt] as [
        number,
        number,
        number,
      ][],
    }));
  }, [procedure, origin]);

  const procFixMarkers = useMemo(() => {
    if (!procedure) return [];
    const seen = new Set<string>();
    const all = [...procedure.iaf_fixes, ...procedure.final_legs];
    return all
      .filter((fx) => {
        if (seen.has(fx.name)) return false;
        seen.add(fx.name);
        return true;
      })
      .map((fx) => ({
        name: fx.name,
        role: fx.role,
        pos: geoToScenePos(fx.lat_deg, fx.lon_deg, fx.min_alt_msl_ft, origin),
      }));
  }, [procedure, origin]);

  const iafHoldPoints = useMemo(() => {
    if (!procedure?.iaf_hold) return null;
    return buildHoldingRacetrackPoints(procedure.iaf_hold, origin, 90.0);
  }, [procedure, origin]);

  const missedHoldPoints = useMemo(() => {
    if (!procedure?.missed_hold) return null;
    return buildHoldingRacetrackPoints(procedure.missed_hold, origin, 90.0);
  }, [procedure, origin]);

  const missedLegPoints = useMemo(() => {
    if (!procedure?.missed_hold || procedure.final_legs.length === 0) return null;
    const mapFix = procedure.final_legs[procedure.final_legs.length - 1];
    const mh = procedure.missed_hold;
    return [
      geoToScenePos(mapFix.lat_deg, mapFix.lon_deg, mapFix.min_alt_msl_ft, origin),
      geoToScenePos(mh.fix_lat_deg, mh.fix_lon_deg, mh.min_alt_msl_ft, origin),
    ] as [number, number, number][];
  }, [procedure, origin]);

  // Phase 11: 8 nm dashed TRACON assigned radar vector ray along vector_heading_mag_deg at vector_alt_msl_ft
  const radarVectorRayPoints = useMemo(() => {
    if (!radarVectorsActive || vectorHeadingMagDeg === null) return null;
    const hdgTrueRad = degToRad((vectorHeadingMagDeg + 13.0) % 360);
    const rayLenM = 8.0 * M_PER_NM;
    const yAlt = vectorAltMslFt !== null ? vectorAltMslFt * M_PER_FT : aircraftPos[1];
    const start: [number, number, number] = [aircraftPos[0], yAlt, aircraftPos[2]];
    const end: [number, number, number] = [
      aircraftPos[0] + Math.sin(hdgTrueRad) * rayLenM,
      yAlt,
      aircraftPos[2] - Math.cos(hdgTrueRad) * rayLenM,
    ];
    return [start, end] as [number, number, number][];
  }, [radarVectorsActive, vectorHeadingMagDeg, vectorAltMslFt, aircraftPos]);

  return (
    <group>
      {/* Glowing 3D flown trajectory ribbon */}
      {trailPoints && (
        <Line
          points={trailPoints}
          color={engineOut ? "#f97316" : "#38bdf8"}
          lineWidth={3}
          transparent
          opacity={0.9}
        />
      )}

      {/* Planned cross-country route line */}
      {routePoints && (
        <Line
          points={routePoints}
          color="#a78bfa"
          lineWidth={1.8}
          dashed
          dashSize={300}
          gapSize={180}
          transparent
          opacity={0.75}
        />
      )}

      {/* Active IFR Approach Procedure: T-transitions, Final Approach Course & Fix Diamonds */}
      {procTransitionLines.map((seg) => (
        <Line
          key={seg.name}
          points={seg.pts}
          color="#e879f9"
          lineWidth={1.6}
          dashed
          dashSize={180}
          gapSize={120}
          transparent
          opacity={0.7}
        />
      ))}
      {procFinalPoints && (
        <Line
          points={procFinalPoints}
          color="#f472b6"
          lineWidth={2.6}
          transparent
          opacity={0.9}
        />
      )}
      {missedLegPoints && (
        <Line
          points={missedLegPoints}
          color={missedHoldActive ? "#f59e0b" : "#94a3b8"}
          lineWidth={missedHoldActive ? 2.4 : 1.4}
          dashed
          dashSize={220}
          gapSize={160}
          transparent
          opacity={missedHoldActive ? 0.95 : 0.55}
        />
      )}
      {iafHoldPoints && (
        <Line
          points={iafHoldPoints}
          color={holdingActive && !missedHoldActive ? "#facc15" : "#c084fc"}
          lineWidth={holdingActive && !missedHoldActive ? 2.8 : 1.6}
          transparent
          opacity={holdingActive && !missedHoldActive ? 0.95 : 0.65}
        />
      )}
      {missedHoldPoints && (
        <Line
          points={missedHoldPoints}
          color={missedHoldActive ? "#f59e0b" : "#f472b6"}
          lineWidth={missedHoldActive ? 3.0 : 1.6}
          transparent
          opacity={missedHoldActive ? 0.98 : 0.6}
        />
      )}
      {procFixMarkers.map((fx) => (
        <mesh key={fx.name} position={fx.pos}>
          <octahedronGeometry args={[fx.role === "FAF" ? 55 : 40, 0]} />
          <meshBasicMaterial
            color={fx.role === "FAF" ? "#f43f5e" : fx.role === "MAP" ? "#22d3ee" : "#e879f9"}
            wireframe
          />
        </mesh>
      ))}

      {/* Phase 11: 3D TRACON Assigned Radar Vector Heading Ray (8 nm) */}
      {radarVectorRayPoints && (
        <Line
          points={radarVectorRayPoints}
          color="#10b981"
          lineWidth={3.0}
          dashed
          dashSize={260}
          gapSize={140}
          transparent
          opacity={0.92}
        />
      )}

      {/* 2 Hz Reachable Glide-Footprint Ring */}
      {glidePoints && (
        <Line
          points={glidePoints}
          color={engineOut ? "#ef4444" : "#10b981"}
          lineWidth={engineOut ? 3.5 : 2.2}
          transparent
          opacity={engineOut ? 0.95 : 0.7}
        />
      )}
    </group>
  );
}
