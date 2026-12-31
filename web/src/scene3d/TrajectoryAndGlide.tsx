import { useMemo } from "react";
import { Line } from "@react-three/drei";
import { computeGlideRingElevFt, geoToScenePos, type GeoOrigin } from "./geo3d";

interface TrajectoryAndGlideProps {
  origin: GeoOrigin;
  localGroundElevFt: number;
  trail: [number, number, number][];
  waypoints: { name: string; lat_deg: number; lon_deg: number; alt_msl_ft: number }[];
  glideRingLatLon: [number, number][];
  aircraftAltMslFt: number;
  aircraftAltAglFt: number;
  engineOut: boolean;
}

export function TrajectoryAndGlide({
  origin,
  localGroundElevFt,
  trail,
  waypoints,
  glideRingLatLon,
  aircraftAltMslFt,
  aircraftAltAglFt,
  engineOut,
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
