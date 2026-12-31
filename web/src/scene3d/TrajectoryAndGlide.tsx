import { useEffect, useMemo, useRef } from "react";
import { useFrame } from "@react-three/fiber";
import { Line } from "@react-three/drei";
import * as THREE from "three";
import {
  MAX_GLIDE_RING_POINTS,
  MAX_TRAIL_POINTS,
  S,
  U,
  sharedTelemetryStore,
} from "../store/telemetryStore";
import type { ProcedureData } from "../types/telemetry";
import {
  M_PER_FT,
  M_PER_NM,
  buildHoldingRacetrackPoints,
  computeGlideRingElevFt,
  degToRad,
  geoToScenePos,
  geoToScenePosInto,
  type GeoOrigin,
} from "./geo3d";

interface TrajectoryAndGlideProps {
  origin: GeoOrigin;
  waypoints: { name: string; lat_deg: number; lon_deg: number; alt_msl_ft: number }[];
  procedure?: ProcedureData | null;
  holdingActive?: boolean;
  missedHoldActive?: boolean;
}

export function TrajectoryAndGlide({
  origin,
  waypoints,
  procedure,
  holdingActive = false,
  missedHoldActive = false,
}: TrajectoryAndGlideProps) {
  const lastTrailVerRef = useRef(-1);
  const lastGlideVerRef = useRef(-1);
  const lastGlideElevRef = useRef(-99999);
  const originRef = useRef(origin);
  originRef.current = origin;

  // Preallocated dynamic GPU buffers (ZERO per-frame geometry allocation!)
  const dynamic = useMemo(() => {
    const trailArr = new Float32Array(MAX_TRAIL_POINTS * 3);
    const trailAttr = new THREE.BufferAttribute(trailArr, 3);
    trailAttr.setUsage(THREE.DynamicDrawUsage);
    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute("position", trailAttr);
    trailGeo.setDrawRange(0, 0);
    const trailMat = new THREE.LineBasicMaterial({
      color: "#38bdf8",
      transparent: true,
      opacity: 0.9,
    });
    const trailLine = new THREE.Line(trailGeo, trailMat);
    trailLine.frustumCulled = false;

    const glideArr = new Float32Array((MAX_GLIDE_RING_POINTS + 1) * 3);
    const glideAttr = new THREE.BufferAttribute(glideArr, 3);
    glideAttr.setUsage(THREE.DynamicDrawUsage);
    const glideGeo = new THREE.BufferGeometry();
    glideGeo.setAttribute("position", glideAttr);
    glideGeo.setDrawRange(0, 0);
    const glideMat = new THREE.LineBasicMaterial({
      color: "#10b981",
      transparent: true,
      opacity: 0.75,
    });
    const glideLine = new THREE.Line(glideGeo, glideMat);
    glideLine.frustumCulled = false;

    const vecArr = new Float32Array(2 * 3);
    const vecAttr = new THREE.BufferAttribute(vecArr, 3);
    vecAttr.setUsage(THREE.DynamicDrawUsage);
    const vecGeo = new THREE.BufferGeometry();
    vecGeo.setAttribute("position", vecAttr);
    vecGeo.setDrawRange(0, 0);
    const vecMat = new THREE.LineBasicMaterial({
      color: "#10b981",
      transparent: true,
      opacity: 0.92,
    });
    const vecLine = new THREE.Line(vecGeo, vecMat);
    vecLine.frustumCulled = false;

    return {
      trailArr,
      trailAttr,
      trailGeo,
      trailMat,
      trailLine,
      glideArr,
      glideAttr,
      glideGeo,
      glideMat,
      glideLine,
      vecArr,
      vecAttr,
      vecGeo,
      vecMat,
      vecLine,
    };
  }, []);

  useEffect(() => {
    lastTrailVerRef.current = -1;
    lastGlideVerRef.current = -1;
  }, [origin]);

  useEffect(() => {
    return () => {
      dynamic.trailGeo.dispose();
      dynamic.trailMat.dispose();
      dynamic.glideGeo.dispose();
      dynamic.glideMat.dispose();
      dynamic.vecGeo.dispose();
      dynamic.vecMat.dispose();
    };
  }, [dynamic]);

  useFrame(() => {
    const store = sharedTelemetryStore;
    const orig = originRef.current;
    const pLo = store.uints[U.PILOT_FLAGS_LO];
    const pHi = store.uints[U.PILOT_FLAGS_HI];
    const faultsMask = store.uints[U.ACTIVE_FAULTS_MASK];
    const engineOut = (pLo & (1 << 8)) !== 0 || (faultsMask & (1 << 4)) !== 0;

    // 1. Flown trajectory ribbon (preallocated ring -> Float32Array + setDrawRange)
    if (store.trailVersion !== lastTrailVerRef.current) {
      lastTrailVerRef.current = store.trailVersion;
      const count = store.trailCount;
      if (count >= 2) {
        const ring = store.trailRing;
        const head = store.trailHead;
        const arr = dynamic.trailArr;
        for (let i = 0; i < count; i++) {
          const slot = (head + i) % MAX_TRAIL_POINTS;
          const base = slot * 3;
          geoToScenePosInto(ring[base], ring[base + 1], ring[base + 2], orig, arr, i * 3);
        }
        dynamic.trailAttr.needsUpdate = true;
        dynamic.trailGeo.setDrawRange(0, count);
      } else {
        dynamic.trailGeo.setDrawRange(0, 0);
      }
    }
    dynamic.trailMat.color.setHex(engineOut ? 0xf97316 : 0x38bdf8);

    // 2. Reachable glide-footprint ring (preallocated Float32Array + setDrawRange)
    const gCnt = store.glideRingCount;
    const altMsl = store.scalars[S.ALT_MSL_FT];
    const altAgl = store.scalars[S.ALT_AGL_FT];
    const localGround = Math.max(0, altMsl - altAgl);
    const showGlide = store.hasFrame && gCnt >= 3 && (engineOut || altAgl >= 25);

    if (!showGlide) {
      dynamic.glideGeo.setDrawRange(0, 0);
    } else {
      const baseElevFt = computeGlideRingElevFt(localGround, altMsl);
      if (
        store.glideRingVersion !== lastGlideVerRef.current ||
        Math.abs(baseElevFt - lastGlideElevRef.current) > 10.0
      ) {
        lastGlideVerRef.current = store.glideRingVersion;
        lastGlideElevRef.current = baseElevFt;
        const gBuf = store.glideRingBuf;
        const arr = dynamic.glideArr;
        for (let i = 0; i < gCnt; i++) {
          geoToScenePosInto(gBuf[i * 2], gBuf[i * 2 + 1], baseElevFt, orig, arr, i * 3);
        }
        // Close ring back to point 0
        arr[gCnt * 3] = arr[0];
        arr[gCnt * 3 + 1] = arr[1];
        arr[gCnt * 3 + 2] = arr[2];
        dynamic.glideAttr.needsUpdate = true;
        dynamic.glideGeo.setDrawRange(0, gCnt + 1);
      }
      dynamic.glideMat.color.setHex(engineOut ? 0xef4444 : 0x10b981);
      dynamic.glideMat.opacity = engineOut ? 0.95 : 0.7;
    }

    // 3. TRACON radar vector ray (2 vertices, preallocated)
    const radarActive = (pHi & (1 << 1)) !== 0;
    const vecHdg = store.scalars[S.VECTOR_HDG_MAG_DEG];
    if (store.hasFrame && radarActive && vecHdg >= 0) {
      const vecAlt = store.scalars[S.VECTOR_ALT_FT];
      const yAlt = vecAlt >= 0 ? vecAlt * M_PER_FT : altMsl * M_PER_FT;
      geoToScenePosInto(
        store.scalars[S.LAT_DEG],
        store.scalars[S.LON_DEG],
        yAlt / M_PER_FT,
        orig,
        dynamic.vecArr,
        0
      );
      const hdgTrueRad = degToRad((vecHdg + 13.0) % 360);
      const rayLenM = 8.0 * M_PER_NM;
      dynamic.vecArr[3] = dynamic.vecArr[0] + Math.sin(hdgTrueRad) * rayLenM;
      dynamic.vecArr[4] = yAlt;
      dynamic.vecArr[5] = dynamic.vecArr[2] - Math.cos(hdgTrueRad) * rayLenM;
      dynamic.vecAttr.needsUpdate = true;
      dynamic.vecGeo.setDrawRange(0, 2);
    } else {
      dynamic.vecGeo.setDrawRange(0, 0);
    }
  });

  const routePoints = useMemo(() => {
    if (waypoints.length < 2) return null;
    return waypoints.map((wp) => geoToScenePos(wp.lat_deg, wp.lon_deg, wp.alt_msl_ft, origin));
  }, [waypoints, origin]);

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

  return (
    <group>
      {/* Dynamic preallocated GPU lines (zero per-frame allocation) */}
      <primitive object={dynamic.trailLine} />
      <primitive object={dynamic.glideLine} />
      <primitive object={dynamic.vecLine} />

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
    </group>
  );
}
