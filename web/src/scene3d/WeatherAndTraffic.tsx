import { memo, useEffect, useMemo, useRef } from "react";
import { useFrame, useThree } from "@react-three/fiber";
import { Html } from "@react-three/drei";
import * as THREE from "three";
import {
  MAX_ADSB_TARGETS,
  MAX_WEATHER_CLOUDS,
  S,
  U,
  sharedTelemetryStore,
} from "../store/telemetryStore";
import type { AdsbTargetSnapshot, TrafficAlertLevel } from "../types/telemetry";
import {
  M_PER_FT,
  M_PER_NM,
  degToRad,
  geoToScenePos,
  geoToScenePosInto,
  shouldShowTrafficBadge,
  type GeoOrigin,
} from "./geo3d";

interface WeatherAndTrafficProps {
  origin: GeoOrigin;
  aircraftPos: [number, number, number];
  adsbTargets: AdsbTargetSnapshot[];
  adsbVersion?: number;
  trafficCpaNm?: number | null;
  trafficThreatCallsign?: string;
}

const PRECIP_STREAK_COUNT = 1200;
const PRECIP_BOX_HALF_XZ_M = 48.0;
const PRECIP_BOX_HALF_Y_M = 32.0;

const dummy = new THREE.Object3D();
const tempColor = new THREE.Color();
const posScratch = new Float32Array(3);
const wingOffScratch = new THREE.Vector3();
const tailOffScratch = new THREE.Vector3();
const adsbEulerScratch = new THREE.Euler(0, 0, 0, "YXZ");

function wrapSignedBox(val: number, halfSpan: number): number {
  const span = halfSpan * 2.0;
  let d = (val + halfSpan) % span;
  if (d < 0) d += span;
  return d - halfSpan;
}

export const WeatherAndTraffic = memo(function WeatherAndTraffic({
  origin,
  aircraftPos,
  adsbTargets,
  trafficCpaNm = null,
  trafficThreatCallsign = "",
}: WeatherAndTrafficProps) {
  const { camera } = useThree();
  const originRef = useRef(origin);
  originRef.current = origin;

  const cloudMeshRef = useRef<THREE.InstancedMesh>(null);
  const bodyMeshRef = useRef<THREE.InstancedMesh>(null);
  const wingMeshRef = useRef<THREE.InstancedMesh>(null);
  const tailMeshRef = useRef<THREE.InstancedMesh>(null);
  const lightningLightRef = useRef<THREE.DirectionalLight>(null);

  const lastCloudVerRef = useRef(-1);
  const lastAdsbVerRef = useRef(-1);
  const prevCamPosRef = useRef(new THREE.Vector3());
  const camInitRef = useRef(false);

  const assets = useMemo(() => {
    const cloudGeo = new THREE.CylinderGeometry(1, 1.05, 1, 24);
    const cloudMat = new THREE.MeshStandardMaterial({
      color: "#ffffff",
      transparent: true,
      opacity: 0.42,
      roughness: 1.0,
      depthWrite: false,
      side: THREE.DoubleSide,
    });

    const bodyGeo = new THREE.BoxGeometry(1.4, 1.1, 7.2);
    const wingGeo = new THREE.BoxGeometry(11.2, 0.22, 1.5);
    const tailGeo = new THREE.BoxGeometry(0.18, 1.6, 1.1);

    const bodyMat = new THREE.MeshStandardMaterial({ color: "#ffffff" });
    const wingMat = new THREE.MeshStandardMaterial({ color: "#f8fafc" });
    const tailMat = new THREE.MeshStandardMaterial({ color: "#ffffff" });

    const vecArr = new Float32Array(MAX_ADSB_TARGETS * 2 * 3);
    const vecCol = new Float32Array(MAX_ADSB_TARGETS * 2 * 3);
    const vecPosAttr = new THREE.BufferAttribute(vecArr, 3);
    const vecColAttr = new THREE.BufferAttribute(vecCol, 3);
    vecPosAttr.setUsage(THREE.DynamicDrawUsage);
    vecColAttr.setUsage(THREE.DynamicDrawUsage);
    const vecGeo = new THREE.BufferGeometry();
    vecGeo.setAttribute("position", vecPosAttr);
    vecGeo.setAttribute("color", vecColAttr);
    vecGeo.setDrawRange(0, 0);
    const vecMat = new THREE.LineBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: 0.9,
    });
    const vecLines = new THREE.LineSegments(vecGeo, vecMat);
    vecLines.frustumCulled = false;

    // Pre-allocated Zero-GC Camera-Wrapped Precipitation Particle Volume (1,200 streaks = 1 draw call)
    const precipSeeds = new Float32Array(PRECIP_STREAK_COUNT * 4);
    let lcg = 0x51f3a9c7;
    const nextRand = () => {
      lcg = (Math.imul(lcg, 1664525) + 1013904223) >>> 0;
      return lcg / 0xffffffff;
    };
    for (let i = 0; i < PRECIP_STREAK_COUNT; i++) {
      const b = i * 4;
      precipSeeds[b] = (nextRand() * 2.0 - 1.0) * PRECIP_BOX_HALF_XZ_M;
      precipSeeds[b + 1] = (nextRand() * 2.0 - 1.0) * PRECIP_BOX_HALF_Y_M;
      precipSeeds[b + 2] = (nextRand() * 2.0 - 1.0) * PRECIP_BOX_HALF_XZ_M;
      precipSeeds[b + 3] = nextRand() * Math.PI * 2.0;
    }
    const precipArr = new Float32Array(PRECIP_STREAK_COUNT * 2 * 3);
    const precipPosAttr = new THREE.BufferAttribute(precipArr, 3);
    precipPosAttr.setUsage(THREE.DynamicDrawUsage);
    const precipGeo = new THREE.BufferGeometry();
    precipGeo.setAttribute("position", precipPosAttr);
    precipGeo.setDrawRange(0, 0);
    const precipMat = new THREE.LineBasicMaterial({
      color: "#cbd5e1",
      transparent: true,
      opacity: 0.65,
      depthWrite: false,
    });
    const precipLines = new THREE.LineSegments(precipGeo, precipMat);
    precipLines.frustumCulled = false;

    return {
      cloudGeo,
      cloudMat,
      bodyGeo,
      wingGeo,
      tailGeo,
      bodyMat,
      wingMat,
      tailMat,
      vecArr,
      vecCol,
      vecPosAttr,
      vecColAttr,
      vecGeo,
      vecMat,
      vecLines,
      precipSeeds,
      precipArr,
      precipPosAttr,
      precipGeo,
      precipMat,
      precipLines,
    };
  }, []);

  useEffect(() => {
    lastCloudVerRef.current = -1;
    lastAdsbVerRef.current = -1;
    camInitRef.current = false;
  }, [origin]);

  useEffect(() => {
    return () => {
      assets.cloudGeo.dispose();
      assets.cloudMat.dispose();
      assets.bodyGeo.dispose();
      assets.wingGeo.dispose();
      assets.tailGeo.dispose();
      assets.bodyMat.dispose();
      assets.wingMat.dispose();
      assets.tailMat.dispose();
      assets.vecGeo.dispose();
      assets.vecMat.dispose();
      assets.precipGeo.dispose();
      assets.precipMat.dispose();
    };
  }, [assets]);

  useFrame((_, delta) => {
    const store = sharedTelemetryStore;
    const orig = originRef.current;
    const sc = store.scalars;
    const ui = store.uints;

    // 1. Weather clouds instanced batch (advecting convective storm & snow tinting)
    if (cloudMeshRef.current && store.cloudVersion !== lastCloudVerRef.current) {
      lastCloudVerRef.current = store.cloudVersion;
      const cnt = Math.min(MAX_WEATHER_CLOUDS, store.cloudCount);
      cloudMeshRef.current.count = cnt;
      for (let i = 0; i < cnt; i++) {
        const cell = store.cloudPool[i];
        const radiusM = Math.max(800, cell.radius_nm * M_PER_NM * 0.55);
        const thicknessM = Math.max(
          120,
          (cell.cloud_top_msl_ft - cell.cloud_base_msl_ft) * M_PER_FT
        );
        const midAltFt = 0.5 * (cell.cloud_base_msl_ft + cell.cloud_top_msl_ft);
        geoToScenePosInto(cell.center_lat_deg, cell.center_lon_deg, midAltFt, orig, posScratch, 0);
        dummy.position.set(posScratch[0], posScratch[1], posScratch[2]);
        dummy.rotation.set(0, 0, 0);
        dummy.scale.set(radiusM, thicknessM, radiusM);
        dummy.updateMatrix();
        cloudMeshRef.current.setMatrixAt(i, dummy.matrix);
        if (cell.is_convective || cell.nexrad_dbz >= 42) {
          tempColor.setHex(cell.nexrad_dbz >= 50 ? 0x1e293b : 0x334155);
        } else if (cell.precip_type === "SNOW") {
          tempColor.setHex(0xf1f5f9);
        } else if (cell.precip_type === "FREEZING_RAIN" || cell.precip_type === "SLEET") {
          tempColor.setHex(0x94a3b8);
        } else {
          tempColor.setHex(cell.visibility_sm <= 2.0 ? 0x94a3b8 : 0xe2e8f0);
        }
        cloudMeshRef.current.setColorAt(i, tempColor);
      }
      cloudMeshRef.current.instanceMatrix.needsUpdate = true;
      if (cloudMeshRef.current.instanceColor) cloudMeshRef.current.instanceColor.needsUpdate = true;
    }

    // 2. Lightning flash directional illumination (zero-GC)
    if (lightningLightRef.current) {
      const lInt = sc[S.LIGHTNING_INTENSITY];
      if (lInt > 0.05) {
        const simT = sc[S.SIM_TIME_S];
        const pulse =
          Math.sin(simT * 23.7) * Math.sin(simT * 41.3) > 0.72 ? lInt * 4.2 : 0.0;
        lightningLightRef.current.intensity = pulse;
      } else if (lightningLightRef.current.intensity !== 0) {
        lightningLightRef.current.intensity = 0;
      }
    }

    // 3. Zero-GC Camera-Wrapped Precipitation Particle Volume (Rain /FZRA / Sleet / Hail / Snow)
    const precipTypeIdx = ui[U.PRECIP_TYPE];
    const precipRate = sc[S.PRECIP_RATE];
    if (precipTypeIdx > 0 && precipRate > 0.02) {
      const dt = Math.min(0.05, Math.max(0.001, delta));
      const cx = camera.position.x;
      const cy = camera.position.y;
      const cz = camera.position.z;
      if (!camInitRef.current) {
        prevCamPosRef.current.set(cx, cy, cz);
        camInitRef.current = true;
      }
      const camVx = (cx - prevCamPosRef.current.x) / dt;
      const camVy = (cy - prevCamPosRef.current.y) / dt;
      const camVz = (cz - prevCamPosRef.current.z) / dt;
      prevCamPosRef.current.set(cx, cy, cz);

      const windToRad = degToRad(sc[S.WIND_FROM_DEG] + 180.0);
      const windMps = sc[S.WIND_SPEED_KT] * 0.514444;
      const wx = Math.sin(windToRad) * windMps;
      const wz = -Math.cos(windToRad) * windMps;

      const isSnow = precipTypeIdx === 4;
      const isSleetOrFzra = precipTypeIdx === 5 || precipTypeIdx === 6;
      const isHailTs = precipTypeIdx === 7;
      const fallSpeedMps = isSnow ? 2.4 : isHailTs ? 16.5 : isSleetOrFzra ? 10.5 : 11.5;

      // Relative particle velocity in camera-local frame (clamped so high-TAS flight streaks cleanly)
      const relVx = Math.max(-75.0, Math.min(75.0, wx - camVx));
      const relVy = Math.max(-45.0, Math.min(-1.5, -fallSpeedMps - camVy * 0.35));
      const relVz = Math.max(-75.0, Math.min(75.0, wz - camVz));

      const streakDt = isSnow ? 0.028 : isHailTs ? 0.048 : 0.042;
      const activeStreaks = Math.max(
        120,
        Math.min(PRECIP_STREAK_COUNT, Math.round(PRECIP_STREAK_COUNT * Math.min(1.0, 0.22 + 0.85 * precipRate)))
      );

      if (isSnow) {
        assets.precipMat.color.setHex(0xffffff);
        assets.precipMat.opacity = Math.min(0.92, 0.45 + 0.45 * precipRate);
      } else if (isHailTs) {
        assets.precipMat.color.setHex(0xe2e8f0);
        assets.precipMat.opacity = Math.min(0.88, 0.38 + 0.48 * precipRate);
      } else if (isSleetOrFzra) {
        assets.precipMat.color.setHex(0xbae6fd);
        assets.precipMat.opacity = Math.min(0.80, 0.32 + 0.45 * precipRate);
      } else {
        assets.precipMat.color.setHex(0x93c5fd);
        assets.precipMat.opacity = Math.min(0.75, 0.26 + 0.46 * precipRate);
      }

      const simT = sc[S.SIM_TIME_S];
      const seeds = assets.precipSeeds;
      const arr = assets.precipArr;
      for (let i = 0; i < activeStreaks; i++) {
        const sb = i * 4;
        const swirlX = isSnow ? Math.sin(simT * 2.3 + seeds[sb + 3]) * 1.4 : 0.0;
        const swirlZ = isSnow ? Math.cos(simT * 2.1 + seeds[sb + 3]) * 1.4 : 0.0;

        const nx = wrapSignedBox(seeds[sb] + (relVx + swirlX) * dt, PRECIP_BOX_HALF_XZ_M);
        const ny = wrapSignedBox(seeds[sb + 1] + relVy * dt, PRECIP_BOX_HALF_Y_M);
        const nz = wrapSignedBox(seeds[sb + 2] + (relVz + swirlZ) * dt, PRECIP_BOX_HALF_XZ_M);
        seeds[sb] = nx;
        seeds[sb + 1] = ny;
        seeds[sb + 2] = nz;

        const px = cx + nx;
        const py = cy + ny;
        const pz = cz + nz;
        const vb = i * 6;
        arr[vb] = px;
        arr[vb + 1] = py;
        arr[vb + 2] = pz;
        arr[vb + 3] = px - (relVx + swirlX) * streakDt;
        arr[vb + 4] = py - relVy * streakDt + (isSnow ? 0.14 : 0.0);
        arr[vb + 5] = pz - (relVz + swirlZ) * streakDt;
      }
      assets.precipPosAttr.needsUpdate = true;
      assets.precipGeo.setDrawRange(0, activeStreaks * 2);
    } else if (assets.precipGeo.drawRange.count !== 0) {
      assets.precipGeo.setDrawRange(0, 0);
    }

    // 4. ADS-B traffic instanced batches + velocity vectors
    if (
      bodyMeshRef.current &&
      wingMeshRef.current &&
      tailMeshRef.current &&
      store.adsbVersion !== lastAdsbVerRef.current
    ) {
      lastAdsbVerRef.current = store.adsbVersion;
      const cnt = Math.min(MAX_ADSB_TARGETS, store.adsbCount);
      bodyMeshRef.current.count = cnt;
      wingMeshRef.current.count = cnt;
      tailMeshRef.current.count = cnt;

      let vecVerts = 0;

      for (let i = 0; i < cnt; i++) {
        const tgt = store.adsbPool[i];
        geoToScenePosInto(tgt.lat_deg, tgt.lon_deg, tgt.alt_msl_ft, orig, posScratch, 0);
        const pitchEst = Math.max(-8, Math.min(10, tgt.vertical_rate_fpm / 110));
        adsbEulerScratch.set(degToRad(pitchEst), -degToRad(tgt.track_deg), 0, "YXZ");

        const isIntruder = tgt.callsign === "N911RW" || tgt.icao_hex === "A99999";
        const threat: TrafficAlertLevel = isIntruder ? "RA" : tgt.threat_level;
        const isRa = threat === "RA";
        const isTa = threat === "TA";
        const isProx = threat === "PROXIMITY";
        const bodyHex = isRa ? 0xef4444 : isTa ? 0xf59e0b : isProx ? 0x38bdf8 : 0xeab308;
        tempColor.setHex(bodyHex);

        // Body
        dummy.position.set(posScratch[0], posScratch[1], posScratch[2]);
        dummy.rotation.copy(adsbEulerScratch);
        dummy.scale.set(1, 1, 1);
        dummy.updateMatrix();
        bodyMeshRef.current.setMatrixAt(i, dummy.matrix);
        bodyMeshRef.current.setColorAt(i, tempColor);

        // Wing
        wingOffScratch.set(0, 0.7, -0.4).applyEuler(adsbEulerScratch);
        dummy.position.set(
          posScratch[0] + wingOffScratch.x,
          posScratch[1] + wingOffScratch.y,
          posScratch[2] + wingOffScratch.z
        );
        dummy.updateMatrix();
        wingMeshRef.current.setMatrixAt(i, dummy.matrix);

        // Tail
        tailOffScratch.set(0, 1.1, 3.1).applyEuler(adsbEulerScratch);
        dummy.position.set(
          posScratch[0] + tailOffScratch.x,
          posScratch[1] + tailOffScratch.y,
          posScratch[2] + tailOffScratch.z
        );
        dummy.updateMatrix();
        tailMeshRef.current.setMatrixAt(i, dummy.matrix);
        tailMeshRef.current.setColorAt(i, tempColor);

        // 45-second velocity vector for RA / TA threats
        if ((isRa || isTa) && tgt.groundspeed_kt > 1.5) {
          const projM = tgt.groundspeed_kt * 0.514444 * 45.0;
          const trkRad = degToRad(tgt.track_deg);
          const vBase = vecVerts * 3;
          assets.vecArr[vBase] = posScratch[0];
          assets.vecArr[vBase + 1] = posScratch[1] + 0.5;
          assets.vecArr[vBase + 2] = posScratch[2];
          assets.vecArr[vBase + 3] = posScratch[0] + Math.sin(trkRad) * projM;
          assets.vecArr[vBase + 4] =
            posScratch[1] + (tgt.vertical_rate_fpm / 60.0) * 45.0 * M_PER_FT;
          assets.vecArr[vBase + 5] = posScratch[2] - Math.cos(trkRad) * projM;

          assets.vecCol[vBase] = tempColor.r;
          assets.vecCol[vBase + 1] = tempColor.g;
          assets.vecCol[vBase + 2] = tempColor.b;
          assets.vecCol[vBase + 3] = tempColor.r;
          assets.vecCol[vBase + 4] = tempColor.g;
          assets.vecCol[vBase + 5] = tempColor.b;
          vecVerts += 2;
        }
      }

      bodyMeshRef.current.instanceMatrix.needsUpdate = true;
      if (bodyMeshRef.current.instanceColor) bodyMeshRef.current.instanceColor.needsUpdate = true;
      wingMeshRef.current.instanceMatrix.needsUpdate = true;
      tailMeshRef.current.instanceMatrix.needsUpdate = true;
      if (tailMeshRef.current.instanceColor) tailMeshRef.current.instanceColor.needsUpdate = true;

      if (vecVerts > 0) {
        assets.vecPosAttr.needsUpdate = true;
        assets.vecColAttr.needsUpdate = true;
      }
      assets.vecGeo.setDrawRange(0, vecVerts);
    }
  });

  return (
    <group>
      <directionalLight
        ref={lightningLightRef}
        position={[-600, 3200, 800]}
        color="#e0f2fe"
        intensity={0}
      />
      <instancedMesh
        ref={cloudMeshRef}
        args={[assets.cloudGeo, assets.cloudMat, MAX_WEATHER_CLOUDS]}
        count={0}
        frustumCulled={false}
      />
      <instancedMesh
        ref={bodyMeshRef}
        args={[assets.bodyGeo, assets.bodyMat, MAX_ADSB_TARGETS]}
        count={0}
        frustumCulled={false}
      />
      <instancedMesh
        ref={wingMeshRef}
        args={[assets.wingGeo, assets.wingMat, MAX_ADSB_TARGETS]}
        count={0}
        frustumCulled={false}
      />
      <instancedMesh
        ref={tailMeshRef}
        args={[assets.tailGeo, assets.tailMat, MAX_ADSB_TARGETS]}
        count={0}
        frustumCulled={false}
      />
      <primitive object={assets.vecLines} />
      <primitive object={assets.precipLines} />

      {/* Distance-culled HTML callsign badges (updated at throttled ~12.5 Hz) */}
      {adsbTargets.map((tgt) => {
        const pos = geoToScenePos(tgt.lat_deg, tgt.lon_deg, tgt.alt_msl_ft, origin);
        const isIntruder = tgt.callsign === "N911RW" || tgt.icao_hex === "A99999";
        const threat: TrafficAlertLevel = isIntruder ? "RA" : tgt.threat_level;
        const isRa = threat === "RA";
        const isTa = threat === "TA";
        const isProx = threat === "PROXIMITY";
        const bodyColor = isRa ? "#ef4444" : isTa ? "#f59e0b" : isProx ? "#38bdf8" : "#eab308";

        if (
          !shouldShowTrafficBadge({
            targetPos: pos,
            aircraftPos,
            priority: isRa || isTa ? "INTRUDER" : "NORMAL",
          })
        ) {
          return null;
        }
        const showCpa =
          (isRa || isTa) && trafficCpaNm !== null && trafficThreatCallsign === tgt.callsign;

        return (
          <Html key={tgt.icao_hex} position={[pos[0], pos[1] + 14, pos[2]]} center zIndexRange={[15, 0]}>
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
        );
      })}
    </group>
  );
});
