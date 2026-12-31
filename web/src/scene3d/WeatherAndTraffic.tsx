import { memo, useEffect, useMemo, useRef } from "react";
import { useFrame } from "@react-three/fiber";
import { Html } from "@react-three/drei";
import * as THREE from "three";
import {
  MAX_ADSB_TARGETS,
  MAX_WEATHER_CLOUDS,
  sharedTelemetryStore,
} from "../store/telemetryStore";
import type { AdsbTargetSnapshot } from "../types/telemetry";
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
  trafficCpaNm?: number | null;
  trafficThreatCallsign?: string;
}

const dummy = new THREE.Object3D();
const tempColor = new THREE.Color();
const posScratch = new Float32Array(3);

export const WeatherAndTraffic = memo(function WeatherAndTraffic({
  origin,
  aircraftPos,
  adsbTargets,
  trafficCpaNm = null,
  trafficThreatCallsign = "",
}: WeatherAndTrafficProps) {
  const originRef = useRef(origin);
  originRef.current = origin;

  const cloudMeshRef = useRef<THREE.InstancedMesh>(null);
  const bodyMeshRef = useRef<THREE.InstancedMesh>(null);
  const wingMeshRef = useRef<THREE.InstancedMesh>(null);
  const tailMeshRef = useRef<THREE.InstancedMesh>(null);

  const lastCloudVerRef = useRef(-1);
  const lastAdsbVerRef = useRef(-1);

  const assets = useMemo(() => {
    const cloudGeo = new THREE.CylinderGeometry(1, 1.05, 1, 24);
    const cloudMat = new THREE.MeshStandardMaterial({
      color: "#ffffff",
      transparent: true,
      opacity: 0.34,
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
    };
  }, []);

  useEffect(() => {
    lastCloudVerRef.current = -1;
    lastAdsbVerRef.current = -1;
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
    };
  }, [assets]);

  useFrame(() => {
    const store = sharedTelemetryStore;
    const orig = originRef.current;

    // 1. Weather clouds instanced batch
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
        tempColor.setHex(cell.visibility_sm <= 2.0 ? 0xcbd5e1 : 0xe2e8f0);
        cloudMeshRef.current.setColorAt(i, tempColor);
      }
      cloudMeshRef.current.instanceMatrix.needsUpdate = true;
      if (cloudMeshRef.current.instanceColor) cloudMeshRef.current.instanceColor.needsUpdate = true;
    }

    // 2. ADS-B traffic instanced batches + velocity vectors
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
      const wingOffLocal = new THREE.Vector3(0, 0.7, -0.4);
      const tailOffLocal = new THREE.Vector3(0, 1.1, 3.1);
      const euler = new THREE.Euler(0, 0, 0, "YXZ");

      for (let i = 0; i < cnt; i++) {
        const tgt = store.adsbPool[i];
        geoToScenePosInto(tgt.lat_deg, tgt.lon_deg, tgt.alt_msl_ft, orig, posScratch, 0);
        const pitchEst = Math.max(-8, Math.min(10, tgt.vertical_rate_fpm / 110));
        euler.set(degToRad(pitchEst), -degToRad(tgt.track_deg), 0, "YXZ");

        const isIntruder = tgt.callsign === "N911RW" || tgt.icao_hex === "A99999";
        const threat = isIntruder ? "RA" : tgt.threat_level || "NONE";
        const isRa = threat === "RA";
        const isTa = threat === "TA";
        const isProx = threat === "PROXIMITY";
        const bodyHex = isRa ? 0xef4444 : isTa ? 0xf59e0b : isProx ? 0x38bdf8 : 0xeab308;
        tempColor.setHex(bodyHex);

        // Body
        dummy.position.set(posScratch[0], posScratch[1], posScratch[2]);
        dummy.rotation.copy(euler);
        dummy.scale.set(1, 1, 1);
        dummy.updateMatrix();
        bodyMeshRef.current.setMatrixAt(i, dummy.matrix);
        bodyMeshRef.current.setColorAt(i, tempColor);

        // Wing
        const wPos = wingOffLocal.clone().applyEuler(euler);
        dummy.position.set(posScratch[0] + wPos.x, posScratch[1] + wPos.y, posScratch[2] + wPos.z);
        dummy.updateMatrix();
        wingMeshRef.current.setMatrixAt(i, dummy.matrix);

        // Tail
        const tPos = tailOffLocal.clone().applyEuler(euler);
        dummy.position.set(posScratch[0] + tPos.x, posScratch[1] + tPos.y, posScratch[2] + tPos.z);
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

      {/* Distance-culled HTML callsign badges (updated at throttled ~12.5 Hz) */}
      {adsbTargets.map((tgt) => {
        const pos = geoToScenePos(tgt.lat_deg, tgt.lon_deg, tgt.alt_msl_ft, origin);
        const isIntruder = tgt.callsign === "N911RW" || tgt.icao_hex === "A99999";
        const threat = isIntruder ? "RA" : tgt.threat_level || "NONE";
        const isRa = threat === "RA";
        const isTa = threat === "TA";
        const isProx = threat === "PROXIMITY";
        const bodyColor = isRa ? "#ef4444" : isTa ? "#f59e0b" : isProx ? "#38bdf8" : "#eab308";

        if (!shouldShowTrafficBadge(pos, aircraftPos, isRa || isTa)) {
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
