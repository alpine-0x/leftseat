import { memo, useRef } from "react";
import { useFrame } from "@react-three/fiber";
import * as THREE from "three";
import { S, U, sharedTelemetryStore } from "../store/telemetryStore";
import { degToRad, geoToScenePosInto, type GeoOrigin } from "./geo3d";

interface C172AircraftModelProps {
  origin: GeoOrigin;
}

const posScratch = new Float32Array(3);

/**
 * Procedural 3D Cessna 172P Skyhawk (~11.0 m wingspan, 8.28 m length).
 * Driven purely via `useFrame` refs reading `sharedTelemetryStore` at 60/120 FPS
 * with ZERO React reconciliation in the hot loop.
 */
export const C172AircraftModel = memo(function C172AircraftModel({
  origin,
}: C172AircraftModelProps) {
  const rootRef = useRef<THREE.Group>(null);
  const propRef = useRef<THREE.Group>(null);
  const propDiscRef = useRef<THREE.Mesh>(null);
  const propDiscMatRef = useRef<THREE.MeshBasicMaterial>(null);

  const flapLRef = useRef<THREE.Group>(null);
  const flapRRef = useRef<THREE.Group>(null);
  const ailLRef = useRef<THREE.Group>(null);
  const ailRRef = useRef<THREE.Group>(null);
  const rudderRef = useRef<THREE.Group>(null);
  const elevatorRef = useRef<THREE.Group>(null);

  const iceGroupRef = useRef<THREE.Group>(null);
  const wingIceRef = useRef<THREE.Mesh>(null);
  const tailIceRef = useRef<THREE.Mesh>(null);
  const wingIceMatRef = useRef<THREE.MeshStandardMaterial>(null);
  const tailIceMatRef = useRef<THREE.MeshStandardMaterial>(null);
  const strutLRef = useRef<THREE.Mesh>(null);
  const strutRRef = useRef<THREE.Mesh>(null);
  const strutLMatRef = useRef<THREE.MeshStandardMaterial>(null);
  const strutRMatRef = useRef<THREE.MeshStandardMaterial>(null);

  const beaconRef = useRef<THREE.MeshBasicMaterial>(null);
  const navLRef = useRef<THREE.MeshBasicMaterial>(null);
  const navRRef = useRef<THREE.MeshBasicMaterial>(null);
  const strobeLRef = useRef<THREE.MeshBasicMaterial>(null);
  const strobeRRef = useRef<THREE.MeshBasicMaterial>(null);
  const ldgLightRef = useRef<THREE.Mesh>(null);

  useFrame((state, delta) => {
    const store = sharedTelemetryStore;
    if (!store.hasFrame) {
      if (rootRef.current) rootRef.current.visible = false;
      return;
    }
    const sc = store.scalars;
    const sw = store.uints[U.SWITCH_BITS];

    if (rootRef.current) {
      rootRef.current.visible = true;
      geoToScenePosInto(sc[S.LAT_DEG], sc[S.LON_DEG], sc[S.ALT_MSL_FT], origin, posScratch, 0);
      rootRef.current.position.set(posScratch[0], posScratch[1], posScratch[2]);
      rootRef.current.rotation.order = "YXZ";
      rootRef.current.rotation.set(
        degToRad(sc[S.PITCH_DEG]),
        -degToRad(sc[S.HEADING_TRUE_DEG]),
        -degToRad(sc[S.ROLL_DEG])
      );
    }

    // Propeller spin & motion blur disc
    const rpm = sc[S.RPM];
    if (propRef.current) {
      const radPerSec = (Math.max(0, rpm) / 60) * Math.PI * 0.45;
      propRef.current.rotation.z += radPerSec * delta;
    }
    const propOpacity = Math.min(0.45, Math.max(0.0, (rpm - 300) / 2200));
    if (propDiscRef.current && propDiscMatRef.current) {
      propDiscRef.current.visible = propOpacity > 0.02;
      propDiscMatRef.current.opacity = propOpacity;
    }

    // Flight control surface deflections
    const flapAngle = degToRad(sc[S.INST_FLAPS_DEG]);
    const aileronAngle = degToRad(sc[S.ACT_AILERON] * 18);
    const elevatorAngle = degToRad(-sc[S.ACT_ELEVATOR] * 20);
    const rudderAngle = degToRad(sc[S.ACT_RUDDER] * 22);
    if (flapLRef.current) flapLRef.current.rotation.x = flapAngle;
    if (flapRRef.current) flapRRef.current.rotation.x = flapAngle;
    if (ailLRef.current) ailLRef.current.rotation.x = aileronAngle;
    if (ailRRef.current) ailRRef.current.rotation.x = -aileronAngle;
    if (elevatorRef.current) elevatorRef.current.rotation.x = elevatorAngle;
    if (rudderRef.current) rudderRef.current.rotation.y = rudderAngle;

    // Airframe structural ice accretion overlay
    const rawIce = sc[S.AIRFRAME_ICE];
    const iceLevel = Number.isFinite(rawIce) ? Math.max(0, Math.min(1, rawIce)) : 0;
    const hasVisibleIce = iceLevel > 0.08;
    if (iceGroupRef.current) {
      iceGroupRef.current.visible = hasVisibleIce;
      if (hasVisibleIce) {
        const op = Math.min(0.95, 0.35 + 0.6 * iceLevel);
        if (wingIceRef.current) {
          wingIceRef.current.scale.set(1, 0.19 + 0.06 * iceLevel, 0.14 + 0.12 * iceLevel);
        }
        if (tailIceRef.current) {
          tailIceRef.current.scale.set(1, 0.13 + 0.04 * iceLevel, 0.1 + 0.08 * iceLevel);
        }
        if (wingIceMatRef.current) wingIceMatRef.current.opacity = op;
        if (tailIceMatRef.current) tailIceMatRef.current.opacity = op;
      }
    }
    const strutRadiusScale = 1 + 0.5 * iceLevel;
    if (strutLRef.current) strutLRef.current.scale.set(strutRadiusScale, 1, strutRadiusScale);
    if (strutRRef.current) strutRRef.current.scale.set(strutRadiusScale, 1, strutRadiusScale);
    const strutHex = hasVisibleIce ? 0xbae6fd : 0xcbd5e1;
    if (strutLMatRef.current) strutLMatRef.current.color.setHex(strutHex);
    if (strutRMatRef.current) strutRMatRef.current.color.setHex(strutHex);

    // Exterior lights from switch_bits (bit7:beacon, bit8:nav, bit9:strobe, bit10:taxi, bit11:landing)
    const t = state.clock.elapsedTime;
    const beaconOn = (sw & (1 << 7)) !== 0;
    const navOn = (sw & (1 << 8)) !== 0;
    const strobeOn = (sw & (1 << 9)) !== 0;
    const taxiOrLdgOn = (sw & ((1 << 10) | (1 << 11))) !== 0;

    if (beaconRef.current) {
      const pulse = beaconOn && Math.sin(t * 7.0) > 0.55;
      beaconRef.current.color.setHex(pulse ? 0xff2222 : 0x440808);
    }
    if (navLRef.current) navLRef.current.color.setHex(navOn ? 0xef4444 : 0x3f1414);
    if (navRRef.current) navRRef.current.color.setHex(navOn ? 0x22c55e : 0x143f20);
    const strobeFlash =
      strobeOn && (t % 1.25 < 0.08 || (t % 1.25 > 0.16 && t % 1.25 < 0.22));
    if (strobeLRef.current) strobeLRef.current.color.setHex(strobeFlash ? 0xffffff : 0x222222);
    if (strobeRRef.current) strobeRRef.current.color.setHex(strobeFlash ? 0xffffff : 0x222222);
    if (ldgLightRef.current) ldgLightRef.current.visible = taxiOrLdgOn;
  });

  return (
    <group ref={rootRef} visible={false}>
      {/* Cabin & forward fuselage */}
      <mesh position={[0, 0.2, -0.4]} castShadow>
        <boxGeometry args={[1.18, 1.22, 3.2]} />
        <meshStandardMaterial color="#f8fafc" roughness={0.35} metalness={0.12} />
      </mesh>
      <mesh position={[0, 0.02, -0.4]}>
        <boxGeometry args={[1.21, 0.22, 3.16]} />
        <meshStandardMaterial color="#1d4ed8" roughness={0.4} />
      </mesh>
      <mesh position={[0, 0.02, -2.55]}>
        <boxGeometry args={[0.99, 0.18, 1.18]} />
        <meshStandardMaterial color="#1d4ed8" roughness={0.4} />
      </mesh>
      {/* Engine cowling / nose */}
      <mesh position={[0, 0.15, -2.55]} castShadow>
        <boxGeometry args={[0.96, 0.92, 1.25]} />
        <meshStandardMaterial color="#f1f5f9" roughness={0.35} />
      </mesh>
      {/* Spinner */}
      <mesh position={[0, 0.15, -3.32]} rotation={[-Math.PI / 2, 0, 0]}>
        <coneGeometry args={[0.24, 0.42, 16]} />
        <meshStandardMaterial color="#cbd5e1" metalness={0.75} roughness={0.25} />
      </mesh>
      {/* Windshield & cabin glass */}
      <mesh position={[0, 0.52, -1.35]} rotation={[0.45, 0, 0]}>
        <boxGeometry args={[1.08, 0.65, 0.95]} />
        <meshStandardMaterial
          color="#0f172a"
          roughness={0.15}
          metalness={0.6}
          transparent
          opacity={0.82}
        />
      </mesh>
      {/* Tapered tailcone */}
      <mesh position={[0, 0.24, 2.75]} rotation={[Math.PI / 2, 0, 0]} castShadow>
        <cylinderGeometry args={[0.24, 0.56, 3.3, 12]} />
        <meshStandardMaterial color="#f8fafc" roughness={0.38} />
      </mesh>

      {/* High Wing */}
      <mesh position={[0, 0.92, -0.35]} castShadow>
        <boxGeometry args={[11.0, 0.18, 1.48]} />
        <meshStandardMaterial color="#f8fafc" roughness={0.35} />
      </mesh>
      <mesh position={[-5.25, 0.93, -0.35]}>
        <boxGeometry args={[0.52, 0.2, 1.5]} />
        <meshStandardMaterial color="#dc2626" roughness={0.4} />
      </mesh>
      <mesh position={[5.25, 0.93, -0.35]}>
        <boxGeometry args={[0.52, 0.2, 1.5]} />
        <meshStandardMaterial color="#dc2626" roughness={0.4} />
      </mesh>

      {/* Wing Struts */}
      <mesh ref={strutLRef} position={[-1.57, 0.275, -0.35]} rotation={[0, 0, 1.05]}>
        <cylinderGeometry args={[0.04, 0.04, 2.38, 8]} />
        <meshStandardMaterial ref={strutLMatRef} color="#cbd5e1" metalness={0.4} roughness={0.4} />
      </mesh>
      <mesh ref={strutRRef} position={[1.57, 0.275, -0.35]} rotation={[0, 0, -1.05]}>
        <cylinderGeometry args={[0.04, 0.04, 2.38, 8]} />
        <meshStandardMaterial ref={strutRMatRef} color="#cbd5e1" metalness={0.4} roughness={0.4} />
      </mesh>

      {/* Leading-edge structural ice accretion overlay */}
      <group ref={iceGroupRef} visible={false}>
        <mesh ref={wingIceRef} position={[0, 0.92, -1.1]}>
          <boxGeometry args={[10.8, 1, 1]} />
          <meshStandardMaterial
            ref={wingIceMatRef}
            color="#e0f2fe"
            emissive="#38bdf8"
            emissiveIntensity={0.22}
            roughness={0.22}
            transparent
            opacity={0.5}
          />
        </mesh>
        <mesh ref={tailIceRef} position={[0, 0.45, 3.68]}>
          <boxGeometry args={[3.4, 1, 1]} />
          <meshStandardMaterial
            ref={tailIceMatRef}
            color="#e0f2fe"
            emissive="#38bdf8"
            emissiveIntensity={0.22}
            roughness={0.22}
            transparent
            opacity={0.5}
          />
        </mesh>
      </group>

      {/* Flaps */}
      <group ref={flapLRef} position={[-1.85, 0.85, 0.42]}>
        <mesh position={[0, 0, 0.22]}>
          <boxGeometry args={[2.1, 0.08, 0.44]} />
          <meshStandardMaterial color="#e2e8f0" />
        </mesh>
      </group>
      <group ref={flapRRef} position={[1.85, 0.85, 0.42]}>
        <mesh position={[0, 0, 0.22]}>
          <boxGeometry args={[2.1, 0.08, 0.44]} />
          <meshStandardMaterial color="#e2e8f0" />
        </mesh>
      </group>

      {/* Ailerons */}
      <group ref={ailLRef} position={[-4.0, 0.88, 0.42]}>
        <mesh position={[0, 0, 0.18]}>
          <boxGeometry args={[1.9, 0.07, 0.36]} />
          <meshStandardMaterial color="#cbd5e1" />
        </mesh>
      </group>
      <group ref={ailRRef} position={[4.0, 0.88, 0.42]}>
        <mesh position={[0, 0, 0.18]}>
          <boxGeometry args={[1.9, 0.07, 0.36]} />
          <meshStandardMaterial color="#cbd5e1" />
        </mesh>
      </group>

      {/* Vertical Stabilizer + Rudder */}
      <mesh position={[0, 1.25, 3.85]} castShadow>
        <boxGeometry args={[0.14, 1.65, 1.15]} />
        <meshStandardMaterial color="#f8fafc" />
      </mesh>
      <mesh position={[0, 1.55, 3.85]}>
        <boxGeometry args={[0.16, 0.45, 1.18]} />
        <meshStandardMaterial color="#1d4ed8" />
      </mesh>
      <group ref={rudderRef} position={[0, 1.22, 4.44]}>
        <mesh position={[0, 0, 0.28]}>
          <boxGeometry args={[0.1, 1.55, 0.56]} />
          <meshStandardMaterial color="#e2e8f0" />
        </mesh>
      </group>

      {/* Horizontal Stabilizer + Elevator */}
      <mesh position={[0, 0.45, 4.05]}>
        <boxGeometry args={[3.45, 0.12, 0.72]} />
        <meshStandardMaterial color="#f8fafc" />
      </mesh>
      <group ref={elevatorRef} position={[0, 0.45, 4.42]}>
        <mesh position={[0, 0, 0.24]}>
          <boxGeometry args={[3.35, 0.08, 0.48]} />
          <meshStandardMaterial color="#cbd5e1" />
        </mesh>
      </group>

      {/* Tricycle Landing Gear */}
      <mesh position={[0, -0.58, -2.35]}>
        <cylinderGeometry args={[0.05, 0.05, 0.9, 8]} />
        <meshStandardMaterial color="#94a3b8" />
      </mesh>
      <mesh position={[0, -1.04, -2.35]} rotation={[0, 0, Math.PI / 2]}>
        <cylinderGeometry args={[0.2, 0.2, 0.14, 12]} />
        <meshStandardMaterial color="#111827" roughness={0.9} />
      </mesh>
      <mesh position={[-0.86, -0.69, -0.15]} rotation={[0, 0, -0.77]}>
        <boxGeometry args={[0.08, 0.94, 0.14]} />
        <meshStandardMaterial color="#cbd5e1" />
      </mesh>
      <mesh position={[0.86, -0.69, -0.15]} rotation={[0, 0, 0.77]}>
        <boxGeometry args={[0.08, 0.94, 0.14]} />
        <meshStandardMaterial color="#cbd5e1" />
      </mesh>
      <mesh position={[-1.22, -1.02, -0.15]} rotation={[0, 0, Math.PI / 2]}>
        <cylinderGeometry args={[0.24, 0.24, 0.16, 12]} />
        <meshStandardMaterial color="#111827" roughness={0.9} />
      </mesh>
      <mesh position={[1.22, -1.02, -0.15]} rotation={[0, 0, Math.PI / 2]}>
        <cylinderGeometry args={[0.24, 0.24, 0.16, 12]} />
        <meshStandardMaterial color="#111827" roughness={0.9} />
      </mesh>

      {/* Spinning Propeller + Blur Disc */}
      <group ref={propRef} position={[0, 0.15, -3.22]}>
        <mesh>
          <boxGeometry args={[1.92, 0.13, 0.04]} />
          <meshStandardMaterial color="#1e293b" metalness={0.5} />
        </mesh>
        <mesh ref={propDiscRef} visible={false}>
          <circleGeometry args={[0.96, 24]} />
          <meshBasicMaterial
            ref={propDiscMatRef}
            color="#94a3b8"
            transparent
            opacity={0}
            side={THREE.DoubleSide}
          />
        </mesh>
      </group>

      {/* Exterior Lights */}
      <mesh position={[0, 2.12, 3.88]}>
        <sphereGeometry args={[0.1, 8, 8]} />
        <meshBasicMaterial ref={beaconRef} color="#440808" />
      </mesh>
      <mesh position={[-5.52, 0.94, -0.75]}>
        <sphereGeometry args={[0.1, 8, 8]} />
        <meshBasicMaterial ref={navLRef} color="#3f1414" />
      </mesh>
      <mesh position={[5.52, 0.94, -0.75]}>
        <sphereGeometry args={[0.1, 8, 8]} />
        <meshBasicMaterial ref={navRRef} color="#143f20" />
      </mesh>
      <mesh position={[-5.54, 0.94, -0.35]}>
        <sphereGeometry args={[0.09, 8, 8]} />
        <meshBasicMaterial ref={strobeLRef} color="#222222" />
      </mesh>
      <mesh position={[5.54, 0.94, -0.35]}>
        <sphereGeometry args={[0.09, 8, 8]} />
        <meshBasicMaterial ref={strobeRRef} color="#222222" />
      </mesh>
      <mesh ref={ldgLightRef} position={[-2.2, 0.88, -1.12]} visible={false}>
        <sphereGeometry args={[0.14, 8, 8]} />
        <meshBasicMaterial color="#fef9c3" />
      </mesh>
    </group>
  );
});
