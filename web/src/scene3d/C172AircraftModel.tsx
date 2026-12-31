import { useRef } from "react";
import { useFrame } from "@react-three/fiber";
import * as THREE from "three";
import type { ActuatorsSnapshot } from "../types/telemetry";
import { attitudeToEulerYXZ, degToRad } from "./geo3d";

interface C172AircraftModelProps {
  position: [number, number, number];
  headingTrueDeg: number;
  pitchDeg: number;
  rollDeg: number;
  rpm: number;
  flapsDeg: number;
  actuators: ActuatorsSnapshot;
  airframeIceFraction?: number;
}

/**
 * Procedural 3D Cessna 172P Skyhawk (~11.0 m wingspan, 8.28 m length).
 * Local axes: -Z forward (nose), +X right wing, +Y dorsal up.
 */
export function C172AircraftModel({
  position,
  headingTrueDeg,
  pitchDeg,
  rollDeg,
  rpm,
  flapsDeg,
  actuators,
  airframeIceFraction = 0,
}: C172AircraftModelProps) {
  const propRef = useRef<THREE.Group>(null);
  const beaconRef = useRef<THREE.MeshBasicMaterial>(null);
  const strobeLRef = useRef<THREE.MeshBasicMaterial>(null);
  const strobeRRef = useRef<THREE.MeshBasicMaterial>(null);

  useFrame((state, delta) => {
    if (propRef.current) {
      // Visual angular spin proportional to RPM
      const radPerSec = (Math.max(0, rpm) / 60) * Math.PI * 0.45;
      propRef.current.rotation.z += radPerSec * delta;
    }
    const t = state.clock.elapsedTime;
    if (beaconRef.current) {
      const pulse = actuators.beacon_light && Math.sin(t * 7.0) > 0.55;
      beaconRef.current.color.set(pulse ? "#ff2222" : "#440808");
    }
    const strobeFlash = actuators.strobe_lights && (t % 1.25 < 0.08 || (t % 1.25 > 0.16 && t % 1.25 < 0.22));
    if (strobeLRef.current) strobeLRef.current.color.set(strobeFlash ? "#ffffff" : "#222222");
    if (strobeRRef.current) strobeRRef.current.color.set(strobeFlash ? "#ffffff" : "#222222");
  });

  const [rx, ry, rz] = attitudeToEulerYXZ(headingTrueDeg, pitchDeg, rollDeg);
  const flapAngle = degToRad(flapsDeg);
  const aileronAngle = degToRad(actuators.aileron * 18);
  const elevatorAngle = degToRad(-actuators.elevator * 20);
  const rudderAngle = degToRad(actuators.rudder * 22);
  const propOpacity = Math.min(0.45, Math.max(0.0, (rpm - 300) / 2200));
  const rawIce = Number.isFinite(airframeIceFraction) ? airframeIceFraction : 0;
  const iceLevel = Math.max(0, Math.min(1, rawIce));
  const hasVisibleIce = iceLevel > 0.08;
  const strutColor = hasVisibleIce ? "#bae6fd" : "#cbd5e1";
  const strutRadiusScale = 1 + 0.5 * iceLevel;
  const wingIceThicknessY = 0.19 + 0.06 * iceLevel;
  const wingIceChordZ = 0.14 + 0.12 * iceLevel;
  const tailIceThicknessY = 0.13 + 0.04 * iceLevel;
  const tailIceChordZ = 0.1 + 0.08 * iceLevel;

  return (
    <group position={position} rotation={[rx, ry, rz, "YXZ"] as unknown as THREE.Euler}>
      {/* Cabin & forward fuselage */}
      <mesh position={[0, 0.2, -0.4]} castShadow>
        <boxGeometry args={[1.18, 1.22, 3.2]} />
        <meshStandardMaterial color="#f8fafc" roughness={0.35} metalness={0.12} />
      </mesh>
      {/* Accent livery stripe along cabin & cowling (matches tapered fuselage width) */}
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
      {/* Spinner (apex forward along -Z) */}
      <mesh position={[0, 0.15, -3.32]} rotation={[-Math.PI / 2, 0, 0]}>
        <coneGeometry args={[0.24, 0.42, 16]} />
        <meshStandardMaterial color="#cbd5e1" metalness={0.75} roughness={0.25} />
      </mesh>
      {/* Windshield & cabin glass */}
      <mesh position={[0, 0.52, -1.35]} rotation={[0.45, 0, 0]}>
        <boxGeometry args={[1.08, 0.65, 0.95]} />
        <meshStandardMaterial color="#0f172a" roughness={0.15} metalness={0.6} transparent opacity={0.82} />
      </mesh>
      {/* Tapered tailcone (wide at cabin -Z, narrow at tail +Z) */}
      <mesh position={[0, 0.24, 2.75]} rotation={[Math.PI / 2, 0, 0]} castShadow>
        <cylinderGeometry args={[0.24, 0.56, 3.3, 12]} />
        <meshStandardMaterial color="#f8fafc" roughness={0.38} />
      </mesh>

      {/* High Wing (11.0 m span, 1.5 m chord) */}
      <mesh position={[0, 0.92, -0.35]} castShadow>
        <boxGeometry args={[11.0, 0.18, 1.48]} />
        <meshStandardMaterial color="#f8fafc" roughness={0.35} />
      </mesh>
      {/* Wingtip accent bands */}
      <mesh position={[-5.25, 0.93, -0.35]}>
        <boxGeometry args={[0.52, 0.2, 1.5]} />
        <meshStandardMaterial color="#dc2626" roughness={0.4} />
      </mesh>
      <mesh position={[5.25, 0.93, -0.35]}>
        <boxGeometry args={[0.52, 0.2, 1.5]} />
        <meshStandardMaterial color="#dc2626" roughness={0.4} />
      </mesh>

      {/* Wing Struts (lower cabin wall outward to high wing underside) */}
      <mesh
        position={[-1.57, 0.275, -0.35]}
        rotation={[0, 0, 1.05]}
        scale={[strutRadiusScale, 1, strutRadiusScale]}
      >
        <cylinderGeometry args={[0.04, 0.04, 2.38, 8]} />
        <meshStandardMaterial color={strutColor} metalness={hasVisibleIce ? 0.15 : 0.4} roughness={hasVisibleIce ? 0.25 : 0.4} />
      </mesh>
      <mesh
        position={[1.57, 0.275, -0.35]}
        rotation={[0, 0, -1.05]}
        scale={[strutRadiusScale, 1, strutRadiusScale]}
      >
        <cylinderGeometry args={[0.04, 0.04, 2.38, 8]} />
        <meshStandardMaterial color={strutColor} metalness={hasVisibleIce ? 0.15 : 0.4} roughness={hasVisibleIce ? 0.25 : 0.4} />
      </mesh>

      {/* Leading-edge structural rime/mixed airframe ice accretion overlay */}
      <group visible={hasVisibleIce}>
        <mesh position={[0, 0.92, -1.10]} scale={[1, wingIceThicknessY, wingIceChordZ]}>
          <boxGeometry args={[10.8, 1, 1]} />
          <meshStandardMaterial
            color="#e0f2fe"
            emissive="#38bdf8"
            emissiveIntensity={0.22}
            roughness={0.22}
            transparent
            opacity={Math.min(0.95, 0.35 + 0.6 * iceLevel)}
          />
        </mesh>
        <mesh position={[0, 0.45, 3.68]} scale={[1, tailIceThicknessY, tailIceChordZ]}>
          <boxGeometry args={[3.4, 1, 1]} />
          <meshStandardMaterial
            color="#e0f2fe"
            emissive="#38bdf8"
            emissiveIntensity={0.22}
            roughness={0.22}
            transparent
            opacity={Math.min(0.95, 0.35 + 0.6 * iceLevel)}
          />
        </mesh>
      </group>

      {/* Flaps (animated 0..30 deg downward deflection) */}
      <group position={[-1.85, 0.85, 0.42]} rotation={[flapAngle, 0, 0]}>
        <mesh position={[0, 0, 0.22]}>
          <boxGeometry args={[2.1, 0.08, 0.44]} />
          <meshStandardMaterial color="#e2e8f0" />
        </mesh>
      </group>
      <group position={[1.85, 0.85, 0.42]} rotation={[flapAngle, 0, 0]}>
        <mesh position={[0, 0, 0.22]}>
          <boxGeometry args={[2.1, 0.08, 0.44]} />
          <meshStandardMaterial color="#e2e8f0" />
        </mesh>
      </group>

      {/* Ailerons */}
      <group position={[-4.0, 0.88, 0.42]} rotation={[aileronAngle, 0, 0]}>
        <mesh position={[0, 0, 0.18]}>
          <boxGeometry args={[1.9, 0.07, 0.36]} />
          <meshStandardMaterial color="#cbd5e1" />
        </mesh>
      </group>
      <group position={[4.0, 0.88, 0.42]} rotation={[-aileronAngle, 0, 0]}>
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
      <group position={[0, 1.22, 4.44]} rotation={[0, rudderAngle, 0]}>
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
      <group position={[0, 0.45, 4.42]} rotation={[elevatorAngle, 0, 0]}>
        <mesh position={[0, 0, 0.24]}>
          <boxGeometry args={[3.35, 0.08, 0.48]} />
          <meshStandardMaterial color="#cbd5e1" />
        </mesh>
      </group>

      {/* Tricycle Landing Gear */}
      {/* Nose strut + wheel */}
      <mesh position={[0, -0.58, -2.35]}>
        <cylinderGeometry args={[0.05, 0.05, 0.9, 8]} />
        <meshStandardMaterial color="#94a3b8" />
      </mesh>
      <mesh position={[0, -1.04, -2.35]} rotation={[0, 0, Math.PI / 2]}>
        <cylinderGeometry args={[0.2, 0.2, 0.14, 12]} />
        <meshStandardMaterial color="#111827" roughness={0.9} />
      </mesh>
      {/* Main gear struts + wheels (angled outward from lower fuselage to wheel axles) */}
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
        {propOpacity > 0.02 && (
          <mesh>
            <circleGeometry args={[0.96, 24]} />
            <meshBasicMaterial
              color="#94a3b8"
              transparent
              opacity={propOpacity}
              side={THREE.DoubleSide}
            />
          </mesh>
        )}
      </group>

      {/* Exterior Lights */}
      {/* Beacon on tail fin */}
      <mesh position={[0, 2.12, 3.88]}>
        <sphereGeometry args={[0.1, 8, 8]} />
        <meshBasicMaterial ref={beaconRef} color="#440808" />
      </mesh>
      {/* Port (Red) & Starboard (Green) Nav Lights */}
      <mesh position={[-5.52, 0.94, -0.75]}>
        <sphereGeometry args={[0.1, 8, 8]} />
        <meshBasicMaterial color={actuators.nav_lights ? "#ef4444" : "#3f1414"} />
      </mesh>
      <mesh position={[5.52, 0.94, -0.75]}>
        <sphereGeometry args={[0.1, 8, 8]} />
        <meshBasicMaterial color={actuators.nav_lights ? "#22c55e" : "#143f20"} />
      </mesh>
      {/* Wingtip Strobes */}
      <mesh position={[-5.54, 0.94, -0.35]}>
        <sphereGeometry args={[0.09, 8, 8]} />
        <meshBasicMaterial ref={strobeLRef} color="#222222" />
      </mesh>
      <mesh position={[5.54, 0.94, -0.35]}>
        <sphereGeometry args={[0.09, 8, 8]} />
        <meshBasicMaterial ref={strobeRRef} color="#222222" />
      </mesh>
      {/* Landing / Taxi Light glow */}
      {(actuators.landing_light || actuators.taxi_light) && (
        <mesh position={[-2.2, 0.88, -1.12]}>
          <sphereGeometry args={[0.14, 8, 8]} />
          <meshBasicMaterial color="#fef9c3" />
        </mesh>
      )}
    </group>
  );
}
