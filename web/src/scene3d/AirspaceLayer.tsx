import { useEffect, useMemo } from "react";
import { Line } from "@react-three/drei";
import * as THREE from "three";
import type { AirspaceShelfData } from "../types/telemetry";
import { buildAirspaceShelfGeometryXZ, M_PER_FT, type GeoOrigin } from "./geo3d";

interface AirspaceLayerProps {
  shelves: AirspaceShelfData[];
  origin: GeoOrigin;
  visible: boolean;
}

function airspaceColor(cls: string): string {
  const c = cls.toUpperCase();
  if (c === "B") return "#2563eb";
  if (c === "C") return "#c026d3";
  if (c === "RESTRICTED") return "#ef4444";
  return "#64748b";
}

function airspaceOpacity(cls: string): number {
  const c = cls.toUpperCase();
  if (c === "RESTRICTED") return 0.14;
  if (c === "B") return 0.08;
  return 0.09;
}

function buildWallGeometry(
  loop: [number, number][],
  floorY: number,
  ceilY: number
): THREE.BufferGeometry {
  const segCount = Math.max(0, loop.length - 1);
  const positions = new Float32Array(segCount * 6 * 3);
  let ptr = 0;
  for (let i = 0; i < segCount; i++) {
    const [x0, z0] = loop[i];
    const [x1, z1] = loop[i + 1];
    // Triangle 1
    positions[ptr++] = x0;
    positions[ptr++] = floorY;
    positions[ptr++] = z0;
    positions[ptr++] = x1;
    positions[ptr++] = floorY;
    positions[ptr++] = z1;
    positions[ptr++] = x1;
    positions[ptr++] = ceilY;
    positions[ptr++] = z1;
    // Triangle 2
    positions[ptr++] = x0;
    positions[ptr++] = floorY;
    positions[ptr++] = z0;
    positions[ptr++] = x1;
    positions[ptr++] = ceilY;
    positions[ptr++] = z1;
    positions[ptr++] = x0;
    positions[ptr++] = ceilY;
    positions[ptr++] = z0;
  }
  const geom = new THREE.BufferGeometry();
  geom.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geom.computeVertexNormals();
  return geom;
}

interface PreparedShelf {
  id: string;
  color: string;
  wallOpacity: number;
  floorRing: [number, number, number][];
  ceilRing: [number, number, number][];
  innerFloorRing: [number, number, number][] | null;
  outerWallGeo: THREE.BufferGeometry;
  innerWallGeo: THREE.BufferGeometry | null;
}

export function AirspaceLayer({ shelves, origin, visible }: AirspaceLayerProps) {
  const prepared = useMemo<PreparedShelf[]>(() => {
    if (!visible || shelves.length === 0) return [];
    return shelves.map((shelf) => {
      const { outerLoop, innerLoop } = buildAirspaceShelfGeometryXZ(shelf, origin, 44);
      const floorY = Math.max(2.0, shelf.floor_msl_ft * M_PER_FT);
      const ceilY = Math.max(floorY + 30.0, shelf.ceiling_msl_ft * M_PER_FT);
      const floorRing: [number, number, number][] = outerLoop.map(([x, z]) => [x, floorY, z]);
      const ceilRing: [number, number, number][] = outerLoop.map(([x, z]) => [x, ceilY, z]);
      const innerFloorRing: [number, number, number][] | null = innerLoop
        ? innerLoop.map(([x, z]) => [x, floorY, z])
        : null;
      return {
        id: shelf.id,
        color: airspaceColor(shelf.airspace_class),
        wallOpacity: airspaceOpacity(shelf.airspace_class),
        floorRing,
        ceilRing,
        innerFloorRing,
        outerWallGeo: buildWallGeometry(outerLoop, floorY, ceilY),
        innerWallGeo: innerLoop ? buildWallGeometry(innerLoop, floorY, ceilY) : null,
      };
    });
  }, [shelves, origin, visible]);

  useEffect(() => {
    return () => {
      for (const s of prepared) {
        s.outerWallGeo.dispose();
        s.innerWallGeo?.dispose();
      }
    };
  }, [prepared]);

  if (!visible || prepared.length === 0) return null;

  return (
    <group name="airspace-layer">
      {prepared.map((s) => (
        <group key={s.id}>
          <mesh geometry={s.outerWallGeo}>
            <meshBasicMaterial
              color={s.color}
              transparent
              opacity={s.wallOpacity}
              side={THREE.DoubleSide}
              depthWrite={false}
            />
          </mesh>
          {s.innerWallGeo && (
            <mesh geometry={s.innerWallGeo}>
              <meshBasicMaterial
                color={s.color}
                transparent
                opacity={s.wallOpacity * 0.75}
                side={THREE.DoubleSide}
                depthWrite={false}
              />
            </mesh>
          )}
          <Line
            points={s.floorRing}
            color={s.color}
            lineWidth={1.6}
            transparent
            opacity={0.75}
          />
          <Line
            points={s.ceilRing}
            color={s.color}
            lineWidth={1.0}
            transparent
            opacity={0.35}
          />
          {s.innerFloorRing && (
            <Line
              points={s.innerFloorRing}
              color={s.color}
              lineWidth={1.2}
              transparent
              opacity={0.55}
            />
          )}
        </group>
      ))}
    </group>
  );
}
