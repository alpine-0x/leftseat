import { useEffect, useMemo } from "react";
import * as THREE from "three";
import type { WorldTerrainData } from "../types/telemetry";
import { M_PER_FT } from "./geo3d";

interface TerrainMeshProps {
  terrain: WorldTerrainData | null;
}

function elevationColor(elevFt: number): [number, number, number] {
  if (elevFt <= 2.0) return [0.09, 0.24, 0.36]; // Bay / ocean shoreline
  if (elevFt <= 120.0) return [0.22, 0.36, 0.24]; // Flat bayshore / valley floor
  if (elevFt <= 900.0) return [0.30, 0.42, 0.25]; // Rolling foothills
  if (elevFt <= 2600.0) return [0.38, 0.40, 0.26]; // Santa Cruz ridges
  if (elevFt <= 5500.0) return [0.43, 0.39, 0.31]; // High chaparral / timber
  return [0.64, 0.66, 0.70]; // High Sierra peaks
}

export function TerrainMesh({ terrain }: TerrainMeshProps) {
  const geometry = useMemo(() => {
    if (!terrain) return null;
    const n = terrain.grid_size;
    const size = terrain.span_m * 2;
    const geo = new THREE.PlaneGeometry(size, size, n - 1, n - 1);
    // Rotate plane into XZ (Y-up): default PlaneGeometry lies in XY with +Y up.
    // After rotateX(-PI/2), vertex row 0 (was +Y) becomes -Z (North), row n-1 becomes +Z (South).
    geo.rotateX(-Math.PI / 2);

    const pos = geo.attributes.position as THREE.BufferAttribute;
    const colors = new Float32Array(pos.count * 3);

    for (let row = 0; row < n; row++) {
      // terrain.elev_ft[0] is South (-span_m), terrain.elev_ft[n-1] is North (+span_m)
      const northIdx = n - 1 - row;
      const elevRow = terrain.elev_ft[northIdx];
      for (let col = 0; col < n; col++) {
        const idx = row * n + col;
        const elevFt = elevRow ? elevRow[col] ?? 0 : 0;
        // Slightly depress terrain by 1.2m below runways so runway asphalt sits crisp without z-fighting
        const yM = elevFt * M_PER_FT - 1.2;
        pos.setY(idx, yM);

        const [r, g, b] = elevationColor(elevFt);
        colors[idx * 3] = r;
        colors[idx * 3 + 1] = g;
        colors[idx * 3 + 2] = b;
      }
    }

    geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
    geo.computeVertexNormals();
    return geo;
  }, [terrain]);

  useEffect(() => {
    return () => {
      geometry?.dispose();
    };
  }, [geometry]);

  return (
    <group>
      {geometry && (
        <mesh geometry={geometry} receiveShadow>
          <meshStandardMaterial
            vertexColors
            roughness={0.92}
            metalness={0.04}
            flatShading={false}
          />
        </mesh>
      )}
      {/* San Francisco Bay & Pacific Ocean sea-level water plane */}
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.6, 0]}>
        <planeGeometry args={[240000, 240000]} />
        <meshStandardMaterial
          color="#0e314d"
          roughness={0.35}
          metalness={0.25}
          transparent
          opacity={0.9}
        />
      </mesh>
    </group>
  );
}
