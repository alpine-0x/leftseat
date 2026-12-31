import { useEffect, useMemo, useRef } from "react";
import * as THREE from "three";
import type { VerticalObstacleData } from "../types/telemetry";
import {
  M_PER_FT,
  degToRad,
  geoToScenePos,
  groupObstaclesByKind,
  type GeoOrigin,
} from "./geo3d";

interface BuildingsAndObstaclesLayerProps {
  obstacles: VerticalObstacleData[];
  origin: GeoOrigin;
}

interface InstanceTransform {
  x: number;
  y: number;
  z: number;
  sx: number;
  sy: number;
  sz: number;
  rotY: number;
  colorHex?: number;
}

function InstancedBatch({
  geometry,
  material,
  items,
  castShadow = false,
}: {
  geometry: THREE.BufferGeometry;
  material: THREE.Material;
  items: InstanceTransform[];
  castShadow?: boolean;
}) {
  const meshRef = useRef<THREE.InstancedMesh | null>(null);

  useEffect(() => {
    const mesh = meshRef.current;
    if (!mesh || items.length === 0) return;
    const dummy = new THREE.Object3D();
    const color = new THREE.Color();

    for (let i = 0; i < items.length; i++) {
      const it = items[i];
      dummy.position.set(it.x, it.y, it.z);
      dummy.rotation.set(0, it.rotY, 0);
      dummy.scale.set(it.sx, it.sy, it.sz);
      dummy.updateMatrix();
      mesh.setMatrixAt(i, dummy.matrix);
      if (it.colorHex !== undefined) {
        color.setHex(it.colorHex);
        mesh.setColorAt(i, color);
      }
    }
    mesh.instanceMatrix.needsUpdate = true;
    if (mesh.instanceColor) {
      mesh.instanceColor.needsUpdate = true;
    }
    mesh.computeBoundingSphere();
  }, [items]);

  if (items.length === 0) return null;

  return (
    <instancedMesh
      key={items.length}
      ref={meshRef}
      args={[geometry, material, items.length]}
      castShadow={castShadow}
      receiveShadow
      frustumCulled={false}
    />
  );
}

export function BuildingsAndObstaclesLayer({
  obstacles,
  origin,
}: BuildingsAndObstaclesLayerProps) {
  const geometries = useMemo(() => {
    return {
      box: new THREE.BoxGeometry(1, 1, 1),
      cylinder: new THREE.CylinderGeometry(0.45, 0.5, 1, 10),
      cab: new THREE.CylinderGeometry(0.75, 0.52, 1, 8),
      mast: new THREE.CylinderGeometry(0.08, 0.45, 1, 6),
      cone: new THREE.ConeGeometry(0.55, 1, 7),
      sphere: new THREE.SphereGeometry(0.5, 8, 8),
    };
  }, []);

  const materials = useMemo(() => {
    return {
      towerShaft: new THREE.MeshStandardMaterial({
        color: "#e2e8f0",
        roughness: 0.72,
        metalness: 0.12,
      }),
      towerCab: new THREE.MeshStandardMaterial({
        color: "#38bdf8",
        roughness: 0.25,
        metalness: 0.25,
        emissive: "#0284c7",
        emissiveIntensity: 0.35,
      }),
      hangar: new THREE.MeshStandardMaterial({
        color: "#cbd5e1",
        roughness: 0.58,
        metalness: 0.22,
      }),
      terminal: new THREE.MeshStandardMaterial({
        color: "#94a3b8",
        roughness: 0.48,
        metalness: 0.24,
      }),
      skyscraper: new THREE.MeshStandardMaterial({
        color: "#ffffff",
        roughness: 0.42,
        metalness: 0.18,
        emissive: "#1e293b",
        emissiveIntensity: 0.18,
      }),
      bridge: new THREE.MeshStandardMaterial({
        color: "#ffffff",
        roughness: 0.5,
        metalness: 0.2,
      }),
      mast: new THREE.MeshStandardMaterial({
        color: "#f8fafc",
        roughness: 0.45,
        metalness: 0.5,
      }),
      beacon: new THREE.MeshStandardMaterial({
        color: "#ef4444",
        emissive: "#ef4444",
        emissiveIntensity: 2.2,
        roughness: 0.2,
      }),
      treeTrunk: new THREE.MeshStandardMaterial({
        color: "#5c4033",
        roughness: 0.95,
      }),
      treeCrown: new THREE.MeshStandardMaterial({
        color: "#1e4d2b",
        roughness: 0.88,
      }),
    };
  }, []);

  useEffect(() => {
    return () => {
      Object.values(geometries).forEach((g) => g.dispose());
      Object.values(materials).forEach((m) => m.dispose());
    };
  }, [geometries, materials]);

  const batches = useMemo(() => {
    const grouped = groupObstaclesByKind(obstacles);
    const towerShafts: InstanceTransform[] = [];
    const towerCabs: InstanceTransform[] = [];
    const hangars: InstanceTransform[] = [];
    const terminals: InstanceTransform[] = [];
    const skyscrapers: InstanceTransform[] = [];
    const bridges: InstanceTransform[] = [];
    const masts: InstanceTransform[] = [];
    const beacons: InstanceTransform[] = [];
    const treeTrunks: InstanceTransform[] = [];
    const treeCrowns: InstanceTransform[] = [];

    const toBase = (obs: VerticalObstacleData) => {
      const [x, yBase, z] = geoToScenePos(obs.lat_deg, obs.lon_deg, obs.base_elev_ft, origin);
      const hM = Math.max(2.0, obs.height_agl_ft * M_PER_FT);
      const rotY = -degToRad(obs.heading_true_deg || 0);
      return { x, yBase, z, hM, rotY };
    };

    // 1. Airport Control Towers (shaft + flared glass cab + roof beacon)
    for (const obs of grouped.TOWER ?? []) {
      const { x, yBase, z, hM, rotY } = toBase(obs);
      const shaftH = hM * 0.78;
      const cabH = Math.max(3.5, hM * 0.22);
      const w = Math.max(8, obs.width_m);
      towerShafts.push({
        x,
        y: yBase + shaftH * 0.5,
        z,
        sx: w * 0.72,
        sy: shaftH,
        sz: w * 0.72,
        rotY,
      });
      towerCabs.push({
        x,
        y: yBase + shaftH + cabH * 0.5,
        z,
        sx: w * 1.15,
        sy: cabH,
        sz: w * 1.15,
        rotY,
      });
      if (obs.lit_beacon) {
        beacons.push({
          x,
          y: yBase + hM + 2.2,
          z,
          sx: 2.6,
          sy: 2.6,
          sz: 2.6,
          rotY: 0,
        });
      }
    }

    // 2. Hangars & Terminals
    for (const obs of grouped.HANGAR ?? []) {
      const { x, yBase, z, hM, rotY } = toBase(obs);
      hangars.push({
        x,
        y: yBase + hM * 0.5,
        z,
        sx: obs.width_m,
        sy: hM,
        sz: obs.depth_m,
        rotY,
      });
    }
    for (const obs of grouped.TERMINAL ?? []) {
      const { x, yBase, z, hM, rotY } = toBase(obs);
      terminals.push({
        x,
        y: yBase + hM * 0.5,
        z,
        sx: obs.width_m,
        sy: hM,
        sz: obs.depth_m,
        rotY,
      });
    }

    // 3. Downtown Skylines
    const skyPalette = [0x64748b, 0x475569, 0x7dd3fc, 0x94a3b8, 0x526478];
    (grouped.SKYSCRAPER ?? []).forEach((obs, idx) => {
      const { x, yBase, z, hM, rotY } = toBase(obs);
      skyscrapers.push({
        x,
        y: yBase + hM * 0.5,
        z,
        sx: obs.width_m,
        sy: hM,
        sz: obs.depth_m,
        rotY,
        colorHex: skyPalette[idx % skyPalette.length],
      });
      if (obs.lit_beacon) {
        beacons.push({
          x,
          y: yBase + hM + 3.0,
          z,
          sx: 3.5,
          sy: 3.5,
          sz: 3.5,
          rotY: 0,
        });
      }
    });

    // 4. Major Bay Bridges (International Orange for Golden Gate, steel gray for Bay/Dumbarton/SMH)
    for (const obs of grouped.BRIDGE ?? []) {
      const { x, yBase, z, hM, rotY } = toBase(obs);
      const isGoldenGate = obs.id.includes("_GG_") || obs.name.toLowerCase().includes("golden gate");
      const isDeck = obs.depth_m > 200.0;
      const colorHex = isGoldenGate ? 0xc0362c : 0x94a3b8;
      if (isDeck) {
        // Elevated roadway deck suspended near top_msl_ft
        const deckThick = 8.0;
        bridges.push({
          x,
          y: yBase + hM - deckThick * 0.5,
          z,
          sx: obs.width_m,
          sy: deckThick,
          sz: obs.depth_m,
          rotY,
          colorHex,
        });
      } else {
        bridges.push({
          x,
          y: yBase + hM * 0.5,
          z,
          sx: obs.width_m,
          sy: hM,
          sz: obs.depth_m,
          rotY,
          colorHex,
        });
      }
      if (obs.lit_beacon) {
        beacons.push({
          x,
          y: yBase + hM + 3.0,
          z,
          sx: 3.6,
          sy: 3.6,
          sz: 3.6,
          rotY: 0,
        });
      }
    }

    // 5. Mountain/Ridge Radio Masts (Sutro Tower, Mt. Diablo, Loma Prieta, etc.)
    for (const obs of grouped.MAST ?? []) {
      const { x, yBase, z, hM, rotY } = toBase(obs);
      masts.push({
        x,
        y: yBase + hM * 0.5,
        z,
        sx: Math.max(12.0, obs.width_m),
        sy: hM,
        sz: Math.max(12.0, obs.depth_m),
        rotY,
      });
      if (obs.lit_beacon) {
        beacons.push({
          x,
          y: yBase + hM + 4.0,
          z,
          sx: 5.0,
          sy: 5.0,
          sz: 5.0,
          rotY: 0,
        });
      }
    }

    // 6. Threshold / Departure Conifer Tree Clusters (3 clustered trees per charted TREES obstacle)
    const treeOffsets = [
      [0, 0, 1.0],
      [-0.28, 0.22, 0.86],
      [0.26, -0.20, 0.90],
    ];
    for (const obs of grouped.TREES ?? []) {
      const { x, yBase, z, hM } = toBase(obs);
      const spread = Math.max(10.0, obs.width_m * 0.65);
      for (const [ox, oz, scale] of treeOffsets) {
        const th = hM * scale;
        const tx = x + ox * spread;
        const tz = z + oz * spread;
        const trunkH = th * 0.28;
        const crownH = th * 0.78;
        treeTrunks.push({
          x: tx,
          y: yBase + trunkH * 0.5,
          z: tz,
          sx: 2.2,
          sy: trunkH,
          sz: 2.2,
          rotY: 0,
        });
        treeCrowns.push({
          x: tx,
          y: yBase + trunkH + crownH * 0.45,
          z: tz,
          sx: Math.max(9.0, obs.width_m * 0.36 * scale),
          sy: crownH,
          sz: Math.max(9.0, obs.depth_m * 0.36 * scale),
          rotY: 0,
        });
      }
    }

    return {
      towerShafts,
      towerCabs,
      hangars,
      terminals,
      skyscrapers,
      bridges,
      masts,
      beacons,
      treeTrunks,
      treeCrowns,
    };
  }, [obstacles, origin]);

  if (obstacles.length === 0) return null;

  return (
    <group>
      <InstancedBatch
        geometry={geometries.cylinder}
        material={materials.towerShaft}
        items={batches.towerShafts}
        castShadow
      />
      <InstancedBatch
        geometry={geometries.cab}
        material={materials.towerCab}
        items={batches.towerCabs}
      />
      <InstancedBatch
        geometry={geometries.box}
        material={materials.hangar}
        items={batches.hangars}
        castShadow
      />
      <InstancedBatch
        geometry={geometries.box}
        material={materials.terminal}
        items={batches.terminals}
        castShadow
      />
      <InstancedBatch
        geometry={geometries.box}
        material={materials.skyscraper}
        items={batches.skyscrapers}
        castShadow
      />
      <InstancedBatch
        geometry={geometries.box}
        material={materials.bridge}
        items={batches.bridges}
      />
      <InstancedBatch
        geometry={geometries.mast}
        material={materials.mast}
        items={batches.masts}
      />
      <InstancedBatch
        geometry={geometries.sphere}
        material={materials.beacon}
        items={batches.beacons}
      />
      <InstancedBatch
        geometry={geometries.cylinder}
        material={materials.treeTrunk}
        items={batches.treeTrunks}
      />
      <InstancedBatch
        geometry={geometries.cone}
        material={materials.treeCrown}
        items={batches.treeCrowns}
      />
    </group>
  );
}
