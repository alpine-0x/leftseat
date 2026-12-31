import { useEffect, useMemo } from "react";
import * as THREE from "three";
import type { TerrainPatchData, WorldTerrainData } from "../types/telemetry";
import {
  M_PER_FT,
  geoToScenePos,
  isPatchCellWater,
  isRegionalQuadCoveredByLocalPatches,
  samplePatchElevationFt,
  terrainVertexColor,
  type GeoOrigin,
} from "./geo3d";

interface TerrainMeshProps {
  terrain: WorldTerrainData | null;
  origin: GeoOrigin;
}

function buildGeoreferencedPatchGeometry(
  patch: TerrainPatchData,
  origin: GeoOrigin,
  regionalPatch: TerrainPatchData | null,
  localPatches: TerrainPatchData[],
  localIndex: number = 0
): THREE.BufferGeometry {
  const nLat = patch.n_lat;
  const nLon = patch.n_lon;
  const isLocal = patch.lod === "local";
  const baseDepressM = isLocal ? 1.2 + localIndex * 0.14 : 4.0;

  const vertCount = nLat * nLon;
  const positions = new Float32Array(vertCount * 3);
  const colors = new Float32Array(vertCount * 3);

  const dLat = (patch.lat_max_deg - patch.lat_min_deg) / Math.max(1, nLat - 1);
  const dLon = (patch.lon_max_deg - patch.lon_min_deg) / Math.max(1, nLon - 1);

  // Approximate meters per cell for slope-aware rock/snow shading
  const midLat = 0.5 * (patch.lat_min_deg + patch.lat_max_deg);
  const dyM = Math.max(1.0, dLat * 110992.0);
  const dxM = Math.max(1.0, dLon * 111320.0 * Math.max(0.2, Math.cos((midLat * Math.PI) / 180.0)));

  for (let row = 0; row < nLat; row++) {
    const lat = patch.lat_min_deg + row * dLat;
    const elevRow = patch.elev_ft[row];
    const prevRow = patch.elev_ft[Math.max(0, row - 1)];
    const nextRow = patch.elev_ft[Math.min(nLat - 1, row + 1)];

    for (let col = 0; col < nLon; col++) {
      const lon = patch.lon_min_deg + col * dLon;
      let elevFt = elevRow?.[col] ?? 0;
      const water = isPatchCellWater(patch, row, col);

      // For regional mesh vertices falling inside a high-res local patch, clamp to local DEM
      // elevation so coarse ~3 km regional triangles can never poke above deep mountain valleys
      // (such as KTVL South Lake Tahoe or KHAF coastal valley) along the cutout seam.
      if (!isLocal && localPatches.length > 0) {
        for (const lp of localPatches) {
          if (
            lat >= lp.lat_min_deg &&
            lat <= lp.lat_max_deg &&
            lon >= lp.lon_min_deg &&
            lon <= lp.lon_max_deg
          ) {
            elevFt = Math.min(elevFt, samplePatchElevationFt(lp, lat, lon));
          }
        }
      }

      const [x, yBase, z] = geoToScenePos(lat, lon, elevFt, origin);
      let yM = yBase - baseDepressM;

      // Smoothly stitch outer 4 border rings of local high-res patches onto the regional surface
      // so there is zero cliff, zero seam gap, and zero Z-fighting across Dual-LOD transitions.
      if (isLocal) {
        const edgeDist = Math.min(row, col, nLat - 1 - row, nLon - 1 - col);
        if (edgeDist < 4) {
          const blend = 1.0 - edgeDist / 4.0;
          const regTargetYM = regionalPatch
            ? samplePatchElevationFt(regionalPatch, lat, lon) * M_PER_FT - 4.25
            : yBase - 4.5;
          yM = (1.0 - blend) * yM + blend * regTargetYM;
        }
      }

      const idx = row * nLon + col;
      positions[idx * 3] = x;
      positions[idx * 3 + 1] = yM;
      positions[idx * 3 + 2] = z;

      const zN = nextRow?.[col] ?? elevFt;
      const zS = prevRow?.[col] ?? elevFt;
      const zE = elevRow?.[Math.min(nLon - 1, col + 1)] ?? elevFt;
      const zW = elevRow?.[Math.max(0, col - 1)] ?? elevFt;
      const dzDn = ((zN - zS) * M_PER_FT) / (2.0 * dyM);
      const dzDe = ((zE - zW) * M_PER_FT) / (2.0 * dxM);
      const slopeRad = Math.atan(Math.hypot(dzDn, dzDe));

      const [r, g, b] = terrainVertexColor(elevFt, water, slopeRad);
      colors[idx * 3] = r;
      colors[idx * 3 + 1] = g;
      colors[idx * 3 + 2] = b;
    }
  }

  // Build triangle index buffer with +Y upward normals (row increases North = -Z, col increases East = +X).
  // Omit regional quads strictly covered by a high-res local patch interior so coarse regional
  // triangles never bury runways or valleys (e.g., KTVL/KHAF/KDVO).
  const cellCount = (nLat - 1) * (nLon - 1);
  const indicesArr = new Uint32Array(cellCount * 6);
  let ptr = 0;
  for (let row = 0; row < nLat - 1; row++) {
    const qLat0 = patch.lat_min_deg + row * dLat;
    const qLat1 = patch.lat_min_deg + (row + 1) * dLat;
    for (let col = 0; col < nLon - 1; col++) {
      if (!isLocal && localPatches.length > 0) {
        const qLon0 = patch.lon_min_deg + col * dLon;
        const qLon1 = patch.lon_min_deg + (col + 1) * dLon;
        if (isRegionalQuadCoveredByLocalPatches(qLat0, qLat1, qLon0, qLon1, localPatches, 2)) {
          continue;
        }
      }
      const a = row * nLon + col; // SW
      const b = row * nLon + (col + 1); // SE
      const c = (row + 1) * nLon + col; // NW
      const d = (row + 1) * nLon + (col + 1); // NE
      // CCW looking down from +Y: (a, b, d) and (a, d, c)
      indicesArr[ptr++] = a;
      indicesArr[ptr++] = b;
      indicesArr[ptr++] = d;
      indicesArr[ptr++] = a;
      indicesArr[ptr++] = d;
      indicesArr[ptr++] = c;
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  geo.setIndex(new THREE.BufferAttribute(indicesArr.subarray(0, ptr), 1));
  geo.computeVertexNormals();
  return geo;
}

function buildLegacyTerrainGeometry(terrain: WorldTerrainData): THREE.BufferGeometry {
  const n = terrain.grid_size;
  const size = terrain.span_m * 2;
  const geo = new THREE.PlaneGeometry(size, size, n - 1, n - 1);
  geo.rotateX(-Math.PI / 2);

  const pos = geo.attributes.position as THREE.BufferAttribute;
  const colors = new Float32Array(pos.count * 3);

  for (let row = 0; row < n; row++) {
    const northIdx = n - 1 - row;
    const elevRow = terrain.elev_ft[northIdx];
    for (let col = 0; col < n; col++) {
      const idx = row * n + col;
      const elevFt = elevRow ? elevRow[col] ?? 0 : 0;
      const yM = elevFt * M_PER_FT - 1.2;
      pos.setY(idx, yM);

      const [r, g, b] = terrainVertexColor(elevFt, elevFt <= 2.0, 0);
      colors[idx * 3] = r;
      colors[idx * 3 + 1] = g;
      colors[idx * 3 + 2] = b;
    }
  }

  geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  geo.computeVertexNormals();
  return geo;
}

export function TerrainMesh({ terrain, origin }: TerrainMeshProps) {
  const hasPatches = Boolean(terrain?.patches && terrain.patches.length > 0);

  const patchGeometries = useMemo(() => {
    if (!terrain?.patches || terrain.patches.length === 0) return [];
    const regionalPatch = terrain.patches.find((p) => p.lod === "regional") ?? null;
    const localPatches = terrain.patches.filter((p) => p.lod === "local");
    let localCounter = 0;
    return terrain.patches.map((patch) => {
      const lIdx = patch.lod === "local" ? localCounter++ : 0;
      return {
        id: patch.id,
        lod: patch.lod,
        geometry: buildGeoreferencedPatchGeometry(patch, origin, regionalPatch, localPatches, lIdx),
      };
    });
  }, [terrain, origin]);

  const legacyGeometry = useMemo(() => {
    if (!terrain || hasPatches) return null;
    return buildLegacyTerrainGeometry(terrain);
  }, [terrain, hasPatches]);

  useEffect(() => {
    return () => {
      for (const item of patchGeometries) {
        item.geometry.dispose();
      }
      legacyGeometry?.dispose();
    };
  }, [patchGeometries, legacyGeometry]);

  return (
    <group>
      {patchGeometries.map((item) => (
        <mesh
          key={item.id}
          geometry={item.geometry}
          receiveShadow
          renderOrder={item.lod === "local" ? 2 : 1}
        >
          <meshStandardMaterial
            vertexColors
            roughness={0.88}
            metalness={0.05}
            flatShading={false}
          />
        </mesh>
      ))}

      {legacyGeometry && (
        <mesh geometry={legacyGeometry} receiveShadow>
          <meshStandardMaterial
            vertexColors
            roughness={0.92}
            metalness={0.04}
            flatShading={false}
          />
        </mesh>
      )}

      {/* Sea-level ocean horizon plane (kept slightly below regional ocean mesh when Dual-LOD active) */}
      <mesh
        rotation={[-Math.PI / 2, 0, 0]}
        position={[0, hasPatches ? -9.0 : -0.6, 0]}
      >
        <planeGeometry args={[hasPatches ? 650000 : 240000, hasPatches ? 650000 : 240000]} />
        <meshStandardMaterial
          color="#0d2f4b"
          roughness={0.35}
          metalness={0.22}
          transparent
          opacity={0.92}
        />
      </mesh>
    </group>
  );
}
