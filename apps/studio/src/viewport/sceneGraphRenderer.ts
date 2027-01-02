import * as THREE from 'three';
import {
  QuatWxyz,
  SceneBodyNode,
  SceneGeomNode,
  SceneGraphPayload,
  SceneJointNode,
  SceneMeshAsset,
  SitePoseCompact,
  Vec3,
  decodeFloat32ArrayBase64,
  decodeUint32ArrayBase64,
} from '../protocol/types';
import { readCssToken } from '../ui/theme';

export type PbrMaterialClass =
  | 'ceramic_white'
  | 'anodized_dark'
  | 'cnc_aluminum'
  | 'matte_polymer'
  | 'workbench_table'
  | 'explicit_pbr'
  | 'collision_overlay';

export interface PbrClassificationResult {
  kind: PbrMaterialClass;
  material: THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial;
}

const DEFAULT_FALLBACK_METALLIC = 0.15;
const DEFAULT_FALLBACK_ROUGHNESS = 0.55;
const QUAT_NORM_EPS = 1e-8;

/**
 * Safely writes a MuJoCo `[w, x, y, z]` quaternion into a Three.js `Quaternion(x, y, z, w)`
 * with degeneracy & non-finite guard: falls back to identity `(0, 0, 0, 1)` when `norm < 1e-8`
 * and always normalizes to unit length so Three.js transform matrices never produce `NaN`.
 */
export function setNormalizedQuatWxyz(
  target: THREE.Quaternion,
  qw: number,
  qx: number,
  qy: number,
  qz: number
): void {
  if (
    !Number.isFinite(qw) ||
    !Number.isFinite(qx) ||
    !Number.isFinite(qy) ||
    !Number.isFinite(qz)
  ) {
    target.set(0, 0, 0, 1);
    return;
  }
  const norm = Math.hypot(qw, qx, qy, qz);
  if (norm < QUAT_NORM_EPS) {
    target.set(0, 0, 0, 1);
    return;
  }
  const inv = 1 / norm;
  target.set(qx * inv, qy * inv, qz * inv, qw * inv);
}

function clamp(v: number, lo: number, hi: number): number {
  if (!Number.isFinite(v)) return lo;
  return Math.max(lo, Math.min(hi, v));
}

function rgbToHsl(r: number, g: number, b: number): { h: number; s: number; l: number } {
  const max = Math.max(r, g, b);
  const min = Math.min(r, g, b);
  const l = (max + min) * 0.5;
  if (max === min) return { h: 0, s: 0, l };
  const d = max - min;
  const s = l > 0.5 ? d / (2 - max - min) : d / (max + min);
  let h = 0;
  if (max === r) h = (g - b) / d + (g < b ? 6 : 0);
  else if (max === g) h = (b - r) / d + 2;
  else h = (r - g) / d + 4;
  h /= 6;
  return { h, s, l };
}

/**
 * Classifies a MuJoCo `SceneGeomNode` into an industrial PBR Three.js material
 * strictly following SimDesigner v0.2 §1.5 rules:
 * - Default visual meshes are opaque (`transparent: false, opacity: 1.0`) unless `rgba[3] < 0.99`.
 * - Ceramic/painted white -> `MeshPhysicalMaterial` with clearcoat 0.68 & clamped luminance <= #EFF2F6.
 * - Anodized dark metal -> `MeshStandardMaterial` with floor >= #1F2530, metalness 0.68, roughness 0.34.
 * - CNC aluminum / steel -> `MeshPhysicalMaterial` with metalness 0.84, roughness 0.26, clearcoat 0.12.
 * - Matte engineering polymer (PA12) -> `MeshPhysicalMaterial` with saturation x0.85, roughness 0.50.
 * - Workbench / table -> `MeshStandardMaterial` matte slate/wood, roughness 0.74.
 */
export function classifyPbrMaterial(
  geom: SceneGeomNode,
  isLight = false
): PbrClassificationResult {
  const r = clamp(geom.rgba[0], 0, 1);
  const g = clamp(geom.rgba[1], 0, 1);
  const b = clamp(geom.rgba[2], 0, 1);
  const a = clamp(geom.rgba[3], 0, 1);
  const isTransparent = a < 0.99;

  const combinedName = `${geom.name} ${geom.body_name}`.toLowerCase();
  const isTable =
    combinedName.includes('table') ||
    combinedName.includes('desk') ||
    combinedName.includes('bench');

  const hsl = rgbToHsl(r, g, b);
  const chroma = Math.max(r, g, b) - Math.min(r, g, b);

  // 0. Non-ground plane geom fallback -> matte studio surface (never metallic mirror)
  if (geom.geom_type === 'plane') {
    const planeColor = new THREE.Color(isLight ? '#E8EDF3' : '#161C26');
    const mat = new THREE.MeshStandardMaterial({
      color: planeColor,
      roughness: 0.92,
      metalness: 0.0,
      transparent: isTransparent,
      opacity: isTransparent ? a : 1.0,
    });
    return { kind: 'workbench_table', material: mat };
  }

  // 1. Workbench / Table surface
  if (isTable) {
    const tableColor = new THREE.Color(isLight ? '#D8C7B0' : '#252C38');
    // Blend slightly with authored color if author gave non-gray tint
    if (hsl.s > 0.18 && chroma >= 0.08) {
      tableColor.lerp(new THREE.Color().setRGB(r, g, b, THREE.SRGBColorSpace), 0.35);
    }
    const mat = new THREE.MeshStandardMaterial({
      color: tableColor,
      roughness: 0.74,
      metalness: 0.02,
      transparent: isTransparent,
      opacity: isTransparent ? a : 1.0,
    });
    return { kind: 'workbench_table', material: mat };
  }

  // 2. Industrial ceramic / painted white (L > 0.76 && low saturation / low chroma)
  if (hsl.l > 0.76 && (hsl.s < 0.14 || chroma < 0.08)) {
    const maxC = 0xef / 255;
    const color = new THREE.Color().setRGB(
      Math.min(r, maxC),
      Math.min(g, 0xf2 / 255),
      Math.min(b, 0xf6 / 255),
      THREE.SRGBColorSpace
    );
    const mat = new THREE.MeshPhysicalMaterial({
      color,
      roughness: 0.25,
      metalness: 0.04,
      clearcoat: 0.68,
      clearcoatRoughness: 0.16,
      transparent: isTransparent,
      opacity: isTransparent ? a : 1.0,
    });
    return { kind: 'ceramic_white', material: mat };
  }

  // 3. Anodized black / dark motor housing (L < 0.28 && low saturation / low chroma)
  if (hsl.l < 0.28 && (hsl.s < 0.16 || chroma < 0.08)) {
    const color = new THREE.Color().setRGB(
      Math.max(r, 0x1f / 255),
      Math.max(g, 0x25 / 255),
      Math.max(b, 0x30 / 255),
      THREE.SRGBColorSpace
    );
    const mat = new THREE.MeshStandardMaterial({
      color,
      roughness: 0.34,
      metalness: 0.68,
      envMapIntensity: 1.15,
      transparent: isTransparent,
      opacity: isTransparent ? a : 1.0,
    });
    return { kind: 'anodized_dark', material: mat };
  }

  // 4. CNC Aluminum / Stainless steel (0.28 <= L <= 0.76 && low saturation / low chroma)
  if (hsl.l >= 0.28 && hsl.l <= 0.76 && (hsl.s < 0.14 || chroma < 0.09)) {
    const color = new THREE.Color().setRGB(r, g, b, THREE.SRGBColorSpace);
    const mat = new THREE.MeshPhysicalMaterial({
      color,
      roughness: 0.26,
      metalness: 0.84,
      clearcoat: 0.12,
      envMapIntensity: 1.1,
      transparent: isTransparent,
      opacity: isTransparent ? a : 1.0,
    });
    return { kind: 'cnc_aluminum', material: mat };
  }

  // 5. Explicit non-default PBR metallic/roughness authored in MJCF/GLB
  const hasExplicitPbr =
    Math.abs(geom.metallic - DEFAULT_FALLBACK_METALLIC) > 0.05 &&
    geom.metallic > 0.45 &&
    Math.abs(geom.roughness - DEFAULT_FALLBACK_ROUGHNESS) > 0.05;
  if (hasExplicitPbr) {
    const color = new THREE.Color().setRGB(r, g, b, THREE.SRGBColorSpace);
    const mat = new THREE.MeshPhysicalMaterial({
      color,
      metalness: clamp(geom.metallic, 0, 1),
      roughness: clamp(geom.roughness, 0.08, 0.98),
      clearcoat: clamp((1 - geom.roughness) * 0.35, 0, 0.5),
      transparent: isTransparent,
      opacity: isTransparent ? a : 1.0,
    });
    return { kind: 'explicit_pbr', material: mat };
  }

  // 6. Matte engineering plastic / 3D printed PA12 (S >= 0.14)
  const color = new THREE.Color().setHSL(hsl.h, clamp(hsl.s * 0.85, 0, 1), clamp(hsl.l, 0.12, 0.86));
  const mat = new THREE.MeshPhysicalMaterial({
    color,
    roughness: 0.50,
    metalness: 0.04,
    clearcoat: 0.14,
    clearcoatRoughness: 0.42,
    transparent: isTransparent,
    opacity: isTransparent ? a : 1.0,
  });
  return { kind: 'matte_polymer', material: mat };
}

/**
 * Decodes a `SceneMeshAsset` from little-endian base64 float32/uint32 buffers into a
 * validated Three.js `BufferGeometry`. Returns null if buffers are malformed, misaligned,
 * out-of-range, or contain non-finite values.
 */
export function buildMeshBufferGeometry(asset: SceneMeshAsset): THREE.BufferGeometry | null {
  if (asset.vertex_count <= 0 || asset.triangle_count <= 0) return null;
  const positions = decodeFloat32ArrayBase64(asset.positions_f32_b64, asset.vertex_count * 3);
  if (!positions) return null;

  const indices = decodeUint32ArrayBase64(asset.indices_u32_b64, asset.triangle_count * 3);
  if (!indices) return null;

  // Verify every index is strictly within [0, vertex_count)
  for (let i = 0; i < indices.length; i++) {
    if (indices[i]! >= asset.vertex_count) {
      return null;
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  geo.setIndex(new THREE.BufferAttribute(indices, 1));

  const normals =
    asset.normals_f32_b64.length > 0
      ? decodeFloat32ArrayBase64(asset.normals_f32_b64, asset.vertex_count * 3)
      : null;

  if (normals) {
    geo.setAttribute('normal', new THREE.BufferAttribute(normals, 3));
  } else {
    geo.computeVertexNormals();
  }
  geo.computeBoundingSphere();
  geo.computeBoundingBox();
  return geo;
}

/**
 * Builds a Three.js `BufferGeometry` for any of the 7 MuJoCo geom primitives:
 * `plane`, `sphere`, `capsule`, `cylinder`, `box`, `ellipsoid`, `mesh`.
 *
 * Strictly aligns with SimArchitect §1.4 & §1.6:
 * - ONLY `cylinder` and `capsule` receive a one-time static `geo.rotateX(Math.PI / 2)`
 *   to align Three.js Y-axis primitives to MuJoCo's local Z axis.
 * - `mesh` geometries are reused from `meshGeoCache` (never duplicated).
 */
export function buildGeomBufferGeometry(
  geom: SceneGeomNode,
  meshGeoCache: ReadonlyMap<number, THREE.BufferGeometry>,
  boundsRadius = 1.0
): { geometry: THREE.BufferGeometry; shared: boolean } | null {
  const sx = Number.isFinite(geom.size[0]) ? Math.abs(geom.size[0]) : 0.05;
  const sy = Number.isFinite(geom.size[1]) ? Math.abs(geom.size[1]) : 0.05;
  const sz = Number.isFinite(geom.size[2]) ? Math.abs(geom.size[2]) : 0.05;

  switch (geom.geom_type) {
    case 'plane': {
      const extent = Math.max(boundsRadius * 6, 8.0);
      const w = sx > 1e-4 ? sx * 2 : extent;
      const h = sy > 1e-4 ? sy * 2 : extent;
      // MuJoCo plane lies in local XY with +Z normal, matching Three.js PlaneGeometry natively!
      return { geometry: new THREE.PlaneGeometry(w, h), shared: false };
    }
    case 'sphere': {
      const r = Math.max(1e-4, sx);
      return { geometry: new THREE.SphereGeometry(r, 24, 18), shared: false };
    }
    case 'capsule': {
      const r = Math.max(1e-4, sx);
      const len = Math.max(1e-4, sy * 2);
      const geo = new THREE.CapsuleGeometry(r, len, 10, 20);
      geo.rotateX(Math.PI / 2);
      return { geometry: geo, shared: false };
    }
    case 'cylinder': {
      const r = Math.max(1e-4, sx);
      const h = Math.max(1e-4, sy * 2);
      const geo = new THREE.CylinderGeometry(r, r, h, 24);
      geo.rotateX(Math.PI / 2);
      return { geometry: geo, shared: false };
    }
    case 'box': {
      const geo = new THREE.BoxGeometry(
        Math.max(1e-4, sx * 2),
        Math.max(1e-4, sy * 2),
        Math.max(1e-4, sz * 2)
      );
      return { geometry: geo, shared: false };
    }
    case 'ellipsoid': {
      const geo = new THREE.SphereGeometry(1, 24, 18);
      geo.scale(Math.max(1e-4, sx), Math.max(1e-4, sy), Math.max(1e-4, sz));
      return { geometry: geo, shared: false };
    }
    case 'mesh': {
      if (geom.mesh_id === undefined || geom.mesh_id === null) return null;
      const cached = meshGeoCache.get(geom.mesh_id);
      if (!cached) return null;
      return { geometry: cached, shared: true };
    }
    default:
      return null;
  }
}

interface BuiltBodyRecord {
  spec: SceneBodyNode;
  group: THREE.Group;
  visualGroup: THREE.Group;
  collisionGroup: THREE.Group;
  wireframeGroup: THREE.Group;
  jointGroup: THREE.Group;
  siteGroup: THREE.Group;
  visualMaterials: Array<THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial>;
  geomSpecs: SceneGeomNode[];
}

export interface SceneGraphVisibilityFlags {
  visual: boolean;
  collision: boolean;
  wireframe: boolean;
  joints: boolean;
}

/**
 * Universal data-driven Three.js SceneGraphRenderer (Actua Studio v0.2).
 *
 * Mounts inside `ThreeViewport.sceneRoot` (which carries the SINGLE `rotation.x = -Math.PI / 2`
 * MuJoCo Z-up -> Three.js Y-up basis transform).
 *
 * Every `body_id` owns a direct `THREE.Group` child of `this.root` driven by MuJoCo native
 * world Z-up `[px, py, pz, qw, qx, qy, qz]` poses with zero per-geom matrix overhead.
 */
export class SceneGraphRenderer {
  public readonly root = new THREE.Group();

  private graph: SceneGraphPayload | null = null;
  private bodyNodes: Array<THREE.Group | null> = [];
  private bodyById = new Map<number, BuiltBodyRecord>();
  private bodyByName = new Map<string, BuiltBodyRecord>();
  private meshGeoCache = new Map<number, THREE.BufferGeometry>();
  private meshShaDedup = new Map<string, THREE.BufferGeometry>();
  private ownedGeometries = new Set<THREE.BufferGeometry>();
  private ownedMaterials = new Set<THREE.Material>();

  private collisionFillMat: THREE.MeshStandardMaterial | null = null;
  private collisionWireMat: THREE.LineBasicMaterial | null = null;
  private topoWireMat: THREE.LineBasicMaterial | null = null;
  private jointAxisMat: THREE.MeshBasicMaterial | null = null;
  private jointLimitMat: THREE.LineBasicMaterial | null = null;

  private flags: SceneGraphVisibilityFlags = {
    visual: true,
    collision: false,
    wireframe: false,
    joints: false,
  };

  private selectedBodyId: number | null = null;
  private hoveredBodyId: number | null = null;
  private hiddenBodyIds = new Set<number>();
  private isolatedBodyId: number | null = null;
  private latestEeSites = new Map<string, SitePoseCompact>();

  constructor() {
    this.root.name = 'ActuaSceneGraphRoot';
  }

  getGraph(): SceneGraphPayload | null {
    return this.graph;
  }

  getBodyGroup(bodyId: number): THREE.Group | null {
    return this.bodyById.get(bodyId)?.group ?? null;
  }

  getBodyGroupByName(name: string): THREE.Group | null {
    return this.bodyByName.get(name)?.group ?? null;
  }

  getMeshCacheSize(): number {
    return this.meshShaDedup.size;
  }

  getOwnedGeometryCount(): number {
    return this.ownedGeometries.size;
  }

  getOwnedMaterialCount(): number {
    return this.ownedMaterials.size;
  }

  getVisibilityFlags(): SceneGraphVisibilityFlags {
    return { ...this.flags };
  }

  getIsolatedBodyId(): number | null {
    return this.isolatedBodyId;
  }

  getHiddenBodyIds(): ReadonlySet<number> {
    return this.hiddenBodyIds;
  }

  /**
   * Loads any validated `SceneGraphPayload`, disposing all previous GPU resources first.
   */
  loadSceneGraph(graph: SceneGraphPayload, isLight = false): void {
    this.clear();
    this.graph = graph;
    this.latestEeSites.clear();

    // Shared overlay materials (owned and disposed cleanly on clear/dispose)
    this.collisionFillMat = new THREE.MeshStandardMaterial({
      color: new THREE.Color('#06B6D4'),
      opacity: isLight ? 0.18 : 0.20,
      transparent: true,
      roughness: 0.4,
      metalness: 0.05,
      depthWrite: false,
      polygonOffset: true,
      polygonOffsetFactor: -1,
      polygonOffsetUnits: -1,
    });
    this.collisionWireMat = new THREE.LineBasicMaterial({
      color: new THREE.Color(isLight ? '#0891B2' : '#06B6D4'),
      transparent: true,
      opacity: isLight ? 0.52 : 0.48,
      depthWrite: false,
    });
    this.topoWireMat = new THREE.LineBasicMaterial({
      color: new THREE.Color(isLight ? '#0F172A' : '#FFFFFF'),
      transparent: true,
      opacity: 0.18,
      depthWrite: false,
    });
    this.jointAxisMat = new THREE.MeshBasicMaterial({
      color: new THREE.Color(isLight ? '#0284C7' : '#38BDF8'),
      transparent: true,
      opacity: 0.92,
      depthTest: false,
    });
    this.jointLimitMat = new THREE.LineBasicMaterial({
      color: new THREE.Color(isLight ? '#D97706' : '#F59E0B'),
      transparent: true,
      opacity: 0.85,
      depthTest: false,
    });

    this.ownedMaterials.add(this.collisionFillMat);
    this.ownedMaterials.add(this.collisionWireMat);
    this.ownedMaterials.add(this.topoWireMat);
    this.ownedMaterials.add(this.jointAxisMat);
    this.ownedMaterials.add(this.jointLimitMat);

    // 1. Decode and deduplicate meshes by sha256
    for (const asset of graph.meshes) {
      let geo = this.meshShaDedup.get(asset.sha256);
      if (!geo) {
        const built = buildMeshBufferGeometry(asset);
        if (!built) continue;
        geo = built;
        this.meshShaDedup.set(asset.sha256, geo);
        this.ownedGeometries.add(geo);
      }
      this.meshGeoCache.set(asset.mesh_id, geo);
    }

    // 2. Build one THREE.Group per body_id
    let maxBodyId = 0;
    for (const b of graph.bodies) {
      if (b.body_id > maxBodyId) maxBodyId = b.body_id;
    }
    this.bodyNodes = new Array<THREE.Group | null>(maxBodyId + 1).fill(null);

    for (const b of graph.bodies) {
      const group = new THREE.Group();
      group.name = b.name;
      group.position.set(b.initial_pos[0], b.initial_pos[1], b.initial_pos[2]);
      // MuJoCo [w, x, y, z] -> normalized Three.js Quaternion.set(x, y, z, w)
      setNormalizedQuatWxyz(
        group.quaternion,
        b.initial_quat_wxyz[0],
        b.initial_quat_wxyz[1],
        b.initial_quat_wxyz[2],
        b.initial_quat_wxyz[3]
      );
      group.userData.bodyId = b.body_id;
      group.userData.bodyName = b.name;
      group.userData.isDynamic = b.is_dynamic;
      group.userData.isRobotLink = b.is_robot_link;

      const visualGroup = new THREE.Group();
      visualGroup.name = `${b.name}:visual`;
      const collisionGroup = new THREE.Group();
      collisionGroup.name = `${b.name}:collision`;
      const wireframeGroup = new THREE.Group();
      wireframeGroup.name = `${b.name}:wireframe`;
      const jointGroup = new THREE.Group();
      jointGroup.name = `${b.name}:joints`;
      const siteGroup = new THREE.Group();
      siteGroup.name = `${b.name}:sites`;

      group.add(visualGroup, collisionGroup, wireframeGroup, jointGroup, siteGroup);
      this.root.add(group);
      this.bodyNodes[b.body_id] = group;

      const rec: BuiltBodyRecord = {
        spec: b,
        group,
        visualGroup,
        collisionGroup,
        wireframeGroup,
        jointGroup,
        siteGroup,
        visualMaterials: [],
        geomSpecs: [],
      };
      this.bodyById.set(b.body_id, rec);
      this.bodyByName.set(b.name, rec);
    }

    // 3. Attach geoms under their owning body with local_pos & local_quat_wxyz
    for (const geom of graph.geoms) {
      const rec = this.bodyById.get(geom.body_id);
      if (!rec) continue;
      rec.geomSpecs.push(geom);

      const built = buildGeomBufferGeometry(geom, this.meshGeoCache, graph.bounds.radius);
      if (!built) continue;
      if (!built.shared) {
        this.ownedGeometries.add(built.geometry);
      }

      const applyLocalTransform = (obj: THREE.Object3D) => {
        obj.position.set(geom.local_pos[0], geom.local_pos[1], geom.local_pos[2]);
        setNormalizedQuatWxyz(
          obj.quaternion,
          geom.local_quat_wxyz[0],
          geom.local_quat_wxyz[1],
          geom.local_quat_wxyz[2],
          geom.local_quat_wxyz[3]
        );
        obj.userData.bodyId = rec.spec.body_id;
        obj.userData.bodyName = rec.spec.name;
        obj.userData.entityId = rec.spec.name;
        obj.userData.geomId = geom.geom_id;
        obj.userData.geomName = geom.name;
        obj.userData.geomType = geom.geom_type;
        obj.userData.isDynamic = rec.spec.is_dynamic;
      };

      if (geom.is_visual) {
        // World ground planes (body 0 at z≈0) are rendered by ThreeViewport's theme-synced
        // ShadowMaterial + 4-component fading metric grid; skip opaque duplicate planes to
        // prevent z-fighting and metallic specular glare over the studio floor.
        const isWorldGroundPlane =
          geom.geom_type === 'plane' &&
          geom.body_id === 0 &&
          Math.abs(geom.local_pos[2]) < 0.002;
        if (!isWorldGroundPlane) {
          const classified = classifyPbrMaterial(geom, isLight);
          this.ownedMaterials.add(classified.material);
          rec.visualMaterials.push(classified.material);

          const mesh = new THREE.Mesh(built.geometry, classified.material);
          mesh.name = geom.name;
          mesh.castShadow = geom.geom_type !== 'plane';
          mesh.receiveShadow = true;
          mesh.userData.pbrClass = classified.kind;
          applyLocalTransform(mesh);
          rec.visualGroup.add(mesh);

          // Optional wireframe topology overlay (only visible when Wire toggle is ON)
          if (geom.geom_type !== 'plane' && this.topoWireMat) {
            const wireGeo = new THREE.WireframeGeometry(built.geometry);
            this.ownedGeometries.add(wireGeo);
            const wire = new THREE.LineSegments(wireGeo, this.topoWireMat);
            wire.name = `${geom.name}:wire`;
            applyLocalTransform(wire);
            rec.wireframeGroup.add(wire);
          }
        }
      }

      if (geom.is_collision && geom.geom_type !== 'plane' && this.collisionFillMat && this.collisionWireMat) {
        const colMesh = new THREE.Mesh(built.geometry, this.collisionFillMat);
        colMesh.name = `${geom.name}:col_fill`;
        applyLocalTransform(colMesh);
        rec.collisionGroup.add(colMesh);

        const colEdgeGeo = new THREE.EdgesGeometry(built.geometry, 24);
        this.ownedGeometries.add(colEdgeGeo);
        const colWire = new THREE.LineSegments(colEdgeGeo, this.collisionWireMat);
        colWire.name = `${geom.name}:col_wire`;
        applyLocalTransform(colWire);
        rec.collisionGroup.add(colWire);
      }
    }

    // 4. Build joint origin + axis vector + limit arc visualizers
    for (const joint of graph.joints) {
      const rec = this.bodyById.get(joint.body_id);
      if (!rec) continue;
      this.attachJointVisualizer(rec, joint);
    }

    // 5. Build end-effector / site triad markers
    for (const site of graph.sites) {
      const rec = this.bodyById.get(site.body_id);
      if (!rec || !site.is_ee) continue;
      const triad = this.buildSiteTriad(site.name);
      triad.position.set(site.local_pos[0], site.local_pos[1], site.local_pos[2]);
      setNormalizedQuatWxyz(
        triad.quaternion,
        site.local_quat_wxyz[0],
        site.local_quat_wxyz[1],
        site.local_quat_wxyz[2],
        site.local_quat_wxyz[3]
      );
      rec.siteGroup.add(triad);
    }

    this.applyLayerVisibility();
    this.applyBodyVisibilityStates();
    this.refreshSelectionHighlights();
  }

  private attachJointVisualizer(rec: BuiltBodyRecord, joint: SceneJointNode): void {
    if (!this.jointAxisMat || !this.jointLimitMat) return;
    const axis = new THREE.Vector3(joint.axis[0], joint.axis[1], joint.axis[2]);
    if (axis.lengthSq() < 1e-8) axis.set(0, 0, 1);
    axis.normalize();

    const jGroup = new THREE.Group();
    jGroup.name = `joint_viz:${joint.name}`;

    // Origin sphere
    const originGeo = new THREE.SphereGeometry(0.011, 12, 12);
    this.ownedGeometries.add(originGeo);
    const originMesh = new THREE.Mesh(originGeo, this.jointAxisMat);
    jGroup.add(originMesh);

    // Axis shaft + cone aligned to joint.axis
    const axisLen = 0.085;
    const shaftGeo = new THREE.CylinderGeometry(0.0026, 0.0026, axisLen, 8);
    shaftGeo.translate(0, axisLen * 0.5, 0);
    this.ownedGeometries.add(shaftGeo);
    const coneGeo = new THREE.ConeGeometry(0.0075, 0.022, 10);
    coneGeo.translate(0, axisLen + 0.011, 0);
    this.ownedGeometries.add(coneGeo);

    const arrowHolder = new THREE.Group();
    arrowHolder.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), axis);
    arrowHolder.add(new THREE.Mesh(shaftGeo, this.jointAxisMat));
    arrowHolder.add(new THREE.Mesh(coneGeo, this.jointAxisMat));
    jGroup.add(arrowHolder);

    // Hinge limit fan arc
    if (joint.joint_type === 'hinge' && joint.limited && joint.range[1] > joint.range[0]) {
      const span = Math.min(Math.PI * 2, joint.range[1] - joint.range[0]);
      const steps = 20;
      const r = 0.036;
      const pts: THREE.Vector3[] = [];
      for (let i = 0; i <= steps; i++) {
        const ang = joint.range[0] + (span * i) / steps;
        pts.push(new THREE.Vector3(Math.cos(ang) * r, 0, Math.sin(ang) * r));
      }
      const arcGeo = new THREE.BufferGeometry().setFromPoints(pts);
      this.ownedGeometries.add(arcGeo);
      const arc = new THREE.Line(arcGeo, this.jointLimitMat);
      arc.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), axis);
      jGroup.add(arc);
    }

    rec.jointGroup.add(jGroup);
  }

  private buildSiteTriad(siteName: string): THREE.Group {
    const g = new THREE.Group();
    g.name = `site:${siteName}`;
    const len = 0.045;
    const defs: Array<{ dir: Vec3; color: string }> = [
      { dir: [len, 0, 0], color: '#E5534B' },
      { dir: [0, len, 0], color: '#3FB950' },
      { dir: [0, 0, len], color: '#539BF5' },
    ];
    for (const d of defs) {
      const geo = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0, 0, 0),
        new THREE.Vector3(d.dir[0], d.dir[1], d.dir[2]),
      ]);
      const mat = new THREE.LineBasicMaterial({ color: new THREE.Color(d.color), depthTest: false });
      this.ownedGeometries.add(geo);
      this.ownedMaterials.add(mat);
      g.add(new THREE.Line(geo, mat));
    }
    return g;
  }

  /**
   * 60fps zero-GC fast path: writes MuJoCo native Z-up world poses directly from
   * `Float32Array` (`nbody * 7`: `[px, py, pz, qw, qx, qy, qz]`).
   */
  applyBodyPosesF32(poses: Float32Array): boolean {
    if (poses.length === 0 || poses.length % 7 !== 0) return false;
    const count = Math.min(this.bodyNodes.length, Math.floor(poses.length / 7));
    for (let bid = 1; bid < count; bid++) {
      const node = this.bodyNodes[bid];
      if (!node) continue;
      const off = bid * 7;
      const px = poses[off]!;
      const py = poses[off + 1]!;
      const pz = poses[off + 2]!;
      const qw = poses[off + 3]!;
      const qx = poses[off + 4]!;
      const qy = poses[off + 5]!;
      const qz = poses[off + 6]!;
      if (
        !Number.isFinite(px) ||
        !Number.isFinite(py) ||
        !Number.isFinite(pz) ||
        !Number.isFinite(qw) ||
        !Number.isFinite(qx) ||
        !Number.isFinite(qy) ||
        !Number.isFinite(qz)
      ) {
        continue;
      }
      node.position.set(px, py, pz);
      // Three.js Quaternion.set(x, y, z, w) <- MuJoCo [w, x, y, z] with degeneracy guard
      setNormalizedQuatWxyz(node.quaternion, qw, qx, qy, qz);
    }
    return true;
  }

  applyBodyPoseByName(name: string, pos: Vec3, quatWxyz: QuatWxyz): boolean {
    const rec = this.bodyByName.get(name);
    if (!rec) return false;
    rec.group.position.set(pos[0], pos[1], pos[2]);
    setNormalizedQuatWxyz(rec.group.quaternion, quatWxyz[0], quatWxyz[1], quatWxyz[2], quatWxyz[3]);
    return true;
  }

  updateEeSites(sites?: SitePoseCompact[]): void {
    if (!sites) return;
    this.latestEeSites.clear();
    for (const s of sites) {
      this.latestEeSites.set(s.name, s);
    }
  }

  /**
   * Resolves the current MuJoCo Z-up world position of a named end-effector site or body.
   */
  getTargetWorldPosMj(targetName?: string | null): Vec3 | null {
    if (targetName) {
      const liveSite = this.latestEeSites.get(targetName);
      if (liveSite) return [liveSite.pos[0], liveSite.pos[1], liveSite.pos[2]];
    }
    if (!this.graph) return null;

    const site =
      (targetName ? this.graph.sites.find((s) => s.name === targetName) : undefined) ??
      this.graph.sites.find((s) => s.is_ee) ??
      this.graph.sites[0];

    if (site) {
      const rec = this.bodyById.get(site.body_id);
      if (rec) {
        const local = new THREE.Vector3(site.local_pos[0], site.local_pos[1], site.local_pos[2]);
        local.applyQuaternion(rec.group.quaternion).add(rec.group.position);
        return [local.x, local.y, local.z];
      }
    }

    if (targetName) {
      const rec = this.bodyByName.get(targetName);
      if (rec) {
        return [rec.group.position.x, rec.group.position.y, rec.group.position.z];
      }
    }

    // Fallback to deepest robot link
    const robotBodies = this.graph.bodies.filter((b) => b.is_robot_link);
    const leaf = robotBodies[robotBodies.length - 1];
    if (leaf) {
      const rec = this.bodyById.get(leaf.body_id);
      if (rec) {
        return [rec.group.position.x, rec.group.position.y, rec.group.position.z];
      }
    }
    return null;
  }

  setVisibilityFlags(partial: Partial<SceneGraphVisibilityFlags>): void {
    this.flags = { ...this.flags, ...partial };
    this.applyLayerVisibility();
  }

  private applyLayerVisibility(): void {
    for (const rec of this.bodyById.values()) {
      rec.visualGroup.visible = this.flags.visual;
      rec.collisionGroup.visible = this.flags.collision;
      rec.wireframeGroup.visible = this.flags.wireframe;
      rec.jointGroup.visible = this.flags.joints;
      rec.siteGroup.visible = this.flags.joints;
    }
  }

  setSelectedBody(bodyId: number | null): void {
    this.selectedBodyId = bodyId;
    this.refreshSelectionHighlights();
  }

  setSelectedBodyByName(name: string | null): void {
    if (!name) {
      this.setSelectedBody(null);
      return;
    }
    const rec = this.bodyByName.get(name);
    this.setSelectedBody(rec ? rec.spec.body_id : null);
  }

  setHoveredBody(bodyId: number | null): void {
    if (this.hoveredBodyId === bodyId) return;
    this.hoveredBodyId = bodyId;
    this.refreshSelectionHighlights();
  }

  setBodyVisibility(bodyId: number, visible: boolean): void {
    if (visible) this.hiddenBodyIds.delete(bodyId);
    else this.hiddenBodyIds.add(bodyId);
    this.applyBodyVisibilityStates();
  }

  /**
   * Isolates a body and all of its kinematic descendants (`Alt+Click`).
   * Calling again with the same `bodyId` or `null` restores all bodies.
   */
  isolateBody(bodyId: number | null): number | null {
    if (bodyId === null || this.isolatedBodyId === bodyId) {
      this.isolatedBodyId = null;
    } else {
      this.isolatedBodyId = bodyId;
    }
    this.applyBodyVisibilityStates();
    return this.isolatedBodyId;
  }

  private collectDescendantIds(rootId: number): Set<number> {
    const out = new Set<number>([rootId]);
    if (!this.graph) return out;
    let changed = true;
    while (changed) {
      changed = false;
      for (const b of this.graph.bodies) {
        if (!out.has(b.body_id) && out.has(b.parent_id)) {
          out.add(b.body_id);
          changed = true;
        }
      }
    }
    return out;
  }

  private applyBodyVisibilityStates(): void {
    const isolatedSet =
      this.isolatedBodyId !== null ? this.collectDescendantIds(this.isolatedBodyId) : null;

    for (const [bid, rec] of this.bodyById.entries()) {
      if (bid === 0) {
        rec.group.visible = true;
        continue;
      }
      if (isolatedSet) {
        rec.group.visible = isolatedSet.has(bid);
      } else {
        rec.group.visible = !this.hiddenBodyIds.has(bid);
      }
    }
  }

  refreshSelectionHighlights(): void {
    const humanHex = readCssToken('--sem-human', '#06B6D4');
    const humanColor = new THREE.Color(humanHex);

    for (const [bid, rec] of this.bodyById.entries()) {
      const isSelected = bid === this.selectedBodyId;
      const isHovered = bid === this.hoveredBodyId;
      for (const mat of rec.visualMaterials) {
        if (isSelected || isHovered) {
          mat.emissive.copy(humanColor);
          mat.emissiveIntensity = isSelected ? 0.24 : 0.14;
        } else {
          mat.emissive.setHex(0x000000);
          mat.emissiveIntensity = 0;
        }
      }
    }
  }

  applyTheme(isLight: boolean): void {
    if (this.collisionFillMat) {
      this.collisionFillMat.opacity = isLight ? 0.18 : 0.20;
    }
    if (this.collisionWireMat) {
      this.collisionWireMat.color.set(isLight ? '#0891B2' : '#06B6D4');
      this.collisionWireMat.opacity = isLight ? 0.52 : 0.48;
    }
    if (this.topoWireMat) {
      this.topoWireMat.color.set(isLight ? '#0F172A' : '#FFFFFF');
    }
    if (this.jointAxisMat) {
      this.jointAxisMat.color.set(isLight ? '#0284C7' : '#38BDF8');
    }
    if (this.jointLimitMat) {
      this.jointLimitMat.color.set(isLight ? '#D97706' : '#F59E0B');
    }
    // Refresh tabletop workbench material tone on theme switch
    for (const rec of this.bodyById.values()) {
      rec.visualGroup.children.forEach((child) => {
        if (child instanceof THREE.Mesh && child.userData.pbrClass === 'workbench_table') {
          const mat = child.material as THREE.MeshStandardMaterial;
          mat.color.set(isLight ? '#D8C7B0' : '#252C38');
        }
      });
    }
    this.refreshSelectionHighlights();
  }

  /**
   * Computes the world-space Three.js Y-up bounding box of visible non-plane geometry
   * for golden-ratio `Fit View` framing and tight directional shadow frustum fitting.
   */
  computeModelBoundingBox(excludePlanes = true): THREE.Box3 {
    this.root.updateMatrixWorld(true);
    const box = new THREE.Box3();
    for (const rec of this.bodyById.values()) {
      if (!rec.group.visible) continue;
      for (const child of rec.visualGroup.children) {
        if (excludePlanes && child.userData.geomType === 'plane') continue;
        box.expandByObject(child);
      }
      if (this.flags.collision) {
        for (const child of rec.collisionGroup.children) {
          if (excludePlanes && child.userData.geomType === 'plane') continue;
          box.expandByObject(child);
        }
      }
    }
    if (box.isEmpty()) {
      if (this.graph) {
        // Map MuJoCo bounds [x, y, z] -> Three.js Y-up [x, z, -y]
        const { min, max } = this.graph.bounds;
        box.expandByPoint(new THREE.Vector3(min[0], min[2], -max[1]));
        box.expandByPoint(new THREE.Vector3(max[0], max[2], -min[1]));
      } else {
        box.set(new THREE.Vector3(-0.5, 0, -0.5), new THREE.Vector3(0.5, 0.8, 0.5));
      }
    }
    return box;
  }

  computeBodyBoundingBox(bodyId: number): THREE.Box3 | null {
    const rec = this.bodyById.get(bodyId);
    if (!rec) return null;
    this.root.updateMatrixWorld(true);
    const box = new THREE.Box3();
    for (const child of rec.visualGroup.children) {
      if (child.userData.geomType === 'plane') continue;
      box.expandByObject(child);
    }
    if (box.isEmpty()) {
      const worldPos = new THREE.Vector3();
      rec.group.getWorldPosition(worldPos);
      box.setFromCenterAndSize(worldPos, new THREE.Vector3(0.18, 0.18, 0.18));
    }
    return box;
  }

  getPickableObjects(dynamicOnly = false): THREE.Object3D[] {
    const targets: THREE.Object3D[] = [];
    for (const rec of this.bodyById.values()) {
      if (!rec.group.visible) continue;
      if (dynamicOnly && !rec.spec.is_dynamic) continue;
      if (rec.visualGroup.visible) targets.push(rec.visualGroup);
    }
    return targets;
  }

  clear(): void {
    this.root.clear();
    for (const geo of this.ownedGeometries) {
      geo.dispose();
    }
    this.ownedGeometries.clear();

    for (const mat of this.ownedMaterials) {
      mat.dispose();
    }
    this.ownedMaterials.clear();

    this.meshGeoCache.clear();
    this.meshShaDedup.clear();
    this.bodyNodes = [];
    this.bodyById.clear();
    this.bodyByName.clear();
    this.hiddenBodyIds.clear();
    this.isolatedBodyId = null;
    this.selectedBodyId = null;
    this.hoveredBodyId = null;
    this.latestEeSites.clear();
    this.collisionFillMat = null;
    this.collisionWireMat = null;
    this.topoWireMat = null;
    this.jointAxisMat = null;
    this.jointLimitMat = null;
    this.graph = null;
  }

  dispose(): void {
    this.clear();
  }
}
