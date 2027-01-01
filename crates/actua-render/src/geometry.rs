// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Shared triangle tessellation for `RenderSnapshot` consumed identically by:
//! - the `wgpu` headless RGB-D backend (`wgpu_backend.rs`)
//! - the pure-Rust CPU metric-depth fallback (`cpu_rgbd.rs`)
//! - the studio 4-view software rasterizer (`raster.rs`)
//!
//! Preserves smooth per-vertex normals for indexed meshes (`RenderMesh::normals`)
//! and emits analytical smooth normals for curved primitives (spheres, ellipsoids,
//! cylinders, capsules), plus foreground world AABBs and soft ground-contact AO blobs.

use actua_kernel::{
    BodyState, GeometryPrimitive, RenderGeom, RenderGeomPrimitive, RenderMesh, RenderSnapshot,
    SceneSpec,
};
use bytemuck::{Pod, Zeroable};
use glam::{DQuat, DVec3, Quat, Vec3};
use std::collections::HashMap;
use std::f32::consts::PI;

/// Vertex flag bit: geometry is a ground plane (eligible for metric grid & soft contact AO).
pub const VERTEX_FLAG_PLANE: u32 = 1 << 0;
/// Vertex flag bit: geometry is a translucent collision overlay wireframe/hull.
pub const VERTEX_FLAG_COLLISION_OVERLAY: u32 = 1 << 1;

/// GPU-ready vertex shared between `wgpu` WGSL vertex buffers and the CPU rasterizers.
#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct GpuVertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 4],
    pub seg_id: u32,
    pub metallic: f32,
    pub roughness: f32,
    pub flags: u32,
}

/// Soft ground-contact AO disc projected beneath each foreground non-plane visual geom.
#[derive(Debug, Clone, Copy)]
pub struct ShadowCasterBlob {
    pub center_xy: [f32; 2],
    pub radius_xy: [f32; 2],
    pub min_z: f32,
}

/// Tessellated indexed triangle scene in world coordinates.
#[derive(Debug, Clone, Default)]
pub struct SceneGeometry {
    pub vertices: Vec<GpuVertex>,
    pub indices: Vec<u32>,
    /// World-space AABB of all foreground non-plane visual geometry.
    pub foreground_aabb: Option<([f32; 3], [f32; 3])>,
    /// Estimated ground plane Z height (defaults to `0.0`).
    pub floor_z: f32,
    /// Soft ground contact AO blobs beneath foreground bodies/geoms.
    pub shadow_blobs: Vec<ShadowCasterBlob>,
    /// Per-geom world-space AABBs of all foreground non-plane visual geoms (for exact framing).
    pub geom_aabbs: Vec<([f32; 3], [f32; 3])>,
}

impl SceneGeometry {
    /// Tessellate every visual geom (`is_visual == true`) in `snapshot` into world-space triangles
    /// with smooth vertex normals and consistent CCW outward orientation.
    pub fn from_snapshot(snapshot: &RenderSnapshot) -> Self {
        Self::from_snapshot_with_options(snapshot, false)
    }

    /// Tessellate `snapshot` with optional collision-geom inclusion (`show_collision`).
    pub fn from_snapshot_with_options(snapshot: &RenderSnapshot, show_collision: bool) -> Self {
        let mut out = Self {
            vertices: Vec::with_capacity(snapshot.geoms.len() * 64),
            indices: Vec::with_capacity(snapshot.geoms.len() * 128),
            foreground_aabb: None,
            floor_z: 0.0,
            shadow_blobs: Vec::with_capacity(snapshot.geoms.len()),
            geom_aabbs: Vec::with_capacity(snapshot.geoms.len()),
        };

        let mut fg_min = Vec3::splat(f32::INFINITY);
        let mut fg_max = Vec3::splat(f32::NEG_INFINITY);
        let mut has_fg = false;
        let mut found_floor = false;

        for geom in &snapshot.geoms {
            if matches!(geom.primitive, RenderGeomPrimitive::Plane { .. }) && !found_floor {
                out.floor_z = geom.pos[2] as f32;
                found_floor = true;
            }
            if !geom.is_visual && !(show_collision && geom.is_collision) {
                continue;
            }
            let overlay = !geom.is_visual && show_collision;
            let start_v = out.vertices.len();
            emit_render_geom(geom, &snapshot.meshes, overlay, &mut out);

            if !matches!(geom.primitive, RenderGeomPrimitive::Plane { .. })
                && out.vertices.len() > start_v
            {
                let mut gmin = Vec3::splat(f32::INFINITY);
                let mut gmax = Vec3::splat(f32::NEG_INFINITY);
                for v in &out.vertices[start_v..] {
                    let p = Vec3::from_array(v.pos);
                    if p.is_finite() {
                        gmin = gmin.min(p);
                        gmax = gmax.max(p);
                    }
                }
                if gmin.x.is_finite() && gmax.x.is_finite() {
                    if geom.is_visual {
                        fg_min = fg_min.min(gmin);
                        fg_max = fg_max.max(gmax);
                        has_fg = true;
                        out.geom_aabbs.push((gmin.to_array(), gmax.to_array()));
                    }
                    let rx = ((gmax.x - gmin.x) * 0.5).max(0.025);
                    let ry = ((gmax.y - gmin.y) * 0.5).max(0.025);
                    out.shadow_blobs.push(ShadowCasterBlob {
                        center_xy: [(gmin.x + gmax.x) * 0.5, (gmin.y + gmax.y) * 0.5],
                        radius_xy: [rx, ry],
                        min_z: gmin.z,
                    });
                }
            }
        }

        if has_fg && fg_min.is_finite() && fg_max.is_finite() {
            out.foreground_aabb = Some((fg_min.to_array(), fg_max.to_array()));
            // P1-2: When no explicit ground plane exists, align studio floor to foreground base.
            if !found_floor {
                out.floor_z = fg_min.z;
            }
        }
        out
    }

    /// High-frequency RGB-D policy-loop tessellation (optimized for `<= 256x256` dual camera loops).
    ///
    /// Skips foreground AABB / shadow-blob scans not needed by RGB-D and, when total visual mesh
    /// triangle count exceeds `12_000` (e.g. Franka Panda's 55k-tri Menagerie visual meshes),
    /// renders per-body collision hulls (shaded with the body's primary visual PBR color) for
    /// heavy visual-only robot bodies while preserving exact visual/collider geometry for all
    /// other entities (`table`, `cup`, `floor`, etc.) so depth reprojection remains `< 2.0 mm`.
    pub fn from_snapshot_policy_fast(snapshot: &RenderSnapshot) -> Self {
        let mut total_visual_tris = 0usize;
        for g in &snapshot.geoms {
            if g.is_visual {
                if let RenderGeomPrimitive::Mesh { mesh_id } = g.primitive {
                    if let Some(m) = snapshot.meshes.get(mesh_id) {
                        total_visual_tris += m.indices.len();
                    }
                }
            }
        }

        let use_collision_lod = total_visual_tris > 12_000;
        let mut body_visual_pbr: HashMap<u32, ([f32; 4], f32, f32)> = HashMap::new();
        let mut body_has_both: HashMap<u32, (bool, bool)> = HashMap::new();
        if use_collision_lod {
            for g in &snapshot.geoms {
                if matches!(g.primitive, RenderGeomPrimitive::Plane { .. }) {
                    continue;
                }
                let entry = body_has_both.entry(g.body_id).or_insert((false, false));
                if g.is_visual && !g.is_collision {
                    entry.0 = true;
                    body_visual_pbr
                        .entry(g.body_id)
                        .or_insert((g.rgba, g.metallic, g.roughness));
                }
                if g.is_collision && !g.is_visual {
                    entry.1 = true;
                }
            }
        }

        let mut out = Self {
            vertices: Vec::with_capacity(if use_collision_lod {
                4096
            } else {
                snapshot.geoms.len() * 64
            }),
            indices: Vec::with_capacity(if use_collision_lod {
                12288
            } else {
                snapshot.geoms.len() * 128
            }),
            foreground_aabb: None,
            floor_z: 0.0,
            shadow_blobs: Vec::new(),
            geom_aabbs: Vec::new(),
        };

        for geom in &snapshot.geoms {
            if use_collision_lod {
                let has_split = body_has_both
                    .get(&geom.body_id)
                    .is_some_and(|&(has_vis_only, has_col_only)| has_vis_only && has_col_only);
                if has_split {
                    if geom.is_collision && !geom.is_visual {
                        let mut painted = geom.clone();
                        if let Some(&(rgba, metallic, roughness)) =
                            body_visual_pbr.get(&geom.body_id)
                        {
                            painted.rgba = rgba;
                            painted.metallic = metallic;
                            painted.roughness = roughness;
                        }
                        emit_render_geom(&painted, &snapshot.meshes, false, &mut out);
                    }
                    continue;
                }
            }
            if !geom.is_visual {
                continue;
            }
            emit_render_geom(geom, &snapshot.meshes, false, &mut out);
        }
        out
    }
}

/// Build a `RenderSnapshot` from a `SceneSpec` + live `BodyState` slice when a `SimKernel`
/// snapshot is not directly supplied.
pub fn snapshot_from_scene(scene: &SceneSpec, bodies: &[BodyState]) -> RenderSnapshot {
    let live: HashMap<&str, &BodyState> = bodies.iter().map(|b| (b.name.as_str(), b)).collect();
    let mut geoms = Vec::with_capacity(scene.entities.len());
    let mut meshes = Vec::new();

    for (idx, entity) in scene.entities.iter().enumerate() {
        let (pos, quat) = if let Some(b) = live.get(entity.name.as_str()) {
            (b.pos, b.quat)
        } else {
            (entity.pose.pos, entity.pose.quat)
        };
        let body_id = (idx + 1) as u32;
        let rgba = entity.material.rgba;
        let (metallic, roughness) = infer_material_pbr(&entity.material.name, rgba);

        match &entity.primitive {
            GeometryPrimitive::Plane { size } => {
                geoms.push(RenderGeom {
                    geom_id: idx as u32,
                    body_id,
                    name: entity.name.clone(),
                    body_name: entity.name.clone(),
                    pos,
                    quat,
                    primitive: RenderGeomPrimitive::Plane {
                        half_size: [size[0] as f32, size[1] as f32],
                    },
                    rgba,
                    metallic,
                    roughness,
                    group: 0,
                    is_visual: true,
                    is_collision: true,
                });
            }
            GeometryPrimitive::Box { size } => {
                geoms.push(RenderGeom {
                    geom_id: idx as u32,
                    body_id,
                    name: entity.name.clone(),
                    body_name: entity.name.clone(),
                    pos,
                    quat,
                    primitive: RenderGeomPrimitive::Box {
                        half_extents: [
                            (size[0] * 0.5) as f32,
                            (size[1] * 0.5) as f32,
                            (size[2] * 0.5) as f32,
                        ],
                    },
                    rgba,
                    metallic,
                    roughness,
                    group: 0,
                    is_visual: true,
                    is_collision: true,
                });
            }
            GeometryPrimitive::Sphere { radius } => {
                geoms.push(RenderGeom {
                    geom_id: idx as u32,
                    body_id,
                    name: entity.name.clone(),
                    body_name: entity.name.clone(),
                    pos,
                    quat,
                    primitive: RenderGeomPrimitive::Sphere {
                        radius: *radius as f32,
                    },
                    rgba,
                    metallic,
                    roughness,
                    group: 0,
                    is_visual: true,
                    is_collision: true,
                });
            }
            GeometryPrimitive::Cylinder { radius, height } => {
                geoms.push(RenderGeom {
                    geom_id: idx as u32,
                    body_id,
                    name: entity.name.clone(),
                    body_name: entity.name.clone(),
                    pos,
                    quat,
                    primitive: RenderGeomPrimitive::Cylinder {
                        radius: *radius as f32,
                        half_height: (height * 0.5) as f32,
                    },
                    rgba,
                    metallic,
                    roughness,
                    group: 0,
                    is_visual: true,
                    is_collision: true,
                });
            }
            GeometryPrimitive::Ramp {
                length,
                width,
                angle_deg,
            } => {
                let rad = angle_deg.to_radians();
                let lx = (*length * rad.cos()) as f32;
                let h = (*length * rad.sin()) as f32;
                let hx = lx * 0.5;
                let hy = (*width * 0.5) as f32;
                let mesh_id = meshes.len();
                meshes.push(RenderMesh {
                    vertices: vec![
                        [-hx, -hy, 0.0],
                        [hx, -hy, 0.0],
                        [hx, hy, 0.0],
                        [-hx, hy, 0.0],
                        [-hx, -hy, h],
                        [-hx, hy, h],
                    ],
                    normals: Vec::new(),
                    indices: vec![
                        [0, 2, 1],
                        [0, 3, 2],
                        [0, 4, 5],
                        [0, 5, 3],
                        [4, 1, 2],
                        [4, 2, 5],
                        [0, 1, 4],
                        [3, 5, 2],
                    ],
                });
                geoms.push(RenderGeom {
                    geom_id: idx as u32,
                    body_id,
                    name: entity.name.clone(),
                    body_name: entity.name.clone(),
                    pos,
                    quat,
                    primitive: RenderGeomPrimitive::Mesh { mesh_id },
                    rgba,
                    metallic,
                    roughness,
                    group: 0,
                    is_visual: true,
                    is_collision: true,
                });
            }
            GeometryPrimitive::Mesh {
                mesh: Some(ref tri),
                ..
            } => {
                let mesh_id = meshes.len();
                meshes.push(RenderMesh {
                    vertices: tri
                        .vertices
                        .iter()
                        .map(|v| [v[0] as f32, v[1] as f32, v[2] as f32])
                        .collect(),
                    normals: Vec::new(),
                    indices: tri.triangles.clone(),
                });
                geoms.push(RenderGeom {
                    geom_id: idx as u32,
                    body_id,
                    name: entity.name.clone(),
                    body_name: entity.name.clone(),
                    pos,
                    quat,
                    primitive: RenderGeomPrimitive::Mesh { mesh_id },
                    rgba,
                    metallic,
                    roughness,
                    group: 0,
                    is_visual: true,
                    is_collision: true,
                });
            }
            GeometryPrimitive::Assembly { parts } => {
                let b_pos = DVec3::from_array(pos);
                let b_q = safe_dquat_wxyz(quat);
                for (p_idx, part) in parts.iter().enumerate() {
                    let lp = DVec3::from_array(part.local_pose.pos);
                    let lq = safe_dquat_wxyz(part.local_pose.quat);
                    let w_pos = (b_pos + b_q * lp).to_array();
                    let w_q_d = (b_q * lq).normalize();
                    let w_quat = [w_q_d.w, w_q_d.x, w_q_d.y, w_q_d.z];
                    let p_rgba = part.material.rgba;
                    let (pm, pr) = infer_material_pbr(&part.material.name, p_rgba);
                    let p_prim = match &part.primitive {
                        GeometryPrimitive::Box { size } => RenderGeomPrimitive::Box {
                            half_extents: [
                                (size[0] * 0.5) as f32,
                                (size[1] * 0.5) as f32,
                                (size[2] * 0.5) as f32,
                            ],
                        },
                        GeometryPrimitive::Sphere { radius } => RenderGeomPrimitive::Sphere {
                            radius: *radius as f32,
                        },
                        GeometryPrimitive::Cylinder { radius, height } => {
                            RenderGeomPrimitive::Cylinder {
                                radius: *radius as f32,
                                half_height: (height * 0.5) as f32,
                            }
                        }
                        GeometryPrimitive::Mesh {
                            mesh: Some(ref tri),
                            ..
                        } => {
                            let mesh_id = meshes.len();
                            meshes.push(RenderMesh {
                                vertices: tri
                                    .vertices
                                    .iter()
                                    .map(|v| [v[0] as f32, v[1] as f32, v[2] as f32])
                                    .collect(),
                                normals: Vec::new(),
                                indices: tri.triangles.clone(),
                            });
                            RenderGeomPrimitive::Mesh { mesh_id }
                        }
                        _ => continue,
                    };
                    geoms.push(RenderGeom {
                        geom_id: (idx * 64 + p_idx) as u32,
                        body_id,
                        name: format!("{}.{}", entity.name, part.name),
                        body_name: entity.name.clone(),
                        pos: w_pos,
                        quat: w_quat,
                        primitive: p_prim,
                        rgba: p_rgba,
                        metallic: pm,
                        roughness: pr,
                        group: 0,
                        is_visual: true,
                        is_collision: true,
                    });
                }
            }
            _ => {}
        }
    }

    RenderSnapshot {
        geoms,
        meshes,
        cameras: Vec::new(),
    }
}

/// Heuristic PBR `(metallic, roughness)` inference aligned with Studio v0.2 material spec.
pub fn infer_material_pbr(name: &str, rgba: [f32; 4]) -> (f32, f32) {
    let lower = name.to_ascii_lowercase();
    if lower.contains("steel") || lower.contains("aluminum") || lower.contains("metal") {
        return (0.78, 0.28);
    }
    if lower.contains("wood") || lower.contains("concrete") || lower.contains("rubber") {
        return (0.04, 0.78);
    }
    if lower.contains("ceramic") {
        return (0.06, 0.26);
    }
    if lower.contains("pla") || lower.contains("plastic") {
        return (0.04, 0.48);
    }
    let max_c = rgba[0].max(rgba[1]).max(rgba[2]);
    let min_c = rgba[0].min(rgba[1]).min(rgba[2]);
    let lum = 0.5 * (max_c + min_c);
    let sat = if max_c > 1e-4 {
        (max_c - min_c) / max_c
    } else {
        0.0
    };
    if sat < 0.14 && lum > 0.76 {
        // Industrial ceramic/enamel white (Franka Panda links)
        (0.06, 0.26)
    } else if sat < 0.16 && lum < 0.28 {
        // Anodized dark metal / actuator housing
        (0.65, 0.34)
    } else if sat < 0.14 {
        // Machined aluminum / stainless steel
        (0.76, 0.28)
    } else {
        // Matte engineering polymer / painted part
        (0.05, 0.48)
    }
}

fn safe_dquat_wxyz(quat: [f64; 4]) -> DQuat {
    match actua_kernel::validate_and_normalize_quat(quat) {
        Ok(q) => DQuat::from_xyzw(q[1], q[2], q[3], q[0]),
        Err(_) => DQuat::IDENTITY,
    }
}

#[allow(clippy::too_many_arguments)]
fn push_tri_flat(
    out: &mut SceneGeometry,
    a: Vec3,
    b: Vec3,
    c: Vec3,
    color: [f32; 4],
    seg_id: u32,
    metallic: f32,
    roughness: f32,
    flags: u32,
) {
    let n = (b - a).cross(c - a).normalize_or_zero();
    let n_arr = [n.x, n.y, n.z];
    let base = out.vertices.len() as u32;
    out.vertices.push(GpuVertex {
        pos: [a.x, a.y, a.z],
        normal: n_arr,
        color,
        seg_id,
        metallic,
        roughness,
        flags,
    });
    out.vertices.push(GpuVertex {
        pos: [b.x, b.y, b.z],
        normal: n_arr,
        color,
        seg_id,
        metallic,
        roughness,
        flags,
    });
    out.vertices.push(GpuVertex {
        pos: [c.x, c.y, c.z],
        normal: n_arr,
        color,
        seg_id,
        metallic,
        roughness,
        flags,
    });
    out.indices.extend_from_slice(&[base, base + 1, base + 2]);
}

#[allow(clippy::too_many_arguments)]
fn push_tri_smooth(
    out: &mut SceneGeometry,
    a: Vec3,
    na: Vec3,
    b: Vec3,
    nb: Vec3,
    c: Vec3,
    nc: Vec3,
    color: [f32; 4],
    seg_id: u32,
    metallic: f32,
    roughness: f32,
    flags: u32,
) {
    let base = out.vertices.len() as u32;
    out.vertices.push(GpuVertex {
        pos: a.to_array(),
        normal: na.normalize_or_zero().to_array(),
        color,
        seg_id,
        metallic,
        roughness,
        flags,
    });
    out.vertices.push(GpuVertex {
        pos: b.to_array(),
        normal: nb.normalize_or_zero().to_array(),
        color,
        seg_id,
        metallic,
        roughness,
        flags,
    });
    out.vertices.push(GpuVertex {
        pos: c.to_array(),
        normal: nc.normalize_or_zero().to_array(),
        color,
        seg_id,
        metallic,
        roughness,
        flags,
    });
    out.indices.extend_from_slice(&[base, base + 1, base + 2]);
}

fn emit_render_geom(
    geom: &RenderGeom,
    meshes: &[RenderMesh],
    collision_overlay: bool,
    out: &mut SceneGeometry,
) {
    let pos = DVec3::from_array(geom.pos);
    let quat = safe_dquat_wxyz(geom.quat);
    let q32 = Quat::from_xyzw(quat.x as f32, quat.y as f32, quat.z as f32, quat.w as f32);
    let p32 = Vec3::new(pos.x as f32, pos.y as f32, pos.z as f32);

    let (color, metallic, roughness, base_flags) = if collision_overlay {
        (
            [0.08, 0.72, 0.85, 0.45],
            0.1,
            0.6,
            VERTEX_FLAG_COLLISION_OVERLAY,
        )
    } else {
        // Refine default metallic/roughness when MuJoCo provides generic defaults
        let (inf_m, inf_r) = infer_material_pbr(&geom.name, geom.rgba);
        let is_default_pbr =
            (geom.metallic - 0.15).abs() < 0.02 && (geom.roughness - 0.55).abs() < 0.02;
        let m = if is_default_pbr { inf_m } else { geom.metallic };
        let r = if is_default_pbr {
            inf_r
        } else {
            geom.roughness
        };
        (geom.rgba, m, r, 0u32)
    };

    let seg_id = if geom.body_id > 0 {
        geom.body_id
    } else {
        geom.geom_id + 1
    };

    let xf = |p: [f64; 3]| -> Vec3 {
        let w = pos + quat * DVec3::from_array(p);
        Vec3::new(w.x as f32, w.y as f32, w.z as f32)
    };
    let xf_n = |n: [f64; 3]| -> Vec3 {
        let nw = quat * DVec3::from_array(n);
        Vec3::new(nw.x as f32, nw.y as f32, nw.z as f32).normalize_or_zero()
    };

    match geom.primitive {
        RenderGeomPrimitive::Plane { half_size } => {
            let hx = half_size[0].clamp(2.0, 20.0) as f64;
            let hy = half_size[1].clamp(2.0, 20.0) as f64;
            let v0 = xf([-hx, -hy, 0.0]);
            let v1 = xf([hx, -hy, 0.0]);
            let v2 = xf([hx, hy, 0.0]);
            let v3 = xf([-hx, hy, 0.0]);
            let flags = base_flags | VERTEX_FLAG_PLANE;
            push_tri_flat(out, v0, v1, v2, color, seg_id, metallic, roughness, flags);
            push_tri_flat(out, v0, v2, v3, color, seg_id, metallic, roughness, flags);
        }
        RenderGeomPrimitive::Box { half_extents } => {
            let [hx, hy, hz] = [
                half_extents[0] as f64,
                half_extents[1] as f64,
                half_extents[2] as f64,
            ];
            let v = [
                xf([-hx, -hy, -hz]),
                xf([hx, -hy, -hz]),
                xf([hx, hy, -hz]),
                xf([-hx, hy, -hz]),
                xf([-hx, -hy, hz]),
                xf([hx, -hy, hz]),
                xf([hx, hy, hz]),
                xf([-hx, hy, hz]),
            ];
            let faces = [
                [0, 3, 2],
                [0, 2, 1], // -Z
                [4, 5, 6],
                [4, 6, 7], // +Z
                [0, 1, 5],
                [0, 5, 4], // -Y
                [2, 3, 7],
                [2, 7, 6], // +Y
                [0, 4, 7],
                [0, 7, 3], // -X
                [1, 2, 6],
                [1, 6, 5], // +X
            ];
            for [a, b, c] in faces {
                push_tri_flat(
                    out, v[a], v[b], v[c], color, seg_id, metallic, roughness, base_flags,
                );
            }
        }
        RenderGeomPrimitive::Sphere { radius } => {
            emit_ellipsoid_smooth(
                &xf,
                &xf_n,
                [radius as f64, radius as f64, radius as f64],
                16,
                32,
                color,
                seg_id,
                metallic,
                roughness,
                base_flags,
                out,
            );
        }
        RenderGeomPrimitive::Ellipsoid { radii } => {
            emit_ellipsoid_smooth(
                &xf,
                &xf_n,
                [radii[0] as f64, radii[1] as f64, radii[2] as f64],
                14,
                28,
                color,
                seg_id,
                metallic,
                roughness,
                base_flags,
                out,
            );
        }
        RenderGeomPrimitive::Cylinder {
            radius,
            half_height,
        } => {
            let segs = 32usize;
            let r = radius as f64;
            let hz = half_height as f64;
            let c_bot = xf([0.0, 0.0, -hz]);
            let c_top = xf([0.0, 0.0, hz]);
            let mut ring_b = Vec::with_capacity(segs);
            let mut ring_t = Vec::with_capacity(segs);
            let mut ring_n = Vec::with_capacity(segs);
            for i in 0..segs {
                let th = 2.0 * std::f64::consts::PI * (i as f64) / (segs as f64);
                let ct = th.cos();
                let st = th.sin();
                ring_b.push(xf([r * ct, r * st, -hz]));
                ring_t.push(xf([r * ct, r * st, hz]));
                ring_n.push(xf_n([ct, st, 0.0]));
            }
            for i in 0..segs {
                let nxt = (i + 1) % segs;
                // Flat caps with crisp analytical Z normals
                push_tri_flat(
                    out,
                    c_bot,
                    ring_b[nxt],
                    ring_b[i],
                    color,
                    seg_id,
                    metallic,
                    roughness,
                    base_flags,
                );
                push_tri_flat(
                    out,
                    c_top,
                    ring_t[i],
                    ring_t[nxt],
                    color,
                    seg_id,
                    metallic,
                    roughness,
                    base_flags,
                );
                // Smooth radial normals on outer barrel
                push_tri_smooth(
                    out,
                    ring_b[i],
                    ring_n[i],
                    ring_b[nxt],
                    ring_n[nxt],
                    ring_t[nxt],
                    ring_n[nxt],
                    color,
                    seg_id,
                    metallic,
                    roughness,
                    base_flags,
                );
                push_tri_smooth(
                    out,
                    ring_b[i],
                    ring_n[i],
                    ring_t[nxt],
                    ring_n[nxt],
                    ring_t[i],
                    ring_n[i],
                    color,
                    seg_id,
                    metallic,
                    roughness,
                    base_flags,
                );
            }
        }
        RenderGeomPrimitive::Capsule {
            radius,
            half_length,
        } => {
            let segs = 24usize;
            let hemi = 8usize;
            let r = radius as f64;
            let hh = half_length as f64;
            let mut rings_p: Vec<Vec<Vec3>> = Vec::with_capacity(hemi * 2 + 1);
            let mut rings_n: Vec<Vec<Vec3>> = Vec::with_capacity(hemi * 2 + 1);
            let top_pole = xf([0.0, 0.0, hh + r]);
            let top_n = xf_n([0.0, 0.0, 1.0]);
            let bot_pole = xf([0.0, 0.0, -(hh + r)]);
            let bot_n = xf_n([0.0, 0.0, -1.0]);

            for k in 1..=hemi {
                let phi = (0.5 * std::f64::consts::PI) * (k as f64) / (hemi as f64);
                let zr = hh + r * phi.cos();
                let rr = r * phi.sin();
                let mut rp = Vec::with_capacity(segs);
                let mut rn = Vec::with_capacity(segs);
                for s in 0..segs {
                    let th = 2.0 * std::f64::consts::PI * (s as f64) / (segs as f64);
                    let ct = th.cos();
                    let st = th.sin();
                    rp.push(xf([rr * ct, rr * st, zr]));
                    rn.push(xf_n([phi.sin() * ct, phi.sin() * st, phi.cos()]));
                }
                rings_p.push(rp);
                rings_n.push(rn);
            }
            for k in 0..hemi {
                let phi = (0.5 * std::f64::consts::PI) * (1.0 + (k as f64) / (hemi as f64));
                let zr = -hh + r * phi.cos();
                let rr = r * phi.sin();
                let mut rp = Vec::with_capacity(segs);
                let mut rn = Vec::with_capacity(segs);
                for s in 0..segs {
                    let th = 2.0 * std::f64::consts::PI * (s as f64) / (segs as f64);
                    let ct = th.cos();
                    let st = th.sin();
                    rp.push(xf([rr * ct, rr * st, zr]));
                    rn.push(xf_n([phi.sin() * ct, phi.sin() * st, phi.cos()]));
                }
                rings_p.push(rp);
                rings_n.push(rn);
            }

            for s in 0..segs {
                let nxt = (s + 1) % segs;
                push_tri_smooth(
                    out,
                    top_pole,
                    top_n,
                    rings_p[0][s],
                    rings_n[0][s],
                    rings_p[0][nxt],
                    rings_n[0][nxt],
                    color,
                    seg_id,
                    metallic,
                    roughness,
                    base_flags,
                );
            }
            for r_idx in 0..rings_p.len().saturating_sub(1) {
                for s in 0..segs {
                    let nxt = (s + 1) % segs;
                    push_tri_smooth(
                        out,
                        rings_p[r_idx][s],
                        rings_n[r_idx][s],
                        rings_p[r_idx + 1][s],
                        rings_n[r_idx + 1][s],
                        rings_p[r_idx + 1][nxt],
                        rings_n[r_idx + 1][nxt],
                        color,
                        seg_id,
                        metallic,
                        roughness,
                        base_flags,
                    );
                    push_tri_smooth(
                        out,
                        rings_p[r_idx][s],
                        rings_n[r_idx][s],
                        rings_p[r_idx + 1][nxt],
                        rings_n[r_idx + 1][nxt],
                        rings_p[r_idx][nxt],
                        rings_n[r_idx][nxt],
                        color,
                        seg_id,
                        metallic,
                        roughness,
                        base_flags,
                    );
                }
            }
            if let (Some(last_p), Some(last_n)) = (rings_p.last(), rings_n.last()) {
                for s in 0..segs {
                    let nxt = (s + 1) % segs;
                    push_tri_smooth(
                        out,
                        bot_pole,
                        bot_n,
                        last_p[nxt],
                        last_n[nxt],
                        last_p[s],
                        last_n[s],
                        color,
                        seg_id,
                        metallic,
                        roughness,
                        base_flags,
                    );
                }
            }
        }
        RenderGeomPrimitive::Mesh { mesh_id } => {
            if let Some(mesh) = meshes.get(mesh_id) {
                let vn = mesh.vertices.len();
                if vn == 0 || mesh.indices.is_empty() {
                    return;
                }
                if mesh.normals.len() == vn {
                    // Indexed emission: emits each vertex ONCE (3x-6x fewer vertex transforms!)
                    let base = out.vertices.len() as u32;
                    out.vertices.reserve(vn);
                    for i in 0..vn {
                        let v_local = Vec3::from_array(mesh.vertices[i]);
                        let n_local = Vec3::from_array(mesh.normals[i]);
                        let w_pos = p32 + q32 * v_local;
                        let w_nrm = (q32 * n_local).normalize_or_zero();
                        out.vertices.push(GpuVertex {
                            pos: w_pos.to_array(),
                            normal: w_nrm.to_array(),
                            color,
                            seg_id,
                            metallic,
                            roughness,
                            flags: base_flags,
                        });
                    }
                    out.indices.reserve(mesh.indices.len() * 3);
                    for &[ia, ib, ic] in &mesh.indices {
                        if (ia as usize) < vn && (ib as usize) < vn && (ic as usize) < vn {
                            out.indices.push(base + ia);
                            out.indices.push(base + ib);
                            out.indices.push(base + ic);
                        }
                    }
                } else {
                    for &[ia, ib, ic] in &mesh.indices {
                        if let (Some(&va), Some(&vb), Some(&vc)) = (
                            mesh.vertices.get(ia as usize),
                            mesh.vertices.get(ib as usize),
                            mesh.vertices.get(ic as usize),
                        ) {
                            let a = p32 + q32 * Vec3::from_array(va);
                            let b = p32 + q32 * Vec3::from_array(vb);
                            let c = p32 + q32 * Vec3::from_array(vc);
                            push_tri_flat(
                                out, a, b, c, color, seg_id, metallic, roughness, base_flags,
                            );
                        }
                    }
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_ellipsoid_smooth(
    xf: &impl Fn([f64; 3]) -> Vec3,
    xf_n: &impl Fn([f64; 3]) -> Vec3,
    radii: [f64; 3],
    rings: usize,
    segs: usize,
    color: [f32; 4],
    seg_id: u32,
    metallic: f32,
    roughness: f32,
    flags: u32,
    out: &mut SceneGeometry,
) {
    let inv_rx = 1.0 / radii[0].max(1e-6);
    let inv_ry = 1.0 / radii[1].max(1e-6);
    let inv_rz = 1.0 / radii[2].max(1e-6);

    let mut pts = Vec::with_capacity(2 + (rings - 1) * segs);
    let mut nrms = Vec::with_capacity(2 + (rings - 1) * segs);
    pts.push(xf([0.0, 0.0, radii[2]]));
    nrms.push(xf_n([0.0, 0.0, 1.0]));

    for ring in 1..rings {
        let phi = (PI as f64) * (ring as f64) / (rings as f64);
        let sp = phi.sin();
        let cp = phi.cos();
        for s in 0..segs {
            let th = 2.0 * std::f64::consts::PI * (s as f64) / (segs as f64);
            let ct = th.cos();
            let st = th.sin();
            let p = [radii[0] * sp * ct, radii[1] * sp * st, radii[2] * cp];
            pts.push(xf(p));
            nrms.push(xf_n([
                p[0] * inv_rx * inv_rx,
                p[1] * inv_ry * inv_ry,
                p[2] * inv_rz * inv_rz,
            ]));
        }
    }
    let bot = pts.len();
    pts.push(xf([0.0, 0.0, -radii[2]]));
    nrms.push(xf_n([0.0, 0.0, -1.0]));

    for s in 0..segs {
        let nxt = (s + 1) % segs;
        push_tri_smooth(
            out,
            pts[0],
            nrms[0],
            pts[1 + s],
            nrms[1 + s],
            pts[1 + nxt],
            nrms[1 + nxt],
            color,
            seg_id,
            metallic,
            roughness,
            flags,
        );
    }
    for ring in 0..(rings - 2) {
        let r0 = 1 + ring * segs;
        let r1 = 1 + (ring + 1) * segs;
        for s in 0..segs {
            let nxt = (s + 1) % segs;
            push_tri_smooth(
                out,
                pts[r0 + s],
                nrms[r0 + s],
                pts[r1 + s],
                nrms[r1 + s],
                pts[r1 + nxt],
                nrms[r1 + nxt],
                color,
                seg_id,
                metallic,
                roughness,
                flags,
            );
            push_tri_smooth(
                out,
                pts[r0 + s],
                nrms[r0 + s],
                pts[r1 + nxt],
                nrms[r1 + nxt],
                pts[r0 + nxt],
                nrms[r0 + nxt],
                color,
                seg_id,
                metallic,
                roughness,
                flags,
            );
        }
    }
    let last = 1 + (rings - 2) * segs;
    for s in 0..segs {
        let nxt = (s + 1) % segs;
        push_tri_smooth(
            out,
            pts[bot],
            nrms[bot],
            pts[last + nxt],
            nrms[last + nxt],
            pts[last + s],
            nrms[last + s],
            color,
            seg_id,
            metallic,
            roughness,
            flags,
        );
    }
}
