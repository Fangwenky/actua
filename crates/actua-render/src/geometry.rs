// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Shared triangle tessellation for `RenderSnapshot` consumed identically by both
//! the `wgpu` headless backend and the pure-Rust CPU metric-depth fallback.

use actua_kernel::{
    BodyState, GeometryPrimitive, RenderGeom, RenderGeomPrimitive, RenderMesh, RenderSnapshot,
    SceneSpec,
};
use bytemuck::{Pod, Zeroable};
use glam::{DQuat, DVec3, Vec3};
use std::collections::HashMap;
use std::f32::consts::PI;

/// GPU-ready vertex shared between `wgpu` WGSL vertex buffers and the CPU rasterizer.
#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct GpuVertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 4],
    pub seg_id: u32,
    pub _pad: [u32; 3],
}

/// Tessellated indexed triangle scene in world coordinates.
#[derive(Debug, Clone, Default)]
pub struct SceneGeometry {
    pub vertices: Vec<GpuVertex>,
    pub indices: Vec<u32>,
}

impl SceneGeometry {
    /// Tessellate every live geom in `snapshot` into world-space triangles with consistent CCW outward normals.
    pub fn from_snapshot(snapshot: &RenderSnapshot) -> Self {
        let mut out = Self {
            vertices: Vec::with_capacity(snapshot.geoms.len() * 64),
            indices: Vec::with_capacity(snapshot.geoms.len() * 128),
        };
        for geom in &snapshot.geoms {
            if !geom.is_visual {
                continue;
            }
            emit_render_geom(geom, &snapshot.meshes, &mut out);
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
                    metallic: 0.15,
                    roughness: 0.55,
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
                    metallic: 0.15,
                    roughness: 0.55,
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
                    metallic: 0.15,
                    roughness: 0.55,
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
                    metallic: 0.15,
                    roughness: 0.55,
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
                    metallic: 0.15,
                    roughness: 0.55,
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
                    metallic: 0.15,
                    roughness: 0.55,
                    group: 0,
                    is_visual: true,
                    is_collision: true,
                });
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

fn safe_dquat_wxyz(quat: [f64; 4]) -> DQuat {
    match actua_kernel::validate_and_normalize_quat(quat) {
        Ok(q) => DQuat::from_xyzw(q[1], q[2], q[3], q[0]),
        Err(_) => DQuat::IDENTITY,
    }
}

fn push_tri(out: &mut SceneGeometry, a: Vec3, b: Vec3, c: Vec3, color: [f32; 4], seg_id: u32) {
    let n = (b - a).cross(c - a).normalize_or_zero();
    let n_arr = [n.x, n.y, n.z];
    let base = out.vertices.len() as u32;
    out.vertices.push(GpuVertex {
        pos: [a.x, a.y, a.z],
        normal: n_arr,
        color,
        seg_id,
        _pad: [0; 3],
    });
    out.vertices.push(GpuVertex {
        pos: [b.x, b.y, b.z],
        normal: n_arr,
        color,
        seg_id,
        _pad: [0; 3],
    });
    out.vertices.push(GpuVertex {
        pos: [c.x, c.y, c.z],
        normal: n_arr,
        color,
        seg_id,
        _pad: [0; 3],
    });
    out.indices.extend_from_slice(&[base, base + 1, base + 2]);
}

fn emit_render_geom(geom: &RenderGeom, meshes: &[RenderMesh], out: &mut SceneGeometry) {
    let pos = DVec3::from_array(geom.pos);
    let quat = safe_dquat_wxyz(geom.quat);
    let color = geom.rgba;
    // Non-zero instance segmentation ID (body_id if > 0, else geom_id + 1)
    let seg_id = if geom.body_id > 0 {
        geom.body_id
    } else {
        geom.geom_id + 1
    };

    let xf = |p: [f64; 3]| -> Vec3 {
        let w = pos + quat * DVec3::from_array(p);
        Vec3::new(w.x as f32, w.y as f32, w.z as f32)
    };

    match geom.primitive {
        RenderGeomPrimitive::Plane { half_size } => {
            let hx = half_size[0].clamp(2.0, 20.0) as f64;
            let hy = half_size[1].clamp(2.0, 20.0) as f64;
            let v0 = xf([-hx, -hy, 0.0]);
            let v1 = xf([hx, -hy, 0.0]);
            let v2 = xf([hx, hy, 0.0]);
            let v3 = xf([-hx, hy, 0.0]);
            push_tri(out, v0, v1, v2, color, seg_id);
            push_tri(out, v0, v2, v3, color, seg_id);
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
            // Strictly CCW outward-facing faces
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
                push_tri(out, v[a], v[b], v[c], color, seg_id);
            }
        }
        RenderGeomPrimitive::Sphere { radius } => {
            emit_ellipsoid(
                &xf,
                [radius as f64, radius as f64, radius as f64],
                16,
                32,
                color,
                seg_id,
                out,
            );
        }
        RenderGeomPrimitive::Ellipsoid { radii } => {
            emit_ellipsoid(
                &xf,
                [radii[0] as f64, radii[1] as f64, radii[2] as f64],
                14,
                28,
                color,
                seg_id,
                out,
            );
        }
        RenderGeomPrimitive::Cylinder {
            radius,
            half_height,
        } => {
            // 32 radial segments -> chord sagitta on 4cm cylinder is 0.19mm (<< 2mm gate)
            let segs = 32usize;
            let r = radius as f64;
            let hz = half_height as f64;
            let c_bot = xf([0.0, 0.0, -hz]);
            let c_top = xf([0.0, 0.0, hz]);
            let mut ring_b = Vec::with_capacity(segs);
            let mut ring_t = Vec::with_capacity(segs);
            for i in 0..segs {
                let th = 2.0 * std::f64::consts::PI * (i as f64) / (segs as f64);
                ring_b.push(xf([r * th.cos(), r * th.sin(), -hz]));
                ring_t.push(xf([r * th.cos(), r * th.sin(), hz]));
            }
            for i in 0..segs {
                let nxt = (i + 1) % segs;
                // Bottom cap (-Z outward)
                push_tri(out, c_bot, ring_b[nxt], ring_b[i], color, seg_id);
                // Top cap (+Z outward)
                push_tri(out, c_top, ring_t[i], ring_t[nxt], color, seg_id);
                // Outer barrel
                push_tri(out, ring_b[i], ring_b[nxt], ring_t[nxt], color, seg_id);
                push_tri(out, ring_b[i], ring_t[nxt], ring_t[i], color, seg_id);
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
            let mut rings: Vec<Vec<Vec3>> = Vec::with_capacity(hemi * 2 + 1);
            let top_pole = xf([0.0, 0.0, hh + r]);
            let bot_pole = xf([0.0, 0.0, -(hh + r)]);

            // Top hemisphere rings (from pole down to z = +hh)
            for k in 1..=hemi {
                let phi = (0.5 * std::f64::consts::PI) * (k as f64) / (hemi as f64);
                let zr = hh + r * phi.cos();
                let rr = r * phi.sin();
                let mut ring = Vec::with_capacity(segs);
                for s in 0..segs {
                    let th = 2.0 * std::f64::consts::PI * (s as f64) / (segs as f64);
                    ring.push(xf([rr * th.cos(), rr * th.sin(), zr]));
                }
                rings.push(ring);
            }
            // Bottom hemisphere rings (from z = -hh down toward bot_pole)
            for k in 0..hemi {
                let phi = (0.5 * std::f64::consts::PI) * (1.0 + (k as f64) / (hemi as f64));
                let zr = -hh + r * phi.cos();
                let rr = r * phi.sin();
                let mut ring = Vec::with_capacity(segs);
                for s in 0..segs {
                    let th = 2.0 * std::f64::consts::PI * (s as f64) / (segs as f64);
                    ring.push(xf([rr * th.cos(), rr * th.sin(), zr]));
                }
                rings.push(ring);
            }

            // Top pole fan
            for s in 0..segs {
                let nxt = (s + 1) % segs;
                push_tri(out, top_pole, rings[0][s], rings[0][nxt], color, seg_id);
            }
            // Ring strips (covers top hemi + barrel + bottom hemi seamlessly)
            for r_idx in 0..rings.len().saturating_sub(1) {
                for s in 0..segs {
                    let nxt = (s + 1) % segs;
                    let a = rings[r_idx][s];
                    let b = rings[r_idx + 1][s];
                    let c = rings[r_idx + 1][nxt];
                    let d = rings[r_idx][nxt];
                    push_tri(out, a, b, c, color, seg_id);
                    push_tri(out, a, c, d, color, seg_id);
                }
            }
            // Bottom pole fan
            if let Some(last) = rings.last() {
                for s in 0..segs {
                    let nxt = (s + 1) % segs;
                    push_tri(out, bot_pole, last[nxt], last[s], color, seg_id);
                }
            }
        }
        RenderGeomPrimitive::Mesh { mesh_id } => {
            if let Some(mesh) = meshes.get(mesh_id) {
                for &[ia, ib, ic] in &mesh.indices {
                    if let (Some(&va), Some(&vb), Some(&vc)) = (
                        mesh.vertices.get(ia as usize),
                        mesh.vertices.get(ib as usize),
                        mesh.vertices.get(ic as usize),
                    ) {
                        let a = xf([va[0] as f64, va[1] as f64, va[2] as f64]);
                        let b = xf([vb[0] as f64, vb[1] as f64, vb[2] as f64]);
                        let c = xf([vc[0] as f64, vc[1] as f64, vc[2] as f64]);
                        push_tri(out, a, b, c, color, seg_id);
                    }
                }
            }
        }
    }
}

fn emit_ellipsoid(
    xf: &impl Fn([f64; 3]) -> Vec3,
    radii: [f64; 3],
    rings: usize,
    segs: usize,
    color: [f32; 4],
    seg_id: u32,
    out: &mut SceneGeometry,
) {
    let mut pts = Vec::with_capacity(2 + (rings - 1) * segs);
    pts.push(xf([0.0, 0.0, radii[2]]));
    for ring in 1..rings {
        let phi = (PI as f64) * (ring as f64) / (rings as f64);
        for s in 0..segs {
            let th = 2.0 * std::f64::consts::PI * (s as f64) / (segs as f64);
            pts.push(xf([
                radii[0] * phi.sin() * th.cos(),
                radii[1] * phi.sin() * th.sin(),
                radii[2] * phi.cos(),
            ]));
        }
    }
    let bot = pts.len();
    pts.push(xf([0.0, 0.0, -radii[2]]));

    for s in 0..segs {
        let nxt = (s + 1) % segs;
        push_tri(out, pts[0], pts[1 + s], pts[1 + nxt], color, seg_id);
    }
    for ring in 0..(rings - 2) {
        let r0 = 1 + ring * segs;
        let r1 = 1 + (ring + 1) * segs;
        for s in 0..segs {
            let nxt = (s + 1) % segs;
            push_tri(out, pts[r0 + s], pts[r1 + s], pts[r1 + nxt], color, seg_id);
            push_tri(
                out,
                pts[r0 + s],
                pts[r1 + nxt],
                pts[r0 + nxt],
                color,
                seg_id,
            );
        }
    }
    let last = 1 + (rings - 2) * segs;
    for s in 0..segs {
        let nxt = (s + 1) % segs;
        push_tri(out, pts[bot], pts[last + nxt], pts[last + s], color, seg_id);
    }
}
