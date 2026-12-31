// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Pure-Rust CPU z-buffered triangle rasterizer for 4-view Actua debug inspection.

use crate::png::{encode_base64, encode_rgb8_png};
use actua_kernel::{BodyState, ContactRecord, EntitySpec, GeometryPrimitive, SceneSpec};
use glam::{DQuat, DVec3, Mat4, Vec3, Vec4};
use std::collections::HashMap;
use std::f32::consts::PI;

/// Canonical 4 diagnostic camera angles for `observe` and `actua run --render`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DebugView {
    Iso,
    Top,
    Front,
    Side,
}

impl DebugView {
    pub const ALL_FOUR: [DebugView; 4] = [
        DebugView::Iso,
        DebugView::Top,
        DebugView::Front,
        DebugView::Side,
    ];

    pub fn name(self) -> &'static str {
        match self {
            DebugView::Iso => "iso",
            DebugView::Top => "top",
            DebugView::Front => "front",
            DebugView::Side => "side",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            DebugView::Iso => "ISO",
            DebugView::Top => "TOP",
            DebugView::Front => "FRONT",
            DebugView::Side => "SIDE",
        }
    }
}

/// Rendered RGB8 framebuffer with PNG & base64 encoding helpers.
#[derive(Debug, Clone)]
pub struct RenderedImage {
    pub width: u32,
    pub height: u32,
    pub rgb: Vec<u8>,
}

impl RenderedImage {
    pub fn to_png(&self) -> Vec<u8> {
        encode_rgb8_png(self.width, self.height, &self.rgb)
    }

    pub fn to_png_base64(&self) -> String {
        encode_base64(&self.to_png())
    }
}

/// Single named debug view image.
#[derive(Debug, Clone)]
pub struct NamedRender {
    pub view: DebugView,
    pub image: RenderedImage,
}

#[derive(Clone, Copy)]
struct TriMesh3 {
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    color: [f32; 3],
}

/// Render a single diagnostic view (`iso`, `top`, `front`, `side`) of a scene + live body states.
pub fn render_view(
    scene: &SceneSpec,
    bodies: &[BodyState],
    contacts: &[ContactRecord],
    view: DebugView,
    width: u32,
    height: u32,
) -> RenderedImage {
    if width == 0 || height == 0 {
        return RenderedImage {
            width,
            height,
            rgb: Vec::new(),
        };
    }
    let tris = collect_scene_triangles(scene, bodies);
    let (center, radius) = compute_scene_bounds(&tris, contacts);

    let (eye, up) = camera_for_view(view, center, radius);
    let aspect = (width as f32) / (height.max(1) as f32);
    let proj = Mat4::perspective_rh(45.0_f32.to_radians(), aspect, 0.02, radius * 25.0 + 20.0);
    let view_mat = Mat4::look_at_rh(eye, center, up);
    let vp = proj * view_mat;

    let w = width as usize;
    let h = height as usize;
    let mut rgb = vec![0u8; w * h * 3];
    let mut zbuf = vec![f32::INFINITY; w * h];

    // Dark precision-instrument background gradient (#0B111A -> #131E2E)
    for y in 0..h {
        let t = (y as f32) / (h.max(1) as f32);
        let r = (11.0 + 8.0 * t) as u8;
        let g = (17.0 + 13.0 * t) as u8;
        let b = (26.0 + 20.0 * t) as u8;
        for x in 0..w {
            let idx = (y * w + x) * 3;
            rgb[idx] = r;
            rgb[idx + 1] = g;
            rgb[idx + 2] = b;
        }
    }

    // Ground reference grid at z = 0
    draw_ground_grid(&mut rgb, &mut zbuf, w, h, vp, center, radius);

    // Rasterize all scene triangles with flat Lambertian + rim lighting
    let light_dir = Vec3::new(0.45, -0.55, 0.85).normalize();
    let fill_dir = Vec3::new(-0.5, 0.6, 0.4).normalize();
    for tri in &tris {
        rasterize_triangle(&mut rgb, &mut zbuf, w, h, vp, tri, light_dir, fill_dir);
    }

    // Overlay contact highlights (bright amber/red dot + normal force ray)
    for c in contacts {
        let p = Vec3::new(c.pos[0] as f32, c.pos[1] as f32, c.pos[2] as f32);
        let n = Vec3::new(c.normal[0] as f32, c.normal[1] as f32, c.normal[2] as f32);
        let col = if c.dist_m < -0.002 {
            [239u8, 68, 68]
        } else {
            [245u8, 158, 11]
        };
        if let Some((sx, sy, sz)) = project_point(vp, p, w, h) {
            draw_disc(&mut rgb, &mut zbuf, w, h, sx, sy, sz - 0.002, 3, col);
        }
        let ray_len = (0.05 + (c.normal_force_n as f32 * 0.005).min(0.25)).max(0.05);
        draw_line_3d(&mut rgb, &mut zbuf, w, h, vp, p, p + n * ray_len, col);
    }

    // Stamp crisp top-left view badge
    draw_text_5x7(&mut rgb, w, h, 8, 8, view.label(), [226, 232, 240]);

    RenderedImage { width, height, rgb }
}

/// Render all 4 canonical debug views (`iso`, `top`, `front`, `side`) individually.
pub fn render_four_views(
    scene: &SceneSpec,
    bodies: &[BodyState],
    contacts: &[ContactRecord],
    view_width: u32,
    view_height: u32,
) -> [NamedRender; 4] {
    [
        NamedRender {
            view: DebugView::Iso,
            image: render_view(
                scene,
                bodies,
                contacts,
                DebugView::Iso,
                view_width,
                view_height,
            ),
        },
        NamedRender {
            view: DebugView::Top,
            image: render_view(
                scene,
                bodies,
                contacts,
                DebugView::Top,
                view_width,
                view_height,
            ),
        },
        NamedRender {
            view: DebugView::Front,
            image: render_view(
                scene,
                bodies,
                contacts,
                DebugView::Front,
                view_width,
                view_height,
            ),
        },
        NamedRender {
            view: DebugView::Side,
            image: render_view(
                scene,
                bodies,
                contacts,
                DebugView::Side,
                view_width,
                view_height,
            ),
        },
    ]
}

/// Render a 2x2 four-view diagnostic contact sheet (`[ISO | TOP] / [FRONT | SIDE]`).
pub fn render_four_view_sheet(
    scene: &SceneSpec,
    bodies: &[BodyState],
    contacts: &[ContactRecord],
    quad_width: u32,
    quad_height: u32,
) -> RenderedImage {
    if quad_width == 0 || quad_height == 0 {
        return RenderedImage {
            width: 0,
            height: 0,
            rgb: Vec::new(),
        };
    }
    let views = render_four_views(scene, bodies, contacts, quad_width, quad_height);
    let qw = quad_width as usize;
    let qh = quad_height as usize;
    let out_w = qw * 2;
    let out_h = qh * 2;
    let mut rgb = vec![0u8; out_w * out_h * 3];

    let offsets = [(0, 0), (qw, 0), (0, qh), (qw, qh)];
    for (v, &(ox, oy)) in views.iter().zip(offsets.iter()) {
        for y in 0..qh {
            let src_start = y * qw * 3;
            let dst_start = ((oy + y) * out_w + ox) * 3;
            rgb[dst_start..dst_start + qw * 3]
                .copy_from_slice(&v.image.rgb[src_start..src_start + qw * 3]);
        }
    }

    // Crisp 1px divider crosshair (#334155)
    for x in 0..out_w {
        let idx = (qh * out_w + x) * 3;
        rgb[idx..idx + 3].copy_from_slice(&[51, 65, 85]);
    }
    for y in 0..out_h {
        let idx = (y * out_w + qw) * 3;
        rgb[idx..idx + 3].copy_from_slice(&[51, 65, 85]);
    }

    RenderedImage {
        width: out_w as u32,
        height: out_h as u32,
        rgb,
    }
}

fn safe_dquat_wxyz(quat: [f64; 4]) -> DQuat {
    match actua_kernel::validate_and_normalize_quat(quat) {
        Ok(q) => DQuat::from_xyzw(q[1], q[2], q[3], q[0]),
        Err(_) => DQuat::IDENTITY,
    }
}

fn collect_scene_triangles(scene: &SceneSpec, bodies: &[BodyState]) -> Vec<TriMesh3> {
    let live: HashMap<&str, &BodyState> = bodies.iter().map(|b| (b.name.as_str(), b)).collect();
    let mut tris = Vec::with_capacity(512);

    for entity in &scene.entities {
        let (pos, quat) = if let Some(b) = live.get(entity.name.as_str()) {
            (DVec3::from_array(b.pos), safe_dquat_wxyz(b.quat))
        } else {
            (
                DVec3::from_array(entity.pose.pos),
                safe_dquat_wxyz(entity.pose.quat),
            )
        };
        let color = [
            entity.material.rgba[0],
            entity.material.rgba[1],
            entity.material.rgba[2],
        ];
        emit_entity_triangles(entity, pos, quat, color, &mut tris);
    }
    tris
}

fn emit_entity_triangles(
    entity: &EntitySpec,
    pos: DVec3,
    quat: DQuat,
    color: [f32; 3],
    out: &mut Vec<TriMesh3>,
) {
    let xf = |p: [f64; 3]| -> Vec3 {
        let w = pos + quat * DVec3::from_array(p);
        Vec3::new(w.x as f32, w.y as f32, w.z as f32)
    };

    match &entity.primitive {
        GeometryPrimitive::Plane { .. }
        | GeometryPrimitive::Camera
        | GeometryPrimitive::RegionCircle { .. }
        | GeometryPrimitive::RegionBox { .. } => {}
        GeometryPrimitive::Box { size } => {
            let [hx, hy, hz] = [size[0] * 0.5, size[1] * 0.5, size[2] * 0.5];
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
                [0, 2, 1],
                [0, 3, 2],
                [4, 5, 6],
                [4, 6, 7],
                [0, 1, 5],
                [0, 5, 4],
                [2, 3, 7],
                [2, 7, 6],
                [0, 4, 7],
                [0, 7, 3],
                [1, 2, 6],
                [1, 6, 5],
            ];
            for [a, b, c] in faces {
                out.push(TriMesh3 {
                    v0: v[a],
                    v1: v[b],
                    v2: v[c],
                    color,
                });
            }
        }
        GeometryPrimitive::Sphere { radius } => {
            let r = *radius as f32;
            let rings = 8usize;
            let segs = 12usize;
            let mut pts = Vec::new();
            pts.push(xf([0.0, 0.0, r as f64]));
            for ring in 1..rings {
                let phi = PI * (ring as f32) / (rings as f32);
                for s in 0..segs {
                    let th = 2.0 * PI * (s as f32) / (segs as f32);
                    pts.push(xf([
                        (r * phi.sin() * th.cos()) as f64,
                        (r * phi.sin() * th.sin()) as f64,
                        (r * phi.cos()) as f64,
                    ]));
                }
            }
            let bot = pts.len();
            pts.push(xf([0.0, 0.0, -(r as f64)]));
            for s in 0..segs {
                let nxt = (s + 1) % segs;
                out.push(TriMesh3 {
                    v0: pts[0],
                    v1: pts[1 + s],
                    v2: pts[1 + nxt],
                    color,
                });
            }
            for ring in 0..(rings - 2) {
                let r0 = 1 + ring * segs;
                let r1 = 1 + (ring + 1) * segs;
                for s in 0..segs {
                    let nxt = (s + 1) % segs;
                    out.push(TriMesh3 {
                        v0: pts[r0 + s],
                        v1: pts[r1 + s],
                        v2: pts[r1 + nxt],
                        color,
                    });
                    out.push(TriMesh3 {
                        v0: pts[r0 + s],
                        v1: pts[r1 + nxt],
                        v2: pts[r0 + nxt],
                        color,
                    });
                }
            }
            let last = 1 + (rings - 2) * segs;
            for s in 0..segs {
                let nxt = (s + 1) % segs;
                out.push(TriMesh3 {
                    v0: pts[bot],
                    v1: pts[last + nxt],
                    v2: pts[last + s],
                    color,
                });
            }
        }
        GeometryPrimitive::Cylinder { radius, height } => {
            let segs = 16usize;
            let hz = height * 0.5;
            let c_bot = xf([0.0, 0.0, -hz]);
            let c_top = xf([0.0, 0.0, hz]);
            let mut ring_b = Vec::with_capacity(segs);
            let mut ring_t = Vec::with_capacity(segs);
            for i in 0..segs {
                let th = 2.0 * std::f64::consts::PI * (i as f64) / (segs as f64);
                ring_b.push(xf([radius * th.cos(), radius * th.sin(), -hz]));
                ring_t.push(xf([radius * th.cos(), radius * th.sin(), hz]));
            }
            for i in 0..segs {
                let nxt = (i + 1) % segs;
                out.push(TriMesh3 {
                    v0: c_bot,
                    v1: ring_b[nxt],
                    v2: ring_b[i],
                    color,
                });
                out.push(TriMesh3 {
                    v0: c_top,
                    v1: ring_t[i],
                    v2: ring_t[nxt],
                    color,
                });
                out.push(TriMesh3 {
                    v0: ring_b[i],
                    v1: ring_b[nxt],
                    v2: ring_t[nxt],
                    color,
                });
                out.push(TriMesh3 {
                    v0: ring_b[i],
                    v1: ring_t[nxt],
                    v2: ring_t[i],
                    color,
                });
            }
        }
        GeometryPrimitive::Ramp {
            length,
            width,
            angle_deg,
        } => {
            let rad = angle_deg.to_radians();
            let lx = length * rad.cos();
            let h = length * rad.sin();
            let hx = lx * 0.5;
            let hy = width * 0.5;
            let v = [
                xf([-hx, -hy, 0.0]),
                xf([hx, -hy, 0.0]),
                xf([hx, hy, 0.0]),
                xf([-hx, hy, 0.0]),
                xf([-hx, -hy, h]),
                xf([-hx, hy, h]),
            ];
            let faces = [
                [0, 2, 1],
                [0, 3, 2],
                [0, 4, 5],
                [0, 5, 3],
                [4, 1, 2],
                [4, 2, 5],
                [0, 1, 4],
                [3, 5, 2],
            ];
            for [a, b, c] in faces {
                out.push(TriMesh3 {
                    v0: v[a],
                    v1: v[b],
                    v2: v[c],
                    color,
                });
            }
        }
        GeometryPrimitive::Mesh { mesh, .. } => {
            if let Some(ref tri) = mesh {
                for &[a, b, c] in &tri.triangles {
                    if let (Some(&va), Some(&vb), Some(&vc)) = (
                        tri.vertices.get(a as usize),
                        tri.vertices.get(b as usize),
                        tri.vertices.get(c as usize),
                    ) {
                        out.push(TriMesh3 {
                            v0: xf(va),
                            v1: xf(vb),
                            v2: xf(vc),
                            color,
                        });
                    }
                }
            } else if let Some(ref analysis) = entity.mesh_analysis {
                for hull in &analysis.hulls {
                    for &[a, b, c] in &hull.triangles {
                        if let (Some(&va), Some(&vb), Some(&vc)) = (
                            hull.vertices.get(a as usize),
                            hull.vertices.get(b as usize),
                            hull.vertices.get(c as usize),
                        ) {
                            out.push(TriMesh3 {
                                v0: xf(va),
                                v1: xf(vb),
                                v2: xf(vc),
                                color,
                            });
                        }
                    }
                }
            }
        }
        GeometryPrimitive::Robot { .. } => {
            // Simple base cylinder proxy for Phase 1
            let proxy = EntitySpec {
                primitive: GeometryPrimitive::Cylinder {
                    radius: 0.08,
                    height: 0.14,
                },
                ..entity.clone()
            };
            emit_entity_triangles(&proxy, pos, quat, color, out);
        }
    }
}

fn compute_scene_bounds(tris: &[TriMesh3], contacts: &[ContactRecord]) -> (Vec3, f32) {
    let mut min = Vec3::splat(f32::INFINITY);
    let mut max = Vec3::splat(f32::NEG_INFINITY);
    for t in tris {
        for v in [t.v0, t.v1, t.v2] {
            min = min.min(v);
            max = max.max(v);
        }
    }
    for c in contacts {
        let p = Vec3::new(c.pos[0] as f32, c.pos[1] as f32, c.pos[2] as f32);
        min = min.min(p);
        max = max.max(p);
    }
    if !min.x.is_finite() {
        return (Vec3::new(0.0, 0.0, 0.3), 1.0);
    }
    let center = (min + max) * 0.5;
    let radius = ((max - min).length() * 0.5).clamp(0.25, 25.0);
    (center, radius)
}

fn camera_for_view(view: DebugView, center: Vec3, radius: f32) -> (Vec3, Vec3) {
    let d = radius * 2.75;
    match view {
        DebugView::Iso => (center + Vec3::new(d * 0.72, -d * 0.78, d * 0.62), Vec3::Z),
        DebugView::Top => (center + Vec3::new(0.0, -0.001, d * 1.15), Vec3::Y),
        DebugView::Front => (center + Vec3::new(0.0, -d * 1.15, d * 0.12), Vec3::Z),
        DebugView::Side => (center + Vec3::new(d * 1.15, 0.0, d * 0.12), Vec3::Z),
    }
}

fn project_point(vp: Mat4, p: Vec3, w: usize, h: usize) -> Option<(f32, f32, f32)> {
    let clip: Vec4 = vp * Vec4::new(p.x, p.y, p.z, 1.0);
    if !clip.w.is_finite() || clip.w <= 1e-4 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    if !ndc.is_finite() {
        return None;
    }
    let sx = (ndc.x * 0.5 + 0.5) * (w as f32);
    let sy = (1.0 - (ndc.y * 0.5 + 0.5)) * (h as f32);
    Some((sx, sy, ndc.z))
}

#[allow(clippy::too_many_arguments)]
fn rasterize_triangle(
    rgb: &mut [u8],
    zbuf: &mut [f32],
    w: usize,
    h: usize,
    vp: Mat4,
    tri: &TriMesh3,
    light_dir: Vec3,
    fill_dir: Vec3,
) {
    let (Some(p0), Some(p1), Some(p2)) = (
        project_point(vp, tri.v0, w, h),
        project_point(vp, tri.v1, w, h),
        project_point(vp, tri.v2, w, h),
    ) else {
        return;
    };

    let area = edge_fn(p0.0, p0.1, p1.0, p1.1, p2.0, p2.1);
    if area.abs() < 1e-4 {
        return;
    }

    let min_x = p0.0.min(p1.0).min(p2.0).floor().max(0.0) as i32;
    let max_x = p0.0.max(p1.0).max(p2.0).ceil().min((w - 1) as f32) as i32;
    let min_y = p0.1.min(p1.1).min(p2.1).floor().max(0.0) as i32;
    let max_y = p0.1.max(p1.1).max(p2.1).ceil().min((h - 1) as f32) as i32;

    if min_x > max_x || min_y > max_y {
        return;
    }

    let n = (tri.v1 - tri.v0).cross(tri.v2 - tri.v0).normalize_or_zero();
    let diff = n.dot(light_dir).abs() * 0.68 + n.dot(fill_dir).abs() * 0.18 + 0.22;
    let shade = diff.min(1.0);
    let r = (tri.color[0] * shade * 255.0).clamp(0.0, 255.0) as u8;
    let g = (tri.color[1] * shade * 255.0).clamp(0.0, 255.0) as u8;
    let b = (tri.color[2] * shade * 255.0).clamp(0.0, 255.0) as u8;

    let inv_area = 1.0 / area;
    let sign = if area > 0.0 { 1.0 } else { -1.0 };

    for y in min_y..=max_y {
        let py = y as f32 + 0.5;
        for x in min_x..=max_x {
            let px = x as f32 + 0.5;
            let w0 = edge_fn(p1.0, p1.1, p2.0, p2.1, px, py) * sign;
            let w1 = edge_fn(p2.0, p2.1, p0.0, p0.1, px, py) * sign;
            let w2 = edge_fn(p0.0, p0.1, p1.0, p1.1, px, py) * sign;
            if w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0 {
                let z = (w0 * p0.2 + w1 * p1.2 + w2 * p2.2) * (inv_area * sign);
                if (0.0..=1.0).contains(&z) {
                    let pidx = (y as usize) * w + (x as usize);
                    if z < zbuf[pidx] {
                        zbuf[pidx] = z;
                        let cidx = pidx * 3;
                        rgb[cidx] = r;
                        rgb[cidx + 1] = g;
                        rgb[cidx + 2] = b;
                    }
                }
            }
        }
    }
}

#[inline]
fn edge_fn(ax: f32, ay: f32, bx: f32, by: f32, cx: f32, cy: f32) -> f32 {
    (cx - ax) * (by - ay) - (cy - ay) * (bx - ax)
}

fn draw_ground_grid(
    rgb: &mut [u8],
    zbuf: &mut [f32],
    w: usize,
    h: usize,
    vp: Mat4,
    center: Vec3,
    radius: f32,
) {
    let half = (radius * 2.2).ceil().clamp(1.0, 6.0);
    let step = (half / 5.0).max(0.25);
    let grid_col = [34u8, 49, 68];
    let axis_x = [180u8, 65, 65];
    let axis_y = [65u8, 165, 95];

    let mut t = -half;
    while t <= half + 1e-4 {
        let cx = center.x.round();
        let cy = center.y.round();
        let col_x = if t.abs() < 1e-3 { axis_x } else { grid_col };
        let col_y = if t.abs() < 1e-3 { axis_y } else { grid_col };
        draw_line_3d(
            rgb,
            zbuf,
            w,
            h,
            vp,
            Vec3::new(cx - half, cy + t, 0.0),
            Vec3::new(cx + half, cy + t, 0.0),
            col_x,
        );
        draw_line_3d(
            rgb,
            zbuf,
            w,
            h,
            vp,
            Vec3::new(cx + t, cy - half, 0.0),
            Vec3::new(cx + t, cy + half, 0.0),
            col_y,
        );
        t += step;
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_line_3d(
    rgb: &mut [u8],
    zbuf: &mut [f32],
    w: usize,
    h: usize,
    vp: Mat4,
    a: Vec3,
    b: Vec3,
    col: [u8; 3],
) {
    let (Some(p0), Some(p1)) = (project_point(vp, a, w, h), project_point(vp, b, w, h)) else {
        return;
    };
    let dx = p1.0 - p0.0;
    let dy = p1.1 - p0.1;
    let steps = dx.abs().max(dy.abs()).ceil().min(2000.0) as i32;
    if steps <= 0 {
        return;
    }
    for i in 0..=steps {
        let t = (i as f32) / (steps as f32);
        let x = (p0.0 + dx * t).round() as i32;
        let y = (p0.1 + dy * t).round() as i32;
        let z = p0.2 + (p1.2 - p0.2) * t;
        if x >= 0 && x < w as i32 && y >= 0 && y < h as i32 && (0.0..=1.0).contains(&z) {
            let pidx = (y as usize) * w + (x as usize);
            if z <= zbuf[pidx] {
                zbuf[pidx] = z;
                let cidx = pidx * 3;
                rgb[cidx..cidx + 3].copy_from_slice(&col);
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_disc(
    rgb: &mut [u8],
    zbuf: &mut [f32],
    w: usize,
    h: usize,
    cx: f32,
    cy: f32,
    z: f32,
    r: i32,
    col: [u8; 3],
) {
    let icx = cx.round() as i32;
    let icy = cy.round() as i32;
    for dy in -r..=r {
        for dx in -r..=r {
            if dx * dx + dy * dy <= r * r {
                let x = icx + dx;
                let y = icy + dy;
                if x >= 0 && x < w as i32 && y >= 0 && y < h as i32 {
                    let pidx = (y as usize) * w + (x as usize);
                    if z < zbuf[pidx] {
                        zbuf[pidx] = z;
                        rgb[pidx * 3..pidx * 3 + 3].copy_from_slice(&col);
                    }
                }
            }
        }
    }
}

fn draw_text_5x7(
    rgb: &mut [u8],
    w: usize,
    h: usize,
    x0: usize,
    y0: usize,
    text: &str,
    col: [u8; 3],
) {
    let mut cx = x0;
    for ch in text.chars() {
        let glyph = glyph_5x7(ch);
        for (row, bits) in glyph.iter().enumerate() {
            for col_i in 0..5 {
                if (bits >> (4 - col_i)) & 1 == 1 {
                    let x = cx + col_i;
                    let y = y0 + row;
                    if x < w && y < h {
                        let idx = (y * w + x) * 3;
                        rgb[idx..idx + 3].copy_from_slice(&col);
                    }
                }
            }
        }
        cx += 6;
    }
}

fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch {
        'I' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x1F],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'D' => [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        _ => [0; 7],
    }
}
