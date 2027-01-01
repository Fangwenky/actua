// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Pure-Rust studio-grade CPU z-buffered triangle rasterizer for 4-view & single-view
//! inspection of arbitrary MuJoCo `RenderSnapshot`s (MJCF robots, URDFs, STL/OBJ/GLB CAD,
//! and Actua DSL scenes).
//!
//! Features:
//! - Direct `RenderSnapshot` consumption (`is_visual == true` filtering, optional collision overlay)
//! - Smooth normal interpolation with Studio 3-Point Engineering Shading + metallic/roughness specular + Fresnel rim
//! - Soft ground-contact AO shadows + anti-aliased radial-fading metric floor grid (0.5m / 0.1m)
//! - Exact foreground AABB 8-corner projection auto-framing (`fovy = 36°`, ~72–82% subject fill)
//! - Default `1280x960` 4-view contact sheet (`640x480` per quadrant) with crisp HUD badge & scale bar

use crate::cpu_rgbd::shade_studio_3point;
use crate::geometry::{
    snapshot_from_scene, SceneGeometry, ShadowCasterBlob, VERTEX_FLAG_COLLISION_OVERLAY,
    VERTEX_FLAG_PLANE,
};
use crate::png::{encode_base64, encode_rgb8_png};
use actua_kernel::{BodyState, ContactRecord, RenderSnapshot, SceneSpec};
use glam::{Mat4, Vec3, Vec4};

/// Default quadrant width for `1280x960` 4-view studio contact sheets.
pub const DEFAULT_FOUR_VIEW_QUAD_WIDTH: u32 = 640;
/// Default quadrant height for `1280x960` 4-view studio contact sheets.
pub const DEFAULT_FOUR_VIEW_QUAD_HEIGHT: u32 = 480;

/// Studio visual theme for offline renders.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StudioTheme {
    #[default]
    Dark,
    Light,
}

/// Configurable rendering options for snapshot-driven 4-view & single-view renders.
#[derive(Debug, Clone, Copy)]
pub struct FourViewOptions {
    pub theme: StudioTheme,
    pub show_collision: bool,
    pub show_contacts: bool,
    pub show_grid: bool,
    pub show_hud: bool,
}

impl Default for FourViewOptions {
    fn default() -> Self {
        Self {
            theme: StudioTheme::Dark,
            show_collision: false,
            show_contacts: true,
            show_grid: true,
            show_hud: true,
        }
    }
}

/// Canonical 4 diagnostic camera angles for `observe`, `actua render`, and `actua run --render`.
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

/// Render a single studio diagnostic view directly from a live `RenderSnapshot`.
pub fn render_view_from_snapshot(
    snapshot: &RenderSnapshot,
    contacts: &[ContactRecord],
    view: DebugView,
    width: u32,
    height: u32,
    opts: &FourViewOptions,
) -> RenderedImage {
    if width == 0 || height == 0 {
        return RenderedImage {
            width,
            height,
            rgb: Vec::new(),
        };
    }
    let geom = SceneGeometry::from_snapshot_with_options(snapshot, opts.show_collision);
    render_view_from_geometry(&geom, contacts, view, width, height, opts)
}

/// Render all 4 canonical views (`iso`, `top`, `front`, `side`) from a single `RenderSnapshot`
/// (tessellates geometry once and reuses it across all 4 angles!).
pub fn render_four_views_from_snapshot(
    snapshot: &RenderSnapshot,
    contacts: &[ContactRecord],
    quad_width: u32,
    quad_height: u32,
    opts: &FourViewOptions,
) -> [NamedRender; 4] {
    let geom = SceneGeometry::from_snapshot_with_options(snapshot, opts.show_collision);
    [
        NamedRender {
            view: DebugView::Iso,
            image: render_view_from_geometry(
                &geom,
                contacts,
                DebugView::Iso,
                quad_width,
                quad_height,
                opts,
            ),
        },
        NamedRender {
            view: DebugView::Top,
            image: render_view_from_geometry(
                &geom,
                contacts,
                DebugView::Top,
                quad_width,
                quad_height,
                opts,
            ),
        },
        NamedRender {
            view: DebugView::Front,
            image: render_view_from_geometry(
                &geom,
                contacts,
                DebugView::Front,
                quad_width,
                quad_height,
                opts,
            ),
        },
        NamedRender {
            view: DebugView::Side,
            image: render_view_from_geometry(
                &geom,
                contacts,
                DebugView::Side,
                quad_width,
                quad_height,
                opts,
            ),
        },
    ]
}

/// Render a 2x2 four-view studio contact sheet (`[ISO | TOP] / [FRONT | SIDE]`) directly from a `RenderSnapshot`.
pub fn render_four_view_sheet_from_snapshot(
    snapshot: &RenderSnapshot,
    contacts: &[ContactRecord],
    quad_width: u32,
    quad_height: u32,
    opts: &FourViewOptions,
) -> RenderedImage {
    if quad_width == 0 || quad_height == 0 {
        return RenderedImage {
            width: 0,
            height: 0,
            rgb: Vec::new(),
        };
    }
    let views = render_four_views_from_snapshot(snapshot, contacts, quad_width, quad_height, opts);
    assemble_four_view_sheet(&views, quad_width, quad_height, opts.theme)
}

/// Backward-compatible wrapper rendering a single view from `SceneSpec` + live `BodyState`s.
pub fn render_view(
    scene: &SceneSpec,
    bodies: &[BodyState],
    contacts: &[ContactRecord],
    view: DebugView,
    width: u32,
    height: u32,
) -> RenderedImage {
    let snap = snapshot_from_scene(scene, bodies);
    render_view_from_snapshot(
        &snap,
        contacts,
        view,
        width,
        height,
        &FourViewOptions::default(),
    )
}

/// Backward-compatible wrapper rendering all 4 views from `SceneSpec` + live `BodyState`s.
pub fn render_four_views(
    scene: &SceneSpec,
    bodies: &[BodyState],
    contacts: &[ContactRecord],
    view_width: u32,
    view_height: u32,
) -> [NamedRender; 4] {
    let snap = snapshot_from_scene(scene, bodies);
    render_four_views_from_snapshot(
        &snap,
        contacts,
        view_width,
        view_height,
        &FourViewOptions::default(),
    )
}

/// Backward-compatible wrapper rendering a 2x2 4-view sheet from `SceneSpec` + live `BodyState`s.
pub fn render_four_view_sheet(
    scene: &SceneSpec,
    bodies: &[BodyState],
    contacts: &[ContactRecord],
    quad_width: u32,
    quad_height: u32,
) -> RenderedImage {
    let snap = snapshot_from_scene(scene, bodies);
    render_four_view_sheet_from_snapshot(
        &snap,
        contacts,
        quad_width,
        quad_height,
        &FourViewOptions::default(),
    )
}

fn assemble_four_view_sheet(
    views: &[NamedRender; 4],
    quad_width: u32,
    quad_height: u32,
    theme: StudioTheme,
) -> RenderedImage {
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

    let div_col = match theme {
        StudioTheme::Dark => [45u8, 58, 76],
        StudioTheme::Light => [203u8, 213, 225],
    };
    for x in 0..out_w {
        let idx = (qh * out_w + x) * 3;
        rgb[idx..idx + 3].copy_from_slice(&div_col);
    }
    for y in 0..out_h {
        let idx = (y * out_w + qw) * 3;
        rgb[idx..idx + 3].copy_from_slice(&div_col);
    }

    RenderedImage {
        width: out_w as u32,
        height: out_h as u32,
        rgb,
    }
}

/// Exact tight auto-framing camera for a view angle (`fovy = 36°`, 72–82% subject fill).
struct FramedCamera {
    eye: Vec3,
    target: Vec3,
    right: Vec3,
    up: Vec3,
    forward: Vec3,
    near: f32,
    far: f32,
    fovy_rad: f32,
    /// Approximate meters per pixel at the target plane (for the HUD metric scale bar).
    meters_per_pixel: f32,
}

fn compute_tight_camera(
    geom: &SceneGeometry,
    view: DebugView,
    width: u32,
    height: u32,
) -> FramedCamera {
    let (bmin, bmax) = match geom.foreground_aabb {
        Some((mn, mx)) => (Vec3::from_array(mn), Vec3::from_array(mx)),
        None => (Vec3::new(-0.5, -0.5, 0.0), Vec3::new(0.5, 0.5, 0.6)),
    };
    let mut center = (bmin + bmax) * 0.5;
    let ext = ((bmax - bmin) * 0.5).max(Vec3::splat(0.03));

    // View direction from target -> eye
    let (dir_to_eye, up_hint) = match view {
        DebugView::Iso => {
            let az = (-40.0_f32).to_radians();
            let el = 28.0_f32.to_radians();
            (
                Vec3::new(el.cos() * az.cos(), el.cos() * az.sin(), el.sin()).normalize(),
                Vec3::Z,
            )
        }
        DebugView::Top => (Vec3::new(0.0, -0.001, 1.0).normalize(), Vec3::Y),
        DebugView::Front => (Vec3::new(0.0, -1.0, 0.10).normalize(), Vec3::Z),
        DebugView::Side => (Vec3::new(1.0, 0.0, 0.10).normalize(), Vec3::Z),
    };

    let forward = (-dir_to_eye).normalize();
    let right = forward.cross(up_hint).normalize_or_zero();
    let right = if right.length_squared() < 1e-6 {
        Vec3::X
    } else {
        right
    };
    let up = right.cross(forward).normalize();

    // Project strided foreground visual vertices AND all 8 AABB corners of every foreground geom
    // onto camera (right, up, forward) basis for exact tight silhouette framing (~72-82% viewport
    // fill) without skipping wide low-vertex tabletops/bases (P2-4).
    let mut r_min = f32::INFINITY;
    let mut r_max = f32::NEG_INFINITY;
    let mut u_min = f32::INFINITY;
    let mut u_max = f32::NEG_INFINITY;
    let mut f_min = f32::INFINITY;
    let mut f_max = f32::NEG_INFINITY;

    let mut include_pt = |p: Vec3| {
        let rel = p - center;
        if !rel.is_finite() {
            return;
        }
        let pr = rel.dot(right);
        let pu = rel.dot(up);
        let pf = rel.dot(forward);
        r_min = r_min.min(pr);
        r_max = r_max.max(pr);
        u_min = u_min.min(pu);
        u_max = u_max.max(pu);
        f_min = f_min.min(pf);
        f_max = f_max.max(pf);
    };

    let stride = (geom.vertices.len() / 2048).max(1);
    for v in geom.vertices.iter().step_by(stride) {
        if (v.flags & VERTEX_FLAG_PLANE) != 0 {
            continue;
        }
        include_pt(Vec3::from_array(v.pos));
    }
    for &(gmin, gmax) in &geom.geom_aabbs {
        for &x in &[gmin[0], gmax[0]] {
            for &y in &[gmin[1], gmax[1]] {
                for &z in &[gmin[2], gmax[2]] {
                    include_pt(Vec3::new(x, y, z));
                }
            }
        }
    }

    let (half_w, half_h, half_d) = if r_min.is_finite() && r_max > r_min {
        let dr = 0.5 * (r_min + r_max);
        let du = 0.5 * (u_min + u_max);
        let df = 0.5 * (f_min + f_max);
        center += right * dr + up * du + forward * df;
        (
            ((r_max - r_min) * 0.5).max(0.025),
            ((u_max - u_min) * 0.5).max(0.025),
            ((f_max - f_min) * 0.5).max(0.025),
        )
    } else {
        let corners = [
            Vec3::new(-ext.x, -ext.y, -ext.z),
            Vec3::new(ext.x, -ext.y, -ext.z),
            Vec3::new(ext.x, ext.y, -ext.z),
            Vec3::new(-ext.x, ext.y, -ext.z),
            Vec3::new(-ext.x, -ext.y, ext.z),
            Vec3::new(ext.x, -ext.y, ext.z),
            Vec3::new(ext.x, ext.y, ext.z),
            Vec3::new(-ext.x, ext.y, ext.z),
        ];
        let mut hw = 0.03f32;
        let mut hh = 0.03f32;
        let mut hd = 0.03f32;
        for c in &corners {
            hw = hw.max(c.dot(right).abs());
            hh = hh.max(c.dot(up).abs());
            hd = hd.max(c.dot(forward).abs());
        }
        (hw, hh, hd)
    };

    let fovy_rad = 36.0_f32.to_radians();
    let aspect = (width.max(1) as f32) / (height.max(1) as f32);
    let tan_half_fovy = (fovy_rad * 0.5).tan();
    let tan_half_fovx = tan_half_fovy * aspect;

    // Exact tight distance: ~74-82% viewport fill across dominant axis
    let dist = (half_h / tan_half_fovy).max(half_w / tan_half_fovx) * 1.18 + half_d * 0.45;
    let dist = dist.max(0.15);
    let eye = center + dir_to_eye * dist;
    let near = (dist - half_d * 1.8).clamp(0.01, 0.25);
    let far = (dist + half_d * 6.0 + 15.0).max(10.0);
    let meters_per_pixel = (2.0 * dist * tan_half_fovy) / (height.max(1) as f32);

    FramedCamera {
        eye,
        target: center,
        right,
        up,
        forward,
        near,
        far,
        fovy_rad,
        meters_per_pixel,
    }
}

#[derive(Clone, Copy)]
struct StudioVert {
    /// Camera-space coordinates (+X right, +Y up, -Z forward).
    cam_pos: Vec3,
    /// Pre-shaded RGB `[0..255]` (used for fast Gouraud path and near-plane clipping).
    col: [f32; 3],
    /// World-space position (for per-pixel floor grid / soft contact shadows / Phong).
    world_pos: Vec3,
    /// World-space normal.
    world_nrm: Vec3,
}

fn render_view_from_geometry(
    geom: &SceneGeometry,
    contacts: &[ContactRecord],
    view: DebugView,
    width: u32,
    height: u32,
    opts: &FourViewOptions,
) -> RenderedImage {
    if width == 0 || height == 0 {
        return RenderedImage {
            width,
            height,
            rgb: Vec::new(),
        };
    }

    let w = width as usize;
    let h = height as usize;
    let npx = w * h;
    let mut rgb = vec![0u8; npx * 3];
    // Store `inv_d = 1.0 / d` (0.0 = background, larger = closer) for perspective-correct depth
    let mut inv_depth = vec![0.0f32; npx];

    // 1. Studio backdrop radial/vertical cyclorama gradient
    fill_studio_background(&mut rgb, w, h, opts.theme);

    let cam = compute_tight_camera(geom, view, width, height);
    let aspect = (w as f32) / (h.max(1) as f32);
    let tan_half_fovy = (cam.fovy_rad * 0.5).tan();
    let fy = (h as f32 * 0.5) / tan_half_fovy;
    let fx = fy;
    let cx = w as f32 * 0.5;
    let cy = h as f32 * 0.5;
    let inv_near = 1.0 / cam.near;
    let inv_far = 1.0 / cam.far;

    // Projection matrix for 3D line/contact overlays
    let view_mat = Mat4::look_at_rh(cam.eye, cam.target, cam.up);
    let proj_mat = Mat4::perspective_rh(cam.fovy_rad, aspect, cam.near, cam.far);
    let vp = proj_mat * view_mat;

    // 2. Transform & studio-shade all unique vertices once for this view
    let mut sverts: Vec<StudioVert> = Vec::with_capacity(geom.vertices.len());
    for v in &geom.vertices {
        let wp = Vec3::from_array(v.pos);
        let rel = wp - cam.eye;
        let cp = Vec3::new(rel.dot(cam.right), rel.dot(cam.up), -rel.dot(cam.forward));
        let wn = Vec3::from_array(v.normal);
        let col = if (v.flags & VERTEX_FLAG_COLLISION_OVERLAY) != 0 {
            [38.0, 200.0, 230.0]
        } else {
            shade_studio_3point(
                wp,
                wn,
                [v.color[0], v.color[1], v.color[2]],
                v.metallic,
                v.roughness,
                cam.eye,
            )
        };
        sverts.push(StudioVert {
            cam_pos: cp,
            col,
            world_pos: wp,
            world_nrm: wn,
        });
    }

    let mut clipped: [StudioVert; 4] = [StudioVert {
        cam_pos: Vec3::ZERO,
        col: [0.0; 3],
        world_pos: Vec3::ZERO,
        world_nrm: Vec3::Z,
    }; 4];

    let w_lim = (w - 1) as f32;
    let h_lim = (h - 1) as f32;

    // 3. Rasterize all non-plane scene triangles FIRST (early-Z rejects occluded floor pixels!)
    for tri in geom.indices.chunks_exact(3) {
        let i0 = tri[0] as usize;
        let i1 = tri[1] as usize;
        let i2 = tri[2] as usize;
        let v0_meta = &geom.vertices[i0];
        if (v0_meta.flags & VERTEX_FLAG_PLANE) != 0 && opts.show_grid {
            continue;
        }
        let is_overlay = (v0_meta.flags & VERTEX_FLAG_COLLISION_OVERLAY) != 0;

        let sv0 = sverts[i0];
        let sv1 = sverts[i1];
        let sv2 = sverts[i2];

        if sv0.cam_pos.z > -cam.near && sv1.cam_pos.z > -cam.near && sv2.cam_pos.z > -cam.near {
            continue;
        }
        if sv0.cam_pos.z < -cam.far && sv1.cam_pos.z < -cam.far && sv2.cam_pos.z < -cam.far {
            continue;
        }

        let n_clip = if sv0.cam_pos.z <= -cam.near
            && sv1.cam_pos.z <= -cam.near
            && sv2.cam_pos.z <= -cam.near
        {
            clipped[0] = sv0;
            clipped[1] = sv1;
            clipped[2] = sv2;
            3
        } else {
            clip_studio_near(sv0, sv1, sv2, cam.near, &mut clipped)
        };
        if n_clip < 3 {
            continue;
        }

        let base_rgb = [v0_meta.color[0], v0_meta.color[1], v0_meta.color[2]];
        let metallic = v0_meta.metallic;
        let roughness = v0_meta.roughness;

        for t in 0..(n_clip - 2) {
            let v0 = clipped[0];
            let v1 = clipped[t + 1];
            let v2 = clipped[t + 2];

            let inv_d0 = 1.0 / (-v0.cam_pos.z);
            let inv_d1 = 1.0 / (-v1.cam_pos.z);
            let inv_d2 = 1.0 / (-v2.cam_pos.z);

            let sx0 = cx + fx * (v0.cam_pos.x * inv_d0);
            let sy0 = cy - fy * (v0.cam_pos.y * inv_d0);
            let sx1 = cx + fx * (v1.cam_pos.x * inv_d1);
            let sy1 = cy - fy * (v1.cam_pos.y * inv_d1);
            let sx2 = cx + fx * (v2.cam_pos.x * inv_d2);
            let sy2 = cy - fy * (v2.cam_pos.y * inv_d2);
            if !sx0.is_finite()
                || !sy0.is_finite()
                || !sx1.is_finite()
                || !sy1.is_finite()
                || !sx2.is_finite()
                || !sy2.is_finite()
            {
                continue;
            }

            let area = (sx2 - sx0) * (sy1 - sy0) - (sy2 - sy0) * (sx1 - sx0);
            if !area.is_finite() || area.abs() < 1e-4 {
                continue;
            }

            let min_x = sx0.min(sx1).min(sx2).floor().max(0.0) as i32;
            let max_x = sx0.max(sx1).max(sx2).ceil().min(w_lim) as i32;
            let min_y = sy0.min(sy1).min(sy2).floor().max(0.0) as i32;
            let max_y = sy0.max(sy1).max(sy2).ceil().min(h_lim) as i32;
            if min_x > max_x || min_y > max_y {
                continue;
            }

            let sign = if area > 0.0 { 1.0 } else { -1.0 };
            let inv_abs_area = 1.0 / area.abs();

            let a0 = (sy2 - sy1) * sign;
            let b0 = (sx1 - sx2) * sign;
            let a1 = (sy0 - sy2) * sign;
            let b1 = (sx2 - sx0) * sign;
            let a2 = (sy1 - sy0) * sign;
            let b2 = (sx0 - sx1) * sign;

            let start_x = min_x as f32 + 0.5;
            let start_y = min_y as f32 + 0.5;

            let mut row_e0 = ((start_x - sx1) * (sy2 - sy1) - (start_y - sy1) * (sx2 - sx1)) * sign;
            let mut row_e1 = ((start_x - sx2) * (sy0 - sy2) - (start_y - sy2) * (sx0 - sx2)) * sign;
            let mut row_e2 = ((start_x - sx0) * (sy1 - sy0) - (start_y - sy0) * (sx1 - sx0)) * sign;

            let dinv_dx = (a0 * inv_d0 + a1 * inv_d1 + a2 * inv_d2) * inv_abs_area;
            let dinv_dy = (b0 * inv_d0 + b1 * inv_d1 + b2 * inv_d2) * inv_abs_area;
            let mut row_inv_d =
                (row_e0 * inv_d0 + row_e1 * inv_d1 + row_e2 * inv_d2) * inv_abs_area;

            // Use per-pixel Phong shading only on large curved triangles; flat faces & dense meshes
            // use super-fast incremental Gouraud shading with studio 3-point vertex lighting.
            let bbox_w = (max_x as i64 - min_x as i64 + 1).max(0) as usize;
            let bbox_h = (max_y as i64 - min_y as i64 + 1).max(0) as usize;
            let bbox_px = bbox_w.saturating_mul(bbox_h);
            let is_curved =
                v0.world_nrm.dot(v1.world_nrm) < 0.995 || v1.world_nrm.dot(v2.world_nrm) < 0.995;
            let use_phong = !is_overlay && is_curved && bbox_px > 256;

            if use_phong {
                for y in min_y..=max_y {
                    let mut e0 = row_e0;
                    let mut e1 = row_e1;
                    let mut e2 = row_e2;
                    let mut inv_d = row_inv_d;
                    let row_off = (y as usize) * w;

                    for x in min_x..=max_x {
                        if e0 >= 0.0
                            && e1 >= 0.0
                            && e2 >= 0.0
                            && inv_d >= inv_far
                            && inv_d <= inv_near
                        {
                            let pidx = row_off + (x as usize);
                            if inv_d > inv_depth[pidx] {
                                inv_depth[pidx] = inv_d;
                                let w0 = e0 * inv_abs_area;
                                let w1 = e1 * inv_abs_area;
                                let w2 = e2 * inv_abs_area;
                                let n = v0.world_nrm * w0 + v1.world_nrm * w1 + v2.world_nrm * w2;
                                let wp = v0.world_pos * w0 + v1.world_pos * w1 + v2.world_pos * w2;
                                let col = shade_studio_3point(
                                    wp, n, base_rgb, metallic, roughness, cam.eye,
                                );
                                let cidx = pidx * 3;
                                rgb[cidx] = col[0] as u8;
                                rgb[cidx + 1] = col[1] as u8;
                                rgb[cidx + 2] = col[2] as u8;
                            }
                        }
                        e0 += a0;
                        e1 += a1;
                        e2 += a2;
                        inv_d += dinv_dx;
                    }
                    row_e0 += b0;
                    row_e1 += b1;
                    row_e2 += b2;
                    row_inv_d += dinv_dy;
                }
            } else {
                let dr_dx = (a0 * v0.col[0] + a1 * v1.col[0] + a2 * v2.col[0]) * inv_abs_area;
                let dr_dy = (b0 * v0.col[0] + b1 * v1.col[0] + b2 * v2.col[0]) * inv_abs_area;
                let mut row_r =
                    (row_e0 * v0.col[0] + row_e1 * v1.col[0] + row_e2 * v2.col[0]) * inv_abs_area;

                let dg_dx = (a0 * v0.col[1] + a1 * v1.col[1] + a2 * v2.col[1]) * inv_abs_area;
                let dg_dy = (b0 * v0.col[1] + b1 * v1.col[1] + b2 * v2.col[1]) * inv_abs_area;
                let mut row_g =
                    (row_e0 * v0.col[1] + row_e1 * v1.col[1] + row_e2 * v2.col[1]) * inv_abs_area;

                let db_dx = (a0 * v0.col[2] + a1 * v1.col[2] + a2 * v2.col[2]) * inv_abs_area;
                let db_dy = (b0 * v0.col[2] + b1 * v1.col[2] + b2 * v2.col[2]) * inv_abs_area;
                let mut row_b =
                    (row_e0 * v0.col[2] + row_e1 * v1.col[2] + row_e2 * v2.col[2]) * inv_abs_area;

                for y in min_y..=max_y {
                    let mut e0 = row_e0;
                    let mut e1 = row_e1;
                    let mut e2 = row_e2;
                    let mut inv_d = row_inv_d;
                    let mut cr = row_r;
                    let mut cg = row_g;
                    let mut cb = row_b;
                    let row_off = (y as usize) * w;

                    for x in min_x..=max_x {
                        if e0 >= 0.0
                            && e1 >= 0.0
                            && e2 >= 0.0
                            && inv_d >= inv_far
                            && inv_d <= inv_near
                        {
                            let pidx = row_off + (x as usize);
                            if is_overlay {
                                if inv_d >= inv_depth[pidx] * 0.995 {
                                    let cidx = pidx * 3;
                                    rgb[cidx] = ((rgb[cidx] as f32) * 0.72 + cr * 0.28) as u8;
                                    rgb[cidx + 1] =
                                        ((rgb[cidx + 1] as f32) * 0.72 + cg * 0.28) as u8;
                                    rgb[cidx + 2] =
                                        ((rgb[cidx + 2] as f32) * 0.72 + cb * 0.28) as u8;
                                }
                            } else if inv_d > inv_depth[pidx] {
                                inv_depth[pidx] = inv_d;
                                let cidx = pidx * 3;
                                rgb[cidx] = cr.clamp(0.0, 255.0) as u8;
                                rgb[cidx + 1] = cg.clamp(0.0, 255.0) as u8;
                                rgb[cidx + 2] = cb.clamp(0.0, 255.0) as u8;
                            }
                        }
                        e0 += a0;
                        e1 += a1;
                        e2 += a2;
                        inv_d += dinv_dx;
                        cr += dr_dx;
                        cg += dg_dx;
                        cb += db_dx;
                    }
                    row_e0 += b0;
                    row_e1 += b1;
                    row_e2 += b2;
                    row_inv_d += dinv_dy;
                    row_r += dr_dy;
                    row_g += dg_dy;
                    row_b += db_dy;
                }
            }
        }
    }

    // 4. Crisp metric floor grid + projected soft ground contact AO shadows (blazing fast even in debug!)
    if opts.show_grid {
        render_studio_floor_fast(
            &mut rgb,
            &mut inv_depth,
            w,
            h,
            &cam,
            vp,
            fx,
            fy,
            cx,
            cy,
            geom.floor_z,
            &geom.shadow_blobs,
            opts.theme,
        );
    }

    // 5. Crisp contact highlights (slender amber/red dot + normal force ray)
    if opts.show_contacts {
        for c in contacts {
            let p = Vec3::new(c.pos[0] as f32, c.pos[1] as f32, c.pos[2] as f32);
            let n = Vec3::new(c.normal[0] as f32, c.normal[1] as f32, c.normal[2] as f32);
            let col = if c.dist_m < -0.002 {
                [239u8, 68, 68]
            } else {
                [245u8, 158, 11]
            };
            if let Some((sx, sy, depth)) = project_point(vp, p, cam.eye, cam.forward, w, h) {
                draw_disc(
                    &mut rgb,
                    &mut inv_depth,
                    w,
                    h,
                    sx,
                    sy,
                    1.0 / (depth - 0.005).max(0.005),
                    3,
                    col,
                );
            }
            let ray_len = (0.04 + (c.normal_force_n as f32 * 0.004).min(0.18)).max(0.04);
            draw_line_3d(
                &mut rgb,
                &mut inv_depth,
                w,
                h,
                vp,
                cam.eye,
                cam.forward,
                p,
                p + n * ray_len,
                col,
                0.99,
                true,
            );
        }
    }

    // 6. Crisp HUD view badge + metric scale bar
    if opts.show_hud {
        draw_hud_overlay(&mut rgb, w, h, view, cam.meters_per_pixel, opts.theme);
    }

    RenderedImage { width, height, rgb }
}

fn fill_studio_background(rgb: &mut [u8], w: usize, h: usize, theme: StudioTheme) {
    let inv_h = 1.0 / (h.max(1) as f32);
    for y in 0..h {
        let t = (y as f32) * inv_h;
        let col = match theme {
            StudioTheme::Dark => [
                (26.0 - 14.0 * t) as u8,
                (34.0 - 17.0 * t) as u8,
                (49.0 - 23.0 * t) as u8,
            ],
            StudioTheme::Light => [
                (255.0 - 24.0 * t) as u8,
                (255.0 - 20.0 * t) as u8,
                (255.0 - 13.0 * t) as u8,
            ],
        };
        let row = &mut rgb[y * w * 3..(y + 1) * w * 3];
        for px in row.chunks_exact_mut(3) {
            px[0] = col[0];
            px[1] = col[1];
            px[2] = col[2];
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn render_studio_floor_fast(
    rgb: &mut [u8],
    inv_depth: &mut [f32],
    w: usize,
    h: usize,
    cam: &FramedCamera,
    vp: Mat4,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    floor_z: f32,
    shadow_blobs: &[ShadowCasterBlob],
    theme: StudioTheme,
) {
    let tc_x = cam.target.x;
    let tc_y = cam.target.y;
    let half = ((cam.eye - cam.target).length() * 0.95).clamp(0.6, 4.0);
    let major_step = if half <= 0.9 { 0.25 } else { 0.5 };
    let minor_step = major_step * 0.2;

    let (minor_c, major_c, axis_x_c, axis_y_c, shadow_strength) = match theme {
        StudioTheme::Dark => (
            [30u8, 40, 56],
            [48u8, 64, 88],
            [175u8, 68, 68],
            [62u8, 162, 92],
            0.50f32,
        ),
        StudioTheme::Light => (
            [218u8, 226, 236],
            [184u8, 198, 214],
            [210u8, 72, 72],
            [52u8, 156, 86],
            0.26f32,
        ),
    };

    // 1. Crisp circularly-bounded minor & major metric grid lines on z = floor_z
    let origin_x = (tc_x / major_step).round() * major_step;
    let origin_y = (tc_y / major_step).round() * major_step;
    let n_minor = (half / minor_step).ceil().min(20.0) as i32;
    let r_clip = half;

    for i in -n_minor..=n_minor {
        let off = (i as f32) * minor_step;
        let span = (r_clip * r_clip - off * off).max(0.0).sqrt();
        if span < 0.02 {
            continue;
        }
        let is_major = i % 5 == 0;
        let y_line = origin_y + off;
        let x_line = origin_x + off;
        let col_x = if y_line.abs() < minor_step * 0.25 {
            axis_x_c
        } else if is_major {
            major_c
        } else {
            minor_c
        };
        let col_y = if x_line.abs() < minor_step * 0.25 {
            axis_y_c
        } else if is_major {
            major_c
        } else {
            minor_c
        };
        // P1-2: Strict occlusion test (`depth_bias = 1.0005`, no depth write) so floor grid
        // lines never bleed through coplanar or elevated solid geometry!
        draw_line_3d(
            rgb,
            inv_depth,
            w,
            h,
            vp,
            cam.eye,
            cam.forward,
            Vec3::new(origin_x - span, y_line, floor_z),
            Vec3::new(origin_x + span, y_line, floor_z),
            col_x,
            1.0005,
            false,
        );
        draw_line_3d(
            rgb,
            inv_depth,
            w,
            h,
            vp,
            cam.eye,
            cam.forward,
            Vec3::new(x_line, origin_y - span, floor_z),
            Vec3::new(x_line, origin_y + span, floor_z),
            col_y,
            1.0005,
            false,
        );
    }

    // 2. Projected soft ground contact AO shadows strictly within each blob's screen-space bbox
    let eye_dz = floor_z - cam.eye.z;
    if eye_dz.abs() < 1e-4 {
        return;
    }
    let inv_fx = 1.0 / fx;
    let inv_fy = 1.0 / fy;
    let w_lim = (w - 1) as f32;
    let h_lim = (h - 1) as f32;

    for blob in shadow_blobs {
        // P1-2: Skip objects extending below/through floor_z to prevent self-shadow z-fighting
        if blob.min_z < floor_z - 1e-3 {
            continue;
        }
        let z_gap = (blob.min_z - floor_z).max(0.0);
        if z_gap > 0.45 {
            continue;
        }
        let spread = 1.0 + z_gap * 2.2;
        let rx = blob.radius_xy[0] * spread + 0.03;
        let ry = blob.radius_xy[1] * spread + 0.03;
        let bx = rx * 1.5;
        let by = ry * 1.5;
        let corners = [
            Vec3::new(blob.center_xy[0] - bx, blob.center_xy[1] - by, floor_z),
            Vec3::new(blob.center_xy[0] + bx, blob.center_xy[1] - by, floor_z),
            Vec3::new(blob.center_xy[0] + bx, blob.center_xy[1] + by, floor_z),
            Vec3::new(blob.center_xy[0] - bx, blob.center_xy[1] + by, floor_z),
        ];
        let mut min_x = w_lim;
        let mut max_x = 0.0f32;
        let mut min_y = h_lim;
        let mut max_y = 0.0f32;
        let mut any_vis = false;
        for &c in &corners {
            if let Some((sx, sy, _)) = project_point(vp, c, cam.eye, cam.forward, w, h) {
                min_x = min_x.min(sx);
                max_x = max_x.max(sx);
                min_y = min_y.min(sy);
                max_y = max_y.max(sy);
                any_vis = true;
            }
        }
        if !any_vis {
            continue;
        }
        let ix0 = min_x.floor().max(0.0) as usize;
        let ix1 = max_x.ceil().min(w_lim) as usize;
        let iy0 = min_y.floor().max(0.0) as usize;
        let iy1 = max_y.ceil().min(h_lim) as usize;
        if ix0 > ix1 || iy0 > iy1 {
            continue;
        }
        let inv_rx = 1.0 / rx;
        let inv_ry = 1.0 / ry;
        let strength = (1.0 - z_gap / 0.45) * shadow_strength;

        for y in iy0..=iy1 {
            let ny = (cy - (y as f32 + 0.5)) * inv_fy;
            let row_off = y * w;
            for x in ix0..=ix1 {
                let pidx = row_off + x;
                let nx = ((x as f32 + 0.5) - cx) * inv_fx;
                let ray = cam.right * nx + cam.up * ny + cam.forward;
                if ray.z.abs() < 1e-5 {
                    continue;
                }
                let t = eye_dz / ray.z;
                if t <= cam.near || t >= cam.far {
                    continue;
                }
                let inv_d = 1.0 / t;
                // Only darken floor pixels strictly not occluded by closer or coplanar solid geometry
                if inv_d <= inv_depth[pidx] * 1.001 {
                    continue;
                }
                let hx = cam.eye.x + ray.x * t;
                let hy = cam.eye.y + ray.y * t;
                let dx = (hx - blob.center_xy[0]) * inv_rx;
                let dy = (hy - blob.center_xy[1]) * inv_ry;
                let d2 = dx * dx + dy * dy;
                if d2 < 2.25 {
                    let falloff = 1.0 - d2 * (1.0 / 2.25);
                    let ao = (1.0 - falloff * falloff * strength).clamp(0.32, 1.0);
                    let cidx = pidx * 3;
                    rgb[cidx] = ((rgb[cidx] as f32) * ao) as u8;
                    rgb[cidx + 1] = ((rgb[cidx + 1] as f32) * ao) as u8;
                    rgb[cidx + 2] = ((rgb[cidx + 2] as f32) * ao) as u8;
                }
            }
        }
    }
}

#[inline]
fn clip_studio_near(
    v0: StudioVert,
    v1: StudioVert,
    v2: StudioVert,
    near: f32,
    out: &mut [StudioVert; 4],
) -> usize {
    let inp = [v0, v1, v2];
    let mut count = 0usize;
    let z_lim = -near;

    let mut prev = inp[2];
    let mut prev_in = prev.cam_pos.z <= z_lim;
    for &curr in &inp {
        let curr_in = curr.cam_pos.z <= z_lim;
        if curr_in != prev_in {
            let denom = curr.cam_pos.z - prev.cam_pos.z;
            if denom.abs() > 1e-12 {
                let t = ((z_lim - prev.cam_pos.z) / denom).clamp(0.0, 1.0);
                if count < 4 {
                    out[count] = StudioVert {
                        cam_pos: prev.cam_pos + (curr.cam_pos - prev.cam_pos) * t,
                        col: [
                            prev.col[0] + (curr.col[0] - prev.col[0]) * t,
                            prev.col[1] + (curr.col[1] - prev.col[1]) * t,
                            prev.col[2] + (curr.col[2] - prev.col[2]) * t,
                        ],
                        world_pos: prev.world_pos + (curr.world_pos - prev.world_pos) * t,
                        world_nrm: (prev.world_nrm + (curr.world_nrm - prev.world_nrm) * t)
                            .normalize_or_zero(),
                    };
                    count += 1;
                }
            }
        }
        if curr_in && count < 4 {
            out[count] = curr;
            count += 1;
        }
        prev = curr;
        prev_in = curr_in;
    }
    count
}

fn project_point(
    vp: Mat4,
    p: Vec3,
    eye: Vec3,
    forward: Vec3,
    w: usize,
    h: usize,
) -> Option<(f32, f32, f32)> {
    let depth = (p - eye).dot(forward);
    if depth <= 0.005 {
        return None;
    }
    let clip = vp * Vec4::new(p.x, p.y, p.z, 1.0);
    if clip.w.abs() < 1e-6 || clip.w <= 0.0 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    let sx = (ndc.x * 0.5 + 0.5) * (w as f32);
    let sy = (0.5 - ndc.y * 0.5) * (h as f32);
    Some((sx, sy, depth))
}

#[allow(clippy::too_many_arguments)]
fn draw_line_3d(
    rgb: &mut [u8],
    inv_depth: &mut [f32],
    w: usize,
    h: usize,
    vp: Mat4,
    eye: Vec3,
    forward: Vec3,
    a: Vec3,
    b: Vec3,
    col: [u8; 3],
    depth_bias: f32,
    write_depth: bool,
) {
    let (Some(p0), Some(p1)) = (
        project_point(vp, a, eye, forward, w, h),
        project_point(vp, b, eye, forward, w, h),
    ) else {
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
        let depth = p0.2 + (p1.2 - p0.2) * t;
        if x >= 0 && x < w as i32 && y >= 0 && y < h as i32 && depth > 0.005 {
            let pidx = (y as usize) * w + (x as usize);
            let inv_d = 1.0 / depth;
            if inv_d > inv_depth[pidx] * depth_bias {
                if write_depth {
                    inv_depth[pidx] = inv_d;
                }
                let cidx = pidx * 3;
                rgb[cidx..cidx + 3].copy_from_slice(&col);
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_disc(
    rgb: &mut [u8],
    inv_depth: &mut [f32],
    w: usize,
    h: usize,
    cx: f32,
    cy: f32,
    inv_d: f32,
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
                    if inv_d >= inv_depth[pidx] {
                        inv_depth[pidx] = inv_d;
                        rgb[pidx * 3..pidx * 3 + 3].copy_from_slice(&col);
                    }
                }
            }
        }
    }
}

fn draw_hud_overlay(
    rgb: &mut [u8],
    w: usize,
    h: usize,
    view: DebugView,
    meters_per_pixel: f32,
    theme: StudioTheme,
) {
    let (pill_bg, text_col, bar_col) = match theme {
        StudioTheme::Dark => ([15u8, 23, 36], [226u8, 232, 240], [148u8, 163, 184]),
        StudioTheme::Light => ([255u8, 255, 255], [15u8, 23, 42], [71u8, 85, 105]),
    };

    // Top-left view label pill
    let label = view.label();
    let pill_w = label.len() * 6 + 12;
    let pill_h = 15usize;
    for py in 8..(8 + pill_h).min(h) {
        for px in 8..(8 + pill_w).min(w) {
            let idx = (py * w + px) * 3;
            for c in 0..3 {
                rgb[idx + c] = ((rgb[idx + c] as f32) * 0.35 + (pill_bg[c] as f32) * 0.65) as u8;
            }
        }
    }
    draw_text_5x7(rgb, w, h, 14, 12, label, text_col);

    // Bottom-right metric scale bar (nice engineering step: 0.05m, 0.1m, 0.2m, 0.5m, 1.0m)
    if w >= 120 && h >= 40 && meters_per_pixel > 1e-6 {
        let target_px = (w as f32 * 0.16).clamp(32.0, 120.0);
        let raw_m = target_px * meters_per_pixel;
        let (bar_m, bar_label) = if raw_m < 0.075 {
            (0.05f32, "50MM")
        } else if raw_m < 0.15 {
            (0.10, "10CM")
        } else if raw_m < 0.35 {
            (0.20, "20CM")
        } else if raw_m < 0.75 {
            (0.50, "0.5M")
        } else {
            (1.00, "1.0M")
        };
        let bar_px = (bar_m / meters_per_pixel)
            .round()
            .clamp(16.0, (w / 3) as f32) as usize;
        let x1 = w.saturating_sub(14);
        let x0 = x1.saturating_sub(bar_px);
        let y_bar = h.saturating_sub(12);
        for x in x0..=x1.min(w - 1) {
            let idx = (y_bar * w + x) * 3;
            rgb[idx..idx + 3].copy_from_slice(&bar_col);
        }
        // End ticks
        for dy in 0..4usize {
            let yt = y_bar.saturating_sub(dy);
            for &xt in &[x0, x1.min(w - 1)] {
                let idx = (yt * w + xt) * 3;
                rgb[idx..idx + 3].copy_from_slice(&bar_col);
            }
        }
        let text_w = bar_label.len() * 6;
        let tx = x1.saturating_sub(text_w);
        let ty = y_bar.saturating_sub(11);
        draw_text_5x7(rgb, w, h, tx, ty, bar_label, text_col);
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
        'O' | '0' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'D' => [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x11, 0x11, 0x11, 0x11],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        _ => [0; 7],
    }
}
