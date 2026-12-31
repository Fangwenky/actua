// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! High-throughput pure-Rust CPU software RGB-D + SegID rasterizer fallback.
//!
//! Matches the `wgpu` headless pipeline and `verify_depth_reprojection.py` mathematically:
//! - Exact camera-space near-plane Sutherland-Hodgman clipping (`z_cam <= -near`)
//! - Exact planar optical-axis Z depth (`d = -z_cam` for `opengl_mujoco`, `d = +z_cam` for `opencv`)
//! - Perspective-correct `1 / d` barycentric interpolation at `(u + 0.5, v + 0.5)` pixel centers
//! - Top-to-bottom row layout (no Y-axis flip)
//! - Incremental edge-function inner loop for high FPS at `224x224` dual-camera resolutions

use crate::geometry::SceneGeometry;
use crate::rgbd::{depth_m_to_u16_mm, CameraConvention, RenderBackendKind, RgbdCamera, RgbdFrame};
use glam::{DQuat, DVec3, Vec3};

#[derive(Clone, Copy)]
struct CamVert {
    /// Camera-space coordinates in canonical `opengl_mujoco` frame (+X right, +Y up, -Z forward).
    pos: Vec3,
}

/// Render a full RGB8 + linear planar `depth_f32` + `depth_u16_mm` + optional `seg_id` frame on CPU.
pub fn render_cpu_rgbd(geom: &SceneGeometry, camera: &RgbdCamera) -> RgbdFrame {
    let w = camera.width as usize;
    let h = camera.height as usize;
    let intr = camera.intrinsics();
    let npx = w * h;

    if w == 0 || h == 0 {
        return RgbdFrame {
            camera_name: camera.name.clone(),
            width: camera.width,
            height: camera.height,
            backend: RenderBackendKind::CpuFallback,
            convention: camera.convention,
            intrinsics: intr,
            depth_scale_m: 0.001,
            rgb8: Vec::new(),
            depth_f32: Vec::new(),
            depth_u16_mm: Vec::new(),
            seg_id: camera.render_seg.then(Vec::new),
        };
    }

    let mut rgb8 = vec![0u8; npx * 3];
    // Store `inv_d = 1.0 / d` in the depth buffer (`0.0` = infinity / background, larger `inv_d` = closer!).
    let mut inv_depth_buf = vec![0.0f32; npx];
    let mut seg_buf = if camera.render_seg {
        vec![0u32; npx]
    } else {
        Vec::new()
    };

    // Precision dark-slate studio sky gradient background
    for y in 0..h {
        let t = (y as f32) / (h.max(1) as f32);
        let r = (14.0 + 10.0 * t) as u8;
        let g = (20.0 + 14.0 * t) as u8;
        let b = (30.0 + 20.0 * t) as u8;
        let row_start = y * w * 3;
        for x in 0..w {
            let idx = row_start + x * 3;
            rgb8[idx] = r;
            rgb8[idx + 1] = g;
            rgb8[idx + 2] = b;
        }
    }

    let cam_pos = DVec3::from_array(camera.pos);
    let cam_q = match actua_kernel::validate_and_normalize_quat(camera.quat) {
        Ok(q) => DQuat::from_xyzw(q[1], q[2], q[3], q[0]),
        Err(_) => DQuat::IDENTITY,
    };
    let cam_q_inv = cam_q.inverse();

    // Transform world-space positions into canonical `opengl_mujoco` camera space (+X right, +Y up, -Z forward).
    // For `OpenCv` convention (+X right, +Y down, +Z forward), flip Y and Z so projection math is unified!
    let flip_cv = matches!(camera.convention, CameraConvention::OpenCv);

    let fx = intr.fx as f32;
    let fy = intr.fy as f32;
    let cx = intr.cx as f32;
    let cy = intr.cy as f32;
    let near = camera.near.max(1e-4) as f32;
    let far = camera.far.max(camera.near + 0.05) as f32;
    let inv_far = 1.0 / far;
    let inv_near = 1.0 / near;

    let light_dir = Vec3::new(0.45, -0.55, 0.85).normalize();
    let fill_dir = Vec3::new(-0.5, 0.6, 0.4).normalize();

    // Pre-transform all vertices once per camera
    let mut cam_positions: Vec<Vec3> = Vec::with_capacity(geom.vertices.len());
    for v in &geom.vertices {
        let pw = DVec3::new(v.pos[0] as f64, v.pos[1] as f64, v.pos[2] as f64);
        let mut pc = cam_q_inv * (pw - cam_pos);
        if flip_cv {
            pc.y = -pc.y;
            pc.z = -pc.z;
        }
        cam_positions.push(Vec3::new(pc.x as f32, pc.y as f32, pc.z as f32));
    }

    let mut clipped: [CamVert; 4] = [CamVert { pos: Vec3::ZERO }; 4];
    let want_seg = camera.render_seg;

    for tri in geom.indices.chunks_exact(3) {
        let i0 = tri[0] as usize;
        let i1 = tri[1] as usize;
        let i2 = tri[2] as usize;
        let v0 = &geom.vertices[i0];
        let c0 = cam_positions[i0];
        let c1 = cam_positions[i1];
        let c2 = cam_positions[i2];

        // Quick frustum rejection on Z (everything behind near or beyond far)
        if c0.z > -near && c1.z > -near && c2.z > -near {
            continue;
        }
        if c0.z < -far && c1.z < -far && c2.z < -far {
            continue;
        }

        // Compute flat shading color in world space (matches wgpu WGSL shader!)
        let n = Vec3::from_array(v0.normal);
        let key = n.dot(light_dir).max(0.0) * 0.62 + n.dot(light_dir).abs() * 0.10;
        let fill = n.dot(fill_dir).max(0.0) * 0.18;
        let hemi = (n.z * 0.5 + 0.5) * 0.14 + 0.16;
        let shade = (key + fill + hemi).min(1.0);
        let r = (v0.color[0] * shade * 255.0).clamp(0.0, 255.0) as u8;
        let g = (v0.color[1] * shade * 255.0).clamp(0.0, 255.0) as u8;
        let b = (v0.color[2] * shade * 255.0).clamp(0.0, 255.0) as u8;
        let seg_id = v0.seg_id;

        // Clip against near plane `z_cam <= -near` (produces 0, 3, or 4 vertices)
        let n_clip = clip_triangle_near(c0, c1, c2, near, &mut clipped);
        if n_clip < 3 {
            continue;
        }

        let tri_count = n_clip - 2;
        for t in 0..tri_count {
            let p0 = clipped[0].pos;
            let p1 = clipped[t + 1].pos;
            let p2 = clipped[t + 2].pos;

            let inv_d0 = 1.0 / (-p0.z);
            let inv_d1 = 1.0 / (-p1.z);
            let inv_d2 = 1.0 / (-p2.z);

            let sx0 = cx + fx * (p0.x * inv_d0);
            let sy0 = cy - fy * (p0.y * inv_d0);
            let sx1 = cx + fx * (p1.x * inv_d1);
            let sy1 = cy - fy * (p1.y * inv_d1);
            let sx2 = cx + fx * (p2.x * inv_d2);
            let sy2 = cy - fy * (p2.y * inv_d2);

            let area = (sx2 - sx0) * (sy1 - sy0) - (sy2 - sy0) * (sx1 - sx0);
            if area.abs() < 1e-6 {
                continue;
            }

            let min_x = sx0.min(sx1).min(sx2).floor().max(0.0) as i32;
            let max_x = sx0.max(sx1).max(sx2).ceil().min((w - 1) as f32) as i32;
            let min_y = sy0.min(sy1).min(sy2).floor().max(0.0) as i32;
            let max_y = sy0.max(sy1).max(sy2).ceil().min((h - 1) as f32) as i32;
            if min_x > max_x || min_y > max_y {
                continue;
            }

            // Orient edge functions so inside >= 0 regardless of winding (double-sided for robustness on open/plane meshes)
            let sign = if area > 0.0 { 1.0 } else { -1.0 };
            let inv_abs_area = 1.0 / area.abs();

            // Edge equations e_i(x, y) = A_i * x + B_i * y + C_i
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

            // Perspective-correct `1 / d` is affine in screen space!
            let dinv_dx = (a0 * inv_d0 + a1 * inv_d1 + a2 * inv_d2) * inv_abs_area;
            let dinv_dy = (b0 * inv_d0 + b1 * inv_d1 + b2 * inv_d2) * inv_abs_area;
            let mut row_inv_d =
                (row_e0 * inv_d0 + row_e1 * inv_d1 + row_e2 * inv_d2) * inv_abs_area;

            for y in min_y..=max_y {
                let mut e0 = row_e0;
                let mut e1 = row_e1;
                let mut e2 = row_e2;
                let mut inv_d = row_inv_d;
                let row_off = (y as usize) * w;

                for x in min_x..=max_x {
                    if e0 >= 0.0 && e1 >= 0.0 && e2 >= 0.0 && inv_d >= inv_far && inv_d <= inv_near
                    {
                        let pidx = row_off + (x as usize);
                        if inv_d > inv_depth_buf[pidx] {
                            inv_depth_buf[pidx] = inv_d;
                            let cidx = pidx * 3;
                            rgb8[cidx] = r;
                            rgb8[cidx + 1] = g;
                            rgb8[cidx + 2] = b;
                            if want_seg {
                                seg_buf[pidx] = seg_id;
                            }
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
        }
    }

    // Convert `inv_depth_buf` -> planar linear `depth_f32` (meters) & `depth_u16_mm` (mm)
    let mut depth_f32 = vec![0.0f32; npx];
    let mut depth_u16_mm = vec![0u16; npx];
    for i in 0..npx {
        let inv_d = inv_depth_buf[i];
        if inv_d > 0.0 {
            let d = 1.0 / inv_d;
            depth_f32[i] = d;
            depth_u16_mm[i] = depth_m_to_u16_mm(d);
        }
    }

    RgbdFrame {
        camera_name: camera.name.clone(),
        width: camera.width,
        height: camera.height,
        backend: RenderBackendKind::CpuFallback,
        convention: camera.convention,
        intrinsics: intr,
        depth_scale_m: 0.001,
        rgb8,
        depth_f32,
        depth_u16_mm,
        seg_id: if want_seg { Some(seg_buf) } else { None },
    }
}

/// Sutherland-Hodgman clip of triangle `(v0, v1, v2)` against the camera near plane `z <= -near`.
/// Writes 0, 3, or 4 vertices into `out` and returns the vertex count.
#[inline]
fn clip_triangle_near(v0: Vec3, v1: Vec3, v2: Vec3, near: f32, out: &mut [CamVert; 4]) -> usize {
    let inp = [v0, v1, v2];
    let mut count = 0usize;
    let z_lim = -near;

    let mut prev = inp[2];
    let mut prev_in = prev.z <= z_lim;
    for &curr in &inp {
        let curr_in = curr.z <= z_lim;
        if curr_in != prev_in {
            let denom = curr.z - prev.z;
            if denom.abs() > 1e-12 {
                let t = ((z_lim - prev.z) / denom).clamp(0.0, 1.0);
                if count < 4 {
                    out[count] = CamVert {
                        pos: prev + (curr - prev) * t,
                    };
                    count += 1;
                }
            }
        }
        if curr_in && count < 4 {
            out[count] = CamVert { pos: curr };
            count += 1;
        }
        prev = curr;
        prev_in = curr_in;
    }
    count
}
