// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-render`: Headless offscreen RGB-D + Segmentation renderer (`wgpu` GPU/Lavapipe
//! with automatic pure-Rust CPU metric-depth fallback) plus Phase 1 4-view debug PNGs.

pub mod cpu_rgbd;
pub mod geometry;
pub mod png;
pub mod raster;
pub mod rgbd;
pub mod wgpu_backend;

pub use geometry::{snapshot_from_scene, GpuVertex, SceneGeometry};
pub use png::{encode_base64, encode_rgb8_png};
pub use raster::{
    render_four_view_sheet, render_four_view_sheet_from_snapshot, render_four_views,
    render_four_views_from_snapshot, render_view, render_view_from_snapshot, DebugView,
    FourViewOptions, NamedRender, RenderedImage, StudioTheme, DEFAULT_FOUR_VIEW_QUAD_HEIGHT,
    DEFAULT_FOUR_VIEW_QUAD_WIDTH,
};
pub use rgbd::{
    depth_m_to_u16_mm, CameraConvention, CameraIntrinsics, RenderBackendKind, RgbdCamera,
    RgbdFrame, RgbdRenderer,
};

#[cfg(test)]
mod tests {
    use super::*;
    use actua_kernel::{
        ContactRecord, EntitySpec, GeometryPrimitive, MaterialSpec, Pose, SceneSpec,
    };
    use std::time::Instant;

    fn sample_ramp_scene() -> SceneSpec {
        let mut s = SceneSpec::default();
        s.entities.push(EntitySpec {
            name: "floor".into(),
            primitive: GeometryPrimitive::Plane { size: [5.0, 5.0] },
            is_static: true,
            material: MaterialSpec::default(),
            mass_override: None,
            inertia_override: None,
            collider: Default::default(),
            pose: Pose::identity(),
            initial_vel: [0.0; 3],
            initial_ang_vel: [0.0; 3],
            probes: vec![],
            mount_parent: None,
            actuator: None,
            camera: None,
            source_span: None,
            mesh_analysis: None,
            robot: None,
        });
        s.entities.push(EntitySpec {
            name: "ramp".into(),
            primitive: GeometryPrimitive::Ramp {
                length: 1.6,
                width: 0.4,
                angle_deg: 25.0,
            },
            is_static: true,
            material: MaterialSpec {
                name: "wood".into(),
                rgba: [0.68, 0.52, 0.35, 1.0],
                ..Default::default()
            },
            mass_override: None,
            inertia_override: None,
            collider: Default::default(),
            pose: Pose::identity(),
            initial_vel: [0.0; 3],
            initial_ang_vel: [0.0; 3],
            probes: vec![],
            mount_parent: None,
            actuator: None,
            camera: None,
            source_span: None,
            mesh_analysis: None,
            robot: None,
        });
        s.entities.push(EntitySpec {
            name: "slider".into(),
            primitive: GeometryPrimitive::Box {
                size: [0.14, 0.12, 0.08],
            },
            is_static: false,
            material: MaterialSpec {
                name: "aluminum".into(),
                rgba: [0.22, 0.78, 0.92, 1.0],
                ..Default::default()
            },
            mass_override: Some(0.5),
            inertia_override: None,
            collider: Default::default(),
            pose: Pose::from_pos([0.0, 0.0, 0.45]),
            initial_vel: [0.0; 3],
            initial_ang_vel: [0.0; 3],
            probes: vec![],
            mount_parent: None,
            actuator: None,
            camera: None,
            source_span: None,
            mesh_analysis: None,
            robot: None,
        });
        s
    }

    #[test]
    fn renders_valid_non_blank_distinct_four_views_fast() {
        let scene = sample_ramp_scene();
        let contacts = vec![ContactRecord {
            geom_a: "slider_geom".into(),
            geom_b: "ramp_geom".into(),
            body_a: "slider".into(),
            body_b: "ramp".into(),
            dist_m: -0.0005,
            pos: [0.0, 0.0, 0.41],
            normal: [0.42, 0.0, 0.91],
            normal_force_n: 8.5,
            tangent_force_n: 1.2,
        }];

        let t0 = Instant::now();
        let views = render_four_views(&scene, &[], &contacts, 240, 180);
        let sheet = render_four_view_sheet(&scene, &[], &contacts, 240, 180);
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        println!("actua_render_4views_plus_sheet_ms = {elapsed_ms:.2}");
        assert!(elapsed_ms < 500.0, "CPU render too slow: {elapsed_ms}ms");

        for v in &views {
            let png = v.image.to_png();
            assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
            assert_eq!(&png[12..16], b"IHDR");
            assert!(png.windows(4).any(|w| w == b"IDAT"));
            assert!(png.ends_with(&[0, 0, 0, 0, b'I', b'E', b'N', b'D', 0xAE, 0x42, 0x60, 0x82]));
            // Verify non-blank (must contain bright material/contact pixels)
            assert!(
                v.image.rgb.iter().any(|&c| c > 120),
                "view {:?} rendered blank",
                v.view
            );
        }

        // Verify all 4 camera angles are distinct
        assert_ne!(views[0].image.rgb, views[1].image.rgb);
        assert_ne!(views[0].image.rgb, views[2].image.rgb);
        assert_ne!(views[2].image.rgb, views[3].image.rgb);

        let sheet_png = sheet.to_png();
        assert_eq!(sheet.width, 480);
        assert_eq!(sheet.height, 360);
        assert_eq!(&sheet_png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
    }

    #[test]
    fn zero_dimensions_and_degenerate_quats_do_not_panic() {
        let mut scene = sample_ramp_scene();
        // Put a degenerate zero quaternion and NaN quaternion on scene entities/body states
        scene.entities[2].pose.quat = [0.0, 0.0, 0.0, 0.0];
        let degenerate_bodies = vec![
            actua_kernel::BodyState {
                name: "slider".into(),
                pos: [0.0, 0.0, 0.45],
                quat: [0.0, 0.0, 0.0, 0.0],
                lin_vel: [0.0; 3],
                ang_vel: [0.0; 3],
                mass_kg: 0.5,
                com: [0.0, 0.0, 0.45],
                up_world: [0.0, 0.0, 1.0],
            },
            actua_kernel::BodyState {
                name: "ramp".into(),
                pos: [0.0, 0.0, 0.0],
                quat: [f64::NAN, 0.0, 0.0, 0.0],
                lin_vel: [0.0; 3],
                ang_vel: [0.0; 3],
                mass_kg: 0.0,
                com: [0.0, 0.0, 0.0],
                up_world: [0.0, 0.0, 1.0],
            },
        ];

        // 0x0, 0xN, Nx0 renders must return empty images without panicking
        let img0 = render_view(&scene, &degenerate_bodies, &[], DebugView::Iso, 0, 0);
        assert_eq!(img0.width, 0);
        assert_eq!(img0.height, 0);
        assert!(img0.rgb.is_empty());

        let img0w = render_view(&scene, &degenerate_bodies, &[], DebugView::Top, 0, 64);
        assert_eq!(img0w.width, 0);
        assert!(img0w.rgb.is_empty());

        let sheet0 = render_four_view_sheet(&scene, &degenerate_bodies, &[], 64, 0);
        assert_eq!(sheet0.height, 0);
        assert!(sheet0.rgb.is_empty());

        // Normal render with degenerate quats must succeed cleanly with finite pixels
        let ok = render_view(&scene, &degenerate_bodies, &[], DebugView::Iso, 120, 90);
        assert_eq!(ok.width, 120);
        assert_eq!(ok.height, 90);
        assert_eq!(ok.rgb.len(), 120 * 90 * 3);
    }

    fn point_to_geom_surface_dist_m(
        p_world: glam::DVec3,
        geom: &actua_kernel::RenderGeom,
        meshes: &[actua_kernel::RenderMesh],
    ) -> f64 {
        let gpos = glam::DVec3::from_array(geom.pos);
        let gq = match actua_kernel::validate_and_normalize_quat(geom.quat) {
            Ok(q) => glam::DQuat::from_xyzw(q[1], q[2], q[3], q[0]),
            Err(_) => glam::DQuat::IDENTITY,
        };
        let p = gq.inverse() * (p_world - gpos);
        match geom.primitive {
            actua_kernel::RenderGeomPrimitive::Plane { half_size } => {
                let dx = (p.x.abs() - half_size[0].clamp(2.0, 20.0) as f64).max(0.0);
                let dy = (p.y.abs() - half_size[1].clamp(2.0, 20.0) as f64).max(0.0);
                (dx * dx + dy * dy + p.z * p.z).sqrt()
            }
            actua_kernel::RenderGeomPrimitive::Box { half_extents } => {
                let qx = p.x.abs() - half_extents[0] as f64;
                let qy = p.y.abs() - half_extents[1] as f64;
                let qz = p.z.abs() - half_extents[2] as f64;
                let out = (qx.max(0.0).powi(2) + qy.max(0.0).powi(2) + qz.max(0.0).powi(2)).sqrt();
                let inside = qx.max(qy).max(qz).min(0.0);
                (out + inside).abs()
            }
            actua_kernel::RenderGeomPrimitive::Sphere { radius } => {
                (p.length() - radius as f64).abs()
            }
            actua_kernel::RenderGeomPrimitive::Cylinder {
                radius,
                half_height,
            } => {
                let dr = (p.x * p.x + p.y * p.y).sqrt() - radius as f64;
                let dz = p.z.abs() - half_height as f64;
                let out = (dr.max(0.0).powi(2) + dz.max(0.0).powi(2)).sqrt();
                let inside = dr.max(dz).min(0.0);
                (out + inside).abs()
            }
            actua_kernel::RenderGeomPrimitive::Capsule {
                radius,
                half_length,
            } => {
                let hh = half_length as f64;
                let zc = p.z.clamp(-hh, hh);
                let d = (p.x * p.x + p.y * p.y + (p.z - zc).powi(2)).sqrt() - radius as f64;
                d.abs()
            }
            actua_kernel::RenderGeomPrimitive::Ellipsoid { radii } => {
                let r = glam::DVec3::new(radii[0] as f64, radii[1] as f64, radii[2] as f64);
                let k0 = (p / r).length();
                if k0 < 1e-12 {
                    return r.min_element();
                }
                let k1 = (p / (r * r)).length();
                (k0 * (k0 - 1.0) / k1.max(1e-12)).abs()
            }
            actua_kernel::RenderGeomPrimitive::Mesh { mesh_id } => {
                let Some(mesh) = meshes.get(mesh_id) else {
                    return f64::INFINITY;
                };
                let mut best = f64::INFINITY;
                for &[ia, ib, ic] in &mesh.indices {
                    let a = glam::DVec3::new(
                        mesh.vertices[ia as usize][0] as f64,
                        mesh.vertices[ia as usize][1] as f64,
                        mesh.vertices[ia as usize][2] as f64,
                    );
                    let b = glam::DVec3::new(
                        mesh.vertices[ib as usize][0] as f64,
                        mesh.vertices[ib as usize][1] as f64,
                        mesh.vertices[ib as usize][2] as f64,
                    );
                    let c = glam::DVec3::new(
                        mesh.vertices[ic as usize][0] as f64,
                        mesh.vertices[ic as usize][1] as f64,
                        mesh.vertices[ic as usize][2] as f64,
                    );
                    let d = point_to_triangle_dist(p, a, b, c);
                    if d < best {
                        best = d;
                    }
                }
                best
            }
        }
    }

    fn point_to_triangle_dist(
        p: glam::DVec3,
        a: glam::DVec3,
        b: glam::DVec3,
        c: glam::DVec3,
    ) -> f64 {
        let ab = b - a;
        let ac = c - a;
        let ap = p - a;
        let d1 = ab.dot(ap);
        let d2 = ac.dot(ap);
        if d1 <= 0.0 && d2 <= 0.0 {
            return ap.length();
        }
        let bp = p - b;
        let d3 = ab.dot(bp);
        let d4 = ac.dot(bp);
        if d3 >= 0.0 && d4 <= d3 {
            return bp.length();
        }
        let vc = d1 * d4 - d3 * d2;
        if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
            let v = d1 / (d1 - d3);
            return (p - (a + ab * v)).length();
        }
        let cp = p - c;
        let d5 = ab.dot(cp);
        let d6 = ac.dot(cp);
        if d6 >= 0.0 && d5 <= d6 {
            return cp.length();
        }
        let vb = d5 * d2 - d1 * d6;
        if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
            let w = d2 / (d2 - d6);
            return (p - (a + ac * w)).length();
        }
        let va = d3 * d6 - d5 * d4;
        if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
            let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            return (p - (b + (c - b) * w)).length();
        }
        let denom = 1.0 / (va + vb + vc);
        let v = vb * denom;
        let w = vc * denom;
        (p - (a + ab * v + ac * w)).length()
    }

    fn measure_reprojection_error_mm(
        frame: &RgbdFrame,
        cam: &RgbdCamera,
        snapshot: &actua_kernel::RenderSnapshot,
        use_u16_mm: bool,
    ) -> (usize, f64, f64) {
        let mut count = 0usize;
        let mut sum_mm = 0.0f64;
        let mut max_mm = 0.0f64;
        let w = frame.width as usize;

        // Precompute world-space AABBs for visual mesh geoms so reprojection stays <0.2s on 55k-tri robots
        let visual_geoms: Vec<&actua_kernel::RenderGeom> =
            snapshot.geoms.iter().filter(|g| g.is_visual).collect();
        let mesh_aabbs: Vec<Option<(glam::DVec3, glam::DVec3)>> = visual_geoms
            .iter()
            .map(|g| {
                if let actua_kernel::RenderGeomPrimitive::Mesh { mesh_id } = g.primitive {
                    let mesh = snapshot.meshes.get(mesh_id)?;
                    let gpos = glam::DVec3::from_array(g.pos);
                    let gq = match actua_kernel::validate_and_normalize_quat(g.quat) {
                        Ok(q) => glam::DQuat::from_xyzw(q[1], q[2], q[3], q[0]),
                        Err(_) => glam::DQuat::IDENTITY,
                    };
                    let mut mn = glam::DVec3::splat(f64::INFINITY);
                    let mut mx = glam::DVec3::splat(f64::NEG_INFINITY);
                    for v in &mesh.vertices {
                        let pw =
                            gpos + gq * glam::DVec3::new(v[0] as f64, v[1] as f64, v[2] as f64);
                        mn = mn.min(pw);
                        mx = mx.max(pw);
                    }
                    Some((mn, mx))
                } else {
                    None
                }
            })
            .collect();

        let seg_slice = frame.seg_id.as_deref();
        for v in (0..frame.height).step_by(2) {
            for u in (0..frame.width).step_by(2) {
                let idx = (v as usize) * w + (u as usize);
                let depth_m = if use_u16_mm {
                    let mm = frame.depth_u16_mm[idx];
                    if mm == 0 || mm == 65535 {
                        continue;
                    }
                    (mm as f64) * frame.depth_scale_m
                } else {
                    let d = frame.depth_f32[idx];
                    if d <= 0.0 || !d.is_finite() {
                        continue;
                    }
                    d as f64
                };
                let Some(pw) = cam.unproject_pixel(u, v, depth_m) else {
                    continue;
                };
                let p_vec = glam::DVec3::from_array(pw);
                let mut min_dist_m = f64::INFINITY;
                let px_seg = seg_slice.map(|s| s[idx]).unwrap_or(0);

                // Check geoms matching the pixel's exact seg_id first (usually hits in 1 geom!)
                if px_seg > 0 {
                    for (gi, g) in visual_geoms.iter().enumerate() {
                        let g_seg = if g.body_id > 0 {
                            g.body_id
                        } else {
                            g.geom_id + 1
                        };
                        if g_seg != px_seg {
                            continue;
                        }
                        if let Some((mn, mx)) = mesh_aabbs[gi] {
                            let dx = (mn.x - p_vec.x).max(0.0).max(p_vec.x - mx.x);
                            let dy = (mn.y - p_vec.y).max(0.0).max(p_vec.y - mx.y);
                            let dz = (mn.z - p_vec.z).max(0.0).max(p_vec.z - mx.z);
                            if (dx * dx + dy * dy + dz * dz).sqrt() >= min_dist_m {
                                continue;
                            }
                        }
                        let d = point_to_geom_surface_dist_m(p_vec, g, &snapshot.meshes);
                        if d < min_dist_m {
                            min_dist_m = d;
                        }
                    }
                }
                // Fallback to all remaining visual geoms only if seg_id check didn't reach sub-0.5mm
                if min_dist_m > 0.0005 {
                    for (gi, g) in visual_geoms.iter().enumerate() {
                        if let Some((mn, mx)) = mesh_aabbs[gi] {
                            let dx = (mn.x - p_vec.x).max(0.0).max(p_vec.x - mx.x);
                            let dy = (mn.y - p_vec.y).max(0.0).max(p_vec.y - mx.y);
                            let dz = (mn.z - p_vec.z).max(0.0).max(p_vec.z - mx.z);
                            if (dx * dx + dy * dy + dz * dz).sqrt() >= min_dist_m {
                                continue;
                            }
                        }
                        let d = point_to_geom_surface_dist_m(p_vec, g, &snapshot.meshes);
                        if d < min_dist_m {
                            min_dist_m = d;
                        }
                    }
                }
                let err_mm = min_dist_m * 1000.0;
                count += 1;
                sum_mm += err_mm;
                if err_mm > max_mm {
                    max_mm = err_mm;
                }
            }
        }
        let mean_mm = if count > 0 {
            sum_mm / (count as f64)
        } else {
            f64::INFINITY
        };
        (count, mean_mm, max_mm)
    }

    #[test]
    fn depth_reprojection_accuracy_under_2mm_on_scenario_c_dual_cameras() {
        use actua_kernel::SimKernel;
        let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .to_path_buf();
        let sc_path = repo_root.join("examples").join("scenario_c_grasp.actua");
        let src = std::fs::read_to_string(&sc_path).expect("read scenario_c_grasp.actua");
        let base_dir = sc_path.parent().unwrap().to_path_buf();
        let opts = actua_dsl::CompileOptions {
            base_dir: Some(base_dir.clone()),
            cache_dir: Some(std::env::temp_dir().join("actua-render-test-cache")),
            sandbox_roots: vec![std::fs::canonicalize(&base_dir).unwrap()],
            load_meshes: true,
            ..Default::default()
        };
        let scene = actua_dsl::compile_dsl(&src, &opts).expect("compile Scenario C");
        let kernel = actua_mj::MuJoCoKernel::from_scene(&scene).expect("MuJoCo compile Scenario C");
        let snapshot = kernel.render_snapshot();

        assert!(
            snapshot.cameras.len() >= 2,
            "expected cam_wrist + cam_front in Scenario C, got {}",
            snapshot.cameras.len()
        );
        assert!(
            snapshot.geoms.len() >= 10,
            "expected table + floor + 6-DOF arm links + fingers + mug geoms, got {}",
            snapshot.geoms.len()
        );

        let mut renderer = RgbdRenderer::new();
        println!(
            "[actua-render-probe] os={} arch={} backend={} api={} device_type={} adapter='{}'",
            std::env::consts::OS,
            std::env::consts::ARCH,
            renderer.backend().as_str(),
            renderer.graphics_api(),
            renderer.device_type(),
            renderer.adapter_name()
        );

        for ext in &snapshot.cameras {
            let cam = RgbdCamera::from_extrinsics(ext);
            assert_eq!(cam.width, 224);
            assert_eq!(cam.height, 224);
            let frame = renderer.render_rgbd(&snapshot, &cam);
            assert_eq!(frame.convention, CameraConvention::OpenGlMuJoCo);
            assert_eq!(frame.intrinsics.pixel_center_offset, 0.5);
            assert_eq!(frame.depth_scale_m, 0.001);
            assert!(frame.seg_id.is_some());

            let (n32, mean32, max32) =
                measure_reprojection_error_mm(&frame, &cam, &snapshot, false);
            let (n16, mean16, max16) = measure_reprojection_error_mm(&frame, &cam, &snapshot, true);
            println!(
                "reprojection [{}]: Depth32Float n={n32} mean={mean32:.4}mm max={max32:.4}mm | Depth16 n={n16} mean={mean16:.4}mm max={max16:.4}mm",
                cam.name
            );
            assert!(
                n32 > 1000,
                "camera '{}' saw too few valid pixels ({n32})",
                cam.name
            );
            assert!(
                max32 < 2.0,
                "camera '{}' Depth32Float max reprojection error {max32:.4}mm >= 2.0mm!",
                cam.name
            );
            assert!(
                max16 < 2.0,
                "camera '{}' Depth16(1mm) max reprojection error {max16:.4}mm >= 2.0mm!",
                cam.name
            );
            // Verify valid PNG encoding of both RGB and Depth
            let rgb_png = frame.to_rgb_png();
            assert_eq!(&rgb_png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
            let depth_png = frame.to_depth_png(0.03, 2.0);
            assert_eq!(&depth_png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);

            // Verify explicit OpenCV (+Z forward, +Y down) camera convention parity
            // Rotating OpenGL/MuJoCo camera axes by 180 deg about local X yields the
            // identical camera frustum in OpenCV convention.
            let q_gl = glam::DQuat::from_xyzw(cam.quat[1], cam.quat[2], cam.quat[3], cam.quat[0]);
            let q_cv = (q_gl * glam::DQuat::from_rotation_x(std::f64::consts::PI)).normalize();
            let mut cam_cv = cam.clone();
            cam_cv.convention = CameraConvention::OpenCv;
            cam_cv.quat = [q_cv.w, q_cv.x, q_cv.y, q_cv.z];
            let frame_cv = renderer.render_rgbd(&snapshot, &cam_cv);
            assert_eq!(frame_cv.convention, CameraConvention::OpenCv);
            let (ncv, meancv, maxcv) =
                measure_reprojection_error_mm(&frame_cv, &cam_cv, &snapshot, false);
            assert!(ncv > 1000);
            assert!(
                maxcv < 2.0,
                "camera '{}' OpenCV Depth32Float max reprojection error {maxcv:.4}mm >= 2.0mm (mean={meancv:.4}mm)!",
                cam.name
            );
        }
    }

    #[test]
    fn wrist_camera_extrinsics_sync_with_arm_ee_across_joint_poses() {
        use actua_kernel::{Perturbation, SimKernel};
        let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .to_path_buf();
        let sc_path = repo_root.join("examples").join("scenario_c_grasp.actua");
        let src = std::fs::read_to_string(&sc_path).expect("read scenario_c_grasp.actua");
        let base_dir = sc_path.parent().unwrap().to_path_buf();
        let opts = actua_dsl::CompileOptions {
            base_dir: Some(base_dir.clone()),
            cache_dir: Some(std::env::temp_dir().join("actua-render-test-cache")),
            sandbox_roots: vec![std::fs::canonicalize(&base_dir).unwrap()],
            load_meshes: true,
            ..Default::default()
        };
        let scene = actua_dsl::compile_dsl(&src, &opts).unwrap();
        let mut kernel = actua_mj::MuJoCoKernel::from_scene(&scene).unwrap();
        let cam_spec = scene
            .find_entity("cam_wrist")
            .unwrap()
            .camera
            .as_ref()
            .unwrap();
        let mount_offset = glam::DVec3::from_array(cam_spec.mount_offset);
        let mount_quat = glam::DQuat::from_xyzw(
            cam_spec.mount_quat[1],
            cam_spec.mount_quat[2],
            cam_spec.mount_quat[3],
            cam_spec.mount_quat[0],
        )
        .normalize();

        let joint_names = [
            "arm.joint1",
            "arm.joint2",
            "arm.joint3",
            "arm.joint4",
            "arm.joint5",
            "arm.joint6",
            "arm.joint7",
        ];
        let poses: [[f64; 7]; 5] = [
            [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, -0.785],
            [0.35, -0.25, 0.15, -1.80, 0.20, 1.65, -0.50],
            [-0.45, 0.20, -0.20, -1.40, -0.35, 1.45, -0.95],
            [0.20, -0.35, 0.30, -2.05, 0.45, 1.80, -0.30],
            [-0.25, 0.10, -0.10, -1.65, -0.15, 1.55, -0.60],
        ];

        let mut renderer = RgbdRenderer::new();
        let mut prev_depth: Option<Vec<f32>> = None;
        let mut max_pos_err_m = 0.0f64;
        let mut max_ang_err_rad = 0.0f64;

        for pose in poses {
            for (jname, qval) in joint_names.iter().zip(pose.iter()) {
                let jh = kernel
                    .resolve_joint(jname)
                    .unwrap_or_else(|| panic!("missing joint {jname}"));
                kernel
                    .apply_perturbation(&Perturbation::SetJointQpos {
                        joint: jh,
                        value: *qval,
                    })
                    .unwrap();
            }
            kernel.forward().unwrap();

            let ee = kernel.site_state("arm.ee").expect("arm.ee site");
            let cam = kernel
                .camera_extrinsic("cam_wrist")
                .expect("cam_wrist camera");

            let ee_pos = glam::DVec3::from_array(ee.pos);
            let ee_q =
                glam::DQuat::from_xyzw(ee.quat[1], ee.quat[2], ee.quat[3], ee.quat[0]).normalize();
            let expected_pos = ee_pos + ee_q * mount_offset;
            let expected_q = (ee_q * mount_quat).normalize();

            let actual_pos = glam::DVec3::from_array(cam.pos);
            let actual_q =
                glam::DQuat::from_xyzw(cam.quat[1], cam.quat[2], cam.quat[3], cam.quat[0])
                    .normalize();

            let pos_err = actual_pos.distance(expected_pos);
            let dot = actual_q.dot(expected_q).abs().clamp(0.0, 1.0);
            let ang_err = 2.0 * dot.acos();
            max_pos_err_m = max_pos_err_m.max(pos_err);
            max_ang_err_rad = max_ang_err_rad.max(ang_err);

            assert!(
                pos_err < 1e-5,
                "wrist camera pos err {pos_err:.3e}m exceeded 1e-5m"
            );
            assert!(
                ang_err < 1e-5,
                "wrist camera angular err {ang_err:.3e}rad exceeded 1e-5rad"
            );

            // Render wrist RGB-D at this pose and verify frame updates dynamically
            let snap = kernel.render_snapshot();
            let rgbd_cam = RgbdCamera::from_extrinsics(&cam);
            let frame = renderer.render_rgbd(&snap, &rgbd_cam);
            if let Some(ref prev) = prev_depth {
                assert_ne!(
                    &frame.depth_f32, prev,
                    "moving arm must update wrist RGB-D depth map"
                );
            }
            prev_depth = Some(frame.depth_f32);
        }
        println!(
            "wrist_camera_extrinsic_sync: max_pos_err_m={max_pos_err_m:.3e} max_ang_err_rad={max_ang_err_rad:.3e}"
        );
    }

    #[test]
    fn benchmark_dual_224x224_rgbd_throughput() {
        use actua_kernel::SimKernel;
        let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .to_path_buf();
        let sc_path = repo_root.join("examples").join("scenario_c_grasp.actua");
        let src = std::fs::read_to_string(&sc_path).unwrap();
        let base_dir = sc_path.parent().unwrap().to_path_buf();
        let opts = actua_dsl::CompileOptions {
            base_dir: Some(base_dir.clone()),
            cache_dir: Some(std::env::temp_dir().join("actua-render-test-cache")),
            sandbox_roots: vec![std::fs::canonicalize(&base_dir).unwrap()],
            load_meshes: true,
            ..Default::default()
        };
        let scene = actua_dsl::compile_dsl(&src, &opts).unwrap();
        let kernel = actua_mj::MuJoCoKernel::from_scene(&scene).unwrap();
        let snap = kernel.render_snapshot();
        let mut renderer = RgbdRenderer::new();

        // Warmup
        let _ = renderer.render_all_cameras(&snap);

        let iters = 30usize;
        let t0 = Instant::now();
        for _ in 0..iters {
            let frames = renderer.render_all_cameras(&snap);
            assert_eq!(frames.len(), 2);
        }
        let elapsed_s = t0.elapsed().as_secs_f64();
        let dual_ms = (elapsed_s * 1000.0) / (iters as f64);
        let fps = (iters as f64) / elapsed_s;
        println!(
            "dual_224x224_rgbd_bench: backend={} adapter='{}' ms_per_dual_frame={dual_ms:.3} dual_fps={fps:.1}",
            renderer.backend().as_str(),
            renderer.adapter_name()
        );
    }

    #[test]
    fn p1_2_to_depth_png_uses_standard_metric_polarity_matching_camera_pip() {
        // Construct a 4x1 synthetic depth frame: [near=0.1m, mid=1.05m, far=2.0m, background=0.0m]
        let frame = RgbdFrame {
            camera_name: "depth_test".to_string(),
            width: 4,
            height: 1,
            backend: RenderBackendKind::CpuFallback,
            convention: CameraConvention::OpenGlMuJoCo,
            intrinsics: CameraIntrinsics::from_fovy(4, 1, 60.0),
            depth_scale_m: 0.001,
            rgb8: vec![0; 4 * 3],
            depth_f32: vec![0.1, 1.05, 2.0, 0.0],
            depth_u16_mm: vec![100, 1050, 2000, 0],
            seg_id: None,
        };
        let png = frame.to_depth_png(0.1, 2.0);
        assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);

        // Locate IDAT chunk and extract stored-zlib RGB8 scanline (filter byte 0 + 4*3 RGB bytes)
        let idat_pos = png
            .windows(4)
            .position(|w| w == b"IDAT")
            .expect("IDAT chunk present");
        let idat_data_start = idat_pos + 4;
        // zlib stored block: 2-byte header (0x78, 0x01) + 1-byte bfinal + 2-byte len + 2-byte nlen
        let scanline_start = idat_data_start + 7;
        assert_eq!(png[scanline_start], 0, "expected PNG filter type 0");
        let pixels = &png[scanline_start + 1..scanline_start + 1 + 12];

        let near_luma = pixels[0];
        let mid_luma = pixels[3];
        let far_luma = pixels[6];
        let bg_luma = pixels[9];

        assert_eq!(near_luma, 0, "near depth (min_m) must map to 0 (dark)");
        assert!(
            mid_luma > near_luma && mid_luma < far_luma,
            "mid depth ({mid_luma}) must lie strictly between near ({near_luma}) and far ({far_luma})"
        );
        assert_eq!(far_luma, 255, "far depth (max_m) must map to 255 (bright)");
        assert_eq!(
            bg_luma, 255,
            "invalid/background depth (0.0) must map to 255"
        );
        // Verify grayscale RGB equality for every pixel
        for px in pixels.chunks_exact(3) {
            assert_eq!(px[0], px[1]);
            assert_eq!(px[1], px[2]);
        }
    }

    #[test]
    fn p2_2_extreme_fovy_and_zero_normal_geometry_render_safely() {
        use actua_kernel::{RenderGeom, RenderGeomPrimitive, RenderMesh, RenderSnapshot};

        // Degenerate/zero-normal mesh + normal box
        let snap = RenderSnapshot {
            meshes: vec![RenderMesh {
                vertices: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
                normals: Vec::new(),
                indices: vec![[0, 1, 2]],
            }],
            geoms: vec![
                RenderGeom {
                    geom_id: 0,
                    name: "degen_mesh".to_string(),
                    body_id: 1,
                    body_name: "body1".to_string(),
                    primitive: RenderGeomPrimitive::Mesh { mesh_id: 0 },
                    pos: [0.0, 0.0, 0.0],
                    quat: [1.0, 0.0, 0.0, 0.0],
                    rgba: [0.8, 0.2, 0.2, 1.0],
                    metallic: 0.15,
                    roughness: 0.55,
                    group: 0,
                    is_visual: true,
                    is_collision: true,
                },
                RenderGeom {
                    geom_id: 1,
                    name: "box_geom".to_string(),
                    body_id: 2,
                    body_name: "body2".to_string(),
                    primitive: RenderGeomPrimitive::Box {
                        half_extents: [0.2, 0.2, 0.2],
                    },
                    pos: [0.0, 0.0, 0.0],
                    quat: [1.0, 0.0, 0.0, 0.0],
                    rgba: [0.2, 0.7, 0.3, 1.0],
                    metallic: 0.15,
                    roughness: 0.55,
                    group: 0,
                    is_visual: true,
                    is_collision: true,
                },
            ],
            cameras: vec![],
        };

        let mut renderer = RgbdRenderer::new();
        for bad_fovy in [0.0, -45.0, 180.0, 360.0, f64::NAN] {
            let cam = RgbdCamera {
                name: "extreme_cam".to_string(),
                width: 32,
                height: 32,
                fovy_deg: bad_fovy,
                near: 0.05,
                far: 5.0,
                pos: [0.0, 0.0, 1.5],
                quat: [1.0, 0.0, 0.0, 0.0],
                convention: CameraConvention::OpenGlMuJoCo,
                render_seg: true,
            };
            let frame = renderer.render_rgbd(&snap, &cam);
            assert_eq!(frame.depth_f32.len(), 32 * 32);
            assert!(
                frame.depth_f32.iter().all(|d| d.is_finite()),
                "non-finite depth produced for fovy_deg={bad_fovy}"
            );
        }
    }

    #[test]
    fn v02_full_mesh_studio_render_and_auto_framing_coverage() {
        use actua_kernel::SimKernel;
        let repo_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap()
            .to_path_buf();

        for (label, rel) in [
            (
                "franka_panda",
                "examples/robots/franka_emika_panda/panda.xml",
            ),
            ("so_arm100", "examples/robots/trs_so_arm100/so_arm100.xml"),
            ("iso_flange", "examples/assets/iso_flange_bracket.stl"),
        ] {
            let model_path = repo_root.join(rel);
            let opts = actua_dsl::AutoStageOptions {
                cache_dir: Some(std::env::temp_dir().join("actua-render-v02-cov-cache")),
                ..Default::default()
            };
            let loaded = actua_dsl::load_any_model(&model_path, &opts).unwrap();
            let kernel = actua_mj::MuJoCoKernel::from_scene(&loaded.scene).unwrap();
            let mut snap = kernel.render_snapshot();
            assert!(!snap.meshes.is_empty(), "{label} must export meshes");
            // Exclude infinite ground plane so we measure exact foreground subject viewport fill
            snap.geoms.retain(|g| {
                !matches!(g.primitive, actua_kernel::RenderGeomPrimitive::Plane { .. })
            });

            // Render single ISO view without grid/HUD to measure exact foreground bounding coverage
            let no_grid = FourViewOptions {
                show_grid: false,
                show_hud: false,
                show_contacts: false,
                ..FourViewOptions::default()
            };
            let iso = render_view_from_snapshot(&snap, &[], DebugView::Iso, 320, 240, &no_grid);
            let mut min_x = 320usize;
            let mut max_x = 0usize;
            let mut min_y = 240usize;
            let mut max_y = 0usize;
            for y in 0..240usize {
                // Sample background color at left edge of scanline
                let bg_idx = y * 320 * 3;
                let bg = [iso.rgb[bg_idx], iso.rgb[bg_idx + 1], iso.rgb[bg_idx + 2]];
                for x in 0..320usize {
                    let idx = (y * 320 + x) * 3;
                    let diff = (iso.rgb[idx] as i32 - bg[0] as i32).abs()
                        + (iso.rgb[idx + 1] as i32 - bg[1] as i32).abs()
                        + (iso.rgb[idx + 2] as i32 - bg[2] as i32).abs();
                    if diff > 18 {
                        min_x = min_x.min(x);
                        max_x = max_x.max(x);
                        min_y = min_y.min(y);
                        max_y = max_y.max(y);
                    }
                }
            }
            assert!(max_x > min_x && max_y > min_y, "{label} rendered blank");
            let span_x_pct = ((max_x - min_x) as f64 / 320.0) * 100.0;
            let span_y_pct = ((max_y - min_y) as f64 / 240.0) * 100.0;
            let dom_pct = span_x_pct.max(span_y_pct);
            println!(
                "v02_auto_frame [{label}]: bbox_x={span_x_pct:.1}% bbox_y={span_y_pct:.1}% dominant={dom_pct:.1}%"
            );
            assert!(
                (50.0..=95.0).contains(&dom_pct),
                "{label} auto-framing dominant viewport coverage {dom_pct:.1}% outside [50%, 95%]"
            );
        }
    }

    #[test]
    fn p1_2_no_plane_sets_floor_z_to_fg_min_and_grid_never_bleeds_through_solid_plate() {
        use actua_kernel::SimKernel;
        // Steel baseplate spanning z in [-0.05, 0.0] with NO infinite plane geom (like scenario_b_bracket)
        let dsl = r#"
world { gravity: -9.81 m/s^2, dt: 2ms, seed: 42 }
test_plate = box(1.2m, 1.2m, 0.05m) | static | mat("steel") | at(0, 0, -0.025m)
"#;
        let scene = actua_dsl::compile_dsl(dsl, &actua_dsl::CompileOptions::default()).unwrap();
        let kernel = actua_mj::MuJoCoKernel::from_scene(&scene).unwrap();
        let snap = kernel.render_snapshot();
        let geom = SceneGeometry::from_snapshot(&snap);

        // 1. `!found_floor` must align floor_z to fg_min.z (-0.05), NOT coplanar 0.0!
        assert!(
            (geom.floor_z - (-0.05)).abs() < 1e-4,
            "expected floor_z == -0.05 when no plane geom exists, got {}",
            geom.floor_z
        );
        assert_eq!(geom.geom_aabbs.len(), 1);

        // 2. Top-down render of the uniform steel plate must have uniform center pixels with
        //    ZERO grid line bleed-through (axis red/green or dark grid lines).
        let top = render_view_from_snapshot(
            &snap,
            &[],
            DebugView::Top,
            320,
            240,
            &FourViewOptions {
                show_hud: false,
                ..FourViewOptions::default()
            },
        );
        let center_idx = (120 * 320 + 160) * 3;
        let c0 = [
            top.rgb[center_idx] as i32,
            top.rgb[center_idx + 1] as i32,
            top.rgb[center_idx + 2] as i32,
        ];
        // Sample a 40x40 patch around the plate center (where world X=0 / Y=0 red/green axes sit!)
        let mut max_dev = 0i32;
        for y in 100..140 {
            for x in 140..180 {
                let idx = (y * 320 + x) * 3;
                let dev = (top.rgb[idx] as i32 - c0[0]).abs()
                    + (top.rgb[idx + 1] as i32 - c0[1]).abs()
                    + (top.rgb[idx + 2] as i32 - c0[2]).abs();
                max_dev = max_dev.max(dev);
            }
        }
        assert!(
            max_dev < 16,
            "grid or shadow bled through solid plate top face (max center patch color dev={max_dev})"
        );
    }
}
