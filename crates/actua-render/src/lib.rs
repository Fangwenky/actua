// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-render`: Phase 1 lightweight (<100KB) pure-Rust CPU software rasterizer
//! producing 4-view debug PNGs (`iso`, `top`, `front`, `side`) with zero GPU/OSMesa
//! or heavy image crate dependencies.

pub mod png;
pub mod raster;

pub use png::{encode_base64, encode_rgb8_png};
pub use raster::{
    render_four_view_sheet, render_four_views, render_view, DebugView, NamedRender, RenderedImage,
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
}
