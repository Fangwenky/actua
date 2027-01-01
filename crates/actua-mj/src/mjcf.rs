// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Deterministic `SceneSpec` -> MJCF XML compiler for MuJoCo 4.2.x.

use crate::robot::{has_attached_robot_spec, is_robot_mounted_camera};
use actua_kernel::{
    EntitySpec, GeometryPrimitive, Integrator, JointKind, JointSpec, Pose, SceneSpec,
};
use glam::{DQuat, DVec3};
use std::collections::{HashMap, HashSet};
use std::fmt::Write;

/// Compute the 6 local vertices and 8 triangular faces of a wedge ramp sloping down along `+X`.
///
/// Bottom lies on `z = 0`, high end at `x = -Lx/2, z = H`, low end at `x = +Lx/2, z = 0`.
pub fn ramp_wedge_vertices(length: f64, width: f64, angle_deg: f64) -> [[f64; 3]; 6] {
    let rad = angle_deg.to_radians();
    let lx = length * rad.cos();
    let h = length * rad.sin();
    let hx = lx * 0.5;
    let hy = width * 0.5;
    [
        [-hx, -hy, 0.0],
        [hx, -hy, 0.0],
        [hx, hy, 0.0],
        [-hx, hy, 0.0],
        [-hx, -hy, h],
        [-hx, hy, h],
    ]
}

/// Convert physical restitution `e in [0, 1]` into MuJoCo soft-contact `solref = (timeconst, dampratio)`.
pub fn restitution_to_solref(restitution: f64, dt_s: f64) -> [f64; 2] {
    let e = restitution.clamp(0.0, 0.99);
    let timeconst = (dt_s * 4.0).max(0.004);
    let dampratio = if e <= 1e-4 {
        1.0
    } else {
        let ln_e = e.ln();
        let pi = std::f64::consts::PI;
        (-ln_e / (pi * pi + ln_e * ln_e).sqrt()).clamp(0.05, 1.0)
    };
    [timeconst, dampratio]
}

/// Compile a `SceneSpec` into deterministic MJCF XML suitable for `mj_parseXMLString`.
pub fn scene_to_mjcf(scene: &SceneSpec) -> String {
    let mut xml = String::with_capacity(4096);
    let integrator = match scene.world.integrator {
        Integrator::Euler => "Euler",
        Integrator::Rk4 => "RK4",
        Integrator::Implicit => "implicit",
        Integrator::ImplicitFast => "implicitfast",
        Integrator::Discrete => "Euler",
    };

    let _ = writeln!(xml, "<mujoco model=\"actua_scene\">");
    let _ = writeln!(
        xml,
        "  <compiler angle=\"radian\" coordinate=\"local\" autolimits=\"true\"/>"
    );
    let _ = writeln!(
        xml,
        "  <option timestep=\"{:.9}\" gravity=\"{:.9} {:.9} {:.9}\" integrator=\"{}\" iterations=\"{}\">",
        scene.world.dt_s,
        scene.world.gravity[0],
        scene.world.gravity[1],
        scene.world.gravity[2],
        integrator,
        scene.world.solver_iters.max(1),
    );
    let _ = writeln!(xml, "    <flag energy=\"enable\"/>");
    let _ = writeln!(xml, "  </option>");

    // Collect inline mesh assets (ramps & imported meshes / convex decomposition hulls)
    let mut assets_xml = String::new();
    for entity in &scene.entities {
        match &entity.primitive {
            GeometryPrimitive::Ramp {
                length,
                width,
                angle_deg,
            } => {
                let verts = ramp_wedge_vertices(*length, *width, *angle_deg);
                let vstr = format_vertices(&verts);
                let _ = writeln!(
                    assets_xml,
                    "    <mesh name=\"{}_ramp_mesh\" vertex=\"{}\"/>",
                    xml_escape(&entity.name),
                    vstr
                );
            }
            GeometryPrimitive::Mesh { mesh, .. } => {
                if let Some(ref analysis) = entity.mesh_analysis {
                    for (hi, hull) in analysis.hulls.iter().enumerate() {
                        if hull.vertices.len() >= 4 {
                            let vstr = format_vertices(&hull.vertices);
                            let _ = writeln!(
                                assets_xml,
                                "    <mesh name=\"{}_hull_{hi}\" vertex=\"{}\"/>",
                                xml_escape(&entity.name),
                                vstr
                            );
                        }
                    }
                    if let Some(ref tri) = mesh {
                        if tri.vertices.len() >= 4 && !tri.triangles.is_empty() {
                            let vstr = format_vertices(&tri.vertices);
                            let fstr = format_faces(&tri.triangles);
                            let _ = writeln!(
                                assets_xml,
                                "    <mesh name=\"{}_visual_mesh\" vertex=\"{}\" face=\"{}\"/>",
                                xml_escape(&entity.name),
                                vstr,
                                fstr
                            );
                        }
                    }
                } else if let Some(ref tri) = mesh {
                    if tri.vertices.len() >= 4 {
                        let vstr = format_vertices(&tri.vertices);
                        if !tri.triangles.is_empty() {
                            let fstr = format_faces(&tri.triangles);
                            let _ = writeln!(
                                assets_xml,
                                "    <mesh name=\"{}_raw_mesh\" vertex=\"{}\" face=\"{}\"/>",
                                xml_escape(&entity.name),
                                vstr,
                                fstr
                            );
                        } else {
                            let _ = writeln!(
                                assets_xml,
                                "    <mesh name=\"{}_raw_mesh\" vertex=\"{}\"/>",
                                xml_escape(&entity.name),
                                vstr
                            );
                        }
                    }
                }
            }
            GeometryPrimitive::Assembly { parts } => {
                for part in parts {
                    let prefix = format!("{}_{}", entity.name, part.name);
                    match &part.primitive {
                        GeometryPrimitive::Ramp {
                            length,
                            width,
                            angle_deg,
                        } => {
                            let verts = ramp_wedge_vertices(*length, *width, *angle_deg);
                            let vstr = format_vertices(&verts);
                            let _ = writeln!(
                                assets_xml,
                                "    <mesh name=\"{}_ramp_mesh\" vertex=\"{}\"/>",
                                xml_escape(&prefix),
                                vstr
                            );
                        }
                        GeometryPrimitive::Mesh { mesh, .. } => {
                            if let Some(ref analysis) = part.mesh_analysis {
                                for (hi, hull) in analysis.hulls.iter().enumerate() {
                                    if hull.vertices.len() >= 4 {
                                        let vstr = format_vertices(&hull.vertices);
                                        let _ = writeln!(
                                            assets_xml,
                                            "    <mesh name=\"{}_hull_{hi}\" vertex=\"{}\"/>",
                                            xml_escape(&prefix),
                                            vstr
                                        );
                                    }
                                }
                                if let Some(ref tri) = mesh {
                                    if tri.vertices.len() >= 4 && !tri.triangles.is_empty() {
                                        let vstr = format_vertices(&tri.vertices);
                                        let fstr = format_faces(&tri.triangles);
                                        let _ = writeln!(
                                            assets_xml,
                                            "    <mesh name=\"{}_visual_mesh\" vertex=\"{}\" face=\"{}\"/>",
                                            xml_escape(&prefix),
                                            vstr,
                                            fstr
                                        );
                                    }
                                }
                            } else if let Some(ref tri) = mesh {
                                if tri.vertices.len() >= 4 {
                                    let vstr = format_vertices(&tri.vertices);
                                    if !tri.triangles.is_empty() {
                                        let fstr = format_faces(&tri.triangles);
                                        let _ = writeln!(
                                            assets_xml,
                                            "    <mesh name=\"{}_raw_mesh\" vertex=\"{}\" face=\"{}\"/>",
                                            xml_escape(&prefix),
                                            vstr,
                                            fstr
                                        );
                                    } else {
                                        let _ = writeln!(
                                            assets_xml,
                                            "    <mesh name=\"{}_raw_mesh\" vertex=\"{}\"/>",
                                            xml_escape(&prefix),
                                            vstr
                                        );
                                    }
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
            _ => {}
        }
    }

    if !assets_xml.is_empty() {
        let _ = writeln!(xml, "  <asset>");
        xml.push_str(&assets_xml);
        let _ = writeln!(xml, "  </asset>");
    }

    // Build parent -> child joint lookup so explicit tree joints nest cleanly in MuJoCo's tree.
    // `JointKind::Weld` is emitted in `<equality><weld .../>` without reparenting so closed chains work!
    let mut child_joints: HashMap<&str, Vec<&JointSpec>> = HashMap::new();
    let mut attached_children: HashSet<&str> = HashSet::new();
    for j in &scene.joints {
        if j.kind == JointKind::Weld {
            continue;
        }
        child_joints.entry(j.parent.as_str()).or_default().push(j);
        attached_children.insert(j.child.as_str());
    }
    let entity_map: HashMap<&str, &EntitySpec> = scene
        .entities
        .iter()
        .map(|e| (e.name.as_str(), e))
        .collect();

    let _ = writeln!(xml, "  <worldbody>");
    let _ = writeln!(
        xml,
        "    <light name=\"sun\" pos=\"2 -2 4\" dir=\"-0.4 0.4 -1\" diffuse=\"0.8 0.8 0.8\"/>"
    );

    // 1. Planes and world-level cameras first (MuJoCo requires plane geoms directly on worldbody)
    for entity in &scene.entities {
        match &entity.primitive {
            GeometryPrimitive::Plane { size } => {
                let solref = restitution_to_solref(entity.material.restitution, scene.world.dt_s);
                let _ = writeln!(
                    xml,
                    "    <geom name=\"{}\" type=\"plane\" pos=\"{:.9} {:.9} {:.9}\" quat=\"{:.9} {:.9} {:.9} {:.9}\" size=\"{:.9} {:.9} 0.1\" friction=\"{:.6} {:.6} {:.6}\" solref=\"{:.6} {:.6}\" rgba=\"{:.4} {:.4} {:.4} {:.4}\"/>",
                    xml_escape(&entity.name),
                    entity.pose.pos[0],
                    entity.pose.pos[1],
                    entity.pose.pos[2],
                    entity.pose.quat[0],
                    entity.pose.quat[1],
                    entity.pose.quat[2],
                    entity.pose.quat[3],
                    size[0].max(1.0),
                    size[1].max(1.0),
                    entity.material.mu_slide,
                    entity.material.mu_spin,
                    entity.material.mu_roll,
                    solref[0],
                    solref[1],
                    entity.material.rgba[0],
                    entity.material.rgba[1],
                    entity.material.rgba[2],
                    entity.material.rgba[3],
                );
            }
            GeometryPrimitive::Camera => {
                if is_robot_mounted_camera(entity, scene) {
                    continue;
                }
                let fov = entity.camera.as_ref().map(|c| c.fov_deg).unwrap_or(60.0);
                let _ = writeln!(
                    xml,
                    "    <camera name=\"{}\" pos=\"{:.9} {:.9} {:.9}\" quat=\"{:.9} {:.9} {:.9} {:.9}\" fovy=\"{:.4}\"/>",
                    xml_escape(&entity.name),
                    entity.pose.pos[0],
                    entity.pose.pos[1],
                    entity.pose.pos[2],
                    entity.pose.quat[0],
                    entity.pose.quat[1],
                    entity.pose.quat[2],
                    entity.pose.quat[3],
                    fov
                );
            }
            GeometryPrimitive::Assembly { parts } => {
                for part in parts {
                    let prefix = format!("{}_{}", entity.name, part.name);
                    match &part.primitive {
                        GeometryPrimitive::Ramp {
                            length,
                            width,
                            angle_deg,
                        } => {
                            let verts = ramp_wedge_vertices(*length, *width, *angle_deg);
                            let vstr = format_vertices(&verts);
                            let _ = writeln!(
                                assets_xml,
                                "    <mesh name=\"{}_ramp_mesh\" vertex=\"{}\"/>",
                                xml_escape(&prefix),
                                vstr
                            );
                        }
                        GeometryPrimitive::Mesh { mesh, .. } => {
                            if let Some(ref analysis) = part.mesh_analysis {
                                for (hi, hull) in analysis.hulls.iter().enumerate() {
                                    if hull.vertices.len() >= 4 {
                                        let vstr = format_vertices(&hull.vertices);
                                        let _ = writeln!(
                                            assets_xml,
                                            "    <mesh name=\"{}_hull_{hi}\" vertex=\"{}\"/>",
                                            xml_escape(&prefix),
                                            vstr
                                        );
                                    }
                                }
                                if let Some(ref tri) = mesh {
                                    if tri.vertices.len() >= 4 && !tri.triangles.is_empty() {
                                        let vstr = format_vertices(&tri.vertices);
                                        let fstr = format_faces(&tri.triangles);
                                        let _ = writeln!(
                                            assets_xml,
                                            "    <mesh name=\"{}_visual_mesh\" vertex=\"{}\" face=\"{}\"/>",
                                            xml_escape(&prefix),
                                            vstr,
                                            fstr
                                        );
                                    }
                                }
                            } else if let Some(ref tri) = mesh {
                                if tri.vertices.len() >= 4 {
                                    let vstr = format_vertices(&tri.vertices);
                                    if !tri.triangles.is_empty() {
                                        let fstr = format_faces(&tri.triangles);
                                        let _ = writeln!(
                                            assets_xml,
                                            "    <mesh name=\"{}_raw_mesh\" vertex=\"{}\" face=\"{}\"/>",
                                            xml_escape(&prefix),
                                            vstr,
                                            fstr
                                        );
                                    } else {
                                        let _ = writeln!(
                                            assets_xml,
                                            "    <mesh name=\"{}_raw_mesh\" vertex=\"{}\"/>",
                                            xml_escape(&prefix),
                                            vstr
                                        );
                                    }
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
            _ => {}
        }
    }

    let mut visited: HashSet<&str> = HashSet::new();

    // 2. Top-level physical bodies (not attached as a child of another body via JointSpec)
    for entity in &scene.entities {
        if is_non_body_primitive(&entity.primitive) || has_attached_robot_spec(entity) {
            continue;
        }
        if attached_children.contains(entity.name.as_str()) {
            continue;
        }
        write_body_recursive(
            &mut xml,
            entity,
            None,
            None,
            &child_joints,
            &entity_map,
            &mut visited,
            scene.world.dt_s,
            2,
        );
    }

    // 3. Joints whose parent is explicitly "world"
    if let Some(world_joints) = child_joints.get("world") {
        for j in world_joints {
            if let Some(child) = entity_map.get(j.child.as_str()) {
                write_body_recursive(
                    &mut xml,
                    child,
                    None,
                    Some(j),
                    &child_joints,
                    &entity_map,
                    &mut visited,
                    scene.world.dt_s,
                    2,
                );
            }
        }
    }

    // 3b. Fallback for disconnected cycles where every body in a cycle had an incoming joint
    for entity in &scene.entities {
        if is_non_body_primitive(&entity.primitive)
            || has_attached_robot_spec(entity)
            || visited.contains(entity.name.as_str())
        {
            continue;
        }
        write_body_recursive(
            &mut xml,
            entity,
            None,
            None,
            &child_joints,
            &entity_map,
            &mut visited,
            scene.world.dt_s,
            2,
        );
    }

    let _ = writeln!(xml, "  </worldbody>");

    // 4. Actuators for joints with kp or max_torque
    let mut act_xml = String::new();
    for j in &scene.joints {
        if let Some(kp) = j.kp {
            let kd = j.kd.unwrap_or(j.damping);
            let ctrl_limit = j
                .max_torque
                .map(|t| format!(" forcelimited=\"true\" forcerange=\"{:.6} {:.6}\"", -t, t))
                .unwrap_or_default();
            let _ = writeln!(
                act_xml,
                "    <position name=\"{}_act\" joint=\"{}\" kp=\"{:.6}\" kv=\"{:.6}\"{}/>",
                xml_escape(&j.name),
                xml_escape(&j.name),
                kp,
                kd,
                ctrl_limit
            );
        }
    }
    if !act_xml.is_empty() {
        let _ = writeln!(xml, "  <actuator>");
        xml.push_str(&act_xml);
        let _ = writeln!(xml, "  </actuator>");
    }

    // 5. Explicit weld equality constraints (`joint ... : weld(a, b)`)
    let mut eq_xml = String::new();
    for j in &scene.joints {
        if j.kind == JointKind::Weld {
            let _ = writeln!(
                eq_xml,
                "    <weld name=\"{}\" body1=\"{}\" body2=\"{}\"/>",
                xml_escape(&j.name),
                xml_escape(&j.parent),
                xml_escape(&j.child),
            );
        }
    }
    if !eq_xml.is_empty() {
        let _ = writeln!(xml, "  <equality>");
        xml.push_str(&eq_xml);
        let _ = writeln!(xml, "  </equality>");
    }

    let _ = writeln!(xml, "</mujoco>");
    xml
}

fn is_non_body_primitive(prim: &GeometryPrimitive) -> bool {
    matches!(
        prim,
        GeometryPrimitive::Plane { .. }
            | GeometryPrimitive::Camera
            | GeometryPrimitive::RegionCircle { .. }
            | GeometryPrimitive::RegionBox { .. }
    )
}

/// Convert a child entity's world pose into local coordinates relative to `parent_pose`
/// (required because `<compiler coordinate="local"/>`).
fn world_to_local_pose(child_world: Pose, parent_world: Option<Pose>) -> Pose {
    let Some(parent) = parent_world else {
        return child_world;
    };
    let p_pos = DVec3::from_array(parent.pos);
    let p_q = DQuat::from_xyzw(
        parent.quat[1],
        parent.quat[2],
        parent.quat[3],
        parent.quat[0],
    )
    .normalize();
    let c_pos = DVec3::from_array(child_world.pos);
    let c_q = DQuat::from_xyzw(
        child_world.quat[1],
        child_world.quat[2],
        child_world.quat[3],
        child_world.quat[0],
    )
    .normalize();
    let p_inv = p_q.inverse();
    let local_pos = p_inv * (c_pos - p_pos);
    let local_q = (p_inv * c_q).normalize();
    Pose {
        pos: local_pos.to_array(),
        quat: [local_q.w, local_q.x, local_q.y, local_q.z],
    }
}

#[allow(clippy::too_many_arguments)]
fn write_body_recursive<'a>(
    xml: &mut String,
    entity: &'a EntitySpec,
    parent_world_pose: Option<Pose>,
    incoming_joint: Option<&JointSpec>,
    child_joints: &HashMap<&str, Vec<&JointSpec>>,
    entity_map: &HashMap<&str, &'a EntitySpec>,
    visited: &mut HashSet<&'a str>,
    dt_s: f64,
    indent_lvl: usize,
) {
    if !visited.insert(entity.name.as_str()) {
        return;
    }

    let ind = "  ".repeat(indent_lvl);
    let inner = "  ".repeat(indent_lvl + 1);
    let name = xml_escape(&entity.name);
    let local_pose = world_to_local_pose(entity.pose, parent_world_pose);

    let _ = writeln!(
        xml,
        "{ind}<body name=\"{name}\" pos=\"{:.9} {:.9} {:.9}\" quat=\"{:.9} {:.9} {:.9} {:.9}\">",
        local_pose.pos[0],
        local_pose.pos[1],
        local_pose.pos[2],
        local_pose.quat[0],
        local_pose.quat[1],
        local_pose.quat[2],
        local_pose.quat[3],
    );

    // Joint declaration
    if let Some(j) = incoming_joint {
        match j.kind {
            JointKind::Fixed | JointKind::Weld => {}
            JointKind::Free => {
                let _ = writeln!(xml, "{inner}<freejoint name=\"{}\"/>", xml_escape(&j.name));
            }
            JointKind::Ball => {
                let _ = writeln!(
                    xml,
                    "{inner}<joint name=\"{}\" type=\"ball\" pos=\"{:.9} {:.9} {:.9}\" damping=\"{:.6}\" armature=\"{:.6}\"/>",
                    xml_escape(&j.name),
                    j.anchor[0],
                    j.anchor[1],
                    j.anchor[2],
                    j.damping,
                    j.armature
                );
            }
            JointKind::Hinge | JointKind::Slide => {
                let jtype = if j.kind == JointKind::Hinge {
                    "hinge"
                } else {
                    "slide"
                };
                let range_attr = match (j.limit_min, j.limit_max) {
                    (Some(lo), Some(hi)) if lo < hi => {
                        format!(" limited=\"true\" range=\"{:.9} {:.9}\"", lo, hi)
                    }
                    _ => String::new(),
                };
                let _ = writeln!(
                    xml,
                    "{inner}<joint name=\"{}\" type=\"{jtype}\" pos=\"{:.9} {:.9} {:.9}\" axis=\"{:.9} {:.9} {:.9}\" ref=\"{:.9}\" damping=\"{:.6}\" stiffness=\"{:.6}\" armature=\"{:.6}\"{range_attr}/>",
                    xml_escape(&j.name),
                    j.anchor[0],
                    j.anchor[1],
                    j.anchor[2],
                    j.axis[0],
                    j.axis[1],
                    j.axis[2],
                    j.initial_q,
                    j.damping,
                    j.stiffness,
                    j.armature,
                );
            }
        }
    } else if !entity.is_static {
        let _ = writeln!(xml, "{inner}<freejoint name=\"{name}_free\"/>");
    }

    // Explicit inertial block if inertia_override or mesh_analysis is present on a dynamic body
    if !entity.is_static {
        if let Some(diag_i) = entity.inertia_override {
            let m = entity.estimated_mass_kg().unwrap_or(1.0).max(1e-6);
            let _ = writeln!(
                xml,
                "{inner}<inertial pos=\"0 0 0\" mass=\"{:.9}\" diaginertia=\"{:.9} {:.9} {:.9}\"/>",
                m, diag_i[0], diag_i[1], diag_i[2]
            );
        } else if let Some(ref analysis) = entity.mesh_analysis {
            if analysis.mass_props.is_valid {
                let mp = &analysis.mass_props;
                let _ = writeln!(
                    xml,
                    "{inner}<inertial pos=\"{:.9} {:.9} {:.9}\" mass=\"{:.9}\" fullinertia=\"{:.9} {:.9} {:.9} {:.9} {:.9} {:.9}\"/>",
                    mp.com[0],
                    mp.com[1],
                    mp.com[2],
                    mp.mass_kg,
                    mp.inertia_com[0][0],
                    mp.inertia_com[1][1],
                    mp.inertia_com[2][2],
                    mp.inertia_com[0][1],
                    mp.inertia_com[0][2],
                    mp.inertia_com[1][2],
                );
            }
        }
    }

    // Geometry element(s)
    let solref = restitution_to_solref(entity.material.restitution, dt_s);
    let mass_or_density = if entity.is_static || entity.inertia_override.is_some() {
        String::new()
    } else if let Some(m) = entity.mass_override {
        format!(" mass=\"{:.9}\"", m)
    } else {
        format!(" density=\"{:.9}\"", entity.material.density_kg_m3)
    };
    let common_attrs = format!(
        "friction=\"{:.6} {:.6} {:.6}\" solref=\"{:.6} {:.6}\" rgba=\"{:.4} {:.4} {:.4} {:.4}\"{}",
        entity.material.mu_slide,
        entity.material.mu_spin,
        entity.material.mu_roll,
        solref[0],
        solref[1],
        entity.material.rgba[0],
        entity.material.rgba[1],
        entity.material.rgba[2],
        entity.material.rgba[3],
        mass_or_density,
    );

    match &entity.primitive {
        GeometryPrimitive::Box { size } => {
            let _ = writeln!(
                xml,
                "{inner}<geom name=\"{name}_geom\" type=\"box\" size=\"{:.9} {:.9} {:.9}\" {common_attrs}/>",
                size[0] * 0.5,
                size[1] * 0.5,
                size[2] * 0.5
            );
        }
        GeometryPrimitive::Sphere { radius } => {
            let _ = writeln!(
                xml,
                "{inner}<geom name=\"{name}_geom\" type=\"sphere\" size=\"{:.9}\" {common_attrs}/>",
                radius
            );
        }
        GeometryPrimitive::Cylinder { radius, height } => {
            let _ = writeln!(
                xml,
                "{inner}<geom name=\"{name}_geom\" type=\"cylinder\" size=\"{:.9} {:.9}\" {common_attrs}/>",
                radius,
                height * 0.5
            );
        }
        GeometryPrimitive::Ramp { .. } => {
            let _ = writeln!(
                xml,
                "{inner}<geom name=\"{name}_geom\" type=\"mesh\" mesh=\"{name}_ramp_mesh\" {common_attrs}/>"
            );
        }
        GeometryPrimitive::Mesh { mesh, .. } => {
            if let Some(ref analysis) = entity.mesh_analysis {
                let has_visual_mesh = mesh
                    .as_ref()
                    .is_some_and(|t| t.vertices.len() >= 4 && !t.triangles.is_empty());
                if has_visual_mesh {
                    let _ = writeln!(
                        xml,
                        "{inner}<geom name=\"{name}_visual\" type=\"mesh\" mesh=\"{name}_visual_mesh\" group=\"2\" contype=\"0\" conaffinity=\"0\" mass=\"0\" rgba=\"{:.4} {:.4} {:.4} {:.4}\"/>",
                        entity.material.rgba[0],
                        entity.material.rgba[1],
                        entity.material.rgba[2],
                        entity.material.rgba[3],
                    );
                }
                let hull_group = if has_visual_mesh { " group=\"3\"" } else { "" };
                let hull_count = analysis.hulls.len().max(1);
                let per_hull_mass = if entity.is_static || analysis.mass_props.is_valid {
                    String::new()
                } else {
                    let total_m = entity.estimated_mass_kg().unwrap_or(1.0);
                    format!(" mass=\"{:.9}\"", total_m / (hull_count as f64))
                };
                for (hi, hull) in analysis.hulls.iter().enumerate() {
                    if hull.vertices.len() >= 4 {
                        let _ = writeln!(
                            xml,
                            "{inner}<geom name=\"{name}_hull_{hi}\" type=\"mesh\" mesh=\"{name}_hull_{hi}\"{hull_group} friction=\"{:.6} {:.6} {:.6}\" solref=\"{:.6} {:.6}\" rgba=\"{:.4} {:.4} {:.4} {:.4}\"{per_hull_mass}/>",
                            entity.material.mu_slide,
                            entity.material.mu_spin,
                            entity.material.mu_roll,
                            solref[0],
                            solref[1],
                            entity.material.rgba[0],
                            entity.material.rgba[1],
                            entity.material.rgba[2],
                            entity.material.rgba[3],
                        );
                    }
                }
            } else {
                let _ = writeln!(
                    xml,
                    "{inner}<geom name=\"{name}_geom\" type=\"mesh\" mesh=\"{name}_raw_mesh\" {common_attrs}/>"
                );
            }
        }
        GeometryPrimitive::Assembly { parts } => {
            for part in parts {
                let pname = xml_escape(&format!("{}.{}", entity.name, part.name));
                let mprefix = xml_escape(&format!("{}_{}", entity.name, part.name));
                let p_solref = restitution_to_solref(part.material.restitution, dt_s);
                let pose_attr = format!(
                    "pos=\"{:.9} {:.9} {:.9}\" quat=\"{:.9} {:.9} {:.9} {:.9}\"",
                    part.local_pose.pos[0],
                    part.local_pose.pos[1],
                    part.local_pose.pos[2],
                    part.local_pose.quat[0],
                    part.local_pose.quat[1],
                    part.local_pose.quat[2],
                    part.local_pose.quat[3],
                );
                let density_attr = if entity.is_static || entity.mass_override.is_some() {
                    String::new()
                } else {
                    format!(" density=\"{:.6}\"", part.material.density_kg_m3)
                };
                let p_common = format!(
                    "{pose_attr} friction=\"{:.6} {:.6} {:.6}\" solref=\"{:.6} {:.6}\" rgba=\"{:.4} {:.4} {:.4} {:.4}\"{density_attr}",
                    part.material.mu_slide,
                    part.material.mu_spin,
                    part.material.mu_roll,
                    p_solref[0],
                    p_solref[1],
                    part.material.rgba[0],
                    part.material.rgba[1],
                    part.material.rgba[2],
                    part.material.rgba[3],
                );
                match &part.primitive {
                    GeometryPrimitive::Box { size } => {
                        let _ = writeln!(
                            xml,
                            "{inner}<geom name=\"{pname}\" type=\"box\" size=\"{:.9} {:.9} {:.9}\" {p_common}/>",
                            size[0] * 0.5,
                            size[1] * 0.5,
                            size[2] * 0.5,
                        );
                    }
                    GeometryPrimitive::Sphere { radius } => {
                        let _ = writeln!(
                            xml,
                            "{inner}<geom name=\"{pname}\" type=\"sphere\" size=\"{:.9}\" {p_common}/>",
                            radius
                        );
                    }
                    GeometryPrimitive::Cylinder { radius, height } => {
                        let _ = writeln!(
                            xml,
                            "{inner}<geom name=\"{pname}\" type=\"cylinder\" size=\"{:.9} {:.9}\" {p_common}/>",
                            radius,
                            height * 0.5,
                        );
                    }
                    GeometryPrimitive::Ramp { .. } => {
                        let _ = writeln!(
                            xml,
                            "{inner}<geom name=\"{pname}\" type=\"mesh\" mesh=\"{mprefix}_ramp_mesh\" {p_common}/>"
                        );
                    }
                    GeometryPrimitive::Mesh { mesh, .. } => {
                        if let Some(ref analysis) = part.mesh_analysis {
                            let has_vis = mesh
                                .as_ref()
                                .is_some_and(|t| t.vertices.len() >= 4 && !t.triangles.is_empty());
                            if has_vis {
                                let _ = writeln!(
                                    xml,
                                    "{inner}<geom name=\"{pname}_visual\" type=\"mesh\" mesh=\"{mprefix}_visual_mesh\" {pose_attr} group=\"2\" contype=\"0\" conaffinity=\"0\" mass=\"0\" rgba=\"{:.4} {:.4} {:.4} {:.4}\"/>",
                                    part.material.rgba[0],
                                    part.material.rgba[1],
                                    part.material.rgba[2],
                                    part.material.rgba[3],
                                );
                            }
                            let hgrp = if has_vis { " group=\"3\"" } else { "" };
                            for (hi, hull) in analysis.hulls.iter().enumerate() {
                                if hull.vertices.len() >= 4 {
                                    let _ = writeln!(
                                        xml,
                                        "{inner}<geom name=\"{pname}_hull_{hi}\" type=\"mesh\" mesh=\"{mprefix}_hull_{hi}\"{hgrp} {p_common}/>"
                                    );
                                }
                            }
                        } else {
                            let _ = writeln!(
                                xml,
                                "{inner}<geom name=\"{pname}\" type=\"mesh\" mesh=\"{mprefix}_raw_mesh\" {p_common}/>"
                            );
                        }
                    }
                    _ => {}
                }
            }
        }
        GeometryPrimitive::Robot { .. } => {
            // Minimal proxy body for M1 until M2 URDF/MJCF full robot loader
            let _ = writeln!(
                xml,
                "{inner}<geom name=\"{name}_base_geom\" type=\"cylinder\" size=\"0.06 0.05\" {common_attrs}/>"
            );
        }
        _ => {}
    }

    // Recurse into child bodies connected via explicit joints
    if let Some(children) = child_joints.get(entity.name.as_str()) {
        for j in children {
            if let Some(child_entity) = entity_map.get(j.child.as_str()) {
                write_body_recursive(
                    xml,
                    child_entity,
                    Some(entity.pose),
                    Some(j),
                    child_joints,
                    entity_map,
                    visited,
                    dt_s,
                    indent_lvl + 1,
                );
            }
        }
    }

    let _ = writeln!(xml, "{ind}</body>");
}

fn format_vertices(verts: &[[f64; 3]]) -> String {
    let mut s = String::with_capacity(verts.len() * 28);
    for (i, v) in verts.iter().enumerate() {
        if i > 0 {
            s.push(' ');
        }
        let _ = write!(s, "{:.9} {:.9} {:.9}", v[0], v[1], v[2]);
    }
    s
}

fn format_faces(faces: &[[u32; 3]]) -> String {
    let mut s = String::with_capacity(faces.len() * 16);
    for (i, f) in faces.iter().enumerate() {
        if i > 0 {
            s.push(' ');
        }
        let _ = write!(s, "{} {} {}", f[0], f[1], f[2]);
    }
    s
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}
