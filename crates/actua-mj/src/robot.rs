// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! URDF & MJCF robot assembly attachment via MuJoCo 4.2.x `mjSpec` (`mj_parseXMLString` + `mjs_attach`).
//!
//! Attaches imported URDF/MJCF robots into the scene `mjSpec` under Actua semantic path prefixes
//! (`<robot>.<link>`, `<robot>.<joint>`, `<robot>.ee`), synthesizes declared `position`/`pd`/`torque`
//! actuators, and mounts moving wrist/link cameras directly onto the live robot kinematic tree.

use actua_kernel::{
    extract_urdf_mimic_joints, verify_sanitized_xml, EntitySpec, GeometryPrimitive, KernelError,
    RobotActuatorSpec, SceneSpec,
};
use actua_mujoco_sys as sys;
use glam::{DQuat, DVec3};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::ffi::{c_char, c_void, CStr, CString};
use std::ptr;

/// Keyframe joint/actuator values extracted from a robot's `<keyframe>` block before `mjs_attach`.
#[derive(Debug, Clone, Default)]
pub struct ExtractedRobotKeyframe {
    /// Local joint name -> scalar `qpos` value (for 1-DoF hinge/slide joints).
    pub joint_qpos: Vec<(String, f64)>,
    /// Local actuator name -> `ctrl` value.
    pub actuator_ctrl: Vec<(String, f64)>,
}

/// All named keyframes extracted from an attached robot (`robot_entity_name -> key_name -> values`).
pub type AttachedRobotKeyframes = HashMap<String, HashMap<String, ExtractedRobotKeyframe>>;

fn to_cstring(label: &str, value: &str) -> Result<CString, KernelError> {
    CString::new(value)
        .map_err(|e| KernelError::Compile(format!("{label} contains interior NUL byte: {e}")))
}

/// Built-in pure Apache-2.0 6-DOF desktop manipulator + 2-finger parallel gripper (MJCF).
pub const BUILTIN_ACTUA_ARM6_MJCF: &str = r#"<mujoco model="actua_arm6">
  <compiler angle="radian" coordinate="local" autolimits="true"/>
  <worldbody>
    <body name="base_link" pos="0 0 0">
      <inertial pos="0 0 0.030" mass="1.80" diaginertia="0.0024 0.0024 0.0038"/>
      <geom name="base_geom" type="cylinder" pos="0 0 0.030" size="0.065 0.029" rgba="0.18 0.22 0.28 1.0"/>
      <body name="shoulder_link" pos="0 0 0.060">
        <joint name="shoulder_pan" type="hinge" axis="0 0 1" range="-3.14159 3.14159" damping="0.6" armature="0.02"/>
        <inertial pos="0 0 0.038" mass="0.95" diaginertia="0.0012 0.0012 0.0011"/>
        <geom name="shoulder_geom" type="cylinder" pos="0 0 0.038" size="0.048 0.034" rgba="0.12 0.68 0.78 1.0"/>
        <body name="upper_arm_link" pos="0 0 0.078">
          <joint name="shoulder_lift" type="hinge" axis="0 1 0" range="-2.0944 2.0944" damping="0.6" armature="0.02"/>
          <inertial pos="0 0 0.125" mass="0.85" diaginertia="0.0044 0.0044 0.0005"/>
          <geom name="upper_arm_geom" type="cylinder" pos="0 0 0.125" size="0.032 0.118" rgba="0.72 0.76 0.80 1.0"/>
          <body name="forearm_link" pos="0 0 0.250">
            <joint name="elbow" type="hinge" axis="0 1 0" range="-2.5307 2.5307" damping="0.5" armature="0.02"/>
            <inertial pos="0 0 0.110" mass="0.62" diaginertia="0.0025 0.0025 0.0003"/>
            <geom name="forearm_geom" type="cylinder" pos="0 0 0.110" size="0.026 0.103" rgba="0.30 0.36 0.44 1.0"/>
            <body name="wrist_1_link" pos="0 0 0.220">
              <joint name="wrist_1" type="hinge" axis="0 1 0" range="-2.7925 2.7925" damping="0.35" armature="0.01"/>
              <inertial pos="0 0 0.028" mass="0.28" diaginertia="0.00018 0.00018 0.00010"/>
              <geom name="wrist_1_geom" type="cylinder" pos="0 0 0.028" size="0.022 0.024" rgba="0.12 0.68 0.78 1.0"/>
              <body name="wrist_2_link" pos="0 0 0.056">
                <joint name="wrist_2" type="hinge" axis="0 0 1" range="-3.14159 3.14159" damping="0.30" armature="0.01"/>
                <inertial pos="0 0 0.026" mass="0.24" diaginertia="0.00014 0.00014 0.00009"/>
                <geom name="wrist_2_geom" type="cylinder" pos="0 0 0.026" size="0.020 0.022" rgba="0.72 0.76 0.80 1.0"/>
                <body name="wrist_3_link" pos="0 0 0.052">
                  <joint name="wrist_3" type="hinge" axis="0 1 0" range="-3.14159 3.14159" damping="0.25" armature="0.01"/>
                  <inertial pos="0 0 0.015" mass="0.22" diaginertia="0.00020 0.00008 0.00022"/>
                  <geom name="palm_geom" type="box" pos="0 0 0.015" size="0.020 0.048 0.012" rgba="0.18 0.22 0.28 1.0"/>
                  <site name="ee" pos="0 0 0.065" size="0.008" rgba="0.1 0.9 0.3 0.8"/>
                  <site name="wrist_cam_mount" pos="0.045 0 0.015" quat="0 1 0 0" size="0.006" rgba="0.2 0.6 1.0 0.8"/>
                  <body name="gripper_left" pos="0 0.008 0.030">
                    <joint name="finger_left_joint" type="slide" axis="0 1 0" range="0.002 0.042" damping="2.0" armature="0.01"/>
                    <inertial pos="0 0.006 0.035" mass="0.06" diaginertia="0.000028 0.000028 0.000008"/>
                    <geom name="gripper_left_geom" type="box" pos="0 0.006 0.035" size="0.012 0.006 0.033" friction="1.1 0.02 0.001" rgba="0.88 0.45 0.15 1.0"/>
                  </body>
                  <body name="gripper_right" pos="0 -0.008 0.030">
                    <joint name="finger_right_joint" type="slide" axis="0 -1 0" range="0.002 0.042" damping="2.0" armature="0.01"/>
                    <inertial pos="0 -0.006 0.035" mass="0.06" diaginertia="0.000028 0.000028 0.000008"/>
                    <geom name="gripper_right_geom" type="box" pos="0 -0.006 0.035" size="0.012 0.006 0.033" friction="1.1 0.02 0.001" rgba="0.88 0.45 0.15 1.0"/>
                  </body>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>"#;

/// Resolve built-in pure Apache-2.0 robot XML for `builtin://` URIs.
pub fn builtin_robot_xml(uri: &str) -> Option<&'static str> {
    match uri {
        "builtin://actua_arm6" | "builtin://so_arm100" => Some(BUILTIN_ACTUA_ARM6_MJCF),
        _ => None,
    }
}

/// Returns `true` if `entity` is a `Robot` with a real URDF/MJCF XML payload (loaded from disk or builtin).
pub fn has_attached_robot_spec(entity: &EntitySpec) -> bool {
    let GeometryPrimitive::Robot { ref uri, .. } = entity.primitive else {
        return false;
    };
    if entity
        .robot
        .as_ref()
        .and_then(|r| r.xml_content.as_ref())
        .is_some()
    {
        return true;
    }
    builtin_robot_xml(uri).is_some()
}

/// Returns `true` if `entity` is a `Camera` mounted onto a robot link/site in `scene`.
pub fn is_robot_mounted_camera(entity: &EntitySpec, scene: &SceneSpec) -> bool {
    if !matches!(entity.primitive, GeometryPrimitive::Camera) {
        return false;
    }
    let Some(ref mount) = entity.mount_parent else {
        return false;
    };
    let root = mount.split('.').next().unwrap_or(mount);
    scene
        .find_entity(root)
        .map(has_attached_robot_spec)
        .unwrap_or(false)
}

/// Default named home pose for built-in / `actua_arm6` 6-DOF manipulator + gripper.
pub fn default_home_pose() -> HashMap<&'static str, f64> {
    HashMap::from([
        ("shoulder_pan", 0.0),
        ("shoulder_lift", 0.45),
        ("elbow", 1.25),
        ("wrist_1", 1.44),
        ("wrist_2", 0.0),
        ("wrist_3", 0.0),
        ("finger_left_joint", 0.035),
        ("finger_right_joint", 0.035),
    ])
}

/// Attach all URDF/MJCF robot assemblies, synthesize semantic `ee` sites and actuators,
/// register URDF `<mimic>` equality constraints (G7d), extract native `<keyframe>` tables (G5),
/// and attach robot-mounted cameras directly onto the live `mjSpec`.
///
/// # Safety
/// `spec` and `vfs` must be valid MuJoCo pointers owned by the caller.
pub unsafe fn attach_robots_and_cameras(
    spec: *mut sys::mjSpec,
    vfs: *mut sys::mjVFS,
    scene: &SceneSpec,
) -> Result<AttachedRobotKeyframes, KernelError> {
    let world_body = unsafe { sys::mjs_findBody(spec, c"world".as_ptr()) };
    if world_body.is_null() {
        return Err(KernelError::Compile(
            "world body missing from scene mjSpec".to_string(),
        ));
    }

    let empty_vfs: BTreeMap<String, Vec<u8>> = BTreeMap::new();
    let mut loaded_vfs_keys: HashSet<String> = HashSet::new();
    let mut robot_keyframes: AttachedRobotKeyframes = HashMap::new();

    // 1. Attach each robot assembly into worldbody via a positioned mjsFrame + mjs_attach.
    for (robot_idx, entity) in scene.entities.iter().enumerate() {
        let GeometryPrimitive::Robot {
            ref uri,
            ref format,
        } = entity.primitive
        else {
            continue;
        };
        if let Some(load_err) = entity.robot.as_ref().and_then(|r| r.load_error.as_deref()) {
            return Err(KernelError::Compile(format!(
                "PHY-E006: robot '{}' ({uri}) failed sandbox/XML validation: {load_err}",
                entity.name
            )));
        }
        let xml_opt = entity
            .robot
            .as_ref()
            .and_then(|r| r.xml_content.as_deref())
            .or_else(|| builtin_robot_xml(uri));
        let Some(robot_xml) = xml_opt else {
            return Err(KernelError::Compile(format!(
                "PHY-E006: robot '{}' ({uri}) has no loadable URDF/MJCF XML",
                entity.name
            )));
        };

        let vfs_assets = entity
            .robot
            .as_ref()
            .map(|r| &r.vfs_assets)
            .unwrap_or(&empty_vfs);

        // Defense-in-depth: reject <!DOCTYPE>/<!ENTITY>, host compiler dirs, and any
        // unpreloaded <include>/<mesh>/<texture>/<hfield>/<skin> references BEFORE MuJoCo sees them.
        verify_sanitized_xml(robot_xml, vfs_assets).map_err(|e| {
            KernelError::Compile(format!(
                "PHY-E006: robot '{}' ({uri}) rejected by XML sandbox: {e}",
                entity.name
            ))
        })?;

        // Preload all validated nested XML/mesh/texture/hfield/skin buffers into MuJoCo's VFS.
        for (vfs_key, bytes) in vfs_assets {
            if !loaded_vfs_keys.insert(vfs_key.clone()) {
                continue;
            }
            let c_key = to_cstring("robot VFS asset key", vfs_key)?;
            let len = i32::try_from(bytes.len()).map_err(|_| {
                KernelError::Compile(format!(
                    "PHY-E006: VFS asset '{vfs_key}' exceeds MuJoCo buffer size limit"
                ))
            })?;
            let rc = unsafe {
                sys::mj_addBufferVFS(vfs, c_key.as_ptr(), bytes.as_ptr() as *const c_void, len)
            };
            if rc != 0 {
                return Err(KernelError::Compile(format!(
                    "PHY-E006: mj_addBufferVFS failed for '{vfs_key}' (rc={rc})"
                )));
            }
        }

        // Add the sanitized root XML itself to VFS and parse exclusively via VFS (`mj_parseXML`).
        let is_urdf =
            format.eq_ignore_ascii_case("urdf") || robot_xml.trim_start().contains("<robot");
        let root_ext = if is_urdf { "urdf" } else { "xml" };
        let root_vfs_key = format!("actua_vfs_robot_{robot_idx}_root.{root_ext}");
        let c_root_key = to_cstring("robot VFS root key", &root_vfs_key)?;
        let root_len = i32::try_from(robot_xml.len()).map_err(|_| {
            KernelError::Compile(format!(
                "PHY-E006: robot '{}' XML exceeds MuJoCo buffer size limit",
                entity.name
            ))
        })?;
        let rc_root = unsafe {
            sys::mj_addBufferVFS(
                vfs,
                c_root_key.as_ptr(),
                robot_xml.as_ptr() as *const c_void,
                root_len,
            )
        };
        if rc_root != 0 {
            return Err(KernelError::Compile(format!(
                "PHY-E006: mj_addBufferVFS failed for root '{root_vfs_key}' (rc={rc_root})"
            )));
        }
        loaded_vfs_keys.insert(root_vfs_key);

        let mut err_buf = [0 as c_char; 2048];
        let robot_spec = unsafe {
            sys::mj_parseXML(
                c_root_key.as_ptr(),
                vfs,
                err_buf.as_mut_ptr(),
                err_buf.len() as i32,
            )
        };
        if robot_spec.is_null() {
            let msg = unsafe {
                CStr::from_ptr(err_buf.as_ptr())
                    .to_string_lossy()
                    .into_owned()
            };
            return Err(KernelError::Compile(format!(
                "failed to parse robot '{}' ({uri}): {msg}",
                entity.name
            )));
        }

        // G5: Extract native `<keyframe>` qpos/ctrl tables from `robot_spec` before attaching
        // so keyframes work cleanly even when combined with other scene bodies (tables, props).
        let extracted_keys = unsafe { extract_spec_keyframes(robot_spec) };
        if !extracted_keys.is_empty() {
            robot_keyframes.insert(entity.name.clone(), extracted_keys);
        }

        // G7: Raw ROS URDFs do not carry MoveIt SRDF `<disable_collisions>`, so concave STL link
        // housings converted to convex hulls by MuJoCo often overlap at adjacent joints.
        // Exclude adjacent parent-child & grandparent-child link contacts automatically for URDFs.
        if is_urdf {
            unsafe {
                sys::actua_mjs_exclude_adjacent_bodies(robot_spec);
            }
        }

        let frame = unsafe { sys::mjs_addFrame(world_body, ptr::null_mut()) };
        if frame.is_null() {
            unsafe { sys::mj_deleteSpec(robot_spec) };
            return Err(KernelError::Compile(format!(
                "mjs_addFrame failed for robot '{}'",
                entity.name
            )));
        }
        let frame_name = match to_cstring(
            "robot mount frame name",
            &format!("{}_mount_frame", entity.name),
        ) {
            Ok(c) => c,
            Err(e) => {
                unsafe { sys::mj_deleteSpec(robot_spec) };
                return Err(e);
            }
        };
        let frame_elem = unsafe { sys::actua_mjs_frame_element(frame) };
        unsafe {
            sys::mjs_setName(frame_elem, frame_name.as_ptr());
            sys::actua_mjs_frame_set_pose(
                frame,
                entity.pose.pos.as_ptr(),
                entity.pose.quat.as_ptr(),
            );
        }

        let prefix = format!("{}.", entity.name);
        let c_prefix = match to_cstring("robot name prefix", &prefix) {
            Ok(c) => c,
            Err(e) => {
                unsafe { sys::mj_deleteSpec(robot_spec) };
                return Err(e);
            }
        };
        let child_elem = unsafe { sys::actua_mjs_spec_element(robot_spec) };
        let attached =
            unsafe { sys::mjs_attach(frame_elem, child_elem, c_prefix.as_ptr(), c"".as_ptr()) };
        unsafe { sys::mj_deleteSpec(robot_spec) };

        if attached.is_null() {
            let err_ptr = unsafe { sys::mjs_getError(spec) };
            let msg = if err_ptr.is_null() {
                "mjs_attach returned null".to_string()
            } else {
                unsafe { CStr::from_ptr(err_ptr).to_string_lossy().into_owned() }
            };
            return Err(KernelError::Compile(format!(
                "failed to attach robot '{}': {msg}",
                entity.name
            )));
        }

        // 2. Ensure semantic `ee` site, URDF `<mimic>` equalities (G7d), and actuators (G4) exist.
        unsafe {
            ensure_robot_sites(spec, entity, &prefix)?;
            ensure_urdf_mimic_equalities(spec, entity, robot_xml, &prefix)?;
            ensure_robot_actuators(spec, entity, &prefix)?;
        }
    }

    // 3. Attach cameras mounted onto robot sites or links directly onto their host body in mjSpec.
    for entity in &scene.entities {
        if !is_robot_mounted_camera(entity, scene) {
            continue;
        }
        let Some(ref cam) = entity.camera else {
            continue;
        };
        let Some(ref mount_target) = entity.mount_parent else {
            continue;
        };
        unsafe {
            attach_mounted_camera(spec, &entity.name, mount_target, cam)?;
        }
    }

    Ok(robot_keyframes)
}

unsafe fn extract_spec_keyframes(
    robot_spec: *mut sys::mjSpec,
) -> HashMap<String, ExtractedRobotKeyframe> {
    // 1. Collect ordered joints with their qpos slot widths (matching MuJoCo compilation order).
    let mut joint_slots: Vec<(Option<String>, usize)> = Vec::new();
    let mut j_elem = unsafe { sys::mjs_firstElement(robot_spec, sys::mjOBJ_JOINT) };
    while !j_elem.is_null() {
        let jnt = unsafe { sys::mjs_asJoint(j_elem) };
        let jtype = unsafe { sys::actua_mjs_joint_get_type(jnt) };
        let width = match jtype {
            sys::mjJNT_FREE => 7,
            sys::mjJNT_BALL => 4,
            sys::mjJNT_HINGE | sys::mjJNT_SLIDE => 1,
            _ => 0,
        };
        let nptr = unsafe { sys::actua_mjs_element_name(j_elem) };
        let name = if !nptr.is_null() && width == 1 {
            Some(unsafe { CStr::from_ptr(nptr).to_string_lossy().into_owned() })
        } else {
            None
        };
        joint_slots.push((name, width));
        j_elem = unsafe { sys::mjs_nextElement(robot_spec, j_elem) };
    }

    // 2. Collect ordered actuator names.
    let mut act_names: Vec<String> = Vec::new();
    let mut a_elem = unsafe { sys::mjs_firstElement(robot_spec, sys::mjOBJ_ACTUATOR) };
    while !a_elem.is_null() {
        let nptr = unsafe { sys::actua_mjs_element_name(a_elem) };
        let name = if nptr.is_null() {
            format!("actuator_{}", act_names.len())
        } else {
            unsafe { CStr::from_ptr(nptr).to_string_lossy().into_owned() }
        };
        act_names.push(name);
        a_elem = unsafe { sys::mjs_nextElement(robot_spec, a_elem) };
    }

    // 3. Extract each `<key name="..." qpos="..." ctrl="..."/>`.
    let mut out = HashMap::new();
    let mut k_elem = unsafe { sys::mjs_firstElement(robot_spec, sys::mjOBJ_KEY) };
    while !k_elem.is_null() {
        let nptr = unsafe { sys::actua_mjs_element_name(k_elem) };
        let kname = if nptr.is_null() {
            format!("key_{}", out.len())
        } else {
            unsafe { CStr::from_ptr(nptr).to_string_lossy().into_owned() }
        };
        let key = unsafe { sys::mjs_asKey(k_elem) };
        let mut qlen: i32 = 0;
        let qptr = unsafe { sys::actua_mjs_key_qpos(key, &mut qlen) };
        let mut joint_qpos = Vec::new();
        if !qptr.is_null() && qlen > 0 {
            let qslice = unsafe { std::slice::from_raw_parts(qptr, qlen as usize) };
            let mut cursor = 0usize;
            for (jname_opt, width) in &joint_slots {
                if *width == 1 && cursor < qslice.len() {
                    if let Some(ref jname) = jname_opt {
                        let val = qslice[cursor];
                        if val.is_finite() {
                            joint_qpos.push((jname.clone(), val));
                        }
                    }
                }
                cursor += *width;
            }
        }

        let mut clen: i32 = 0;
        let cptr = unsafe { sys::actua_mjs_key_ctrl(key, &mut clen) };
        let mut actuator_ctrl = Vec::new();
        if !cptr.is_null() && clen > 0 {
            let cslice = unsafe { std::slice::from_raw_parts(cptr, clen as usize) };
            for (idx, aname) in act_names.iter().enumerate() {
                if idx < cslice.len() && cslice[idx].is_finite() {
                    actuator_ctrl.push((aname.clone(), cslice[idx]));
                }
            }
        }

        out.insert(
            kname,
            ExtractedRobotKeyframe {
                joint_qpos,
                actuator_ctrl,
            },
        );
        k_elem = unsafe { sys::mjs_nextElement(robot_spec, k_elem) };
    }
    out
}

unsafe fn ensure_urdf_mimic_equalities(
    spec: *mut sys::mjSpec,
    entity: &EntitySpec,
    robot_xml: &str,
    prefix: &str,
) -> Result<(), KernelError> {
    let mut mimics = entity
        .robot
        .as_ref()
        .map(|r| r.mimic_joints.clone())
        .unwrap_or_default();
    if mimics.is_empty() && robot_xml.contains("<mimic") {
        mimics = extract_urdf_mimic_joints(robot_xml);
    }
    for m in mimics {
        let j1 = format!("{prefix}{}", m.joint);
        let j2 = format!("{prefix}{}", m.mimic_joint);
        let c_j1 = to_cstring("mimic joint1", &j1)?;
        let c_j2 = to_cstring("mimic joint2", &j2)?;
        let e1 = unsafe { sys::mjs_findElement(spec, sys::mjOBJ_JOINT, c_j1.as_ptr()) };
        let e2 = unsafe { sys::mjs_findElement(spec, sys::mjOBJ_JOINT, c_j2.as_ptr()) };
        if e1.is_null() || e2.is_null() {
            continue;
        }
        let eq_name = format!("{prefix}mimic_{}", m.joint);
        let c_eq_name = to_cstring("mimic equality name", &eq_name)?;
        let existing =
            unsafe { sys::mjs_findElement(spec, sys::mjOBJ_EQUALITY, c_eq_name.as_ptr()) };
        if !existing.is_null() {
            continue;
        }
        let eq = unsafe { sys::mjs_addEquality(spec, ptr::null()) };
        if eq.is_null() {
            continue;
        }
        let eq_elem = unsafe { sys::actua_mjs_equality_element(eq) };
        unsafe {
            sys::mjs_setName(eq_elem, c_eq_name.as_ptr());
            sys::actua_mjs_equality_configure_joint(
                eq,
                c_j1.as_ptr(),
                c_j2.as_ptr(),
                m.offset,
                m.multiplier,
            );
        }
    }
    Ok(())
}

unsafe fn ensure_robot_sites(
    spec: *mut sys::mjSpec,
    entity: &EntitySpec,
    prefix: &str,
) -> Result<(), KernelError> {
    let robot_spec = entity.robot.as_ref();
    let ee_site_local = robot_spec
        .and_then(|r| r.ee_site.as_deref())
        .unwrap_or("ee");
    let ee_site_full = format!("{prefix}{ee_site_local}");
    let c_ee_full = to_cstring("robot ee site name", &ee_site_full)?;

    let mut ee_host_body: *mut sys::mjsBody = ptr::null_mut();
    let existing_ee = unsafe { sys::mjs_findElement(spec, sys::mjOBJ_SITE, c_ee_full.as_ptr()) };
    if !existing_ee.is_null() {
        ee_host_body = unsafe { sys::mjs_getParent(existing_ee) };
    } else {
        // G5: First check well-known built-in end-effector sites (e.g. UR5e `attachment_site`,
        // SO-101 `gripperframe`, ROS `tool0`) and alias `<prefix>ee` at the same pose.
        let mut native_ee_pose: Option<([f64; 3], [f64; 4])> = None;
        for native_site in [
            "attachment_site",
            "gripperframe",
            "grip_site",
            "tool0",
            "tcp",
            "ee_site",
        ] {
            let full = format!("{prefix}{native_site}");
            let c_full = to_cstring("robot native ee site", &full)?;
            let se = unsafe { sys::mjs_findElement(spec, sys::mjOBJ_SITE, c_full.as_ptr()) };
            if !se.is_null() {
                ee_host_body = unsafe { sys::mjs_getParent(se) };
                let sptr = unsafe { sys::mjs_asSite(se) };
                let mut sp = [0.0f64; 3];
                let mut sq = [1.0, 0.0, 0.0, 0.0];
                unsafe {
                    sys::actua_mjs_site_get_pose(sptr, sp.as_mut_ptr(), sq.as_mut_ptr());
                }
                native_ee_pose = Some((sp, sq));
                break;
            }
        }

        if ee_host_body.is_null() {
            // G5: Locate target EE palm/wrist body (NEVER attaching to movable gripper fingers!).
            let mut candidate_bodies: Vec<String> = Vec::new();
            if let Some(body_name) = robot_spec.and_then(|r| r.ee_body.as_deref()) {
                candidate_bodies.push(format!("{prefix}{body_name}"));
            }
            for fallback in [
                "hand",
                "Fixed_Jaw",
                "gripper_link",
                "wrist_roll_follower",
                "wrist_3_link",
                "ee_link",
                "tool0",
                "flange",
                "link7",
                "end_effector",
            ] {
                candidate_bodies.push(format!("{prefix}{fallback}"));
            }
            for cand in &candidate_bodies {
                let c_name = to_cstring("robot ee body name", cand)?;
                let b = unsafe { sys::mjs_findBody(spec, c_name.as_ptr()) };
                if !b.is_null() {
                    ee_host_body = b;
                    break;
                }
            }
        }

        if ee_host_body.is_null() {
            // Fallback to the last non-finger body with this robot's prefix.
            let mut last_any: *mut sys::mjsBody = ptr::null_mut();
            let mut elem = unsafe { sys::mjs_firstElement(spec, sys::mjOBJ_BODY) };
            while !elem.is_null() {
                let nptr = unsafe { sys::actua_mjs_element_name(elem) };
                if !nptr.is_null() {
                    let name = unsafe { CStr::from_ptr(nptr).to_string_lossy() };
                    if let Some(local) = name.strip_prefix(prefix) {
                        let b = unsafe { sys::mjs_asBody(elem) };
                        last_any = b;
                        let lower = local.to_ascii_lowercase();
                        if !lower.contains("finger") && !lower.contains("moving_jaw") {
                            ee_host_body = b;
                        }
                    }
                }
                elem = unsafe { sys::mjs_nextElement(spec, elem) };
            }
            if ee_host_body.is_null() {
                ee_host_body = last_any;
            }
        }

        if !ee_host_body.is_null() {
            let site = unsafe { sys::mjs_addSite(ee_host_body, ptr::null()) };
            if !site.is_null() {
                let selem = unsafe { sys::actua_mjs_site_element(site) };
                let (off, q) = native_ee_pose.unwrap_or_else(|| {
                    (
                        robot_spec.map(|r| r.ee_offset).unwrap_or([0.0, 0.0, 0.065]),
                        [1.0, 0.0, 0.0, 0.0],
                    )
                });
                unsafe {
                    sys::mjs_setName(selem, c_ee_full.as_ptr());
                    sys::actua_mjs_site_set_pose(site, off.as_ptr(), q.as_ptr());
                }
            }
        }
    }

    // Ensure `<robot>.wrist_cam_mount` exists on the EE host body (convenience mount for wrist RGB-D).
    let wrist_site_full = format!("{prefix}wrist_cam_mount");
    let c_wrist = to_cstring("robot wrist_cam_mount site name", &wrist_site_full)?;
    let existing_wrist = unsafe { sys::mjs_findElement(spec, sys::mjOBJ_SITE, c_wrist.as_ptr()) };
    if existing_wrist.is_null() && !ee_host_body.is_null() {
        let site = unsafe { sys::mjs_addSite(ee_host_body, ptr::null()) };
        if !site.is_null() {
            let selem = unsafe { sys::actua_mjs_site_element(site) };
            let pos = [0.045, 0.0, 0.015];
            // Rotate 180deg around X so camera local -Z looks along wrist +Z (toward fingers & object)
            let quat = [0.0, 1.0, 0.0, 0.0];
            unsafe {
                sys::mjs_setName(selem, c_wrist.as_ptr());
                sys::actua_mjs_site_set_pose(site, pos.as_ptr(), quat.as_ptr());
            }
        }
    }

    Ok(())
}

unsafe fn ensure_robot_actuators(
    spec: *mut sys::mjSpec,
    entity: &EntitySpec,
    prefix: &str,
) -> Result<(), KernelError> {
    let mut act_specs: Vec<RobotActuatorSpec> = entity
        .robot
        .as_ref()
        .map(|r| r.actuators.clone())
        .unwrap_or_default();

    if act_specs.is_empty() {
        if let Some(ref a) = entity.actuator {
            act_specs.push(RobotActuatorSpec {
                target: None,
                mode: a.mode.clone(),
                kp: a.kp,
                kd: a.kd,
                max_torque: a.max_torque,
                ctrl_range: None,
            });
        }
    }
    if act_specs.is_empty() {
        return Ok(());
    }

    let joint_groups = entity
        .robot
        .as_ref()
        .map(|r| &r.joint_groups)
        .cloned()
        .unwrap_or_default();

    // G4: Collect existing actuator names AND every joint/tendon already driven by a native actuator
    // (including joints coupled via fixed tendons such as Franka Panda's `tendon="split"`).
    let mut existing_acts: HashSet<String> = HashSet::new();
    let mut actuated_joints: HashSet<String> = HashSet::new();
    let mut actuated_tendons: HashSet<String> = HashSet::new();

    let mut a_elem = unsafe { sys::mjs_firstElement(spec, sys::mjOBJ_ACTUATOR) };
    while !a_elem.is_null() {
        let nptr = unsafe { sys::actua_mjs_element_name(a_elem) };
        if !nptr.is_null() {
            existing_acts.insert(unsafe { CStr::from_ptr(nptr).to_string_lossy().into_owned() });
        }
        let act = unsafe { sys::mjs_asActuator(a_elem) };
        let trntype = unsafe { sys::actua_mjs_actuator_trntype(act) };
        let tptr = unsafe { sys::actua_mjs_actuator_target(act) };
        if !tptr.is_null() {
            let target = unsafe { CStr::from_ptr(tptr).to_string_lossy().into_owned() };
            if trntype == sys::mjTRN_JOINT || trntype == sys::mjTRN_JOINTINPARENT {
                actuated_joints.insert(target);
            } else if trntype == sys::mjTRN_TENDON {
                actuated_tendons.insert(target);
            }
        }
        a_elem = unsafe { sys::mjs_nextElement(spec, a_elem) };
    }

    if !actuated_tendons.is_empty() {
        let mut t_elem = unsafe { sys::mjs_firstElement(spec, sys::mjOBJ_TENDON) };
        while !t_elem.is_null() {
            let nptr = unsafe { sys::actua_mjs_element_name(t_elem) };
            if !nptr.is_null() {
                let tname = unsafe { CStr::from_ptr(nptr).to_string_lossy().into_owned() };
                if actuated_tendons.contains(&tname) {
                    let tend = unsafe { sys::mjs_asTendon(t_elem) };
                    let wcount = unsafe { sys::actua_mjs_tendon_wrap_count(tend) };
                    for wi in 0..wcount {
                        let jptr = unsafe { sys::actua_mjs_tendon_wrap_joint_name(tend, wi) };
                        if !jptr.is_null() {
                            actuated_joints.insert(unsafe {
                                CStr::from_ptr(jptr).to_string_lossy().into_owned()
                            });
                        }
                    }
                }
            }
            t_elem = unsafe { sys::mjs_nextElement(spec, t_elem) };
        }
    }

    // Collect all non-free joints belonging to this robot.
    let mut robot_joints: Vec<(String, String, Option<[f64; 2]>)> = Vec::new();
    let mut j_elem = unsafe { sys::mjs_firstElement(spec, sys::mjOBJ_JOINT) };
    while !j_elem.is_null() {
        let nptr = unsafe { sys::actua_mjs_element_name(j_elem) };
        if !nptr.is_null() {
            let full_name = unsafe { CStr::from_ptr(nptr).to_string_lossy().into_owned() };
            if let Some(local_name) = full_name.strip_prefix(prefix).map(ToString::to_string) {
                let jnt = unsafe { sys::mjs_asJoint(j_elem) };
                let jtype = unsafe { sys::actua_mjs_joint_get_type(jnt) };
                if jtype != sys::mjJNT_FREE {
                    let mut r = [0.0f64; 2];
                    let limited = unsafe { sys::actua_mjs_joint_get_range(jnt, r.as_mut_ptr()) };
                    let range = if limited != 0 && r[0] < r[1] {
                        Some(r)
                    } else {
                        None
                    };
                    robot_joints.push((full_name, local_name, range));
                }
            }
        }
        j_elem = unsafe { sys::mjs_nextElement(spec, j_elem) };
    }

    for (full_jname, local_jname, jnt_range) in robot_joints {
        let act_name = format!("{full_jname}_act");
        if existing_acts.contains(&act_name)
            || actuated_joints.contains(&full_jname)
            || actuated_joints.contains(&local_jname)
        {
            continue;
        }
        let matched =
            select_actuator_for_joint(&act_specs, &joint_groups, &full_jname, &local_jname);
        let Some(cfg) = matched else {
            continue;
        };

        let act = unsafe { sys::mjs_addActuator(spec, ptr::null()) };
        if act.is_null() {
            return Err(KernelError::Compile(format!(
                "mjs_addActuator returned null for '{act_name}'"
            )));
        }
        let act_elem = unsafe { sys::actua_mjs_actuator_element(act) };
        let c_aname = to_cstring("robot actuator name", &act_name)?;
        let c_jname = to_cstring("robot joint name", &full_jname)?;
        unsafe {
            sys::mjs_setName(act_elem, c_aname.as_ptr());
        }

        let mode_lower = cfg.mode.to_ascii_lowercase();
        let mode_code = match mode_lower.as_str() {
            "motor" | "torque" => 1,
            "velocity" | "vel" => 2,
            _ => 0, // position / pd / joint_pos
        };
        let eff_range = cfg
            .ctrl_range
            .or(if mode_code == 0 { jnt_range } else { None });
        let (has_cr, cr_lo, cr_hi) = match eff_range {
            Some([lo, hi]) => (1, lo, hi),
            None => (0, 0.0, 0.0),
        };
        let err_ptr = unsafe {
            sys::actua_mjs_actuator_configure(
                act,
                c_jname.as_ptr(),
                mode_code,
                cfg.kp,
                cfg.kd,
                cfg.max_torque,
                has_cr,
                cr_lo,
                cr_hi,
            )
        };
        if !err_ptr.is_null() {
            let msg = unsafe { CStr::from_ptr(err_ptr).to_string_lossy().into_owned() };
            return Err(KernelError::Compile(format!(
                "failed to configure actuator '{act_name}': {msg}"
            )));
        }
    }

    Ok(())
}

fn select_actuator_for_joint<'a>(
    specs: &'a [RobotActuatorSpec],
    groups: &std::collections::BTreeMap<String, Vec<String>>,
    full_jname: &str,
    local_jname: &str,
) -> Option<&'a RobotActuatorSpec> {
    // 1. Exact joint target match
    if let Some(s) = specs.iter().find(|s| {
        s.target
            .as_deref()
            .is_some_and(|t| t == local_jname || t == full_jname)
    }) {
        return Some(s);
    }
    // 2. Named joint group match
    if let Some(s) = specs.iter().find(|s| {
        s.target.as_deref().is_some_and(|t| {
            groups
                .get(t)
                .is_some_and(|members| members.iter().any(|m| m == local_jname || m == full_jname))
        })
    }) {
        return Some(s);
    }
    // 3. Robot-wide fallback (`target: None`)
    specs.iter().find(|s| s.target.is_none())
}

unsafe fn attach_mounted_camera(
    spec: *mut sys::mjSpec,
    cam_name: &str,
    mount_target: &str,
    cam: &actua_kernel::CameraSpec,
) -> Result<(), KernelError> {
    let c_target = to_cstring("camera mount target", mount_target)?;
    let (host_body, site_pos, site_quat) = {
        let site_elem = unsafe { sys::mjs_findElement(spec, sys::mjOBJ_SITE, c_target.as_ptr()) };
        if !site_elem.is_null() {
            let body = unsafe { sys::mjs_getParent(site_elem) };
            let site = unsafe { sys::mjs_asSite(site_elem) };
            let mut spos = [0.0f64; 3];
            let mut squat = [1.0, 0.0, 0.0, 0.0];
            unsafe {
                sys::actua_mjs_site_get_pose(site, spos.as_mut_ptr(), squat.as_mut_ptr());
            }
            (body, spos, squat)
        } else {
            let body = unsafe { sys::mjs_findBody(spec, c_target.as_ptr()) };
            if body.is_null() {
                return Err(KernelError::Compile(format!(
                    "camera '{cam_name}' mount target '{mount_target}' not found in compiled robot mjSpec"
                )));
            }
            (body, [0.0; 3], [1.0, 0.0, 0.0, 0.0])
        }
    };

    if host_body.is_null() {
        return Err(KernelError::Compile(format!(
            "camera '{cam_name}' mount target '{mount_target}' has no parent body"
        )));
    }

    let s_pos = DVec3::from_array(site_pos);
    let s_q = match actua_kernel::validate_and_normalize_quat(site_quat) {
        Ok(q) => DQuat::from_xyzw(q[1], q[2], q[3], q[0]),
        Err(_) => DQuat::IDENTITY,
    };
    let m_off = DVec3::from_array(cam.mount_offset);
    let m_q = match actua_kernel::validate_and_normalize_quat(cam.mount_quat) {
        Ok(q) => DQuat::from_xyzw(q[1], q[2], q[3], q[0]),
        Err(_) => DQuat::IDENTITY,
    };

    let local_pos = (s_pos + s_q * m_off).to_array();
    let combined_q = (s_q * m_q).normalize();
    let local_quat = [combined_q.w, combined_q.x, combined_q.y, combined_q.z];

    let mj_cam = unsafe { sys::mjs_addCamera(host_body, ptr::null()) };
    if mj_cam.is_null() {
        return Err(KernelError::Compile(format!(
            "mjs_addCamera failed for '{cam_name}'"
        )));
    }
    let cam_elem = unsafe { sys::actua_mjs_camera_element(mj_cam) };
    let c_cam_name = to_cstring("camera name", cam_name)?;
    unsafe {
        sys::mjs_setName(cam_elem, c_cam_name.as_ptr());
        sys::actua_mjs_camera_configure(
            mj_cam,
            local_pos.as_ptr(),
            local_quat.as_ptr(),
            cam.fov_deg,
        );
    }
    Ok(())
}
