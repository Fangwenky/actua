// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! MuJoCo 4.2.x implementation of `actua_kernel::SimKernel`.
//!
//! Features:
//! - Real MuJoCo 4.2.x execution via pure Apache-2.0 `actua-mujoco-sys`.
//! - Sub-10us in-place perturbations (`xfrc_applied`, `geom_friction`, `body_mass`,
//!   `qpos`/`qvel`, `ctrl`, `eq_active`) without recompilation.
//! - Dynamic structural scene edits via `mjSpec` + `mj_recompile`, preserving
//!   existing bodies' simulation state while maintaining stable `EntityHandle`s.
//! - Full deterministic state capture & bit-exact restoration via
//!   `mj_getState` / `mj_setState` (`mjSTATE_INTEGRATION`).

pub mod ik;
pub mod mjcf;
pub mod robot;
pub mod scene_graph;

pub use ik::{DragIkConfig, DragIkSolution, DragIkTarget};

use actua_kernel::{
    ActuatorState, BodyState, CameraExtrinsics, ContactRecord, EnergySnapshot, EntityHandle,
    GeometryPrimitive, JointKind, JointState, KernelError, KernelProvenance, Perturbation,
    RenderGeom, RenderGeomPrimitive, RenderMesh, RenderSnapshot, SceneSpec, SimKernel,
    SimStateBlob, SiteState, StaticStabilityReport, StructuralOp,
};
use actua_mujoco_sys as sys;
use glam::{DMat3, DQuat, DVec3};
use sha2::{Digest, Sha256};
use std::collections::HashMap;
use std::ffi::{c_char, CStr, CString};
use std::ptr;
use std::sync::OnceLock;

/// Native MuJoCo 4.2.x simulation kernel.
pub struct MuJoCoKernel {
    spec: *mut sys::mjSpec,
    model: *mut sys::mjModel,
    data: *mut sys::mjData,
    vfs: *mut sys::mjVFS,
    scene: SceneSpec,

    // Stable semantic handle maps (survive mj_recompile index shifts)
    next_handle: u32,
    body_name_to_handle: HashMap<String, EntityHandle>,
    body_handle_to_name: HashMap<EntityHandle, String>,
    body_handle_to_id: HashMap<EntityHandle, i32>,
    body_id_to_name: Vec<String>,

    geom_name_to_handle: HashMap<String, EntityHandle>,
    geom_handle_to_name: HashMap<EntityHandle, String>,
    geom_handle_to_id: HashMap<EntityHandle, i32>,
    geom_id_to_name: Vec<String>,

    joint_name_to_handle: HashMap<String, EntityHandle>,
    joint_handle_to_name: HashMap<EntityHandle, String>,
    joint_handle_to_id: HashMap<EntityHandle, i32>,

    act_name_to_handle: HashMap<String, EntityHandle>,
    act_handle_to_name: HashMap<EntityHandle, String>,
    act_handle_to_id: HashMap<EntityHandle, i32>,

    eq_name_to_handle: HashMap<String, EntityHandle>,
    eq_handle_to_name: HashMap<EntityHandle, String>,
    eq_handle_to_id: HashMap<EntityHandle, i32>,

    // Baseline compiled model parameters for exact cross-branch restoration (P0-5)
    baseline_geom_friction: Vec<f64>,
    baseline_body_mass: Vec<f64>,
    baseline_body_inertia: Vec<f64>,
    model_params_dirty: bool,

    // G5: Native robot keyframes and captured home qpos/ctrl for steady startup & reset_home
    robot_keyframes: robot::AttachedRobotKeyframes,
    home_qpos: Vec<f64>,
    home_ctrl: Vec<f64>,

    // P2-3: Lazily cached static render meshes and geom templates (invalidated on mj_recompile)
    cached_render_meshes: OnceLock<Vec<RenderMesh>>,
    cached_render_geoms: OnceLock<Vec<RenderGeom>>,
}

// Safety: MuJoCoKernel exclusively owns its mjSpec/mjModel/mjData/mjVFS pointers.
unsafe impl Send for MuJoCoKernel {}

impl Drop for MuJoCoKernel {
    fn drop(&mut self) {
        unsafe {
            if !self.data.is_null() {
                sys::mj_deleteData(self.data);
            }
            if !self.model.is_null() {
                sys::mj_deleteModel(self.model);
            }
            if !self.spec.is_null() {
                sys::mj_deleteSpec(self.spec);
            }
            if !self.vfs.is_null() {
                sys::actua_mj_vfs_destroy(self.vfs);
            }
        }
    }
}

impl MuJoCoKernel {
    /// Compile a `SceneSpec` into a live MuJoCo 4.2.x simulation kernel.
    pub fn from_scene(scene: &SceneSpec) -> Result<Self, KernelError> {
        let xml = mjcf::scene_to_mjcf(scene);
        let mut kernel = Self::from_mjcf_with_scene(&xml, scene.clone())?;
        kernel.apply_initial_velocities_and_joints()?;
        kernel.forward()?;
        kernel.capture_home_state();
        Ok(kernel)
    }

    /// Compile raw MJCF XML directly into a live `MuJoCoKernel`.
    pub fn from_mjcf(xml: &str) -> Result<Self, KernelError> {
        let mut kernel = Self::from_mjcf_with_scene(xml, SceneSpec::default())?;
        kernel.forward()?;
        kernel.capture_home_state();
        Ok(kernel)
    }

    /// Compile a sandbox-sanitized standalone MJCF scene (with preloaded VFS assets) directly
    /// into a live `MuJoCoKernel`, applying `keyframe` (defaults to `"home"` if present).
    pub fn from_sanitized_mjcf(
        sanitized: &actua_kernel::SanitizedRobotXml,
        scene: SceneSpec,
        keyframe: Option<&str>,
    ) -> Result<Self, KernelError> {
        actua_kernel::verify_sanitized_xml(&sanitized.xml_content, &sanitized.vfs_assets).map_err(
            |e| KernelError::Compile(format!("PHY-E006: MJCF rejected by XML sandbox: {e}")),
        )?;

        unsafe {
            let vfs = sys::actua_mj_vfs_create();
            for (vfs_key, bytes) in &sanitized.vfs_assets {
                let c_key = CString::new(vfs_key.as_str()).map_err(|e| {
                    sys::actua_mj_vfs_destroy(vfs);
                    KernelError::Compile(format!("VFS key contains interior NUL: {e}"))
                })?;
                let len = i32::try_from(bytes.len()).map_err(|_| {
                    sys::actua_mj_vfs_destroy(vfs);
                    KernelError::Compile(format!("VFS asset '{vfs_key}' exceeds buffer limit"))
                })?;
                let rc = sys::mj_addBufferVFS(
                    vfs,
                    c_key.as_ptr(),
                    bytes.as_ptr() as *const std::ffi::c_void,
                    len,
                );
                if rc != 0 {
                    sys::actua_mj_vfs_destroy(vfs);
                    return Err(KernelError::Compile(format!(
                        "mj_addBufferVFS failed for '{vfs_key}' (rc={rc})"
                    )));
                }
            }

            let root_key = c"actua_vfs_standalone_root.xml";
            let root_len = i32::try_from(sanitized.xml_content.len()).map_err(|_| {
                sys::actua_mj_vfs_destroy(vfs);
                KernelError::Compile("root MJCF exceeds buffer limit".to_string())
            })?;
            let rc_root = sys::mj_addBufferVFS(
                vfs,
                root_key.as_ptr(),
                sanitized.xml_content.as_ptr() as *const std::ffi::c_void,
                root_len,
            );
            if rc_root != 0 {
                sys::actua_mj_vfs_destroy(vfs);
                return Err(KernelError::Compile(format!(
                    "mj_addBufferVFS failed for standalone root (rc={rc_root})"
                )));
            }

            let mut err_buf = [0 as c_char; 2048];
            let spec = sys::mj_parseXML(
                root_key.as_ptr(),
                vfs,
                err_buf.as_mut_ptr(),
                err_buf.len() as i32,
            );
            if spec.is_null() {
                let msg = CStr::from_ptr(err_buf.as_ptr())
                    .to_string_lossy()
                    .into_owned();
                sys::actua_mj_vfs_destroy(vfs);
                return Err(KernelError::Compile(format!("mj_parseXML: {msg}")));
            }

            let model = sys::mj_compile(spec, vfs);
            if model.is_null() {
                let err_ptr = sys::mjs_getError(spec);
                let msg = if err_ptr.is_null() {
                    "unknown mj_compile error".to_string()
                } else {
                    CStr::from_ptr(err_ptr).to_string_lossy().into_owned()
                };
                sys::mj_deleteSpec(spec);
                sys::actua_mj_vfs_destroy(vfs);
                return Err(KernelError::Compile(format!("mj_compile: {msg}")));
            }

            let data = sys::mj_makeData(model);
            if data.is_null() {
                sys::mj_deleteModel(model);
                sys::mj_deleteSpec(spec);
                sys::actua_mj_vfs_destroy(vfs);
                return Err(KernelError::Compile(
                    "mj_makeData returned null".to_string(),
                ));
            }

            // Apply requested keyframe (defaulting to "home" when present).
            let target_kf = keyframe.unwrap_or("home");
            if let Ok(c_kf) = CString::new(target_kf) {
                let kid = sys::mj_name2id(model, sys::mjOBJ_KEY, c_kf.as_ptr());
                if kid >= 0 {
                    sys::mj_resetDataKeyframe(model, data, kid);
                }
            }

            let mut kernel = Self {
                spec,
                model,
                data,
                vfs,
                scene,
                next_handle: 1,
                body_name_to_handle: HashMap::new(),
                body_handle_to_name: HashMap::new(),
                body_handle_to_id: HashMap::new(),
                body_id_to_name: Vec::new(),
                geom_name_to_handle: HashMap::new(),
                geom_handle_to_name: HashMap::new(),
                geom_handle_to_id: HashMap::new(),
                geom_id_to_name: Vec::new(),
                joint_name_to_handle: HashMap::new(),
                joint_handle_to_name: HashMap::new(),
                joint_handle_to_id: HashMap::new(),
                act_name_to_handle: HashMap::new(),
                act_handle_to_name: HashMap::new(),
                act_handle_to_id: HashMap::new(),
                eq_name_to_handle: HashMap::new(),
                eq_handle_to_name: HashMap::new(),
                eq_handle_to_id: HashMap::new(),
                baseline_geom_friction: Vec::new(),
                baseline_body_mass: Vec::new(),
                baseline_body_inertia: Vec::new(),
                model_params_dirty: false,
                robot_keyframes: HashMap::new(),
                home_qpos: Vec::new(),
                home_ctrl: Vec::new(),
                cached_render_meshes: OnceLock::new(),
                cached_render_geoms: OnceLock::new(),
            };
            kernel.rebuild_name_tables();
            kernel.capture_baseline_model_params();
            kernel.forward()?;
            kernel.capture_home_state();
            Ok(kernel)
        }
    }

    fn from_mjcf_with_scene(xml: &str, scene: SceneSpec) -> Result<Self, KernelError> {
        let empty_vfs = std::collections::BTreeMap::new();
        actua_kernel::verify_sanitized_xml(xml, &empty_vfs).map_err(|e| {
            KernelError::Compile(format!("PHY-E006: MJCF rejected by XML sandbox: {e}"))
        })?;
        let c_xml = CString::new(xml)
            .map_err(|e| KernelError::Compile(format!("MJCF contains interior NUL: {e}")))?;

        unsafe {
            let vfs = sys::actua_mj_vfs_create();
            let mut err_buf = [0 as c_char; 2048];
            let spec = sys::mj_parseXMLString(
                c_xml.as_ptr(),
                vfs,
                err_buf.as_mut_ptr(),
                err_buf.len() as i32,
            );
            if spec.is_null() {
                let msg = CStr::from_ptr(err_buf.as_ptr())
                    .to_string_lossy()
                    .into_owned();
                sys::actua_mj_vfs_destroy(vfs);
                return Err(KernelError::Compile(format!("mj_parseXMLString: {msg}")));
            }

            let robot_keyframes = match robot::attach_robots_and_cameras(spec, vfs, &scene) {
                Ok(kfs) => kfs,
                Err(err) => {
                    sys::mj_deleteSpec(spec);
                    sys::actua_mj_vfs_destroy(vfs);
                    return Err(err);
                }
            };

            let model = sys::mj_compile(spec, vfs);
            if model.is_null() {
                let err_ptr = sys::mjs_getError(spec);
                let msg = if err_ptr.is_null() {
                    "unknown mj_compile error".to_string()
                } else {
                    CStr::from_ptr(err_ptr).to_string_lossy().into_owned()
                };
                sys::mj_deleteSpec(spec);
                sys::actua_mj_vfs_destroy(vfs);
                return Err(KernelError::Compile(format!("mj_compile: {msg}")));
            }

            let data = sys::mj_makeData(model);
            if data.is_null() {
                sys::mj_deleteModel(model);
                sys::mj_deleteSpec(spec);
                sys::actua_mj_vfs_destroy(vfs);
                return Err(KernelError::Compile(
                    "mj_makeData returned null".to_string(),
                ));
            }

            let mut kernel = Self {
                spec,
                model,
                data,
                vfs,
                scene,
                next_handle: 1,
                body_name_to_handle: HashMap::new(),
                body_handle_to_name: HashMap::new(),
                body_handle_to_id: HashMap::new(),
                body_id_to_name: Vec::new(),
                geom_name_to_handle: HashMap::new(),
                geom_handle_to_name: HashMap::new(),
                geom_handle_to_id: HashMap::new(),
                geom_id_to_name: Vec::new(),
                joint_name_to_handle: HashMap::new(),
                joint_handle_to_name: HashMap::new(),
                joint_handle_to_id: HashMap::new(),
                act_name_to_handle: HashMap::new(),
                act_handle_to_name: HashMap::new(),
                act_handle_to_id: HashMap::new(),
                eq_name_to_handle: HashMap::new(),
                eq_handle_to_name: HashMap::new(),
                eq_handle_to_id: HashMap::new(),
                baseline_geom_friction: Vec::new(),
                baseline_body_mass: Vec::new(),
                baseline_body_inertia: Vec::new(),
                model_params_dirty: false,
                robot_keyframes,
                home_qpos: Vec::new(),
                home_ctrl: Vec::new(),
                cached_render_meshes: OnceLock::new(),
                cached_render_geoms: OnceLock::new(),
            };
            kernel.rebuild_name_tables();
            kernel.capture_baseline_model_params();
            Ok(kernel)
        }
    }

    fn alloc_handle(&mut self) -> EntityHandle {
        let h = EntityHandle(self.next_handle);
        self.next_handle += 1;
        h
    }

    fn rebuild_name_tables(&mut self) {
        self.cached_render_meshes = OnceLock::new();
        self.cached_render_geoms = OnceLock::new();
        unsafe {
            let nbody = sys::actua_mj_model_nbody(self.model) as usize;
            self.body_id_to_name = Vec::with_capacity(nbody);
            self.body_handle_to_id.clear();
            for id in 0..nbody {
                let ptr = sys::mj_id2name(self.model, sys::mjOBJ_BODY, id as i32);
                let name = if ptr.is_null() {
                    format!("body_{id}")
                } else {
                    CStr::from_ptr(ptr).to_string_lossy().into_owned()
                };
                let handle = if let Some(&h) = self.body_name_to_handle.get(&name) {
                    h
                } else {
                    let h = self.alloc_handle();
                    self.body_name_to_handle.insert(name.clone(), h);
                    self.body_handle_to_name.insert(h, name.clone());
                    h
                };
                self.body_handle_to_id.insert(handle, id as i32);
                self.body_id_to_name.push(name);
            }

            let ngeom = sys::actua_mj_model_ngeom(self.model) as usize;
            self.geom_id_to_name = Vec::with_capacity(ngeom);
            self.geom_handle_to_id.clear();
            for id in 0..ngeom {
                let ptr = sys::mj_id2name(self.model, sys::mjOBJ_GEOM, id as i32);
                let name = if ptr.is_null() {
                    format!("geom_{id}")
                } else {
                    CStr::from_ptr(ptr).to_string_lossy().into_owned()
                };
                let handle = if let Some(&h) = self.geom_name_to_handle.get(&name) {
                    h
                } else {
                    let h = self.alloc_handle();
                    self.geom_name_to_handle.insert(name.clone(), h);
                    self.geom_handle_to_name.insert(h, name.clone());
                    h
                };
                self.geom_handle_to_id.insert(handle, id as i32);
                self.geom_id_to_name.push(name);
            }

            let njnt = sys::actua_mj_model_njnt(self.model) as usize;
            self.joint_handle_to_id.clear();
            for id in 0..njnt {
                let ptr = sys::mj_id2name(self.model, sys::mjOBJ_JOINT, id as i32);
                if ptr.is_null() {
                    continue;
                }
                let name = CStr::from_ptr(ptr).to_string_lossy().into_owned();
                let handle = if let Some(&h) = self.joint_name_to_handle.get(&name) {
                    h
                } else {
                    let h = self.alloc_handle();
                    self.joint_name_to_handle.insert(name.clone(), h);
                    self.joint_handle_to_name.insert(h, name.clone());
                    h
                };
                self.joint_handle_to_id.insert(handle, id as i32);
            }

            let nu = sys::actua_mj_model_nu(self.model) as usize;
            self.act_handle_to_id.clear();
            for id in 0..nu {
                let ptr = sys::mj_id2name(self.model, sys::mjOBJ_ACTUATOR, id as i32);
                if ptr.is_null() {
                    continue;
                }
                let name = CStr::from_ptr(ptr).to_string_lossy().into_owned();
                let handle = if let Some(&h) = self.act_name_to_handle.get(&name) {
                    h
                } else {
                    let h = self.alloc_handle();
                    self.act_name_to_handle.insert(name.clone(), h);
                    self.act_handle_to_name.insert(h, name.clone());
                    h
                };
                self.act_handle_to_id.insert(handle, id as i32);
            }

            let neq = sys::actua_mj_model_neq(self.model) as usize;
            self.eq_handle_to_id.clear();
            for id in 0..neq {
                let ptr = sys::mj_id2name(self.model, sys::mjOBJ_EQUALITY, id as i32);
                let name = if ptr.is_null() {
                    format!("eq_{id}")
                } else {
                    CStr::from_ptr(ptr).to_string_lossy().into_owned()
                };
                let handle = if let Some(&h) = self.eq_name_to_handle.get(&name) {
                    h
                } else {
                    let h = self.alloc_handle();
                    self.eq_name_to_handle.insert(name.clone(), h);
                    self.eq_handle_to_name.insert(h, name.clone());
                    h
                };
                self.eq_handle_to_id.insert(handle, id as i32);
            }
        }
    }

    fn capture_baseline_model_params(&mut self) {
        unsafe {
            let ngeom = sys::actua_mj_model_ngeom(self.model).max(0) as usize;
            let nbody = sys::actua_mj_model_nbody(self.model).max(0) as usize;
            self.baseline_geom_friction = if ngeom > 0 {
                std::slice::from_raw_parts(sys::actua_mj_model_geom_friction(self.model), ngeom * 3)
                    .to_vec()
            } else {
                Vec::new()
            };
            self.baseline_body_mass = if nbody > 0 {
                std::slice::from_raw_parts(sys::actua_mj_model_body_mass(self.model), nbody)
                    .to_vec()
            } else {
                Vec::new()
            };
            self.baseline_body_inertia = if nbody > 0 {
                std::slice::from_raw_parts(sys::actua_mj_model_body_inertia(self.model), nbody * 3)
                    .to_vec()
            } else {
                Vec::new()
            };
            self.model_params_dirty = false;
        }
    }

    /// Resolve `(qpos_adr, dof_adr)` for a 1-DOF hinge/slide joint (zero-alloc hot-path lookup).
    pub fn resolve_joint_qpos_dof(&self, name: &str) -> Option<(usize, usize)> {
        let cname = CString::new(name).ok()?;
        let id = unsafe { sys::mj_name2id(self.model, sys::mjOBJ_JOINT, cname.as_ptr()) };
        if id < 0 {
            return None;
        }
        unsafe {
            let qadr = *sys::actua_mj_model_jnt_qposadr(self.model).add(id as usize);
            let dadr = *sys::actua_mj_model_jnt_dofadr(self.model).add(id as usize);
            if qadr >= 0 && dadr >= 0 {
                Some((qadr as usize, dadr as usize))
            } else {
                None
            }
        }
    }

    /// Resolve raw MuJoCo site ID for zero-alloc hot-path `read_site_pose_fast`.
    pub fn resolve_site_id(&self, name: &str) -> Option<usize> {
        let cname = CString::new(name).ok()?;
        let id = unsafe { sys::mj_name2id(self.model, sys::mjOBJ_SITE, cname.as_ptr()) };
        if id >= 0 {
            Some(id as usize)
        } else {
            None
        }
    }

    /// Number of sites in the compiled MuJoCo model.
    #[inline]
    pub fn nsite(&self) -> usize {
        unsafe { sys::actua_mj_model_nsite(self.model).max(0) as usize }
    }

    /// Zero-alloc, bounds-checked read of `(qpos, qvel, qfrc_actuator)` for a pre-resolved 1-DOF joint.
    ///
    /// Returns `None` if `qadr >= self.nq()`, `dadr >= self.nv()`, or underlying data pointers are null.
    #[inline]
    pub fn read_joint_fast(&self, qadr: usize, dadr: usize) -> Option<(f64, f64, f64)> {
        if qadr >= self.nq() || dadr >= self.nv() {
            return None;
        }
        unsafe {
            let qpos_ptr = sys::actua_mj_data_qpos(self.data);
            let qvel_ptr = sys::actua_mj_data_qvel(self.data);
            let qfrc_ptr = sys::actua_mj_data_qfrc_actuator(self.data);
            if qpos_ptr.is_null() || qvel_ptr.is_null() || qfrc_ptr.is_null() {
                return None;
            }
            let q = *qpos_ptr.add(qadr);
            let v = *qvel_ptr.add(dadr);
            let f = *qfrc_ptr.add(dadr);
            Some((q, v, f))
        }
    }

    /// Zero-alloc, bounds-checked read of `[x, y, z, qw, qx, qy, qz]` for a pre-resolved MuJoCo site ID.
    ///
    /// Returns `None` if `site_id >= self.nsite()`, arithmetic overflows, or data pointers are null.
    #[inline]
    pub fn read_site_pose_fast(&self, site_id: usize) -> Option<[f64; 7]> {
        if site_id >= self.nsite() {
            return None;
        }
        let xpos_off = site_id.checked_mul(3)?;
        let _ = xpos_off.checked_add(2)?;
        let xmat_off = site_id.checked_mul(9)?;
        let _ = xmat_off.checked_add(8)?;
        unsafe {
            let xpos = sys::actua_mj_data_site_xpos(self.data);
            let xmat = sys::actua_mj_data_site_xmat(self.data);
            if xpos.is_null() || xmat.is_null() {
                return None;
            }
            let m = std::slice::from_raw_parts(xmat.add(xmat_off), 9);
            let q = xmat_row_major_to_quat_wxyz(m);
            Some([
                *xpos.add(xpos_off),
                *xpos.add(xpos_off + 1),
                *xpos.add(xpos_off + 2),
                q[0],
                q[1],
                q[2],
                q[3],
            ])
        }
    }

    fn to_mjcf_xml_with_initial_cap(&self, initial_cap: usize) -> Result<String, KernelError> {
        const MAX_XML_BYTES: usize = 64 * 1024 * 1024;
        unsafe {
            let mut cap = initial_cap.max(64);
            let mut err_buf = [0 as c_char; 1024];
            for _ in 0..4 {
                let mut xml_buf = vec![0 as c_char; cap];
                let rc = sys::mj_saveXMLString(
                    self.spec,
                    xml_buf.as_mut_ptr(),
                    xml_buf.len() as i32,
                    err_buf.as_mut_ptr(),
                    err_buf.len() as i32,
                );
                if rc == 0 {
                    return Ok(CStr::from_ptr(xml_buf.as_ptr())
                        .to_string_lossy()
                        .into_owned());
                }
                if rc > 0 {
                    let needed = (rc as usize).saturating_add(1);
                    if needed > MAX_XML_BYTES {
                        return Err(KernelError::Backend(format!(
                            "mj_saveXMLString required buffer {needed} exceeds limit {MAX_XML_BYTES}"
                        )));
                    }
                    cap = needed.max(cap.saturating_mul(2));
                    continue;
                }
                let msg = CStr::from_ptr(err_buf.as_ptr())
                    .to_string_lossy()
                    .into_owned();
                return Err(KernelError::Backend(format!("mj_saveXMLString: {msg}")));
            }
            Err(KernelError::Backend(
                "mj_saveXMLString did not fit after buffer retries".to_string(),
            ))
        }
    }

    fn capture_home_state(&mut self) {
        unsafe {
            let nq = self.nq();
            let nu = self.nu();
            self.home_qpos = if nq > 0 {
                std::slice::from_raw_parts(sys::actua_mj_data_qpos(self.data), nq).to_vec()
            } else {
                Vec::new()
            };
            self.home_ctrl = if nu > 0 {
                std::slice::from_raw_parts(sys::actua_mj_data_ctrl(self.data), nu).to_vec()
            } else {
                Vec::new()
            };
        }
    }

    /// Reset `mjData` cleanly to the captured home keyframe (`qpos`, `ctrl`, zero `qvel`, `mj_forward`).
    pub fn reset_to_home(&mut self) -> Result<(), KernelError> {
        unsafe {
            sys::mj_resetData(self.model, self.data);
            let nq = self.nq();
            if self.home_qpos.len() == nq && nq > 0 {
                let dst = std::slice::from_raw_parts_mut(sys::actua_mj_data_qpos(self.data), nq);
                dst.copy_from_slice(&self.home_qpos);
            }
            let nu = self.nu();
            if self.home_ctrl.len() == nu && nu > 0 {
                let dst = std::slice::from_raw_parts_mut(sys::actua_mj_data_ctrl(self.data), nu);
                dst.copy_from_slice(&self.home_ctrl);
            }
        }
        self.forward()
    }

    /// Exact signed distance between two geoms via MuJoCo `mj_geomDistance`.
    pub fn geom_distance(&mut self, geom1: i32, geom2: i32, distmax: f64) -> (f64, [f64; 6]) {
        let mut fromto = [0.0f64; 6];
        let d = unsafe {
            sys::actua_mj_geom_distance(
                self.model,
                self.data,
                geom1,
                geom2,
                distmax,
                fromto.as_mut_ptr(),
            )
        };
        (d, fromto)
    }

    /// Number of keyframes in the compiled MuJoCo model.
    pub fn nkey(&self) -> usize {
        unsafe { sys::actua_mj_model_nkey(self.model).max(0) as usize }
    }

    /// Apply dynamic N-DoF joint (or actuator/tendon) targets with finite checks and limit clamping.
    ///
    /// Returns the list of `(actuator_or_joint_name, clamped_value)` pairs applied.
    pub fn set_joint_targets(
        &mut self,
        targets: &std::collections::BTreeMap<String, f64>,
    ) -> Result<Vec<(String, f64)>, KernelError> {
        let jstates = self.joint_states();
        let astates = self.actuator_states();
        let mut applied = Vec::new();

        for (raw_name, &raw_val) in targets {
            if !raw_val.is_finite() {
                return Err(KernelError::Backend(format!(
                    "non-finite target value for '{raw_name}': {raw_val}"
                )));
            }

            // 1. Try matching a scalar hinge/slide joint (exact name or unprefixed suffix)
            let matched_joint = jstates.iter().find(|j| j.name == *raw_name).or_else(|| {
                let suffix = format!(".{raw_name}");
                jstates.iter().find(|j| j.name.ends_with(&suffix))
            });

            if let Some(js) = matched_joint {
                let mut val = raw_val;
                if js.limited && js.range[1] > js.range[0] {
                    val = val.clamp(js.range[0], js.range[1]);
                }
                if let Some(act) = astates.iter().find(|a| a.joint == js.name) {
                    if act.ctrl_limited && act.ctrl_range[1] > act.ctrl_range[0] {
                        val = val.clamp(act.ctrl_range[0], act.ctrl_range[1]);
                    }
                    if let Some(ah) = self.resolve_actuator(&act.name) {
                        self.apply_perturbation(&Perturbation::SetControl {
                            actuator: ah,
                            value: val,
                        })?;
                        applied.push((act.name.clone(), val));
                        continue;
                    }
                }
                // Unactuated joint: apply directly to qpos
                if let Some(jh) = self.resolve_joint(&js.name) {
                    self.apply_perturbation(&Perturbation::SetJointQpos {
                        joint: jh,
                        value: val,
                    })?;
                    applied.push((js.name.clone(), val));
                }
                continue;
            }

            // 2. Try matching an actuator directly by name or tendon name (e.g. Panda `actuator8` / `split`)
            let matched_act = astates
                .iter()
                .find(|a| a.name == *raw_name || a.tendon.as_deref() == Some(raw_name.as_str()))
                .or_else(|| {
                    let suffix = format!(".{raw_name}");
                    astates.iter().find(|a| {
                        a.name.ends_with(&suffix)
                            || a.tendon.as_deref().is_some_and(|t| t.ends_with(&suffix))
                    })
                });

            if let Some(act) = matched_act {
                let mut val = raw_val;
                if act.ctrl_limited && act.ctrl_range[1] > act.ctrl_range[0] {
                    val = val.clamp(act.ctrl_range[0], act.ctrl_range[1]);
                }
                if let Some(ah) = self.resolve_actuator(&act.name) {
                    self.apply_perturbation(&Perturbation::SetControl {
                        actuator: ah,
                        value: val,
                    })?;
                    applied.push((act.name.clone(), val));
                }
            }
        }
        Ok(applied)
    }

    fn apply_initial_velocities_and_joints(&mut self) -> Result<(), KernelError> {
        let updates: Vec<(EntityHandle, [f64; 3], [f64; 3])> = self
            .scene
            .entities
            .iter()
            .filter(|e| {
                !e.is_static && (e.initial_vel != [0.0; 3] || e.initial_ang_vel != [0.0; 3])
            })
            .filter_map(|e| {
                self.resolve_body(&e.name)
                    .map(|h| (h, e.initial_vel, e.initial_ang_vel))
            })
            .collect();

        for (body, lin_vel, ang_vel) in updates {
            self.apply_perturbation(&Perturbation::SetBodyVelocity {
                body,
                lin_vel,
                ang_vel,
            })?;
        }

        // Build lookup from full joint name -> bound actuator name (handles native actuator names
        // such as Panda's `panda.actuator1` -> `panda.joint1` and SO-ARM100's `so100.Rotation` -> `so100.Rotation`).
        let joint_to_actuator: HashMap<String, String> = self
            .actuator_states()
            .into_iter()
            .filter(|a| !a.joint.is_empty())
            .map(|a| (a.joint, a.name))
            .collect();

        // G5: Apply native `<keyframe name="home">` (both `qpos` and `ctrl`!) or explicit pose overrides
        // so real robots (Panda, SO-ARM100, UR5e) start in rock-steady static equilibrium with zero arm fling.
        struct RobotInitPose {
            name: String,
            pose_name: Option<String>,
            overrides: Vec<(String, f64)>,
        }
        let robot_inits: Vec<RobotInitPose> = self
            .scene
            .entities
            .iter()
            .filter_map(|e| {
                let r = e.robot.as_ref()?;
                let overrides: Vec<(String, f64)> = r
                    .initial_qpos
                    .iter()
                    .map(|(k, &v)| (k.clone(), v))
                    .collect();
                Some(RobotInitPose {
                    name: e.name.clone(),
                    pose_name: r.initial_pose_name.clone(),
                    overrides,
                })
            })
            .collect();

        for RobotInitPose {
            name: rname,
            pose_name,
            overrides,
        } in robot_inits
        {
            let mut explicit_ctrl_acts: std::collections::HashSet<String> =
                std::collections::HashSet::new();
            let mut targets: HashMap<String, f64> = HashMap::new();

            // Check native `<keyframe>` extracted from the robot's XML first (e.g. "home" or requested name)
            let requested_key = pose_name.as_deref().unwrap_or("home");
            let native_kf = self
                .robot_keyframes
                .get(&rname)
                .and_then(|kfs| kfs.get(requested_key))
                .cloned();

            if let Some(kf) = native_kf {
                for (local_j, q) in kf.joint_qpos {
                    targets.insert(local_j, q);
                }
                for (local_a, c_val) in kf.actuator_ctrl {
                    let full_a = format!("{rname}.{local_a}");
                    if let Some(a_handle) = self
                        .resolve_actuator(&full_a)
                        .or_else(|| self.resolve_actuator(&local_a))
                    {
                        let _ = self.apply_perturbation(&Perturbation::SetControl {
                            actuator: a_handle,
                            value: c_val,
                        });
                        explicit_ctrl_acts.insert(full_a);
                        explicit_ctrl_acts.insert(local_a);
                    }
                }
            } else if pose_name.as_deref() == Some("home") {
                for (j, q) in robot::default_home_pose() {
                    targets.insert(j.to_string(), q);
                }
            }

            let mut override_keys: std::collections::HashSet<String> =
                std::collections::HashSet::new();
            for (j, q) in overrides {
                override_keys.insert(j.clone());
                targets.insert(j, q);
            }

            let mut sorted_targets: Vec<(String, f64)> = targets.into_iter().collect();
            sorted_targets.sort_by(|a, b| a.0.cmp(&b.0));

            for (local_j, q_val) in sorted_targets {
                let full_j = format!("{rname}.{local_j}");
                if let Some(j_handle) = self
                    .resolve_joint(&full_j)
                    .or_else(|| self.resolve_joint(&local_j))
                {
                    let _ = self.apply_perturbation(&Perturbation::SetJointQpos {
                        joint: j_handle,
                        value: q_val,
                    });
                    // Sync bound actuator ctrl unless keyframe already provided an explicit ctrl
                    // (explicit per-joint overrides always update ctrl too).
                    let bound_act_name = joint_to_actuator
                        .get(&full_j)
                        .or_else(|| joint_to_actuator.get(&local_j))
                        .cloned();
                    let is_override = override_keys.contains(&local_j);
                    if let Some(aname) = bound_act_name {
                        if is_override || !explicit_ctrl_acts.contains(&aname) {
                            if let Some(a_handle) = self.resolve_actuator(&aname) {
                                let _ = self.apply_perturbation(&Perturbation::SetControl {
                                    actuator: a_handle,
                                    value: q_val,
                                });
                            }
                        }
                    } else if let Some(a_handle) = self
                        .resolve_actuator(&full_j)
                        .or_else(|| self.resolve_actuator(&local_j))
                    {
                        if is_override || !explicit_ctrl_acts.contains(&full_j) {
                            let _ = self.apply_perturbation(&Perturbation::SetControl {
                                actuator: a_handle,
                                value: q_val,
                            });
                        }
                    }
                }
            }
        }
        Ok(())
    }

    fn body_free_joint_addrs(&self, body_id: i32) -> Option<(usize, usize)> {
        unsafe {
            let nbody = sys::actua_mj_model_nbody(self.model);
            if body_id < 0 || body_id >= nbody {
                return None;
            }
            let jntnum = *sys::actua_mj_model_body_jntnum(self.model).add(body_id as usize);
            if jntnum <= 0 {
                return None;
            }
            let jntadr = *sys::actua_mj_model_body_jntadr(self.model).add(body_id as usize);
            let jtype = *sys::actua_mj_model_jnt_type(self.model).add(jntadr as usize);
            if jtype != sys::mjJNT_FREE {
                return None;
            }
            let qpos_adr = *sys::actua_mj_model_jnt_qposadr(self.model).add(jntadr as usize);
            let dof_adr = *sys::actua_mj_model_jnt_dofadr(self.model).add(jntadr as usize);
            Some((qpos_adr as usize, dof_adr as usize))
        }
    }
}

impl SimKernel for MuJoCoKernel {
    fn provenance(&self) -> KernelProvenance {
        let ver = sys::mujoco_version_string();
        let platform_tag = format!(
            "{}-{}-mj{}",
            std::env::consts::OS,
            std::env::consts::ARCH,
            ver
        );
        let mut h = Sha256::new();
        h.update(b"actua-mj-abi-v1:");
        h.update(platform_tag.as_bytes());
        KernelProvenance {
            engine: "mujoco".to_string(),
            version: ver,
            platform_tag,
            abi_hash: h.finalize().into(),
        }
    }

    fn step(&mut self) -> Result<(), KernelError> {
        unsafe {
            sys::mj_step(self.model, self.data);
        }
        if self.has_non_finite_state() {
            return Err(KernelError::Diverged(
                "non-finite values in qpos/qvel/qacc after mj_step".to_string(),
            ));
        }
        Ok(())
    }

    fn forward(&mut self) -> Result<(), KernelError> {
        unsafe {
            sys::mj_forward(self.model, self.data);
            sys::mj_camlight(self.model, self.data);
            sys::mj_energyPos(self.model, self.data);
            sys::mj_energyVel(self.model, self.data);
        }
        Ok(())
    }

    fn sim_time(&self) -> f64 {
        unsafe { sys::actua_mj_data_time(self.data) }
    }

    fn dt(&self) -> f64 {
        unsafe { sys::actua_mj_model_timestep(self.model) }
    }

    fn nq(&self) -> usize {
        unsafe { sys::actua_mj_model_nq(self.model) as usize }
    }

    fn nv(&self) -> usize {
        unsafe { sys::actua_mj_model_nv(self.model) as usize }
    }

    fn nbody(&self) -> usize {
        unsafe { sys::actua_mj_model_nbody(self.model) as usize }
    }

    fn ngeom(&self) -> usize {
        unsafe { sys::actua_mj_model_ngeom(self.model) as usize }
    }

    fn nu(&self) -> usize {
        unsafe { sys::actua_mj_model_nu(self.model) as usize }
    }

    fn resolve_body(&self, name: &str) -> Option<EntityHandle> {
        self.body_name_to_handle.get(name).copied()
    }

    fn resolve_geom(&self, name: &str) -> Option<EntityHandle> {
        self.geom_name_to_handle
            .get(name)
            .or_else(|| self.geom_name_to_handle.get(&format!("{name}_geom")))
            .copied()
    }

    fn resolve_joint(&self, name: &str) -> Option<EntityHandle> {
        self.joint_name_to_handle.get(name).copied()
    }

    fn resolve_actuator(&self, name: &str) -> Option<EntityHandle> {
        self.act_name_to_handle
            .get(name)
            .or_else(|| self.act_name_to_handle.get(&format!("{name}_act")))
            .copied()
    }

    fn resolve_equality(&self, name: &str) -> Option<EntityHandle> {
        self.eq_name_to_handle.get(name).copied()
    }

    fn reset_model_params(&mut self, _baseline: &SceneSpec) -> Result<(), KernelError> {
        if !self.model_params_dirty {
            return Ok(());
        }
        unsafe {
            let ngeom = sys::actua_mj_model_ngeom(self.model).max(0) as usize;
            let nbody = sys::actua_mj_model_nbody(self.model).max(0) as usize;
            if ngeom > 0 && self.baseline_geom_friction.len() == ngeom * 3 {
                let dst = std::slice::from_raw_parts_mut(
                    sys::actua_mj_model_geom_friction(self.model),
                    ngeom * 3,
                );
                dst.copy_from_slice(&self.baseline_geom_friction);
            }
            let mut mass_changed = false;
            if nbody > 0 && self.baseline_body_mass.len() == nbody {
                let dst = std::slice::from_raw_parts_mut(
                    sys::actua_mj_model_body_mass(self.model),
                    nbody,
                );
                if dst != self.baseline_body_mass.as_slice() {
                    dst.copy_from_slice(&self.baseline_body_mass);
                    mass_changed = true;
                }
            }
            if nbody > 0 && self.baseline_body_inertia.len() == nbody * 3 {
                let dst = std::slice::from_raw_parts_mut(
                    sys::actua_mj_model_body_inertia(self.model),
                    nbody * 3,
                );
                if dst != self.baseline_body_inertia.as_slice() {
                    dst.copy_from_slice(&self.baseline_body_inertia);
                    mass_changed = true;
                }
            }
            if mass_changed {
                let sig = sys::mjSTATE_INTEGRATION;
                let len = sys::mj_stateSize(self.model, sig).max(0) as usize;
                let mut saved = vec![0.0f64; len];
                sys::mj_getState(self.model, self.data, saved.as_mut_ptr(), sig);
                sys::mj_setConst(self.model, self.data);
                sys::mj_setState(self.model, self.data, saved.as_ptr(), sig);
                sys::mj_forward(self.model, self.data);
            }
            self.model_params_dirty = false;
        }
        Ok(())
    }

    #[inline]
    fn apply_perturbation(&mut self, perturbation: &Perturbation) -> Result<(), KernelError> {
        match perturbation {
            Perturbation::ApplyWrench {
                body,
                force,
                torque,
            } => {
                let &bid = self
                    .body_handle_to_id
                    .get(body)
                    .ok_or_else(|| KernelError::InvalidHandle(format!("body {body:?}")))?;
                unsafe {
                    let base = sys::actua_mj_data_xfrc_applied(self.data).add((bid as usize) * 6);
                    *base.add(0) = force[0];
                    *base.add(1) = force[1];
                    *base.add(2) = force[2];
                    *base.add(3) = torque[0];
                    *base.add(4) = torque[1];
                    *base.add(5) = torque[2];
                }
            }
            Perturbation::ClearWrench { body } => {
                let &bid = self
                    .body_handle_to_id
                    .get(body)
                    .ok_or_else(|| KernelError::InvalidHandle(format!("body {body:?}")))?;
                unsafe {
                    let base = sys::actua_mj_data_xfrc_applied(self.data).add((bid as usize) * 6);
                    for i in 0..6 {
                        *base.add(i) = 0.0;
                    }
                }
            }
            Perturbation::SetGeomFriction { geom, friction } => {
                let &gid = self
                    .geom_handle_to_id
                    .get(geom)
                    .ok_or_else(|| KernelError::InvalidHandle(format!("geom {geom:?}")))?;
                unsafe {
                    let base =
                        sys::actua_mj_model_geom_friction(self.model).add((gid as usize) * 3);
                    *base.add(0) = friction[0];
                    *base.add(1) = friction[1];
                    *base.add(2) = friction[2];
                }
                self.model_params_dirty = true;
            }
            Perturbation::SetBodyMass { body, mass_kg } => {
                if !mass_kg.is_finite() || *mass_kg <= 0.0 {
                    return Err(KernelError::Backend(format!(
                        "invalid mass perturbation: {mass_kg}"
                    )));
                }
                let &bid = self
                    .body_handle_to_id
                    .get(body)
                    .ok_or_else(|| KernelError::InvalidHandle(format!("body {body:?}")))?;
                unsafe {
                    let sig = sys::mjSTATE_INTEGRATION;
                    let len = sys::mj_stateSize(self.model, sig).max(0) as usize;
                    let mut saved = vec![0.0f64; len];
                    sys::mj_getState(self.model, self.data, saved.as_mut_ptr(), sig);

                    let mass_ptr = sys::actua_mj_model_body_mass(self.model).add(bid as usize);
                    let old_mass = *mass_ptr;
                    let scale = if old_mass > 1e-12 {
                        *mass_kg / old_mass
                    } else {
                        1.0
                    };
                    *mass_ptr = *mass_kg;
                    let inert_ptr =
                        sys::actua_mj_model_body_inertia(self.model).add((bid as usize) * 3);
                    *inert_ptr.add(0) *= scale;
                    *inert_ptr.add(1) *= scale;
                    *inert_ptr.add(2) *= scale;
                    sys::mj_setConst(self.model, self.data);
                    sys::mj_setState(self.model, self.data, saved.as_ptr(), sig);
                    sys::mj_forward(self.model, self.data);
                }
                self.model_params_dirty = true;
            }
            Perturbation::SetBodyPose { body, pos, quat } => {
                if !pos.iter().all(|c| c.is_finite()) {
                    return Err(KernelError::Backend(format!(
                        "invalid non-finite body position: {pos:?}"
                    )));
                }
                let unit_quat = actua_kernel::validate_and_normalize_quat(*quat)
                    .map_err(KernelError::Backend)?;
                let &bid = self
                    .body_handle_to_id
                    .get(body)
                    .ok_or_else(|| KernelError::InvalidHandle(format!("body {body:?}")))?;
                let (qpos_adr, _) = self.body_free_joint_addrs(bid).ok_or_else(|| {
                    KernelError::InvalidHandle(format!("body {bid} has no free joint"))
                })?;
                unsafe {
                    let qpos = sys::actua_mj_data_qpos(self.data).add(qpos_adr);
                    *qpos.add(0) = pos[0];
                    *qpos.add(1) = pos[1];
                    *qpos.add(2) = pos[2];
                    *qpos.add(3) = unit_quat[0];
                    *qpos.add(4) = unit_quat[1];
                    *qpos.add(5) = unit_quat[2];
                    *qpos.add(6) = unit_quat[3];
                    sys::mj_kinematics(self.model, self.data);
                }
            }
            Perturbation::SetBodyVelocity {
                body,
                lin_vel,
                ang_vel,
            } => {
                let &bid = self
                    .body_handle_to_id
                    .get(body)
                    .ok_or_else(|| KernelError::InvalidHandle(format!("body {body:?}")))?;
                let (_, dof_adr) = self.body_free_joint_addrs(bid).ok_or_else(|| {
                    KernelError::InvalidHandle(format!("body {bid} has no free joint"))
                })?;
                unsafe {
                    let qvel = sys::actua_mj_data_qvel(self.data).add(dof_adr);
                    *qvel.add(0) = lin_vel[0];
                    *qvel.add(1) = lin_vel[1];
                    *qvel.add(2) = lin_vel[2];
                    *qvel.add(3) = ang_vel[0];
                    *qvel.add(4) = ang_vel[1];
                    *qvel.add(5) = ang_vel[2];
                }
            }
            Perturbation::SetEqualityActive { equality, active } => {
                let &eq_id = self
                    .eq_handle_to_id
                    .get(equality)
                    .ok_or_else(|| KernelError::InvalidHandle(format!("equality {equality:?}")))?;
                unsafe {
                    let ok = sys::actua_mj_data_set_eq_active(
                        self.data,
                        self.model,
                        eq_id,
                        i32::from(*active),
                    );
                    if ok == 0 {
                        return Err(KernelError::InvalidHandle(format!("equality {equality:?}")));
                    }
                }
            }
            Perturbation::SetControl { actuator, value } => {
                let &aid = self
                    .act_handle_to_id
                    .get(actuator)
                    .ok_or_else(|| KernelError::InvalidHandle(format!("actuator {actuator:?}")))?;
                unsafe {
                    *sys::actua_mj_data_ctrl(self.data).add(aid as usize) = *value;
                }
            }
            Perturbation::SetJointQpos { joint, value } => {
                if !value.is_finite() {
                    return Err(KernelError::Backend(format!(
                        "non-finite joint qpos value: {value}"
                    )));
                }
                let &jid = self
                    .joint_handle_to_id
                    .get(joint)
                    .ok_or_else(|| KernelError::InvalidHandle(format!("joint {joint:?}")))?;
                unsafe {
                    let jtype = *sys::actua_mj_model_jnt_type(self.model).add(jid as usize);
                    if jtype != sys::mjJNT_HINGE && jtype != sys::mjJNT_SLIDE {
                        return Err(KernelError::InvalidHandle(format!(
                            "joint {jid} is not a 1-DOF hinge/slide joint"
                        )));
                    }
                    let qadr = *sys::actua_mj_model_jnt_qposadr(self.model).add(jid as usize);
                    let dadr = *sys::actua_mj_model_jnt_dofadr(self.model).add(jid as usize);
                    *sys::actua_mj_data_qpos(self.data).add(qadr as usize) = *value;
                    *sys::actua_mj_data_qvel(self.data).add(dadr as usize) = 0.0;
                    sys::mj_kinematics(self.model, self.data);
                    sys::mj_camlight(self.model, self.data);
                }
            }
        }
        Ok(())
    }

    fn apply_structural_edit(&mut self, op: StructuralOp) -> Result<(), KernelError> {
        // Phase 1: Validate all arguments and primitives BEFORE mutating spec or scene.
        enum ValidatedOp {
            AddEntity {
                entity: Box<actua_kernel::EntitySpec>,
                bname: CString,
                jname: Option<CString>,
                gname: CString,
                gtype: i32,
                size: [f64; 3],
                friction: [f64; 3],
            },
            RemoveEntity {
                name: String,
                cname: CString,
            },
            UpdateGeomSize {
                gname: String,
                cname: CString,
                size: [f64; 3],
            },
        }

        let validated = match op {
            StructuralOp::AddEntity(entity) => {
                if entity.name.is_empty() || entity.name == "world" {
                    return Err(KernelError::Recompile(format!(
                        "invalid entity name '{}'",
                        entity.name
                    )));
                }
                if self.body_name_to_handle.contains_key(&entity.name) {
                    return Err(KernelError::Recompile(format!(
                        "body '{}' already exists",
                        entity.name
                    )));
                }
                if !entity.pose.pos.iter().all(|v| v.is_finite())
                    || !entity.pose.quat.iter().all(|v| v.is_finite())
                {
                    return Err(KernelError::Recompile(format!(
                        "body '{}' has non-finite pose",
                        entity.name
                    )));
                }
                if let Some(m) = entity.mass_override {
                    if !m.is_finite() || m <= 0.0 {
                        return Err(KernelError::Recompile(format!(
                            "body '{}' has invalid mass_override {m}",
                            entity.name
                        )));
                    }
                }
                let (gtype, size) = match entity.primitive {
                    GeometryPrimitive::Box { size } => {
                        if !size.iter().all(|v| v.is_finite() && *v > 0.0) {
                            return Err(KernelError::Recompile(format!(
                                "invalid box dimensions {:?}",
                                size
                            )));
                        }
                        (
                            sys::mjGEOM_BOX,
                            [size[0] * 0.5, size[1] * 0.5, size[2] * 0.5],
                        )
                    }
                    GeometryPrimitive::Sphere { radius } => {
                        if !radius.is_finite() || radius <= 0.0 {
                            return Err(KernelError::Recompile(format!(
                                "invalid sphere radius {radius}"
                            )));
                        }
                        (sys::mjGEOM_SPHERE, [radius, 0.0, 0.0])
                    }
                    GeometryPrimitive::Cylinder { radius, height } => {
                        if !radius.is_finite()
                            || radius <= 0.0
                            || !height.is_finite()
                            || height <= 0.0
                        {
                            return Err(KernelError::Recompile(format!(
                                "invalid cylinder dimensions radius={radius}, height={height}"
                            )));
                        }
                        (sys::mjGEOM_CYLINDER, [radius, height * 0.5, 0.0])
                    }
                    _ => {
                        return Err(KernelError::Recompile(
                            "structural AddEntity supports Box/Sphere/Cylinder primitives".into(),
                        ));
                    }
                };
                let bname = CString::new(entity.name.as_str())
                    .map_err(|e| KernelError::Recompile(e.to_string()))?;
                let jname = if !entity.is_static {
                    Some(
                        CString::new(format!("{}_free", entity.name))
                            .map_err(|e| KernelError::Recompile(e.to_string()))?,
                    )
                } else {
                    None
                };
                let gname = CString::new(format!("{}_geom", entity.name))
                    .map_err(|e| KernelError::Recompile(e.to_string()))?;
                let friction = [
                    entity.material.mu_slide,
                    entity.material.mu_spin,
                    entity.material.mu_roll,
                ];
                ValidatedOp::AddEntity {
                    entity,
                    bname,
                    jname,
                    gname,
                    gtype,
                    size,
                    friction,
                }
            }
            StructuralOp::RemoveEntity { name } => {
                if name.is_empty() || name == "world" {
                    return Err(KernelError::InvalidHandle(format!(
                        "cannot remove body '{name}'"
                    )));
                }
                let cname = CString::new(name.as_str())
                    .map_err(|e| KernelError::Recompile(e.to_string()))?;
                ValidatedOp::RemoveEntity { name, cname }
            }
            StructuralOp::UpdateGeomSize { name, size } => {
                if !size.iter().all(|v| v.is_finite() && *v >= 0.0) || size[0] <= 0.0 {
                    return Err(KernelError::Recompile(format!(
                        "invalid geom size {:?}",
                        size
                    )));
                }
                let gname = if name.ends_with("_geom") {
                    name
                } else {
                    format!("{name}_geom")
                };
                let cname = CString::new(gname.as_str())
                    .map_err(|e| KernelError::Recompile(e.to_string()))?;
                ValidatedOp::UpdateGeomSize { gname, cname, size }
            }
        };

        // Phase 2: Mutate an isolated copy of mjSpec so failures leave self.spec & self.scene intact.
        unsafe {
            let candidate_spec = sys::mj_copySpec(self.spec);
            if candidate_spec.is_null() {
                return Err(KernelError::Recompile("mj_copySpec returned null".into()));
            }

            let apply_res: Result<(), KernelError> = (|| match &validated {
                ValidatedOp::AddEntity {
                    entity,
                    bname,
                    jname,
                    gname,
                    gtype,
                    size,
                    friction,
                } => {
                    let world = sys::mjs_findBody(candidate_spec, c"world".as_ptr());
                    if world.is_null() {
                        return Err(KernelError::Recompile(
                            "world body not found in mjSpec".into(),
                        ));
                    }
                    let body = sys::mjs_addBody(world, ptr::null());
                    if body.is_null() {
                        return Err(KernelError::Recompile("mjs_addBody returned null".into()));
                    }
                    let body_elem = sys::actua_mjs_body_element(body);
                    if body_elem.is_null() {
                        return Err(KernelError::Recompile("body element was null".into()));
                    }
                    sys::mjs_setName(body_elem, bname.as_ptr());
                    sys::actua_mjs_body_set_pose(
                        body,
                        entity.pose.pos.as_ptr(),
                        entity.pose.quat.as_ptr(),
                    );

                    if let Some(jname) = jname {
                        let jnt = sys::mjs_addJoint(body, ptr::null());
                        if jnt.is_null() {
                            return Err(KernelError::Recompile(
                                "mjs_addJoint returned null".into(),
                            ));
                        }
                        let jnt_elem = sys::actua_mjs_joint_element(jnt);
                        if jnt_elem.is_null() {
                            return Err(KernelError::Recompile("joint element was null".into()));
                        }
                        sys::mjs_setName(jnt_elem, jname.as_ptr());
                        sys::actua_mjs_joint_set_type(jnt, sys::mjJNT_FREE);
                    }

                    let geom = sys::mjs_addGeom(body, ptr::null());
                    if geom.is_null() {
                        return Err(KernelError::Recompile("mjs_addGeom returned null".into()));
                    }
                    let geom_elem = sys::actua_mjs_geom_element(geom);
                    if geom_elem.is_null() {
                        return Err(KernelError::Recompile("geom element was null".into()));
                    }
                    sys::mjs_setName(geom_elem, gname.as_ptr());
                    sys::actua_mjs_geom_configure(
                        geom,
                        *gtype,
                        size.as_ptr(),
                        friction.as_ptr(),
                        entity.material.density_kg_m3,
                        entity.mass_override.unwrap_or(0.0),
                        entity.material.rgba.as_ptr(),
                    );
                    Ok(())
                }
                ValidatedOp::RemoveEntity { name, cname } => {
                    let body = sys::mjs_findBody(candidate_spec, cname.as_ptr());
                    if body.is_null() {
                        return Err(KernelError::InvalidHandle(format!("body '{name}'")));
                    }
                    let body_elem = sys::actua_mjs_body_element(body);
                    if body_elem.is_null() {
                        return Err(KernelError::Recompile(format!(
                            "body element for '{name}' was null"
                        )));
                    }
                    let rc = sys::mjs_delete(candidate_spec, body_elem);
                    if rc != 0 {
                        return Err(KernelError::Recompile(format!(
                            "mjs_delete failed for '{name}' (rc={rc})"
                        )));
                    }
                    Ok(())
                }
                ValidatedOp::UpdateGeomSize { gname, cname, size } => {
                    let elem =
                        sys::mjs_findElement(candidate_spec, sys::mjOBJ_GEOM, cname.as_ptr());
                    if elem.is_null() {
                        return Err(KernelError::InvalidHandle(format!("geom '{gname}'")));
                    }
                    let geom = sys::mjs_asGeom(elem);
                    if geom.is_null() {
                        return Err(KernelError::Recompile(format!(
                            "mjs_asGeom returned null for '{gname}'"
                        )));
                    }
                    sys::actua_mjs_geom_set_size(geom, size.as_ptr());
                    Ok(())
                }
            })();

            if let Err(e) = apply_res {
                sys::mj_deleteSpec(candidate_spec);
                return Err(e);
            }

            let rc = sys::mj_recompile(candidate_spec, self.vfs, self.model, self.data);
            if rc != 0 {
                let err_ptr = sys::mjs_getError(candidate_spec);
                let msg = if err_ptr.is_null() {
                    format!("mj_recompile returned {rc}")
                } else {
                    CStr::from_ptr(err_ptr).to_string_lossy().into_owned()
                };
                sys::mj_deleteSpec(candidate_spec);
                return Err(KernelError::Recompile(msg));
            }

            // Phase 3: Commit spec & scene only after mj_recompile succeeds.
            sys::mj_deleteSpec(self.spec);
            self.spec = candidate_spec;
        }

        match validated {
            ValidatedOp::AddEntity { entity, .. } => {
                self.scene.entities.push(*entity);
            }
            ValidatedOp::RemoveEntity { name, .. } => {
                self.scene.entities.retain(|e| e.name != name);
            }
            ValidatedOp::UpdateGeomSize { .. } => {}
        }

        self.rebuild_name_tables();
        self.capture_baseline_model_params();
        self.forward()?;
        Ok(())
    }

    fn capture_state(&self) -> Result<SimStateBlob, KernelError> {
        unsafe {
            let sig = sys::mjSTATE_INTEGRATION;
            let len = sys::mj_stateSize(self.model, sig) as usize;
            let mut buf = vec![0.0f64; len];
            sys::mj_getState(self.model, self.data, buf.as_mut_ptr(), sig);
            let mut bytes = Vec::with_capacity(len * 8);
            for v in buf {
                bytes.extend_from_slice(&v.to_le_bytes());
            }
            Ok(SimStateBlob { bytes })
        }
    }

    fn restore_state(&mut self, state: &SimStateBlob) -> Result<(), KernelError> {
        unsafe {
            let sig = sys::mjSTATE_INTEGRATION;
            let len = sys::mj_stateSize(self.model, sig) as usize;
            let expected = len * 8;
            if state.bytes.len() != expected {
                return Err(KernelError::StateSizeMismatch {
                    expected,
                    actual: state.bytes.len(),
                });
            }
            let mut buf = Vec::with_capacity(len);
            for chunk in state.bytes.chunks_exact(8) {
                buf.push(f64::from_le_bytes(chunk.try_into().unwrap()));
            }
            sys::mj_setState(self.model, self.data, buf.as_ptr(), sig);
            sys::mj_forward(self.model, self.data);
            sys::mj_energyPos(self.model, self.data);
            sys::mj_energyVel(self.model, self.data);
            Ok(())
        }
    }

    fn body_states(&self) -> Vec<BodyState> {
        let n = self.nbody();
        let mut out = Vec::with_capacity(n.saturating_sub(1));
        unsafe {
            let xpos = sys::actua_mj_data_xpos(self.data);
            let xquat = sys::actua_mj_data_xquat(self.data);
            let xipos = sys::actua_mj_data_xipos(self.data);
            let cvel = sys::actua_mj_data_cvel(self.data);
            let masses = sys::actua_mj_model_body_mass(self.model);

            for (id, body_name) in self.body_id_to_name.iter().enumerate().take(n).skip(1) {
                let name = body_name.clone();
                let pos = [
                    *xpos.add(id * 3),
                    *xpos.add(id * 3 + 1),
                    *xpos.add(id * 3 + 2),
                ];
                let quat = [
                    *xquat.add(id * 4),
                    *xquat.add(id * 4 + 1),
                    *xquat.add(id * 4 + 2),
                    *xquat.add(id * 4 + 3),
                ];
                let com = [
                    *xipos.add(id * 3),
                    *xipos.add(id * 3 + 1),
                    *xipos.add(id * 3 + 2),
                ];
                // MuJoCo cvel is [rot(3), lin(3)] in world-aligned CoM frame
                let ang_vel = [
                    *cvel.add(id * 6),
                    *cvel.add(id * 6 + 1),
                    *cvel.add(id * 6 + 2),
                ];
                let lin_vel = [
                    *cvel.add(id * 6 + 3),
                    *cvel.add(id * 6 + 4),
                    *cvel.add(id * 6 + 5),
                ];
                let dq = DQuat::from_xyzw(quat[1], quat[2], quat[3], quat[0]).normalize();
                let up_world = (dq * DVec3::Z).to_array();
                let mass_kg = *masses.add(id);

                out.push(BodyState {
                    name,
                    pos,
                    quat,
                    lin_vel,
                    ang_vel,
                    mass_kg,
                    com,
                    up_world,
                });
            }
        }
        out
    }

    fn body_state(&self, name: &str) -> Option<BodyState> {
        let handle = self.resolve_body(name)?;
        let &id = self.body_handle_to_id.get(&handle)?;
        if id <= 0 {
            return None;
        }
        self.body_states().into_iter().nth((id - 1) as usize)
    }

    fn contacts(&self) -> Vec<ContactRecord> {
        unsafe {
            let ncon = sys::actua_mj_data_ncon(self.data);
            let mut out = Vec::with_capacity(ncon.max(0) as usize);
            let mut raw = sys::ActuaMjContact::default();
            for i in 0..ncon {
                if sys::actua_mj_data_get_contact(self.model, self.data, i, &mut raw) == 0 {
                    continue;
                }
                let mut wrench = [0.0f64; 6];
                if raw.exclude == 0 {
                    sys::mj_contactForce(self.model, self.data, i, wrench.as_mut_ptr());
                }
                let (geom_a, body_a) = resolve_contact_endpoint_names(
                    raw.geom1,
                    raw.body1,
                    &self.geom_id_to_name,
                    &self.body_id_to_name,
                );
                let (geom_b, body_b) = resolve_contact_endpoint_names(
                    raw.geom2,
                    raw.body2,
                    &self.geom_id_to_name,
                    &self.body_id_to_name,
                );

                let normal_force_n = wrench[0].abs();
                let tangent_force_n = (wrench[1] * wrench[1] + wrench[2] * wrench[2]).sqrt();

                out.push(ContactRecord {
                    geom_a,
                    geom_b,
                    body_a,
                    body_b,
                    dist_m: raw.dist,
                    pos: raw.pos,
                    normal: raw.normal,
                    normal_force_n,
                    tangent_force_n,
                });
            }
            out
        }
    }

    fn energy(&self) -> EnergySnapshot {
        unsafe {
            sys::mj_energyPos(self.model, self.data);
            sys::mj_energyVel(self.model, self.data);
            let potential_j = sys::actua_mj_data_energy_potential(self.data);
            let kinetic_j = sys::actua_mj_data_energy_kinetic(self.data);
            EnergySnapshot {
                potential_j,
                kinetic_j,
                total_j: potential_j + kinetic_j,
            }
        }
    }

    fn qpos(&self) -> Vec<f64> {
        let n = self.nq();
        unsafe { std::slice::from_raw_parts(sys::actua_mj_data_qpos(self.data), n).to_vec() }
    }

    fn qvel(&self) -> Vec<f64> {
        let n = self.nv();
        unsafe { std::slice::from_raw_parts(sys::actua_mj_data_qvel(self.data), n).to_vec() }
    }

    fn qfrc_actuator(&self) -> Vec<f64> {
        let n = self.nv();
        if n == 0 {
            return Vec::new();
        }
        unsafe {
            std::slice::from_raw_parts(sys::actua_mj_data_qfrc_actuator(self.data), n).to_vec()
        }
    }

    fn sensordata(&self) -> Vec<f64> {
        unsafe {
            let n = sys::actua_mj_model_nsensordata(self.model).max(0) as usize;
            if n == 0 {
                return Vec::new();
            }
            std::slice::from_raw_parts(sys::actua_mj_data_sensordata(self.data), n).to_vec()
        }
    }

    fn site_states(&self) -> Vec<SiteState> {
        unsafe {
            let nsite = sys::actua_mj_model_nsite(self.model).max(0) as usize;
            if nsite == 0 {
                return Vec::new();
            }
            let site_xpos = sys::actua_mj_data_site_xpos(self.data);
            let site_xmat = sys::actua_mj_data_site_xmat(self.data);
            let site_bodyid = sys::actua_mj_model_site_bodyid(self.model);
            let mut out = Vec::with_capacity(nsite);
            for id in 0..nsite {
                let nptr = sys::mj_id2name(self.model, sys::mjOBJ_SITE, id as i32);
                let name = if nptr.is_null() {
                    format!("site_{id}")
                } else {
                    CStr::from_ptr(nptr).to_string_lossy().into_owned()
                };
                let bid = *site_bodyid.add(id);
                let body = self
                    .body_id_to_name
                    .get(bid.max(0) as usize)
                    .cloned()
                    .unwrap_or_else(|| format!("body_{bid}"));
                let pos = [
                    *site_xpos.add(id * 3),
                    *site_xpos.add(id * 3 + 1),
                    *site_xpos.add(id * 3 + 2),
                ];
                let m = std::slice::from_raw_parts(site_xmat.add(id * 9), 9);
                let quat = xmat_row_major_to_quat_wxyz(m);
                out.push(SiteState {
                    name,
                    body,
                    pos,
                    quat,
                });
            }
            out
        }
    }

    fn camera_extrinsics(&self) -> Vec<CameraExtrinsics> {
        unsafe {
            let ncam = sys::actua_mj_model_ncam(self.model).max(0) as usize;
            if ncam == 0 {
                return Vec::new();
            }
            let cam_xpos = sys::actua_mj_data_cam_xpos(self.data);
            let cam_xmat = sys::actua_mj_data_cam_xmat(self.data);
            let cam_bodyid = sys::actua_mj_model_cam_bodyid(self.model);
            let cam_fovy = sys::actua_mj_model_cam_fovy(self.model);
            let mut out = Vec::with_capacity(ncam);
            for id in 0..ncam {
                let nptr = sys::mj_id2name(self.model, sys::mjOBJ_CAMERA, id as i32);
                let name = if nptr.is_null() {
                    format!("cam_{id}")
                } else {
                    CStr::from_ptr(nptr).to_string_lossy().into_owned()
                };
                let bid = *cam_bodyid.add(id);
                let body = self
                    .body_id_to_name
                    .get(bid.max(0) as usize)
                    .cloned()
                    .unwrap_or_else(|| format!("body_{bid}"));
                let pos = [
                    *cam_xpos.add(id * 3),
                    *cam_xpos.add(id * 3 + 1),
                    *cam_xpos.add(id * 3 + 2),
                ];
                let m = std::slice::from_raw_parts(cam_xmat.add(id * 9), 9);
                let quat = xmat_row_major_to_quat_wxyz(m);
                let fovy_deg = *cam_fovy.add(id);
                let cam_spec = self
                    .scene
                    .find_entity(&name)
                    .and_then(|e| e.camera.as_ref());
                let res = cam_spec.map(|c| c.res).unwrap_or([224, 224]);
                let near = cam_spec.map(|c| c.near).unwrap_or(0.02);
                let far = cam_spec.map(|c| c.far).unwrap_or(10.0);
                let channels = cam_spec
                    .map(|c| c.channels.clone())
                    .unwrap_or_else(|| vec!["rgb".to_string(), "depth".to_string()]);
                out.push(CameraExtrinsics {
                    name,
                    body,
                    pos,
                    quat,
                    fovy_deg,
                    res,
                    near,
                    far,
                    channels,
                });
            }
            out
        }
    }

    fn joint_states(&self) -> Vec<JointState> {
        unsafe {
            let njnt = sys::actua_mj_model_njnt(self.model).max(0) as usize;
            if njnt == 0 {
                return Vec::new();
            }
            let jnt_type = sys::actua_mj_model_jnt_type(self.model);
            let jnt_bodyid = sys::actua_mj_model_jnt_bodyid(self.model);
            let jnt_qadr = sys::actua_mj_model_jnt_qposadr(self.model);
            let jnt_dadr = sys::actua_mj_model_jnt_dofadr(self.model);
            let jnt_range = sys::actua_mj_model_jnt_range(self.model);
            let qpos = sys::actua_mj_data_qpos(self.data);
            let qvel = sys::actua_mj_data_qvel(self.data);
            let qfrc_act = sys::actua_mj_data_qfrc_actuator(self.data);

            let mut out = Vec::with_capacity(njnt);
            for id in 0..njnt {
                let jt = *jnt_type.add(id);
                let kind = match jt {
                    sys::mjJNT_HINGE => JointKind::Hinge,
                    sys::mjJNT_SLIDE => JointKind::Slide,
                    sys::mjJNT_BALL => JointKind::Ball,
                    _ => JointKind::Free,
                };
                if !matches!(kind, JointKind::Hinge | JointKind::Slide) {
                    continue;
                }
                let nptr = sys::mj_id2name(self.model, sys::mjOBJ_JOINT, id as i32);
                let name = if nptr.is_null() {
                    format!("joint_{id}")
                } else {
                    CStr::from_ptr(nptr).to_string_lossy().into_owned()
                };
                let bid = *jnt_bodyid.add(id);
                let body = self
                    .body_id_to_name
                    .get(bid.max(0) as usize)
                    .cloned()
                    .unwrap_or_else(|| format!("body_{bid}"));
                let qadr = (*jnt_qadr.add(id)).max(0) as usize;
                let dadr = (*jnt_dadr.add(id)).max(0) as usize;
                let limited = sys::actua_mj_model_jnt_limited_at(self.model, id as i32) != 0;
                let range = [*jnt_range.add(id * 2), *jnt_range.add(id * 2 + 1)];
                out.push(JointState {
                    name,
                    body,
                    kind,
                    qpos: *qpos.add(qadr),
                    qvel: *qvel.add(dadr),
                    qfrc_actuator: *qfrc_act.add(dadr),
                    limited,
                    range,
                });
            }
            out
        }
    }

    fn actuator_states(&self) -> Vec<ActuatorState> {
        unsafe {
            let nu = sys::actua_mj_model_nu(self.model).max(0) as usize;
            if nu == 0 {
                return Vec::new();
            }
            let ctrl = sys::actua_mj_data_ctrl(self.data);
            let aforce = sys::actua_mj_data_actuator_force(self.data);
            let trntype = sys::actua_mj_model_actuator_trntype(self.model);
            let trnid = sys::actua_mj_model_actuator_trnid(self.model);
            let frange = sys::actua_mj_model_actuator_forcerange(self.model);
            let crange = sys::actua_mj_model_actuator_ctrlrange(self.model);

            let mut out = Vec::with_capacity(nu);
            for id in 0..nu {
                let nptr = sys::mj_id2name(self.model, sys::mjOBJ_ACTUATOR, id as i32);
                let name = if nptr.is_null() {
                    format!("actuator_{id}")
                } else {
                    CStr::from_ptr(nptr).to_string_lossy().into_owned()
                };
                let ttype = *trntype.add(id);
                let target_id = *trnid.add(id * 2);
                let is_joint_trn = ttype == sys::mjTRN_JOINT || ttype == sys::mjTRN_JOINTINPARENT;
                let jptr = if is_joint_trn && target_id >= 0 {
                    sys::mj_id2name(self.model, sys::mjOBJ_JOINT, target_id)
                } else {
                    ptr::null()
                };
                let joint = if jptr.is_null() {
                    String::new()
                } else {
                    CStr::from_ptr(jptr).to_string_lossy().into_owned()
                };
                let tendon = if ttype == sys::mjTRN_TENDON && target_id >= 0 {
                    let tptr = sys::mj_id2name(self.model, sys::mjOBJ_TENDON, target_id);
                    if tptr.is_null() {
                        Some(format!("tendon_{target_id}"))
                    } else {
                        Some(CStr::from_ptr(tptr).to_string_lossy().into_owned())
                    }
                } else {
                    None
                };
                let force_limited =
                    sys::actua_mj_model_actuator_forcelimited_at(self.model, id as i32) != 0;
                let force_range = [*frange.add(id * 2), *frange.add(id * 2 + 1)];
                let ctrl_limited =
                    sys::actua_mj_model_actuator_ctrllimited_at(self.model, id as i32) != 0;
                let ctrl_range = [*crange.add(id * 2), *crange.add(id * 2 + 1)];
                out.push(ActuatorState {
                    name,
                    joint,
                    tendon,
                    ctrl: *ctrl.add(id),
                    force: *aforce.add(id),
                    force_limited,
                    force_range,
                    ctrl_limited,
                    ctrl_range,
                });
            }
            out
        }
    }

    fn render_snapshot(&self) -> RenderSnapshot {
        let mut snap = RenderSnapshot::default();
        self.update_render_snapshot(&mut snap);
        snap
    }

    fn update_render_snapshot(&self, snap: &mut RenderSnapshot) {
        unsafe {
            // 1. Lazily extract compiled mesh assets ONCE per compiled model (G3 + P2-3)
            let meshes = self.cached_render_meshes.get_or_init(|| {
                let nmesh = sys::actua_mj_model_nmesh(self.model).max(0) as usize;
                let mut out = Vec::with_capacity(nmesh);
                for mid in 0..nmesh {
                    out.push(scene_graph::extract_render_mesh(self.model, mid));
                }
                out
            });

            // 2. Lazily classify static geom metadata ONCE per compiled model
            let template_geoms = self.cached_render_geoms.get_or_init(|| {
                let ngeom = sys::actua_mj_model_ngeom(self.model).max(0) as usize;
                let classified = scene_graph::classify_all_geoms(self.model);
                let mut out = Vec::with_capacity(ngeom);
                if ngeom > 0 {
                    let gtype = sys::actua_mj_model_geom_type(self.model);
                    let gbody = sys::actua_mj_model_geom_bodyid(self.model);
                    let gdata = sys::actua_mj_model_geom_dataid(self.model);
                    let gsize = sys::actua_mj_model_geom_size(self.model);

                    for (gid, &cls) in classified.iter().enumerate().take(ngeom) {
                        let gt = *gtype.add(gid);
                        let sx = *gsize.add(gid * 3) as f32;
                        let sy = *gsize.add(gid * 3 + 1) as f32;
                        let sz = *gsize.add(gid * 3 + 2) as f32;
                        let primitive = match gt {
                            sys::mjGEOM_PLANE => RenderGeomPrimitive::Plane {
                                half_size: [sx.max(2.0), sy.max(2.0)],
                            },
                            sys::mjGEOM_BOX => RenderGeomPrimitive::Box {
                                half_extents: [sx, sy, sz],
                            },
                            sys::mjGEOM_SPHERE => RenderGeomPrimitive::Sphere { radius: sx },
                            sys::mjGEOM_CAPSULE => RenderGeomPrimitive::Capsule {
                                radius: sx,
                                half_length: sy,
                            },
                            sys::mjGEOM_CYLINDER => RenderGeomPrimitive::Cylinder {
                                radius: sx,
                                half_height: sy,
                            },
                            sys::mjGEOM_ELLIPSOID => RenderGeomPrimitive::Ellipsoid {
                                radii: [sx, sy, sz],
                            },
                            sys::mjGEOM_MESH => {
                                let mid = *gdata.add(gid);
                                if mid < 0 || (mid as usize) >= meshes.len() {
                                    continue;
                                }
                                RenderGeomPrimitive::Mesh {
                                    mesh_id: mid as usize,
                                }
                            }
                            _ => continue,
                        };
                        let bid = (*gbody.add(gid)).max(0) as usize;
                        let name = self
                            .geom_id_to_name
                            .get(gid)
                            .cloned()
                            .unwrap_or_else(|| format!("geom_{gid}"));
                        let body_name = self
                            .body_id_to_name
                            .get(bid)
                            .cloned()
                            .unwrap_or_else(|| format!("body_{bid}"));
                        out.push(RenderGeom {
                            geom_id: gid as u32,
                            body_id: bid as u32,
                            name,
                            body_name,
                            pos: [0.0; 3],
                            quat: [1.0, 0.0, 0.0, 0.0],
                            primitive,
                            rgba: cls.rgba,
                            metallic: cls.metallic,
                            roughness: cls.roughness,
                            group: cls.group,
                            is_visual: cls.is_visual,
                            is_collision: cls.is_collision,
                        });
                    }
                }
                out
            });

            // 3. Populate static buffers only on first call or structural topology change
            let topology_matches = snap.meshes.len() == meshes.len()
                && snap.geoms.len() == template_geoms.len()
                && snap
                    .geoms
                    .iter()
                    .zip(template_geoms.iter())
                    .all(|(a, b)| a.geom_id == b.geom_id);
            if !topology_matches {
                snap.meshes = meshes.clone();
                snap.geoms = template_geoms.clone();
            }

            // 4. Refresh ONLY live world-space geom poses & camera extrinsics in place
            if !snap.geoms.is_empty() {
                let gxpos = sys::actua_mj_data_geom_xpos(self.data);
                let gxmat = sys::actua_mj_data_geom_xmat(self.data);
                for g in &mut snap.geoms {
                    let gid = g.geom_id as usize;
                    g.pos = [
                        *gxpos.add(gid * 3),
                        *gxpos.add(gid * 3 + 1),
                        *gxpos.add(gid * 3 + 2),
                    ];
                    let m = std::slice::from_raw_parts(gxmat.add(gid * 9), 9);
                    g.quat = xmat_row_major_to_quat_wxyz(m);
                }
            }
            snap.cameras = self.camera_extrinsics();
        }
    }

    fn solver_max_iters(&self) -> u32 {
        unsafe { sys::actua_mj_data_solver_niter_max(self.data).max(0) as u32 }
    }

    fn has_non_finite_state(&self) -> bool {
        let nq = self.nq();
        let nv = self.nv();
        unsafe {
            let qpos = std::slice::from_raw_parts(sys::actua_mj_data_qpos(self.data), nq);
            let qvel = std::slice::from_raw_parts(sys::actua_mj_data_qvel(self.data), nv);
            let qacc = std::slice::from_raw_parts(sys::actua_mj_data_qacc(self.data), nv);
            qpos.iter().any(|x| !x.is_finite())
                || qvel.iter().any(|x| !x.is_finite())
                || qacc.iter().any(|x| !x.is_finite())
                || sys::actua_mj_data_has_bad_state_warning(self.data) != 0
                || sys::actua_mj_data_warning_count(self.data, sys::mjWARN_BADQPOS) > 0
                || sys::actua_mj_data_warning_count(self.data, sys::mjWARN_BADQVEL) > 0
                || sys::actua_mj_data_warning_count(self.data, sys::mjWARN_BADQACC) > 0
                || sys::actua_mj_data_warning_count(self.data, sys::mjWARN_BADCTRL) > 0
        }
    }

    fn static_stability(&self) -> Vec<StaticStabilityReport> {
        let bodies = self.body_states();
        let contacts = self.contacts();
        let mut reports = Vec::new();
        for b in bodies {
            let is_dynamic = self
                .scene
                .find_entity(&b.name)
                .map(|e| !e.is_static)
                .unwrap_or(b.mass_kg > 0.0);
            if !is_dynamic {
                continue;
            }
            let support_pts: Vec<[f64; 2]> = contacts
                .iter()
                .filter(|c| c.body_a == b.name || c.body_b == b.name)
                .map(|c| [c.pos[0], c.pos[1]])
                .collect();
            let support_margin_m = if support_pts.len() >= 3 {
                Some(point_to_2d_hull_margin([b.com[0], b.com[1]], &support_pts))
            } else if !support_pts.is_empty() {
                let d = support_pts
                    .iter()
                    .map(|p| ((p[0] - b.com[0]).powi(2) + (p[1] - b.com[1]).powi(2)).sqrt())
                    .fold(f64::INFINITY, f64::min);
                Some(-d)
            } else {
                None
            };
            reports.push(StaticStabilityReport {
                entity: b.name,
                mass_kg: b.mass_kg,
                com: b.com,
                support_margin_m,
            });
        }
        reports
    }

    fn to_mjcf_xml(&self) -> Result<String, KernelError> {
        self.to_mjcf_xml_with_initial_cap(256 * 1024)
    }

    fn compile_scene(scene: &SceneSpec) -> Result<Self, KernelError> {
        Self::from_scene(scene)
    }
}

/// Convert a MuJoCo 3x3 row-major rotation matrix (`xmat[9]`) into a unit quaternion `[w, x, y, z]`.
fn xmat_row_major_to_quat_wxyz(m: &[f64]) -> [f64; 4] {
    let mat = DMat3::from_cols(
        DVec3::new(m[0], m[3], m[6]),
        DVec3::new(m[1], m[4], m[7]),
        DVec3::new(m[2], m[5], m[8]),
    );
    let q = DQuat::from_mat3(&mat).normalize();
    [q.w, q.x, q.y, q.z]
}

/// Bounds-safe contact geom/body name resolver handling negative MuJoCo geom IDs (e.g. flex contacts).
fn resolve_contact_endpoint_names(
    geom_id: i32,
    body_id: i32,
    geom_id_to_name: &[String],
    body_id_to_name: &[String],
) -> (String, String) {
    let geom_name = if geom_id >= 0 {
        geom_id_to_name
            .get(geom_id as usize)
            .cloned()
            .unwrap_or_else(|| format!("geom_{geom_id}"))
    } else {
        format!("geom_invalid_{geom_id}")
    };
    let body_name = if body_id < 0 {
        format!("body_invalid_{body_id}")
    } else if body_id == 0 {
        geom_name.clone()
    } else {
        body_id_to_name
            .get(body_id as usize)
            .cloned()
            .unwrap_or_else(|| format!("body_{body_id}"))
    };
    (geom_name, body_name)
}

/// Signed margin of a 2D point relative to the convex hull of contact points (>0 inside, <0 outside).
fn point_to_2d_hull_margin(pt: [f64; 2], pts: &[[f64; 2]]) -> f64 {
    let mut sorted = pts.to_vec();
    sorted.sort_by(|a, b| a[0].total_cmp(&b[0]).then_with(|| a[1].total_cmp(&b[1])));
    sorted.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9);
    if sorted.len() < 3 {
        return 0.0;
    }

    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };

    let mut lower = Vec::new();
    for &p in &sorted {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper = Vec::new();
    for &p in sorted.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    if lower.len() < 3 {
        return 0.0;
    }

    let mut min_signed_dist = f64::INFINITY;
    for i in 0..lower.len() {
        let a = lower[i];
        let b = lower[(i + 1) % lower.len()];
        let edge = [b[0] - a[0], b[1] - a[1]];
        let len = (edge[0] * edge[0] + edge[1] * edge[1]).sqrt();
        if len < 1e-12 {
            continue;
        }
        // Inward normal for CCW hull: (-ey, ex) / len
        let signed = (-(pt[0] - a[0]) * edge[1] + (pt[1] - a[1]) * edge[0]) / len;
        if signed < min_signed_dist {
            min_signed_dist = signed;
        }
    }
    min_signed_dist
}

#[cfg(test)]
mod tests {
    use super::*;
    use actua_kernel::{
        EntitySpec, GeometryPrimitive, Integrator, JointKind, JointSpec, LintConfig, MaterialSpec,
        Pose, TransactionalWorld, WorldConfig,
    };
    use std::time::Instant;

    fn sample_drop_scene(box_z: f64) -> SceneSpec {
        SceneSpec {
            world: WorldConfig {
                gravity: [0.0, 0.0, -9.81],
                dt_s: 0.002,
                integrator: Integrator::Rk4,
                solver_iters: 50,
                control_rate_hz: None,
                seed: 42,
            },
            entities: vec![
                EntitySpec {
                    name: "floor".to_string(),
                    primitive: GeometryPrimitive::Plane { size: [5.0, 5.0] },
                    is_static: true,
                    material: MaterialSpec::default(),
                    mass_override: None,
                    inertia_override: None,
                    collider: Default::default(),
                    pose: Pose::identity(),
                    initial_vel: [0.0; 3],
                    initial_ang_vel: [0.0; 3],
                    probes: Vec::new(),
                    mount_parent: None,
                    actuator: None,
                    camera: None,
                    source_span: None,
                    mesh_analysis: None,
                    robot: None,
                },
                EntitySpec {
                    name: "block".to_string(),
                    primitive: GeometryPrimitive::Box {
                        size: [0.2, 0.2, 0.2],
                    },
                    is_static: false,
                    material: MaterialSpec {
                        name: "aluminum".to_string(),
                        density_kg_m3: 2700.0,
                        mu_slide: 0.35,
                        mu_spin: 0.005,
                        mu_roll: 0.0001,
                        restitution: 0.25,
                        rgba: [0.7, 0.72, 0.75, 1.0],
                    },
                    mass_override: Some(1.0),
                    inertia_override: None,
                    collider: Default::default(),
                    pose: Pose::from_pos([0.0, 0.0, box_z]),
                    initial_vel: [0.0; 3],
                    initial_ang_vel: [0.0; 3],
                    probes: Vec::new(),
                    mount_parent: None,
                    actuator: None,
                    camera: None,
                    source_span: None,
                    mesh_analysis: None,
                    robot: None,
                },
            ],
            ..Default::default()
        }
    }

    #[test]
    fn in_place_perturbation_latency_under_10us() {
        let mut kernel = MuJoCoKernel::from_scene(&sample_drop_scene(0.5)).unwrap();
        let body = kernel.resolve_body("block").unwrap();
        let geom = kernel.resolve_geom("block").unwrap();

        // Warm up
        for i in 0..200 {
            let f = (i as f64) * 0.01;
            kernel
                .apply_perturbation(&Perturbation::ApplyWrench {
                    body,
                    force: [f, 0.0, 0.0],
                    torque: [0.0, 0.0, 0.0],
                })
                .unwrap();
        }

        let iters = 10_000usize;
        let t0 = Instant::now();
        for i in 0..iters {
            let f = ((i % 100) as f64) * 0.1;
            kernel
                .apply_perturbation(&Perturbation::ApplyWrench {
                    body,
                    force: [f, -f, 0.0],
                    torque: [0.0, 0.0, 0.01],
                })
                .unwrap();
            kernel
                .apply_perturbation(&Perturbation::SetGeomFriction {
                    geom,
                    friction: [0.2 + (i % 50) as f64 * 0.01, 0.005, 0.0001],
                })
                .unwrap();
        }
        let elapsed = t0.elapsed();
        let avg_us = (elapsed.as_secs_f64() * 1_000_000.0) / ((iters * 2) as f64);
        println!(
            "in_place_perturbation_avg_us = {avg_us:.4} us ({} ops)",
            iters * 2
        );
        assert!(
            avg_us < 10.0,
            "in-place perturbation average latency {avg_us:.3}us exceeded 10us budget"
        );
    }

    #[test]
    fn structural_recompile_preserves_existing_body_state_and_handles() {
        let mut kernel = MuJoCoKernel::from_scene(&sample_drop_scene(0.5)).unwrap();
        let block_h = kernel.resolve_body("block").unwrap();
        kernel.step_n(40).unwrap();
        let before = kernel.body_state("block").unwrap();
        let t_before = kernel.sim_time();

        kernel
            .apply_structural_edit(StructuralOp::AddEntity(Box::new(EntitySpec {
                name: "ball".to_string(),
                primitive: GeometryPrimitive::Sphere { radius: 0.06 },
                is_static: false,
                material: MaterialSpec::default(),
                mass_override: Some(0.25),
                inertia_override: None,
                collider: Default::default(),
                pose: Pose::from_pos([1.0, 0.0, 0.8]),
                initial_vel: [0.0; 3],
                initial_ang_vel: [0.0; 3],
                probes: Vec::new(),
                mount_parent: None,
                actuator: None,
                camera: None,
                source_span: None,
                mesh_analysis: None,
                robot: None,
            })))
            .unwrap();

        assert_eq!(kernel.resolve_body("block"), Some(block_h));
        assert!(kernel.resolve_body("ball").is_some());
        let after = kernel.body_state("block").unwrap();
        assert_eq!(after.pos[2].to_bits(), before.pos[2].to_bits());
        assert_eq!(kernel.sim_time().to_bits(), t_before.to_bits());

        // Remove newly added entity
        kernel
            .apply_structural_edit(StructuralOp::RemoveEntity {
                name: "ball".to_string(),
            })
            .unwrap();
        assert_eq!(kernel.nbody(), 2);
    }

    #[test]
    fn snapshot_restore_is_bit_exact() {
        let mut kernel = MuJoCoKernel::from_scene(&sample_drop_scene(0.5)).unwrap();
        kernel.step_n(25).unwrap();
        let snap = kernel.capture_state().unwrap();

        kernel.step_n(120).unwrap();
        let end_1 = kernel.capture_state().unwrap();

        kernel.restore_state(&snap).unwrap();
        kernel.step_n(120).unwrap();
        let end_2 = kernel.capture_state().unwrap();

        assert_eq!(end_1.bytes, end_2.bytes);
        assert_eq!(end_1.sha256(), end_2.sha256());
    }

    #[test]
    fn transactional_physics_lint_intercepts_and_rolls_back_all_four_core_faults() {
        let mut world = TransactionalWorld::<MuJoCoKernel>::new(LintConfig::default());

        // Commit a valid baseline scene (box resting just above floor at z=0.1001)
        let ok = world.define(sample_drop_scene(0.1001), true);
        assert!(
            ok.committed && !ok.rolled_back,
            "baseline failed: {:?}",
            ok.lints
        );
        let baseline_z = world.kernel().unwrap().body_state("block").unwrap().pos[2];

        // Fault 1: Deep interpenetration (PHY-E001) — box z=0.05 penetrates floor by 50mm
        let res1 = world.define(sample_drop_scene(0.05), true);
        assert!(!res1.committed && res1.rolled_back);
        assert!(
            res1.lints.iter().any(|d| d.code == "PHY-E001"),
            "expected PHY-E001, got {:?}",
            res1.lints
        );
        assert_eq!(
            world.kernel().unwrap().body_state("block").unwrap().pos[2],
            baseline_z,
            "state must remain rolled back to baseline"
        );

        // Fault 2: Negative mass (PHY-E002)
        let mut bad_mass = sample_drop_scene(0.2);
        bad_mass.entities[1].mass_override = Some(-0.5);
        let res2 = world.define(bad_mass, true);
        assert!(!res2.committed && res2.rolled_back);
        assert!(res2.lints.iter().any(|d| d.code == "PHY-E002"));

        // Fault 3: Invalid joint limits (PHY-E003)
        let mut bad_joint = sample_drop_scene(0.2);
        bad_joint.joints.push(JointSpec {
            name: "bad_hinge".to_string(),
            kind: JointKind::Hinge,
            parent: "world".to_string(),
            child: "block".to_string(),
            anchor: [0.0; 3],
            axis: [0.0, 1.0, 0.0],
            limit_min: Some(0.5),
            limit_max: Some(-0.5),
            initial_q: 0.0,
            damping: 0.1,
            stiffness: 0.0,
            armature: 0.0,
            kp: None,
            kd: None,
            max_torque: None,
            source_span: None,
        });
        let res3 = world.define(bad_joint, true);
        assert!(!res3.committed && res3.rolled_back);
        assert!(res3.lints.iter().any(|d| d.code == "PHY-E003"));

        // Fault 4: Excessive timestep (PHY-E005)
        let mut bad_dt = sample_drop_scene(0.2);
        bad_dt.world.dt_s = 0.20;
        let res4 = world.define(bad_dt, true);
        assert!(!res4.committed && res4.rolled_back);
        assert!(res4.lints.iter().any(|d| d.code == "PHY-E005"));

        // Verify baseline kernel remained untouched across all 4 rollbacks
        assert_eq!(
            world.kernel().unwrap().body_state("block").unwrap().pos[2],
            baseline_z
        );

        // Also check PHY-W001 minor penetration (0.8mm: allowed to commit with warning)
        let minor = world.define(sample_drop_scene(0.0992), true);
        assert!(minor.committed && !minor.rolled_back);
        assert!(
            minor.lints.iter().any(|d| d.code == "PHY-W001"),
            "expected PHY-W001 warning, got {:?}",
            minor.lints
        );
    }

    #[test]
    fn negative_contact_geom_id_handled_safely() {
        let geom_names = vec!["floor".to_string(), "block_geom".to_string()];
        let body_names = vec!["world".to_string(), "block".to_string()];

        // Negative geom & body sentinel (e.g. MuJoCo flex contact where geom[i] == -1)
        let (ga, ba) = resolve_contact_endpoint_names(-1, -1, &geom_names, &body_names);
        assert_eq!(ga, "geom_invalid_-1");
        assert_eq!(ba, "body_invalid_-1");

        // Out-of-bounds positive indices never panic
        let (gb, bb) = resolve_contact_endpoint_names(999, 999, &geom_names, &body_names);
        assert_eq!(gb, "geom_999");
        assert_eq!(bb, "body_999");

        // Valid world geom (body_id == 0) maps body name to geom name
        let (gw, bw) = resolve_contact_endpoint_names(0, 0, &geom_names, &body_names);
        assert_eq!(gw, "floor");
        assert_eq!(bw, "floor");

        // Valid dynamic geom maps to its body name
        let (gd, bd) = resolve_contact_endpoint_names(1, 1, &geom_names, &body_names);
        assert_eq!(gd, "block_geom");
        assert_eq!(bd, "block");
    }

    #[test]
    fn warning_badqpos_detected_by_has_non_finite_state() {
        unsafe extern "C" fn silent_warning(_msg: *const c_char) {}

        let kernel = MuJoCoKernel::from_scene(&sample_drop_scene(0.5)).unwrap();
        assert!(!kernel.has_non_finite_state());
        unsafe {
            let prev_cb = sys::actua_mj_get_user_warning();
            sys::actua_mj_set_user_warning(Some(silent_warning));
            // Inject NaN into qpos[2] and step to trigger MuJoCo 4.2.0 mjWARN_BADQPOS (index 3)
            *sys::actua_mj_data_qpos(kernel.data).add(2) = f64::NAN;
            sys::mj_step(kernel.model, kernel.data);
            sys::actua_mj_set_user_warning(prev_cb);
            assert!(
                sys::actua_mj_data_warning_count(kernel.data, sys::mjWARN_BADQPOS) > 0,
                "expected mjWARN_BADQPOS (index 3) warning count > 0"
            );
        }
        assert!(kernel.has_non_finite_state());
    }

    #[test]
    fn nested_joint_child_body_uses_local_coordinates_and_detects_cycles() {
        // Parent base at z=0.05 (rotated 90deg around Z), child arm_link at world (0.2, 0.1, 0.3001)
        let rot90_z = DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2);
        let parent_pose = Pose {
            pos: [1.0, 2.0, 0.05],
            quat: [rot90_z.w, rot90_z.x, rot90_z.y, rot90_z.z],
        };
        let child_world_pos = [1.0, 2.0, 0.3001];
        let mut scene = SceneSpec::default();
        scene.entities.push(EntitySpec {
            name: "base".to_string(),
            primitive: GeometryPrimitive::Box {
                size: [0.3, 0.3, 0.1],
            },
            is_static: true,
            material: MaterialSpec::default(),
            mass_override: None,
            inertia_override: None,
            collider: Default::default(),
            pose: parent_pose,
            initial_vel: [0.0; 3],
            initial_ang_vel: [0.0; 3],
            probes: Vec::new(),
            mount_parent: None,
            actuator: None,
            camera: None,
            source_span: None,
            mesh_analysis: None,
            robot: None,
        });
        scene.entities.push(EntitySpec {
            name: "arm_link".to_string(),
            primitive: GeometryPrimitive::Box {
                size: [0.08, 0.08, 0.4],
            },
            is_static: false,
            material: MaterialSpec::default(),
            mass_override: Some(1.2),
            inertia_override: None,
            collider: Default::default(),
            pose: Pose::from_pos(child_world_pos),
            initial_vel: [0.0; 3],
            initial_ang_vel: [0.0; 3],
            probes: Vec::new(),
            mount_parent: None,
            actuator: None,
            camera: None,
            source_span: None,
            mesh_analysis: None,
            robot: None,
        });
        scene.joints.push(JointSpec {
            name: "elbow".to_string(),
            kind: JointKind::Hinge,
            parent: "base".to_string(),
            child: "arm_link".to_string(),
            anchor: [0.0, 0.0, -0.2],
            axis: [0.0, 1.0, 0.0],
            limit_min: Some(-1.0),
            limit_max: Some(1.0),
            initial_q: 0.0,
            damping: 0.1,
            stiffness: 0.0,
            armature: 0.0,
            kp: None,
            kd: None,
            max_torque: None,
            source_span: None,
        });

        let kernel = MuJoCoKernel::from_scene(&scene).unwrap();
        let arm_state = kernel.body_state("arm_link").unwrap();
        for k in 0..3 {
            assert!(
                (arm_state.pos[k] - child_world_pos[k]).abs() < 1e-6,
                "nested child body world pos[{k}]={} expected {} (parent offset must not double-count)",
                arm_state.pos[k],
                child_world_pos[k]
            );
        }

        // Cycle detection: adding arm_link -> base cycle must NOT stack-overflow or duplicate bodies
        let mut cyclic = scene.clone();
        cyclic.joints.push(JointSpec {
            name: "back_edge".to_string(),
            kind: JointKind::Hinge,
            parent: "arm_link".to_string(),
            child: "base".to_string(),
            anchor: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            limit_min: None,
            limit_max: None,
            initial_q: 0.0,
            damping: 0.0,
            stiffness: 0.0,
            armature: 0.0,
            kp: None,
            kd: None,
            max_torque: None,
            source_span: None,
        });
        let xml = mjcf::scene_to_mjcf(&cyclic);
        assert_eq!(xml.matches("name=\"base\"").count(), 1);
        assert_eq!(xml.matches("name=\"arm_link\"").count(), 1);
    }

    #[test]
    fn structural_edit_is_transactional_on_error_and_equality_handles_are_mapped() {
        let mut kernel = MuJoCoKernel::from_scene(&sample_drop_scene(0.5)).unwrap();
        let orig_nbody = kernel.nbody();
        let orig_ngeom = kernel.ngeom();
        let orig_xml = kernel.to_mjcf_xml().unwrap();

        // Failing structural edit: unsupported Plane primitive must NOT contaminate mjSpec or scene
        let err = kernel.apply_structural_edit(StructuralOp::AddEntity(Box::new(EntitySpec {
            name: "bad_plane".to_string(),
            primitive: GeometryPrimitive::Plane { size: [1.0, 1.0] },
            is_static: true,
            material: MaterialSpec::default(),
            mass_override: None,
            inertia_override: None,
            collider: Default::default(),
            pose: Pose::identity(),
            initial_vel: [0.0; 3],
            initial_ang_vel: [0.0; 3],
            probes: Vec::new(),
            mount_parent: None,
            actuator: None,
            camera: None,
            source_span: None,
            mesh_analysis: None,
            robot: None,
        })));
        assert!(err.is_err());
        assert_eq!(kernel.nbody(), orig_nbody);
        assert_eq!(kernel.ngeom(), orig_ngeom);
        assert!(kernel.resolve_body("bad_plane").is_none());
        assert_eq!(kernel.to_mjcf_xml().unwrap(), orig_xml);

        // Failing structural edit: duplicate body name must also fail cleanly
        let dup_err = kernel.apply_structural_edit(StructuralOp::AddEntity(Box::new(EntitySpec {
            name: "block".to_string(),
            primitive: GeometryPrimitive::Sphere { radius: 0.05 },
            is_static: false,
            material: MaterialSpec::default(),
            mass_override: Some(0.5),
            inertia_override: None,
            collider: Default::default(),
            pose: Pose::from_pos([1.0, 0.0, 0.5]),
            initial_vel: [0.0; 3],
            initial_ang_vel: [0.0; 3],
            probes: Vec::new(),
            mount_parent: None,
            actuator: None,
            camera: None,
            source_span: None,
            mesh_analysis: None,
            robot: None,
        })));
        assert!(dup_err.is_err());
        assert_eq!(kernel.nbody(), orig_nbody);

        // Stable equality handle mapping: raw indices must NOT be accepted, mapped handles work
        let eq_xml = r#"
        <mujoco model="eq_test">
          <option timestep="0.002" gravity="0 0 -9.81"/>
          <worldbody>
            <body name="a" pos="0 0 0.5">
              <freejoint name="a_free"/>
              <geom name="a_geom" type="box" size="0.1 0.1 0.1" mass="1.0"/>
            </body>
            <body name="b" pos="0.5 0 0.5">
              <freejoint name="b_free"/>
              <geom name="b_geom" type="box" size="0.1 0.1 0.1" mass="1.0"/>
            </body>
          </worldbody>
          <equality>
            <weld name="ab_weld" body1="a" body2="b"/>
          </equality>
        </mujoco>
        "#;
        let mut eq_kernel = MuJoCoKernel::from_mjcf(eq_xml).unwrap();
        let eq_handle = eq_kernel
            .resolve_equality("ab_weld")
            .expect("equality handle must be resolved by name");
        // Raw index 0 is NOT the allocated EntityHandle (handles start at 1 and bodies/geoms/joints come first)
        assert_ne!(eq_handle, EntityHandle(0));
        assert!(
            eq_kernel
                .apply_perturbation(&Perturbation::SetEqualityActive {
                    equality: EntityHandle(0),
                    active: false,
                })
                .is_err(),
            "raw equality index 0 must be rejected"
        );
        eq_kernel
            .apply_perturbation(&Perturbation::SetEqualityActive {
                equality: eq_handle,
                active: false,
            })
            .unwrap();
        eq_kernel
            .apply_perturbation(&Perturbation::SetEqualityActive {
                equality: eq_handle,
                active: true,
            })
            .unwrap();
    }

    #[test]
    fn to_mjcf_xml_grows_buffer_on_small_initial_capacity() {
        let kernel = MuJoCoKernel::from_scene(&sample_drop_scene(0.5)).unwrap();
        let full = kernel.to_mjcf_xml().unwrap();
        let grown = kernel.to_mjcf_xml_with_initial_cap(64).unwrap();
        assert_eq!(grown, full);
        assert!(grown.contains("<mujoco"));
    }

    #[test]
    fn set_body_pose_validates_and_normalizes_quaternions() {
        let mut kernel = MuJoCoKernel::from_scene(&sample_drop_scene(0.5)).unwrap();
        let body = kernel.resolve_body("block").unwrap();

        // Zero-norm quaternion rejected
        assert!(kernel
            .apply_perturbation(&Perturbation::SetBodyPose {
                body,
                pos: [0.0, 0.0, 0.5],
                quat: [0.0, 0.0, 0.0, 0.0],
            })
            .is_err());

        // NaN / Inf quaternion rejected
        assert!(kernel
            .apply_perturbation(&Perturbation::SetBodyPose {
                body,
                pos: [0.0, 0.0, 0.5],
                quat: [f64::NAN, 0.0, 0.0, 0.0],
            })
            .is_err());
        assert!(kernel
            .apply_perturbation(&Perturbation::SetBodyPose {
                body,
                pos: [0.0, 0.0, 0.5],
                quat: [f64::INFINITY, 0.0, 0.0, 0.0],
            })
            .is_err());

        // Non-finite position rejected
        assert!(kernel
            .apply_perturbation(&Perturbation::SetBodyPose {
                body,
                pos: [f64::NAN, 0.0, 0.5],
                quat: [1.0, 0.0, 0.0, 0.0],
            })
            .is_err());

        // Non-unit finite quaternion is normalized and applied cleanly
        kernel
            .apply_perturbation(&Perturbation::SetBodyPose {
                body,
                pos: [0.25, -0.1, 0.6],
                quat: [2.0, 0.0, 0.0, 0.0],
            })
            .unwrap();
        kernel.forward().unwrap();
        let st = kernel.body_state("block").unwrap();
        assert!((st.pos[0] - 0.25).abs() < 1e-9);
        assert!((st.quat[0] - 1.0).abs() < 1e-9);
    }

    #[test]
    fn p0_1_nested_include_mesh_vfs_preload_and_sandbox_blocks() {
        let base = std::env::temp_dir().join(format!("actua-mj-vfs-p0-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&base);
        let root = base.join("root");
        let outside = base.join("outside");
        std::fs::create_dir_all(root.join("meshes")).unwrap();
        std::fs::create_dir_all(&outside).unwrap();

        let tiny_obj = "\
v 0 0 0
v 0.1 0 0
v 0 0.1 0
v 0 0 0.1
f 1 3 2
f 1 2 4
f 2 3 4
f 3 1 4
";
        std::fs::write(root.join("meshes/tetra.obj"), tiny_obj).unwrap();
        std::fs::write(outside.join("secret.obj"), tiny_obj).unwrap();
        std::fs::write(
            root.join("sub_body.xml"),
            r#"<mujocoinclude>
  <asset>
    <mesh name="tetra_mesh" file="meshes/tetra.obj"/>
  </asset>
  <worldbody>
    <body name="base_link" pos="0 0 0.1">
      <joint name="j0" type="hinge" axis="0 0 1" range="-1.5 1.5"/>
      <geom name="tetra_geom" type="mesh" mesh="tetra_mesh" mass="0.5"/>
    </body>
  </worldbody>
</mujocoinclude>"#,
        )
        .unwrap();
        let valid_root = root.join("robot_with_include.xml");
        std::fs::write(
            &valid_root,
            r#"<mujoco model="vfs_test">
  <compiler angle="radian" coordinate="local" meshdir="meshes"/>
  <include file="sub_body.xml"/>
</mujoco>"#,
        )
        .unwrap();

        // 1. Valid nested <include> + <mesh> inside --root compiles cleanly via mjVFS!
        let sanitized =
            actua_kernel::load_and_sanitize_robot_xml(&valid_root, std::slice::from_ref(&root))
                .expect("valid nested include + mesh must sanitize cleanly");
        assert_eq!(sanitized.vfs_assets.len(), 2);

        let mut scene = SceneSpec::default();
        scene.entities.push(EntitySpec {
            name: "floor".into(),
            primitive: GeometryPrimitive::Plane { size: [5.0, 5.0] },
            is_static: true,
            material: MaterialSpec::default(),
            mass_override: None,
            inertia_override: None,
            collider: actua_kernel::ColliderSpec::default(),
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
        scene.entities.push(EntitySpec {
            name: "vfs_bot".into(),
            primitive: GeometryPrimitive::Robot {
                uri: valid_root.display().to_string(),
                format: "mjcf".into(),
            },
            is_static: false,
            material: MaterialSpec::default(),
            mass_override: None,
            inertia_override: None,
            collider: actua_kernel::ColliderSpec::default(),
            pose: Pose::identity(),
            initial_vel: [0.0; 3],
            initial_ang_vel: [0.0; 3],
            probes: vec![],
            mount_parent: None,
            actuator: None,
            camera: None,
            source_span: None,
            mesh_analysis: None,
            robot: Some(actua_kernel::RobotSpec {
                uri: valid_root.display().to_string(),
                format: "mjcf".into(),
                resolved_path: Some(valid_root.display().to_string()),
                xml_content: Some(sanitized.xml_content),
                vfs_assets: sanitized.vfs_assets,
                ..Default::default()
            }),
        });
        let kernel = MuJoCoKernel::from_scene(&scene)
            .expect("VFS-preloaded nested <include> + <mesh> robot must compile cleanly");
        assert!(kernel.resolve_body("vfs_bot.base_link").is_some());
        assert!(kernel.resolve_joint("vfs_bot.j0").is_some());

        // 2. Direct MuJoCoKernel::from_mjcf / from_scene MUST block raw <include>, <mesh>, and <!DOCTYPE>
        let err_inc =
            MuJoCoKernel::from_mjcf("<mujoco><include file=\"/etc/passwd\"/><worldbody/></mujoco>");
        assert!(err_inc.is_err(), "raw /etc/passwd include must be blocked");
        assert!(err_inc.err().unwrap().to_string().contains("PHY-E006"));

        let err_dt = MuJoCoKernel::from_mjcf(
            "<!DOCTYPE foo [ <!ENTITY e SYSTEM \"file:///etc/passwd\"> ]><mujoco><worldbody/></mujoco>",
        );
        assert!(err_dt.is_err(), "raw DOCTYPE must be blocked");
        assert!(err_dt.err().unwrap().to_string().contains("PHY-E006"));

        let mut evil_scene = SceneSpec::default();
        evil_scene.entities.push(EntitySpec {
            name: "evil_bot".into(),
            primitive: GeometryPrimitive::Robot {
                uri: "evil.urdf".into(),
                format: "urdf".into(),
            },
            is_static: false,
            material: MaterialSpec::default(),
            mass_override: None,
            inertia_override: None,
            collider: actua_kernel::ColliderSpec::default(),
            pose: Pose::identity(),
            initial_vel: [0.0; 3],
            initial_ang_vel: [0.0; 3],
            probes: vec![],
            mount_parent: None,
            actuator: None,
            camera: None,
            source_span: None,
            mesh_analysis: None,
            robot: Some(actua_kernel::RobotSpec {
                uri: "evil.urdf".into(),
                format: "urdf".into(),
                xml_content: Some(format!(
                    "<robot name=\"r\"><link name=\"l\"><visual><geometry><mesh filename=\"{}\"/></geometry></visual></link></robot>",
                    outside.join("secret.obj").display()
                )),
                ..Default::default()
            }),
        });
        let err_mesh = MuJoCoKernel::from_scene(&evil_scene);
        assert!(
            err_mesh.is_err(),
            "unpreloaded outside mesh must be blocked"
        );
        assert!(err_mesh.err().unwrap().to_string().contains("PHY-E006"));

        let _ = std::fs::remove_dir_all(&base);
    }

    #[test]
    fn p1_1_nul_bytes_in_robot_and_camera_identifiers_return_err_without_panicking() {
        let make_robot_scene = |robot_name: &str,
                                ee_site: Option<&str>,
                                ee_body: Option<&str>,
                                cam: Option<(&str, &str)>| {
            let mut scene = SceneSpec::default();
            scene.entities.push(EntitySpec {
                name: robot_name.to_string(),
                primitive: GeometryPrimitive::Robot {
                    uri: "builtin://actua_arm6".to_string(),
                    format: "mjcf".to_string(),
                },
                is_static: false,
                material: MaterialSpec::default(),
                mass_override: None,
                inertia_override: None,
                collider: actua_kernel::ColliderSpec::default(),
                pose: Pose::identity(),
                initial_vel: [0.0; 3],
                initial_ang_vel: [0.0; 3],
                probes: vec![],
                mount_parent: None,
                actuator: None,
                camera: None,
                source_span: None,
                mesh_analysis: None,
                robot: Some(actua_kernel::RobotSpec {
                    uri: "builtin://actua_arm6".to_string(),
                    format: "mjcf".to_string(),
                    ee_site: ee_site.map(ToString::to_string),
                    ee_body: ee_body.map(ToString::to_string),
                    ..Default::default()
                }),
            });
            if let Some((cname, mount)) = cam {
                scene.entities.push(EntitySpec {
                    name: cname.to_string(),
                    primitive: GeometryPrimitive::Camera,
                    is_static: true,
                    material: MaterialSpec::default(),
                    mass_override: None,
                    inertia_override: None,
                    collider: actua_kernel::ColliderSpec::default(),
                    pose: Pose::identity(),
                    initial_vel: [0.0; 3],
                    initial_ang_vel: [0.0; 3],
                    probes: vec![],
                    mount_parent: Some(mount.to_string()),
                    actuator: None,
                    camera: Some(actua_kernel::CameraSpec {
                        res: [64, 64],
                        fov_deg: 60.0,
                        channels: vec!["rgb".into()],
                        near: 0.05,
                        far: 5.0,
                        mount_offset: [0.0; 3],
                        mount_quat: [1.0, 0.0, 0.0, 0.0],
                    }),
                    source_span: None,
                    mesh_analysis: None,
                    robot: None,
                });
            }
            scene
        };

        // 1. NUL byte in ee_site
        let r1 = MuJoCoKernel::from_scene(&make_robot_scene("arm", Some("ee\0evil"), None, None));
        assert!(
            r1.is_err(),
            "NUL byte in ee_site must return Err, not panic"
        );

        // 2. NUL byte in ee_body
        let r2 = MuJoCoKernel::from_scene(&make_robot_scene(
            "arm",
            Some("custom_ee"),
            Some("wrist\0evil"),
            None,
        ));
        assert!(
            r2.is_err(),
            "NUL byte in ee_body must return Err, not panic"
        );

        // 3. NUL byte in robot entity name
        let r3 = MuJoCoKernel::from_scene(&make_robot_scene("arm\0evil", None, None, None));
        assert!(
            r3.is_err(),
            "NUL byte in robot name must return Err, not panic"
        );

        // 4. NUL byte in camera name
        let r4 = MuJoCoKernel::from_scene(&make_robot_scene(
            "arm",
            None,
            None,
            Some(("cam\0evil", "arm.ee")),
        ));
        assert!(
            r4.is_err(),
            "NUL byte in camera name must return Err, not panic"
        );

        // 5. NUL byte in camera mount target
        let r5 = MuJoCoKernel::from_scene(&make_robot_scene(
            "arm",
            None,
            None,
            Some(("cam", "arm.ee\0evil")),
        ));
        assert!(
            r5.is_err(),
            "NUL byte in camera mount target must return Err, not panic"
        );
    }

    #[test]
    fn p2_4_actuator_states_checks_trntype_before_joint_lookup() {
        let xml = r#"
        <mujoco model="trn_type_test">
          <worldbody>
            <body name="link1" pos="0 0 0.5">
              <joint name="hinge0" type="hinge" axis="0 1 0"/>
              <geom name="g1" type="box" size="0.05 0.05 0.2" mass="1.0"/>
              <site name="tip_site" pos="0 0 0.2" size="0.01"/>
            </body>
          </worldbody>
          <actuator>
            <motor name="joint_motor" joint="hinge0" gear="1"/>
            <motor name="site_motor" site="tip_site" gear="1 0 0 0 0 0"/>
          </actuator>
        </mujoco>
        "#;
        let kernel = MuJoCoKernel::from_mjcf(xml).unwrap();
        let states = kernel.actuator_states();
        assert_eq!(states.len(), 2);

        let j_act = states
            .iter()
            .find(|a| a.name == "joint_motor")
            .expect("joint_motor");
        assert_eq!(j_act.joint, "hinge0");

        // site_motor has trntype == mjTRN_SITE and trnid[0] == 0 (site id 0, NOT joint id 0!).
        // actuator_states() MUST NOT misreport joint 0 ("hinge0") as its joint!
        let s_act = states
            .iter()
            .find(|a| a.name == "site_motor")
            .expect("site_motor");
        assert!(
            s_act.joint.is_empty(),
            "non-joint actuator must report empty joint name, got '{}'",
            s_act.joint
        );
    }

    #[test]
    fn p1_1_read_joint_fast_and_site_pose_fast_bounds_checked_no_ub() {
        let xml = r#"
        <mujoco model="bounds_test">
          <worldbody>
            <body name="link1" pos="0 0 0.5">
              <joint name="hinge0" type="hinge" axis="0 1 0"/>
              <geom name="g1" type="box" size="0.05 0.05 0.2" mass="1.0"/>
              <site name="tip_site" pos="0 0 0.2" size="0.01"/>
            </body>
          </worldbody>
        </mujoco>
        "#;
        let mut kernel = MuJoCoKernel::from_mjcf(xml).unwrap();
        kernel.forward().unwrap();
        let nq = kernel.nq();
        let nv = kernel.nv();
        let nsite = kernel.nsite();
        assert_eq!(nq, 1);
        assert_eq!(nv, 1);
        assert_eq!(nsite, 1);

        // Valid in-bounds indices must succeed
        let (q, qv, qf) = kernel.read_joint_fast(0, 0).expect("valid joint indices");
        assert!(q.is_finite() && qv.is_finite() && qf.is_finite());
        let pose = kernel.read_site_pose_fast(0).expect("valid site index");
        assert!(pose.iter().all(|v| v.is_finite()));
        assert!((pose[2] - 0.7).abs() < 1e-6);

        // Out-of-bounds indices must safely return None without UB
        assert!(kernel.read_joint_fast(nq, 0).is_none());
        assert!(kernel.read_joint_fast(0, nv).is_none());
        assert!(kernel.read_joint_fast(nq, nv).is_none());
        assert!(kernel.read_joint_fast(usize::MAX, 0).is_none());
        assert!(kernel.read_joint_fast(0, usize::MAX).is_none());
        assert!(kernel.read_joint_fast(usize::MAX, usize::MAX).is_none());

        assert!(kernel.read_site_pose_fast(nsite).is_none());
        assert!(kernel.read_site_pose_fast(nsite + 100).is_none());
        assert!(kernel.read_site_pose_fast(usize::MAX).is_none());
    }

    #[test]
    fn p1_1_convex_hull_wedge_splits_hard_creases_while_smooth_mesh_stays_smooth() {
        // 1. Sharp vertex-only convex-hull ramp wedge (as emitted for `scenario_a_ramp.actua`)
        //    must crease-split hard >35° edges so every vertex normal matches its flat face normal
        //    (zero MuJoCo averaged-normal crescent shading artifact!).
        let wedge_xml = r#"<mujoco model="ramp_wedge">
  <asset>
    <mesh name="ramp_mesh" vertex="-0.8 -0.225 0  0.8 -0.225 0  -0.8 -0.225 0.746  -0.8 0.225 0  0.8 0.225 0  -0.8 0.225 0.746"/>
  </asset>
  <worldbody>
    <body name="ramp" pos="0 0 0">
      <geom name="ramp_g" type="mesh" mesh="ramp_mesh"/>
    </body>
  </worldbody>
</mujoco>"#;
        let kernel = MuJoCoKernel::from_mjcf(wedge_xml).unwrap();
        let snap = kernel.render_snapshot();
        assert!(
            !snap.meshes.is_empty(),
            "ramp convex hull mesh must exist in render_snapshot"
        );
        let ramp_mesh = &snap.meshes[0];
        assert!(ramp_mesh.indices.len() >= 8);
        for &[i0, i1, i2] in &ramp_mesh.indices {
            let v0 = glam::Vec3::from_array(ramp_mesh.vertices[i0 as usize]);
            let v1 = glam::Vec3::from_array(ramp_mesh.vertices[i1 as usize]);
            let v2 = glam::Vec3::from_array(ramp_mesh.vertices[i2 as usize]);
            let face_n = (v1 - v0).cross(v2 - v0).normalize_or_zero();
            if face_n.length_squared() < 1e-8 {
                continue;
            }
            for &vi in &[i0, i1, i2] {
                let vn = glam::Vec3::from_array(ramp_mesh.normals[vi as usize]).normalize_or_zero();
                let d = vn.dot(face_n);
                assert!(
                    d > 0.99,
                    "sharp ramp wedge normal must match flat face normal (dot={d:.4}, vn={vn:?}, face_n={face_n:?})"
                );
            }
        }

        // 2. Smooth curved mesh (24-segment cylinder OBJ without sharp creases between side facets:
        //    360/24 = 15 deg < 35 deg) retains smooth interpolated normals on its curved side faces.
        let mut obj = String::new();
        let segs = 24usize;
        for s in 0..segs {
            let a = (s as f64) * std::f64::consts::TAU / (segs as f64);
            let x = 0.2 * a.cos();
            let y = 0.2 * a.sin();
            obj.push_str(&format!("v {x:.6} {y:.6} 0.0\n"));
            obj.push_str(&format!("v {x:.6} {y:.6} 0.4\n"));
            obj.push_str(&format!("vn {:.6} {:.6} 0.0\n", a.cos(), a.sin()));
        }
        for s in 0..segs {
            let n = (s + 1) % segs;
            let b0 = s * 2 + 1;
            let t0 = s * 2 + 2;
            let b1 = n * 2 + 1;
            let t1 = n * 2 + 2;
            let ns = s + 1;
            let nn = n + 1;
            obj.push_str(&format!("f {b0}//{ns} {b1}//{nn} {t1}//{nn}\n"));
            obj.push_str(&format!("f {b0}//{ns} {t1}//{nn} {t0}//{ns}\n"));
        }
        let xml = r#"<mujoco model="smooth_cyl">
  <asset><mesh name="cyl" file="cyl.obj"/></asset>
  <worldbody><body name="b" pos="0 0 0.2"><geom type="mesh" mesh="cyl"/></body></worldbody>
</mujoco>"#;
        let mut vfs = std::collections::BTreeMap::new();
        vfs.insert("cyl.obj".to_string(), obj.into_bytes());
        let san = actua_kernel::SanitizedRobotXml {
            xml_content: xml.to_string(),
            vfs_assets: vfs,
            mimic_joints: Vec::new(),
        };
        let k_smooth =
            MuJoCoKernel::from_sanitized_mjcf(&san, actua_kernel::SceneSpec::default(), None)
                .unwrap();
        let snap_s = k_smooth.render_snapshot();
        let sm = &snap_s.meshes[0];
        let mut distinct_tri_normals = 0usize;
        for &[i0, i1, _i2] in &sm.indices {
            let n0 = glam::Vec3::from_array(sm.normals[i0 as usize]);
            let n1 = glam::Vec3::from_array(sm.normals[i1 as usize]);
            if n0.dot(n1) < 0.999 && n0.dot(n1) > 0.85 {
                distinct_tri_normals += 1;
            }
        }
        assert!(
            distinct_tri_normals > 0,
            "smooth curved cylinder mesh must retain interpolated smooth vertex normals"
        );
    }
}
