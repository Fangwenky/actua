// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Pure Apache-2.0 thin C FFI bindings to the MuJoCo 4.2.x core C API.
//!
//! This crate binds ~80 stable MuJoCo C API symbols (model/data lifecycle,
//! `mjSpec`/`mj_recompile`, stepping/forward kinematics, `mj_getState`/`mj_setState`,
//! queries, contacts, VFS, and error/warning callbacks) paired with a minimal C
//! accessor bridge compiled directly against `<mujoco/mujoco.h>` so Rust code never
//! depends on fragile hand-transcribed struct layouts.

#![allow(non_camel_case_types, non_upper_case_globals, dead_code)]

use std::ffi::{c_char, c_double, c_float, c_int, c_uchar, c_void, CStr};

/// MuJoCo floating-point scalar type (`double` in standard builds).
pub type mjtNum = c_double;
pub type mjtByte = c_uchar;
pub type mjtBool = u8;
pub type mjtSize = i64;

// ---- Opaque MuJoCo C structs ----

#[repr(C)]
pub struct mjModel {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjData {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjSpec {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjVFS {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsDefault {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsElement {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsBody {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsFrame {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsGeom {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsJoint {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsSite {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsCamera {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsMesh {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsActuator {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsSensor {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsEquality {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsTendon {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsKey {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjsMaterial {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjString {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjByteVec {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjDoubleVec {
    _private: [u8; 0],
}

#[repr(C)]
pub struct mjIntVec {
    _private: [u8; 0],
}

/// Flat contact record extracted from `mjData.contact[idx]` via the C bridge.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct ActuaMjContact {
    pub dist: f64,
    pub pos: [f64; 3],
    pub normal: [f64; 3],
    pub geom1: c_int,
    pub geom2: c_int,
    pub body1: c_int,
    pub body2: c_int,
    pub dim: c_int,
    pub exclude: c_int,
}

// ---- MuJoCo 4.2.0 constants (verified against include/mujoco/mjtype.h) ----

// mjtState bitflags
pub const mjSTATE_TIME: c_int = 1 << 0;
pub const mjSTATE_QPOS: c_int = 1 << 1;
pub const mjSTATE_QVEL: c_int = 1 << 2;
pub const mjSTATE_ACT: c_int = 1 << 3;
pub const mjSTATE_HISTORY: c_int = 1 << 4;
pub const mjSTATE_WARMSTART: c_int = 1 << 5;
pub const mjSTATE_CTRL: c_int = 1 << 6;
pub const mjSTATE_QFRC_APPLIED: c_int = 1 << 7;
pub const mjSTATE_XFRC_APPLIED: c_int = 1 << 8;
pub const mjSTATE_EQ_ACTIVE: c_int = 1 << 9;
pub const mjSTATE_MOCAP_POS: c_int = 1 << 10;
pub const mjSTATE_MOCAP_QUAT: c_int = 1 << 11;
pub const mjSTATE_USERDATA: c_int = 1 << 12;
pub const mjSTATE_PLUGIN: c_int = 1 << 13;
pub const mjSTATE_PLASTIC: c_int = 1 << 14;

pub const mjSTATE_PHYSICS: c_int =
    mjSTATE_QPOS | mjSTATE_QVEL | mjSTATE_ACT | mjSTATE_HISTORY | mjSTATE_PLASTIC;
pub const mjSTATE_FULLPHYSICS: c_int = mjSTATE_TIME | mjSTATE_PHYSICS | mjSTATE_PLUGIN;
pub const mjSTATE_USER: c_int = mjSTATE_CTRL
    | mjSTATE_QFRC_APPLIED
    | mjSTATE_XFRC_APPLIED
    | mjSTATE_EQ_ACTIVE
    | mjSTATE_MOCAP_POS
    | mjSTATE_MOCAP_QUAT
    | mjSTATE_USERDATA;
pub const mjSTATE_INTEGRATION: c_int = mjSTATE_FULLPHYSICS | mjSTATE_USER | mjSTATE_WARMSTART;

// mjtObj enum values
pub const mjOBJ_UNKNOWN: c_int = 0;
pub const mjOBJ_BODY: c_int = 1;
pub const mjOBJ_XBODY: c_int = 2;
pub const mjOBJ_JOINT: c_int = 3;
pub const mjOBJ_DOF: c_int = 4;
pub const mjOBJ_GEOM: c_int = 5;
pub const mjOBJ_SITE: c_int = 6;
pub const mjOBJ_CAMERA: c_int = 7;
pub const mjOBJ_LIGHT: c_int = 8;
pub const mjOBJ_FLEX: c_int = 9;
pub const mjOBJ_MESH: c_int = 10;
pub const mjOBJ_SKIN: c_int = 11;
pub const mjOBJ_HFIELD: c_int = 12;
pub const mjOBJ_TEXTURE: c_int = 13;
pub const mjOBJ_MATERIAL: c_int = 14;
pub const mjOBJ_PAIR: c_int = 15;
pub const mjOBJ_EXCLUDE: c_int = 16;
pub const mjOBJ_EQUALITY: c_int = 17;
pub const mjOBJ_TENDON: c_int = 18;
pub const mjOBJ_ACTUATOR: c_int = 19;
pub const mjOBJ_SENSOR: c_int = 20;
pub const mjOBJ_NUMERIC: c_int = 21;
pub const mjOBJ_TEXT: c_int = 22;
pub const mjOBJ_TUPLE: c_int = 23;
pub const mjOBJ_KEY: c_int = 24;

// mjtGeom enum values
pub const mjGEOM_PLANE: c_int = 0;
pub const mjGEOM_HFIELD: c_int = 1;
pub const mjGEOM_SPHERE: c_int = 2;
pub const mjGEOM_CAPSULE: c_int = 3;
pub const mjGEOM_ELLIPSOID: c_int = 4;
pub const mjGEOM_CYLINDER: c_int = 5;
pub const mjGEOM_BOX: c_int = 6;
pub const mjGEOM_MESH: c_int = 7;
pub const mjGEOM_SDF: c_int = 8;

// mjtJoint enum values
pub const mjJNT_FREE: c_int = 0;
pub const mjJNT_BALL: c_int = 1;
pub const mjJNT_SLIDE: c_int = 2;
pub const mjJNT_HINGE: c_int = 3;

// mjtTrn enum values (verified against MuJoCo 4.2.0 <mujoco/mjtype.h> with C _Static_assert)
pub const mjTRN_JOINT: c_int = 0;
pub const mjTRN_JOINTINPARENT: c_int = 1;
pub const mjTRN_TENDON: c_int = 3;

// mjtEq & mjtWrap enum values (verified against MuJoCo 4.2.0 <mujoco/mjtype.h> with C _Static_assert)
pub const mjEQ_JOINT: c_int = 2;
pub const mjWRAP_JOINT: c_int = 1;

// mjtIntegrator enum values
pub const mjINT_EULER: c_int = 0;
pub const mjINT_RK4: c_int = 1;
pub const mjINT_IMPLICIT: c_int = 2;
pub const mjINT_IMPLICITFAST: c_int = 3;
pub const mjINT_DISCRETE: c_int = 4;

// mjtWarning indices (verified against MuJoCo 4.2.0 <mujoco/mjtype.h> with C _Static_assert)
pub const mjWARN_INERTIA: c_int = 0;
pub const mjWARN_CONTACTFULL: c_int = 1;
pub const mjWARN_CNSTRFULL: c_int = 2;
pub const mjWARN_BADQPOS: c_int = 3;
pub const mjWARN_BADQVEL: c_int = 4;
pub const mjWARN_BADQACC: c_int = 5;
pub const mjWARN_BADCTRL: c_int = 6;
pub const mjNWARNING: c_int = 7;

// ---- Core MuJoCo 4.2.x C API (~80 symbols) ----

extern "C" {
    // 1. Version & error/warning callbacks
    /// Direct MuJoCo error callback global (non-MSVC only).
    /// MSVC builds must use `actua_mj_get_user_error` / `actua_mj_set_user_error` from the C
    /// bridge to avoid `__declspec(dllimport)` data-symbol linkage mismatches against `mujoco.dll`.
    #[cfg(not(target_env = "msvc"))]
    pub static mut mju_user_error: Option<unsafe extern "C" fn(*const c_char)>;
    /// Direct MuJoCo warning callback global (non-MSVC only).
    /// MSVC builds must use `actua_mj_get_user_warning` / `actua_mj_set_user_warning` from the C
    /// bridge to avoid `__declspec(dllimport)` data-symbol linkage mismatches against `mujoco.dll`.
    #[cfg(not(target_env = "msvc"))]
    pub static mut mju_user_warning: Option<unsafe extern "C" fn(*const c_char)>;
    pub fn mj_version() -> c_int;
    pub fn mj_versionString() -> *const c_char;
    pub fn mju_warningText(warning: c_int, info: usize) -> *const c_char;

    // 2. Virtual File System (VFS)
    pub fn mj_defaultVFS(vfs: *mut mjVFS);
    pub fn mj_addFileVFS(
        vfs: *mut mjVFS,
        directory: *const c_char,
        filename: *const c_char,
    ) -> c_int;
    pub fn mj_addBufferVFS(
        vfs: *mut mjVFS,
        name: *const c_char,
        buffer: *const c_void,
        nbuffer: c_int,
    ) -> c_int;
    pub fn mj_deleteFileVFS(vfs: *mut mjVFS, filename: *const c_char) -> c_int;
    pub fn mj_deleteVFS(vfs: *mut mjVFS);

    // 3. XML parsing, mjSpec lifecycle, compile & recompile
    pub fn mj_makeSpec() -> *mut mjSpec;
    pub fn mj_copySpec(s: *const mjSpec) -> *mut mjSpec;
    pub fn mj_deleteSpec(s: *mut mjSpec);
    pub fn mj_loadXML(
        filename: *const c_char,
        vfs: *const mjVFS,
        error: *mut c_char,
        error_sz: c_int,
    ) -> *mut mjModel;
    pub fn mj_parseXML(
        filename: *const c_char,
        vfs: *const mjVFS,
        error: *mut c_char,
        error_sz: c_int,
    ) -> *mut mjSpec;
    pub fn mj_parseXMLString(
        xml: *const c_char,
        vfs: *const mjVFS,
        error: *mut c_char,
        error_sz: c_int,
    ) -> *mut mjSpec;
    pub fn mj_compile(s: *mut mjSpec, vfs: *const mjVFS) -> *mut mjModel;
    pub fn mj_recompile(
        s: *mut mjSpec,
        vfs: *const mjVFS,
        m: *mut mjModel,
        d: *mut mjData,
    ) -> c_int;
    pub fn mj_saveXML(
        s: *const mjSpec,
        filename: *const c_char,
        error: *mut c_char,
        error_sz: c_int,
    ) -> c_int;
    pub fn mj_saveXMLString(
        s: *const mjSpec,
        xml: *mut c_char,
        xml_sz: c_int,
        error: *mut c_char,
        error_sz: c_int,
    ) -> c_int;
    pub fn mj_saveLastXML(
        filename: *const c_char,
        m: *const mjModel,
        error: *mut c_char,
        error_sz: c_int,
    ) -> c_int;

    // 4. mjSpec structural editing API
    pub fn mjs_getError(s: *mut mjSpec) -> *const c_char;
    pub fn mjs_addBody(body: *mut mjsBody, def: *const mjsDefault) -> *mut mjsBody;
    pub fn mjs_addGeom(body: *mut mjsBody, def: *const mjsDefault) -> *mut mjsGeom;
    pub fn mjs_addJoint(body: *mut mjsBody, def: *const mjsDefault) -> *mut mjsJoint;
    pub fn mjs_addSite(body: *mut mjsBody, def: *const mjsDefault) -> *mut mjsSite;
    pub fn mjs_addCamera(body: *mut mjsBody, def: *const mjsDefault) -> *mut mjsCamera;
    pub fn mjs_addFrame(body: *mut mjsBody, parentframe: *mut mjsFrame) -> *mut mjsFrame;
    pub fn mjs_addMesh(s: *mut mjSpec, def: *const mjsDefault) -> *mut mjsMesh;
    pub fn mjs_addActuator(s: *mut mjSpec, def: *const mjsDefault) -> *mut mjsActuator;
    pub fn mjs_addSensor(s: *mut mjSpec) -> *mut mjsSensor;
    pub fn mjs_addEquality(s: *mut mjSpec, def: *const mjsDefault) -> *mut mjsEquality;
    pub fn mjs_addMaterial(s: *mut mjSpec, def: *const mjsDefault) -> *mut mjsMaterial;
    pub fn mjs_findBody(s: *const mjSpec, name: *const c_char) -> *mut mjsBody;
    pub fn mjs_findChild(body: *const mjsBody, name: *const c_char) -> *mut mjsBody;
    pub fn mjs_findElement(
        s: *const mjSpec,
        obj_type: c_int,
        name: *const c_char,
    ) -> *mut mjsElement;
    pub fn mjs_getParent(element: *const mjsElement) -> *mut mjsBody;
    pub fn mjs_firstElement(s: *const mjSpec, obj_type: c_int) -> *mut mjsElement;
    pub fn mjs_nextElement(s: *const mjSpec, element: *const mjsElement) -> *mut mjsElement;
    pub fn mjs_firstChild(body: *const mjsBody, obj_type: c_int, recurse: c_int)
        -> *mut mjsElement;
    pub fn mjs_nextChild(
        body: *const mjsBody,
        child: *const mjsElement,
        recurse: c_int,
    ) -> *mut mjsElement;
    pub fn mjs_asBody(element: *mut mjsElement) -> *mut mjsBody;
    pub fn mjs_asGeom(element: *mut mjsElement) -> *mut mjsGeom;
    pub fn mjs_asJoint(element: *mut mjsElement) -> *mut mjsJoint;
    pub fn mjs_asSite(element: *mut mjsElement) -> *mut mjsSite;
    pub fn mjs_asCamera(element: *mut mjsElement) -> *mut mjsCamera;
    pub fn mjs_asFrame(element: *mut mjsElement) -> *mut mjsFrame;
    pub fn mjs_asActuator(element: *mut mjsElement) -> *mut mjsActuator;
    pub fn mjs_asEquality(element: *mut mjsElement) -> *mut mjsEquality;
    pub fn mjs_asTendon(element: *mut mjsElement) -> *mut mjsTendon;
    pub fn mjs_asKey(element: *mut mjsElement) -> *mut mjsKey;
    pub fn mjs_attach(
        parent: *mut mjsElement,
        child: *const mjsElement,
        prefix: *const c_char,
        suffix: *const c_char,
    ) -> *mut mjsElement;
    pub fn mjs_delete(spec: *mut mjSpec, element: *mut mjsElement) -> c_int;
    pub fn mjs_setName(element: *mut mjsElement, name: *const c_char) -> c_int;
    pub fn mjs_getName(element: *mut mjsElement) -> *mut mjString;
    pub fn mjs_getString(source: *const mjString) -> *const c_char;
    pub fn mjs_setString(dest: *mut mjString, text: *const c_char);
    pub fn mjs_setBuffer(dest: *mut mjByteVec, array: *const c_void, size: c_int);
    pub fn mjs_setDouble(dest: *mut mjDoubleVec, array: *const c_double, size: c_int);
    pub fn mjs_setInt(dest: *mut mjIntVec, array: *const c_int, size: c_int);

    // 5. mjModel & mjData lifecycle
    pub fn mj_copyModel(dest: *mut mjModel, src: *const mjModel) -> *mut mjModel;
    pub fn mj_sizeModel(m: *const mjModel) -> mjtSize;
    pub fn mj_deleteModel(m: *mut mjModel);
    pub fn mj_makeData(m: *const mjModel) -> *mut mjData;
    pub fn mj_copyData(dest: *mut mjData, m: *const mjModel, src: *const mjData) -> *mut mjData;
    pub fn mj_resetData(m: *const mjModel, d: *mut mjData);
    pub fn mj_resetDataDebug(m: *const mjModel, d: *mut mjData, debug_value: c_uchar);
    pub fn mj_resetDataKeyframe(m: *const mjModel, d: *mut mjData, key: c_int);
    pub fn mj_deleteData(d: *mut mjData);
    pub fn mj_setConst(m: *mut mjModel, d: *mut mjData);

    // 6. Simulation stepping, forward/inverse dynamics & kinematics
    pub fn mj_step(m: *const mjModel, d: *mut mjData);
    pub fn mj_step1(m: *const mjModel, d: *mut mjData);
    pub fn mj_step2(m: *const mjModel, d: *mut mjData);
    pub fn mj_forward(m: *const mjModel, d: *mut mjData);
    pub fn mj_forwardSkip(m: *const mjModel, d: *mut mjData, skipstage: c_int, skipsensor: c_int);
    pub fn mj_inverse(m: *const mjModel, d: *mut mjData);
    pub fn mj_kinematics(m: *const mjModel, d: *mut mjData);
    pub fn mj_comPos(m: *const mjModel, d: *mut mjData);
    pub fn mj_camlight(m: *const mjModel, d: *mut mjData);
    pub fn mj_crb(m: *const mjModel, d: *mut mjData);
    pub fn mj_factorM(m: *const mjModel, d: *mut mjData);
    pub fn mj_collision(m: *const mjModel, d: *mut mjData);
    pub fn mj_makeConstraint(m: *const mjModel, d: *mut mjData);
    pub fn mj_energyPos(m: *const mjModel, d: *mut mjData);
    pub fn mj_energyVel(m: *const mjModel, d: *mut mjData);
    pub fn mj_sensorPos(m: *const mjModel, d: *mut mjData);
    pub fn mj_sensorVel(m: *const mjModel, d: *mut mjData);
    pub fn mj_sensorAcc(m: *const mjModel, d: *mut mjData);
    pub fn mj_fwdPosition(m: *const mjModel, d: *mut mjData);
    pub fn mj_fwdVelocity(m: *const mjModel, d: *mut mjData);
    pub fn mj_fwdActuation(m: *const mjModel, d: *mut mjData);
    pub fn mj_fwdAcceleration(m: *const mjModel, d: *mut mjData);
    pub fn mj_fwdConstraint(m: *const mjModel, d: *mut mjData);
    pub fn mj_Euler(m: *const mjModel, d: *mut mjData);
    pub fn mj_RungeKutta(m: *const mjModel, d: *mut mjData, n: c_int);

    // 7. Deterministic state capture & restore
    pub fn mj_stateSize(m: *const mjModel, sig: c_int) -> c_int;
    pub fn mj_getState(m: *const mjModel, d: *const mjData, state: *mut mjtNum, sig: c_int);
    pub fn mj_setState(m: *const mjModel, d: *mut mjData, state: *const mjtNum, sig: c_int);

    // 8. Queries, names, contacts, rays, mass & Jacobians
    pub fn mj_name2id(m: *const mjModel, obj_type: c_int, name: *const c_char) -> c_int;
    pub fn mj_id2name(m: *const mjModel, obj_type: c_int, id: c_int) -> *const c_char;
    pub fn mj_contactForce(m: *const mjModel, d: *const mjData, id: c_int, result: *mut mjtNum);
    pub fn mj_getTotalmass(m: *const mjModel) -> mjtNum;
    pub fn mj_setTotalmass(m: *mut mjModel, newmass: mjtNum);
    pub fn mj_applyFT(
        m: *const mjModel,
        d: *mut mjData,
        force: *const mjtNum,
        torque: *const mjtNum,
        point: *const mjtNum,
        body: c_int,
        qfrc_target: *mut mjtNum,
    );
    pub fn mj_jacBody(
        m: *const mjModel,
        d: *const mjData,
        jacp: *mut mjtNum,
        jacr: *mut mjtNum,
        body: c_int,
    );
    pub fn mj_jacBodyCom(
        m: *const mjModel,
        d: *const mjData,
        jacp: *mut mjtNum,
        jacr: *mut mjtNum,
        body: c_int,
    );
    pub fn mj_jacSite(
        m: *const mjModel,
        d: *const mjData,
        jacp: *mut mjtNum,
        jacr: *mut mjtNum,
        site: c_int,
    );
    pub fn mj_objectVelocity(
        m: *const mjModel,
        d: *const mjData,
        objtype: c_int,
        objid: c_int,
        res: *mut mjtNum,
        flg_local: c_int,
    );
    pub fn mj_objectAcceleration(
        m: *const mjModel,
        d: *const mjData,
        objtype: c_int,
        objid: c_int,
        res: *mut mjtNum,
        flg_local: c_int,
    );
    pub fn mj_ray(
        m: *const mjModel,
        d: *const mjData,
        pnt: *const mjtNum,
        vec: *const mjtNum,
        geomgroup: *const mjtByte,
        flg_static: mjtByte,
        bodyexclude: c_int,
        geomid: *mut c_int,
        normal: *mut mjtNum,
    ) -> mjtNum;
}

// ---- ABI-safe C accessor bridge (csrc/actua_mj_bridge.c) ----

extern "C" {
    pub fn actua_mj_vfs_create() -> *mut mjVFS;
    pub fn actua_mj_vfs_destroy(vfs: *mut mjVFS);

    pub fn actua_mj_model_nq(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nv(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nu(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_na(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nbody(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_njnt(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_ngeom(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nsite(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_ncam(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_neq(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nmesh(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nmeshvert(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nmeshnormal(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nmeshface(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nmat(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_ntendon(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nkey(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nsensor(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_nsensordata(m: *const mjModel) -> c_int;

    pub fn actua_mj_model_timestep(m: *const mjModel) -> f64;
    pub fn actua_mj_model_set_timestep(m: *mut mjModel, dt: f64);
    pub fn actua_mj_model_gravity(m: *const mjModel, out: *mut f64);
    pub fn actua_mj_model_set_gravity(m: *mut mjModel, gx: f64, gy: f64, gz: f64);
    pub fn actua_mj_model_integrator(m: *const mjModel) -> c_int;
    pub fn actua_mj_model_iterations(m: *const mjModel) -> c_int;

    pub fn actua_mj_model_body_mass(m: *mut mjModel) -> *mut f64;
    pub fn actua_mj_model_body_inertia(m: *mut mjModel) -> *mut f64;
    pub fn actua_mj_model_body_parentid(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_body_dofnum(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_body_weldid(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_body_jntnum(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_body_jntadr(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_qpos0(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_jnt_type(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_jnt_bodyid(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_jnt_qposadr(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_jnt_dofadr(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_jnt_axis(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_jnt_limited_at(m: *const mjModel, idx: c_int) -> c_int;
    pub fn actua_mj_model_jnt_range(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_geom_type(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_geom_bodyid(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_geom_dataid(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_geom_group(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_geom_contype(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_geom_conaffinity(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_geom_matid(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_geom_size(m: *mut mjModel) -> *mut f64;
    pub fn actua_mj_model_geom_friction(m: *mut mjModel) -> *mut f64;
    pub fn actua_mj_model_geom_rgba(m: *const mjModel) -> *const c_float;
    pub fn actua_mj_model_geom_pos(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_geom_quat(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_mat_rgba(m: *const mjModel) -> *const c_float;
    pub fn actua_mj_model_mat_metallic(m: *const mjModel) -> *const c_float;
    pub fn actua_mj_model_mat_roughness(m: *const mjModel) -> *const c_float;
    pub fn actua_mj_model_mat_specular(m: *const mjModel) -> *const c_float;
    pub fn actua_mj_model_mat_shininess(m: *const mjModel) -> *const c_float;
    pub fn actua_mj_model_site_bodyid(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_site_pos(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_site_quat(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_cam_bodyid(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_cam_fovy(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_cam_pos(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_cam_quat(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_mesh_vertadr(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_mesh_vertnum(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_mesh_normaladr(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_mesh_normalnum(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_mesh_faceadr(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_mesh_facenum(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_mesh_vert(m: *const mjModel) -> *const c_float;
    pub fn actua_mj_model_mesh_normal(m: *const mjModel) -> *const c_float;
    pub fn actua_mj_model_mesh_face(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_mesh_facenormal(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_key_qpos(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_key_ctrl(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_tendon_adr(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_tendon_num(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_wrap_type(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_wrap_objid(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_actuator_trntype(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_actuator_trnid(m: *const mjModel) -> *const c_int;
    pub fn actua_mj_model_actuator_forcelimited_at(m: *const mjModel, idx: c_int) -> c_int;
    pub fn actua_mj_model_actuator_forcerange(m: *const mjModel) -> *const f64;
    pub fn actua_mj_model_actuator_ctrllimited_at(m: *const mjModel, idx: c_int) -> c_int;
    pub fn actua_mj_model_actuator_ctrlrange(m: *const mjModel) -> *const f64;

    pub fn actua_mj_data_time(d: *const mjData) -> f64;
    pub fn actua_mj_data_ncon(d: *const mjData) -> c_int;
    pub fn actua_mj_data_energy_potential(d: *const mjData) -> f64;
    pub fn actua_mj_data_energy_kinetic(d: *const mjData) -> f64;

    pub fn actua_mj_data_qpos(d: *mut mjData) -> *mut f64;
    pub fn actua_mj_data_qvel(d: *mut mjData) -> *mut f64;
    pub fn actua_mj_data_qacc(d: *mut mjData) -> *mut f64;
    pub fn actua_mj_data_ctrl(d: *mut mjData) -> *mut f64;
    pub fn actua_mj_data_qfrc_applied(d: *mut mjData) -> *mut f64;
    pub fn actua_mj_data_xfrc_applied(d: *mut mjData) -> *mut f64;
    pub fn actua_mj_data_set_eq_active(
        d: *mut mjData,
        m: *const mjModel,
        idx: c_int,
        active: c_int,
    ) -> c_int;
    pub fn actua_mj_data_xpos(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_xquat(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_xmat(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_xipos(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_cvel(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_geom_xpos(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_geom_xmat(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_site_xpos(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_site_xmat(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_cam_xpos(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_cam_xmat(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_qfrc_actuator(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_actuator_force(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_sensordata(d: *const mjData) -> *const f64;
    pub fn actua_mj_data_ten_length(d: *const mjData) -> *const f64;
    pub fn actua_mj_warn_inertia_idx() -> c_int;
    pub fn actua_mj_warn_contactfull_idx() -> c_int;
    pub fn actua_mj_warn_cnstrfull_idx() -> c_int;
    pub fn actua_mj_warn_badqpos_idx() -> c_int;
    pub fn actua_mj_warn_badqvel_idx() -> c_int;
    pub fn actua_mj_warn_badqacc_idx() -> c_int;
    pub fn actua_mj_warn_badctrl_idx() -> c_int;
    pub fn actua_mj_nwarning_count() -> c_int;
    pub fn actua_mj_get_user_warning() -> Option<unsafe extern "C" fn(*const c_char)>;
    pub fn actua_mj_set_user_warning(cb: Option<unsafe extern "C" fn(*const c_char)>);
    pub fn actua_mj_get_user_error() -> Option<unsafe extern "C" fn(*const c_char)>;
    pub fn actua_mj_set_user_error(cb: Option<unsafe extern "C" fn(*const c_char)>);

    pub fn actua_mj_data_solver_niter_max(d: *const mjData) -> c_int;
    pub fn actua_mj_data_warning_count(d: *const mjData, warning_idx: c_int) -> c_int;
    pub fn actua_mj_data_has_bad_state_warning(d: *const mjData) -> c_int;

    pub fn actua_mj_data_get_contact(
        m: *const mjModel,
        d: *const mjData,
        idx: c_int,
        out: *mut ActuaMjContact,
    ) -> c_int;

    pub fn actua_mjs_spec_element(s: *mut mjSpec) -> *mut mjsElement;
    pub fn actua_mjs_body_element(b: *mut mjsBody) -> *mut mjsElement;
    pub fn actua_mjs_frame_element(f: *mut mjsFrame) -> *mut mjsElement;
    pub fn actua_mjs_geom_element(g: *mut mjsGeom) -> *mut mjsElement;
    pub fn actua_mjs_joint_element(j: *mut mjsJoint) -> *mut mjsElement;
    pub fn actua_mjs_site_element(s: *mut mjsSite) -> *mut mjsElement;
    pub fn actua_mjs_camera_element(c: *mut mjsCamera) -> *mut mjsElement;
    pub fn actua_mjs_actuator_element(a: *mut mjsActuator) -> *mut mjsElement;
    pub fn actua_mjs_equality_element(eq: *mut mjsEquality) -> *mut mjsElement;
    pub fn actua_mjs_tendon_element(t: *mut mjsTendon) -> *mut mjsElement;
    pub fn actua_mjs_key_element(k: *mut mjsKey) -> *mut mjsElement;
    pub fn actua_mjs_actuator_trntype(a: *const mjsActuator) -> c_int;
    pub fn actua_mjs_actuator_target(a: *const mjsActuator) -> *const c_char;
    pub fn actua_mjs_tendon_wrap_count(t: *const mjsTendon) -> c_int;
    pub fn actua_mjs_tendon_wrap_joint_name(t: *const mjsTendon, idx: c_int) -> *const c_char;
    pub fn actua_mjs_key_qpos(k: *const mjsKey, out_len: *mut c_int) -> *const f64;
    pub fn actua_mjs_key_ctrl(k: *const mjsKey, out_len: *mut c_int) -> *const f64;
    pub fn actua_mjs_equality_configure_joint(
        eq: *mut mjsEquality,
        joint1: *const c_char,
        joint2: *const c_char,
        offset: f64,
        multiplier: f64,
    );
    pub fn actua_mjs_element_name(e: *mut mjsElement) -> *const c_char;
    pub fn actua_mjs_frame_set_pose(f: *mut mjsFrame, pos: *const f64, quat: *const f64);
    pub fn actua_mjs_site_set_pose(s: *mut mjsSite, pos: *const f64, quat: *const f64);
    pub fn actua_mjs_site_get_pose(s: *const mjsSite, pos: *mut f64, quat: *mut f64);
    pub fn actua_mjs_camera_configure(
        c: *mut mjsCamera,
        pos: *const f64,
        quat: *const f64,
        fovy: f64,
    );
    pub fn actua_mjs_actuator_configure(
        a: *mut mjsActuator,
        joint_name: *const c_char,
        mode: c_int,
        kp: f64,
        kv: f64,
        max_torque: f64,
        has_ctrl_range: c_int,
        ctrl_min: f64,
        ctrl_max: f64,
    ) -> *const c_char;
    pub fn actua_mjs_joint_get_type(j: *const mjsJoint) -> c_int;
    pub fn actua_mjs_joint_get_range(j: *const mjsJoint, out: *mut f64) -> c_int;
    pub fn actua_mjs_body_set_pose(b: *mut mjsBody, pos: *const f64, quat: *const f64);
    pub fn actua_mjs_geom_configure(
        g: *mut mjsGeom,
        geom_type: c_int,
        size: *const f64,
        friction: *const f64,
        density: f64,
        mass: f64,
        rgba: *const c_float,
    );
    pub fn actua_mjs_geom_set_size(g: *mut mjsGeom, size: *const f64);
    pub fn actua_mjs_joint_set_type(j: *mut mjsJoint, joint_type: c_int);

    pub fn actua_mj_jac_site(
        m: *const mjModel,
        d: *const mjData,
        jacp: *mut f64,
        jacr: *mut f64,
        site: c_int,
    ) -> c_int;

    pub fn actua_mj_geom_distance(
        m: *const mjModel,
        d: *mut mjData,
        geom1: c_int,
        geom2: c_int,
        distmax: f64,
        fromto: *mut f64,
    ) -> f64;
    pub fn actua_mjs_exclude_adjacent_bodies(spec: *mut mjSpec);
}

/// Safe helper returning the linked MuJoCo integer version (e.g. `420` for 4.2.0).
pub fn mujoco_version() -> i32 {
    unsafe { mj_version() }
}

/// Safe helper returning the linked MuJoCo version string (e.g. `"4.2.0"`).
pub fn mujoco_version_string() -> String {
    unsafe {
        let ptr = mj_versionString();
        if ptr.is_null() {
            return String::new();
        }
        CStr::from_ptr(ptr).to_string_lossy().into_owned()
    }
}
