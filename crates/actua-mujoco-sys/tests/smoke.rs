// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

use actua_mujoco_sys as mj;
use std::ffi::{c_char, CStr, CString};
use std::ptr;

#[test]
fn mujoco_4_2_warning_enum_abi_parity() {
    unsafe {
        assert_eq!(mj::mjWARN_INERTIA, mj::actua_mj_warn_inertia_idx());
        assert_eq!(mj::mjWARN_CONTACTFULL, mj::actua_mj_warn_contactfull_idx());
        assert_eq!(mj::mjWARN_CNSTRFULL, mj::actua_mj_warn_cnstrfull_idx());
        assert_eq!(mj::mjWARN_BADQPOS, mj::actua_mj_warn_badqpos_idx());
        assert_eq!(mj::mjWARN_BADQVEL, mj::actua_mj_warn_badqvel_idx());
        assert_eq!(mj::mjWARN_BADQACC, mj::actua_mj_warn_badqacc_idx());
        assert_eq!(mj::mjWARN_BADCTRL, mj::actua_mj_warn_badctrl_idx());
        assert_eq!(mj::mjNWARNING, mj::actua_mj_nwarning_count());
        assert_eq!(mj::mjWARN_BADQPOS, 3);
        assert_eq!(mj::mjWARN_BADQVEL, 4);
        assert_eq!(mj::mjWARN_BADQACC, 5);
        assert_eq!(mj::mjWARN_BADCTRL, 6);
        assert_eq!(mj::mjNWARNING, 7);
    }
}

#[test]
fn mujoco_4_2_version_and_step_smoke() {
    let ver = mj::mujoco_version();
    let ver_str = mj::mujoco_version_string();
    assert!(
        ver >= 420,
        "expected MuJoCo 4.2.x (>=420), got {ver} ({ver_str})"
    );
    assert!(
        ver_str.starts_with("4.2."),
        "expected MuJoCo version string starting with 4.2., got '{ver_str}'"
    );

    let xml = CString::new(
        r#"
        <mujoco model="smoke">
          <option timestep="0.002" gravity="0 0 -9.81" integrator="RK4"/>
          <worldbody>
            <geom name="floor" type="plane" size="5 5 0.1"/>
            <body name="box" pos="0 0 1.0">
              <freejoint name="box_free"/>
              <geom name="box_geom" type="box" size="0.1 0.1 0.1" mass="1.0"/>
            </body>
          </worldbody>
        </mujoco>
        "#,
    )
    .unwrap();

    unsafe {
        let mut err_buf = [0 as c_char; 1024];
        let spec = mj::mj_parseXMLString(
            xml.as_ptr(),
            ptr::null(),
            err_buf.as_mut_ptr(),
            err_buf.len() as i32,
        );
        assert!(
            !spec.is_null(),
            "mj_parseXMLString failed: {:?}",
            CStr::from_ptr(err_buf.as_ptr())
        );

        let model = mj::mj_compile(spec, ptr::null());
        assert!(!model.is_null(), "mj_compile failed");
        assert_eq!(mj::actua_mj_model_nq(model), 7);
        assert_eq!(mj::actua_mj_model_nv(model), 6);

        let data = mj::mj_makeData(model);
        assert!(!data.is_null(), "mj_makeData failed");

        // Capture full deterministic state at t=0
        let sig = mj::mjSTATE_INTEGRATION;
        let state_len = mj::mj_stateSize(model, sig) as usize;
        assert!(state_len > 0);
        let mut state0 = vec![0.0f64; state_len];
        mj::mj_forward(model, data);
        mj::mj_getState(model, data, state0.as_mut_ptr(), sig);

        // Step 50 steps (0.1s) and check gravity drop (~0.049m)
        for _ in 0..50 {
            mj::mj_step(model, data);
        }
        let z_after = *mj::actua_mj_data_qpos(data).add(2);
        assert!(
            z_after < 0.96 && z_after > 0.94,
            "unexpected free-fall z after 0.1s: {z_after}"
        );

        let mut state_after_1 = vec![0.0f64; state_len];
        mj::mj_getState(model, data, state_after_1.as_mut_ptr(), sig);

        // Restore t=0 state and replay 50 steps; assert bit-exact equality
        mj::mj_setState(model, data, state0.as_ptr(), sig);
        mj::mj_forward(model, data);
        for _ in 0..50 {
            mj::mj_step(model, data);
        }
        let mut state_after_2 = vec![0.0f64; state_len];
        mj::mj_getState(model, data, state_after_2.as_mut_ptr(), sig);

        assert_eq!(
            state_after_1
                .iter()
                .map(|x| x.to_bits())
                .collect::<Vec<_>>(),
            state_after_2
                .iter()
                .map(|x| x.to_bits())
                .collect::<Vec<_>>(),
            "state restore + replay must be bit-exact"
        );

        // Verify mjSpec + mj_recompile works in-place preserving existing body state
        let world_name = CString::new("world").unwrap();
        let world = mj::mjs_findBody(spec, world_name.as_ptr());
        assert!(!world.is_null());

        let new_body = mj::mjs_addBody(world, ptr::null());
        assert!(!new_body.is_null());
        let bname = CString::new("added_sphere").unwrap();
        mj::mjs_setName(mj::actua_mjs_body_element(new_body), bname.as_ptr());
        mj::actua_mjs_body_set_pose(
            new_body,
            [1.0, 0.0, 0.5].as_ptr(),
            [1.0, 0.0, 0.0, 0.0].as_ptr(),
        );

        let new_geom = mj::mjs_addGeom(new_body, ptr::null());
        assert!(!new_geom.is_null());
        let gname = CString::new("added_sphere_geom").unwrap();
        mj::mjs_setName(mj::actua_mjs_geom_element(new_geom), gname.as_ptr());
        mj::actua_mjs_geom_configure(
            new_geom,
            mj::mjGEOM_SPHERE,
            [0.05, 0.0, 0.0].as_ptr(),
            [0.5, 0.005, 0.0001].as_ptr(),
            1000.0,
            0.0,
            [0.8, 0.2, 0.2, 1.0].as_ptr(),
        );

        let rc = mj::mj_recompile(spec, ptr::null(), model, data);
        assert_eq!(rc, 0, "mj_recompile failed");
        assert_eq!(mj::actua_mj_model_nbody(model), 3);
        let z_preserved = *mj::actua_mj_data_qpos(data).add(2);
        assert_eq!(
            z_preserved.to_bits(),
            z_after.to_bits(),
            "mj_recompile must preserve existing body qpos"
        );

        mj::mj_deleteData(data);
        mj::mj_deleteModel(model);
        mj::mj_deleteSpec(spec);
    }
}
