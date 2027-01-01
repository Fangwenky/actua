// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Phase 3 (M3) PR 1 tests: deterministic virtual spring-damper drag, zero-teleport continuity,
//! deterministic ZIP `.actuabundle` export/offline bit-exact replay (0.0 error), and security guards.

use actua_dsl::{compile_dsl, CompileOptions};
use actua_kernel::{SimKernel, DEFAULT_SPRING_KD, DEFAULT_SPRING_KP};
use actua_mj::MuJoCoKernel;
use actua_timeline::{
    collect_dsl_vfs_assets, record_actuabundle, replay_and_verify_bundle, ActorKind, ActuaBundle,
    InterventionEvent, InterventionKind, InterventionPayload, TimelineStore,
};
use std::path::PathBuf;

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

#[test]
fn m3_virtual_spring_damper_drag_moves_cup_continuously_without_teleport_and_replays_bit_exact() {
    let examples_dir = repo_root().join("examples");
    let sc_path = examples_dir.join("scenario_c_grasp.actua");
    let dsl_src = std::fs::read_to_string(&sc_path).unwrap();
    let opts = CompileOptions {
        base_dir: Some(examples_dir.clone()),
        cache_dir: Some(std::env::temp_dir().join("actua-m3-spring-cache")),
        sandbox_roots: vec![std::fs::canonicalize(&examples_dir).unwrap()],
        load_meshes: true,
        ..Default::default()
    };
    let scene = compile_dsl(&dsl_src, &opts).unwrap();
    let mut kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let prov = kernel.provenance();

    let cup_init = kernel.body_state("cup").expect("cup body").pos;
    let drag_target = [cup_init[0] + 0.08, cup_init[1] + 0.05, cup_init[2] + 0.02];

    let mut store = TimelineStore::new(32, 250);
    let root = store.register_root(&dsl_src, scene.clone(), &prov);
    store
        .init_branch("main", root, scene.world.seed, &mut kernel)
        .unwrap();

    // Inject quantized spring-damper drag at step 20 for 40 steps (clamped to 15N)
    let drag_ev = InterventionEvent {
        event_id: 1,
        step: 20,
        actor: ActorKind::HumanViewport,
        kind: InterventionKind::DragForce,
        entity: Some("cup".to_string()),
        payload: InterventionPayload::DragForce {
            target_pos: drag_target,
            kp: DEFAULT_SPRING_KP,
            kd: DEFAULT_SPRING_KD,
            max_force_n: 15.0,
            duration_steps: 40,
        },
    };
    // Also inject a robot joint action at step 40 to test combined adversarial + control replay
    let act_ev = InterventionEvent {
        event_id: 2,
        step: 40,
        actor: ActorKind::Policy,
        kind: InterventionKind::ActionCmd,
        entity: Some("arm".to_string()),
        payload: InterventionPayload::SetControl {
            actuator: "arm.actuator1".to_string(),
            value: 0.15,
        },
    };

    // Step one step at a time across the drag window and assert continuous motion (zero teleport!)
    store
        .advance_branch("main", 20, vec![], &mut kernel)
        .unwrap();
    let mut prev_pos = kernel.body_state("cup").unwrap().pos;
    let mut max_step_jump = 0.0f64;

    store
        .advance_branch("main", 1, vec![drag_ev.clone()], &mut kernel)
        .unwrap();
    let p21 = kernel.body_state("cup").unwrap().pos;
    let d0 = ((p21[0] - prev_pos[0]).powi(2)
        + (p21[1] - prev_pos[1]).powi(2)
        + (p21[2] - prev_pos[2]).powi(2))
    .sqrt();
    max_step_jump = max_step_jump.max(d0);
    prev_pos = p21;

    for s in 21..80u64 {
        let evs = if s == 40 {
            vec![act_ev.clone()]
        } else {
            vec![]
        };
        store.advance_branch("main", 1, evs, &mut kernel).unwrap();
        let cur = kernel.body_state("cup").unwrap().pos;
        let step_d = ((cur[0] - prev_pos[0]).powi(2)
            + (cur[1] - prev_pos[1]).powi(2)
            + (cur[2] - prev_pos[2]).powi(2))
        .sqrt();
        max_step_jump = max_step_jump.max(step_d);
        prev_pos = cur;
    }

    let total_disp = ((prev_pos[0] - cup_init[0]).powi(2)
        + (prev_pos[1] - cup_init[1]).powi(2)
        + (prev_pos[2] - cup_init[2]).powi(2))
    .sqrt();
    assert!(
        total_disp > 0.01,
        "virtual spring-damper drag must move the cup noticeably (disp={total_disp:.4}m)"
    );
    assert!(
        max_step_jump < 0.02,
        "body must move continuously under spring-damper force, never teleport (max_step_jump={max_step_jump:.4}m)"
    );

    // Export deterministic ZIP `.actuabundle`, verify byte-for-byte determinism, copy to isolated dir,
    // and replay offline asserting 0.0 error!
    let vfs_assets = collect_dsl_vfs_assets(&dsl_src, &[examples_dir]).unwrap();
    assert!(!vfs_assets.is_empty(), "Scenario C assets must be inlined");

    let events = store.branch_events("main").unwrap();
    let mut rec_kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let bundle = record_actuabundle(
        "scenario_c_grasp",
        "main",
        dsl_src,
        &scene,
        vfs_assets,
        scene.world.seed,
        80,
        &events,
        &mut rec_kernel,
        None,
    )
    .unwrap();

    let bytes_a = bundle.to_zip_bytes().unwrap();
    let bytes_b = bundle.to_zip_bytes().unwrap();
    assert_eq!(
        bytes_a, bytes_b,
        ".actuabundle ZIP must be byte-deterministic"
    );
    assert_eq!(&bytes_a[0..4], b"PK\x03\x04", "must be valid ZIP archive");

    let iso_dir =
        std::env::temp_dir().join(format!("actua-m3-isolated-bundle-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&iso_dir);
    std::fs::create_dir_all(&iso_dir).unwrap();
    let bundle_path = iso_dir.join("scenario_c_drag.actuabundle");
    bundle.save_to_path(&bundle_path).unwrap();

    let loaded = ActuaBundle::load_from_path(&bundle_path).unwrap();
    let vfs_dir = iso_dir.join("vfs_offline");
    std::fs::create_dir_all(&vfs_dir).unwrap();
    loaded.materialize_vfs_assets(&vfs_dir).unwrap();

    let offline_opts = CompileOptions {
        seed_override: Some(loaded.seed),
        base_dir: Some(vfs_dir.clone()),
        cache_dir: Some(vfs_dir.join(".actua-cache")),
        sandbox_roots: vec![std::fs::canonicalize(&vfs_dir).unwrap()],
        load_meshes: true,
        ..Default::default()
    };
    let offline_scene = compile_dsl(&loaded.dsl_source, &offline_opts).unwrap();
    let mut offline_kernel = MuJoCoKernel::from_scene(&offline_scene).unwrap();
    let report = replay_and_verify_bundle(&loaded, &offline_scene, &mut offline_kernel).unwrap();

    assert!(report.bit_exact, "offline replay must be 100% bit-exact");
    assert!(report.state_exact);
    assert!(report.trajectory_exact);
    assert_eq!(report.max_linf_error, 0.0);
    assert_eq!(report.max_body_pos_error_m, 0.0);
    assert_eq!(report.max_qpos_error, 0.0);
    assert_eq!(report.max_ee_pos_error_m, 0.0);
    assert_eq!(report.replayed_state_sha256, bundle.state_sha256);
    assert_eq!(report.replayed_trajectory_sha256, bundle.trajectory_sha256);

    // Tampering a single byte inside ZIP payload must fail CRC/SHA-256 verification!
    let mut tampered = bytes_a.clone();
    if let Some(pos) = tampered.windows(5).position(|w| w == b"cup\",") {
        tampered[pos] = b'X';
        assert!(
            ActuaBundle::from_bytes(&tampered).is_err(),
            "tampered .actuabundle ZIP must be rejected"
        );
    }

    let _ = std::fs::remove_dir_all(&iso_dir);
}

#[test]
fn m3_actuabundle_rejects_zip_slip_member_path() {
    // Craft a minimal valid STORE ZIP containing a zip-slip entry "../evil.txt"
    let name = b"../evil.txt";
    let data = b"pwn";
    let mut buf = Vec::new();
    // Local file header
    buf.extend_from_slice(&0x0403_4b50u32.to_le_bytes());
    buf.extend_from_slice(&20u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0x31f2_63c5u32.to_le_bytes()); // crc32("pwn")
    buf.extend_from_slice(&(data.len() as u32).to_le_bytes());
    buf.extend_from_slice(&(data.len() as u32).to_le_bytes());
    buf.extend_from_slice(&(name.len() as u16).to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(name);
    buf.extend_from_slice(data);
    let cd_offset = buf.len() as u32;
    // Central directory header
    buf.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
    buf.extend_from_slice(&20u16.to_le_bytes());
    buf.extend_from_slice(&20u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0x31f2_63c5u32.to_le_bytes());
    buf.extend_from_slice(&(data.len() as u32).to_le_bytes());
    buf.extend_from_slice(&(data.len() as u32).to_le_bytes());
    buf.extend_from_slice(&(name.len() as u16).to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u32.to_le_bytes());
    buf.extend_from_slice(&0u32.to_le_bytes());
    buf.extend_from_slice(name);
    let cd_size = (buf.len() as u32) - cd_offset;
    // EOCD
    buf.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&1u16.to_le_bytes());
    buf.extend_from_slice(&1u16.to_le_bytes());
    buf.extend_from_slice(&cd_size.to_le_bytes());
    buf.extend_from_slice(&cd_offset.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());

    let err = ActuaBundle::from_bytes(&buf).expect_err("zip-slip path must be rejected");
    assert!(
        err.to_string().contains("zip-slip") || err.to_string().contains("unsafe"),
        "unexpected error: {err}"
    );
}

fn crc32_test(data: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            if crc & 1 != 0 {
                crc = (crc >> 1) ^ 0xedb8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

type ZipTestEntry<'a> = (&'a [u8], &'a [u8], &'a [u8], u16, u16, u32);

/// Helper to craft custom STORE ZIP archives (including adversarial headers / external_attr / mismatches).
fn build_custom_zip(entries: &[ZipTestEntry<'_>]) -> Vec<u8> {
    // Tuple: (local_name, central_name, data, local_method, central_method, external_attr)
    let mut buf = Vec::new();
    let mut offsets = Vec::new();

    for &(l_name, _c_name, data, l_method, _c_method, _ext_attr) in entries {
        offsets.push(buf.len() as u32);
        let crc = crc32_test(data);
        buf.extend_from_slice(&0x0403_4b50u32.to_le_bytes());
        buf.extend_from_slice(&20u16.to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&l_method.to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&crc.to_le_bytes());
        buf.extend_from_slice(&(data.len() as u32).to_le_bytes());
        buf.extend_from_slice(&(data.len() as u32).to_le_bytes());
        buf.extend_from_slice(&(l_name.len() as u16).to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(l_name);
        buf.extend_from_slice(data);
    }

    let cd_offset = buf.len() as u32;
    for (i, &(_l_name, c_name, data, _l_method, c_method, ext_attr)) in entries.iter().enumerate() {
        let crc = crc32_test(data);
        buf.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
        buf.extend_from_slice(&((3u16 << 8) | 20u16).to_le_bytes()); // UNIX made-by
        buf.extend_from_slice(&20u16.to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&c_method.to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&crc.to_le_bytes());
        buf.extend_from_slice(&(data.len() as u32).to_le_bytes());
        buf.extend_from_slice(&(data.len() as u32).to_le_bytes());
        buf.extend_from_slice(&(c_name.len() as u16).to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&0u16.to_le_bytes());
        buf.extend_from_slice(&ext_attr.to_le_bytes());
        buf.extend_from_slice(&offsets[i].to_le_bytes());
        buf.extend_from_slice(c_name);
    }
    let cd_size = (buf.len() as u32) - cd_offset;

    buf.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&(entries.len() as u16).to_le_bytes());
    buf.extend_from_slice(&(entries.len() as u16).to_le_bytes());
    buf.extend_from_slice(&cd_size.to_le_bytes());
    buf.extend_from_slice(&cd_offset.to_le_bytes());
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf
}

#[test]
fn p1_1_actuabundle_rejects_unix_symlink_non_regular_duplicate_mismatch_smuggled_colon_and_oversized(
) {
    use actua_timeline::{validate_bundle_asset_rel_path, BundleError, MAX_ACTUABUNDLE_BYTES};
    use sha2::{Digest, Sha256};

    // 1. UNIX symlink external_attr (0o120777 << 16) -> rejected
    let symlink_zip = build_custom_zip(&[(
        b"vfs/link.obj",
        b"vfs/link.obj",
        b"/etc/passwd",
        0,
        0,
        0o120_777u32 << 16,
    )]);
    let err = ActuaBundle::from_bytes(&symlink_zip).expect_err("UNIX symlink entry must fail");
    assert!(
        err.to_string().contains("non-regular UNIX ZIP entry"),
        "unexpected symlink error: {err}"
    );

    // 2. Duplicate member names -> rejected
    let dup_zip = build_custom_zip(&[
        (b"scene.actua", b"scene.actua", b"world {}", 0, 0, 0),
        (b"scene.actua", b"scene.actua", b"world {}", 0, 0, 0),
    ]);
    let err = ActuaBundle::from_bytes(&dup_zip).expect_err("duplicate member must fail");
    assert!(
        err.to_string().contains("duplicate ZIP member"),
        "unexpected duplicate error: {err}"
    );

    // 3a. Local/central filename mismatch -> rejected
    let name_mismatch_zip =
        build_custom_zip(&[(b"vfs/local.obj", b"vfs/central.obj", b"v 0 0 0\n", 0, 0, 0)]);
    let err = ActuaBundle::from_bytes(&name_mismatch_zip).expect_err("local/central name mismatch");
    assert!(
        err.to_string().contains("local/central filename mismatch"),
        "unexpected filename mismatch error: {err}"
    );

    // 3b. Local/central compression method mismatch -> rejected
    let method_mismatch_zip = build_custom_zip(&[(
        b"scene.actua",
        b"scene.actua",
        b"world {}",
        8, // DEFLATE in local header
        0, // STORE in central directory
        0,
    )]);
    let err =
        ActuaBundle::from_bytes(&method_mismatch_zip).expect_err("local/central method mismatch");
    assert!(
        err.to_string().contains("local/central method mismatch"),
        "unexpected method mismatch error: {err}"
    );

    // 4. Unsigned smuggled extra archive member omitted from manifest.json["files"] -> rejected
    let scene_bytes = b"world { dt: 2ms, seed: 1 }".as_slice();
    let iv_bytes = br#"{"schema_version":1,"events":[],"raw_events":[]}"#.as_slice();
    let act_bytes = br#"{"schema_version":1,"control_period_steps":10,"actions":[]}"#.as_slice();
    let traj_bytes =
        br#"{"schema_version":1,"state_sha256":"aa","trajectory_sha256":"bb","step_digests":[]}"#
            .as_slice();
    let sha = |b: &[u8]| hex::encode(Sha256::digest(b));
    let manifest_bytes = serde_json::to_vec(&serde_json::json!({
        "format": "actuabundle",
        "format_version": "1.0",
        "scene_name": "smuggle_test",
        "seed": 1,
        "dt_s": 0.002,
        "control_period_steps": 10,
        "total_sim_steps": 0,
        "state_sha256": "aa",
        "trajectory_sha256": "bb",
        "platform_provenance": "linux-x86_64",
        "files": {
            "scene.actua": sha(scene_bytes),
            "intervention_log.json": sha(iv_bytes),
            "actions.json": sha(act_bytes),
            "trajectory_hashes.json": sha(traj_bytes)
        }
    }))
    .unwrap();
    let smuggled_zip = build_custom_zip(&[
        (b"actions.json", b"actions.json", act_bytes, 0, 0, 0),
        (
            b"intervention_log.json",
            b"intervention_log.json",
            iv_bytes,
            0,
            0,
            0,
        ),
        (b"manifest.json", b"manifest.json", &manifest_bytes, 0, 0, 0),
        (b"scene.actua", b"scene.actua", scene_bytes, 0, 0, 0),
        (
            b"trajectory_hashes.json",
            b"trajectory_hashes.json",
            traj_bytes,
            0,
            0,
            0,
        ),
        (
            b"vfs/smuggled.obj",
            b"vfs/smuggled.obj",
            b"v 1 2 3\n",
            0,
            0,
            0,
        ),
    ]);
    let err = ActuaBundle::from_bytes(&smuggled_zip)
        .expect_err("unsigned smuggled member must be rejected");
    assert!(
        err.to_string().contains("unsigned extra archive member"),
        "unexpected smuggled error: {err}"
    );

    // 5. Colon / Windows drive prefixes rejected in both validator and ZIP parser
    for bad in ["C:/evil", "vfs/C:/evil", "assets/file:ads"] {
        assert!(
            validate_bundle_asset_rel_path(bad).is_err(),
            "expected '{bad}' to be rejected"
        );
        let bad_zip = build_custom_zip(&[(bad.as_bytes(), bad.as_bytes(), b"x", 0, 0, 0)]);
        assert!(
            ActuaBundle::from_bytes(&bad_zip).is_err(),
            "expected ZIP entry '{bad}' to be rejected"
        );
    }

    // 6. Pre-read oversized file rejection via sparse file (zero RAM allocation)
    let big_path = std::env::temp_dir().join(format!(
        "actua-oversized-bundle-test-{}.actuabundle",
        std::process::id()
    ));
    let _ = std::fs::remove_file(&big_path);
    let f = std::fs::File::create(&big_path).unwrap();
    f.set_len((MAX_ACTUABUNDLE_BYTES as u64) + 1).unwrap();
    drop(f);
    let err = ActuaBundle::load_from_path(&big_path)
        .expect_err("oversized bundle file must fail before reading into RAM");
    assert!(
        matches!(err, BundleError::SizeLimitExceeded { .. }),
        "expected SizeLimitExceeded, got {err:?}"
    );
    let _ = std::fs::remove_file(&big_path);
}

#[test]
fn p2_5_collect_dsl_vfs_assets_excludes_cache_and_unrelated_files_when_xml_at_root() {
    use actua_timeline::collect_dsl_vfs_assets;

    let tmp =
        std::env::temp_dir().join(format!("actua-p2-5-root-xml-bundle-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(tmp.join(".actua-cache")).unwrap();
    std::fs::create_dir_all(tmp.join("meshes")).unwrap();

    std::fs::write(
        tmp.join("robot_at_root.xml"),
        r#"<mujoco model="root_bot">
  <compiler meshdir="meshes"/>
  <asset><mesh name="base" file="link0.stl"/></asset>
  <worldbody><body name="b"><geom type="mesh" mesh="base"/></body></worldbody>
</mujoco>"#,
    )
    .unwrap();
    std::fs::write(tmp.join("meshes/link0.stl"), b"solid s\nendsolid s\n").unwrap();
    std::fs::write(tmp.join(".actua-cache/secret_cache.bin"), b"CACHE_DATA").unwrap();
    std::fs::write(tmp.join("unrelated_workspace.txt"), b"DO_NOT_BUNDLE").unwrap();

    let dsl = r#"
world { gravity: -9.81 m/s^2, dt: 2ms, seed: 1 }
bot = robot("robot_at_root.xml", format="mjcf")
"#;
    let assets = collect_dsl_vfs_assets(dsl, std::slice::from_ref(&tmp)).unwrap();
    assert!(
        assets.contains_key("robot_at_root.xml"),
        "expected robot XML in assets: {:?}",
        assets.keys().collect::<Vec<_>>()
    );
    assert!(
        assets.contains_key("meshes/link0.stl"),
        "expected referenced mesh in assets: {:?}",
        assets.keys().collect::<Vec<_>>()
    );
    assert!(
        !assets.keys().any(|k| k.contains(".actua-cache")),
        ".actua-cache files must NEVER be bundled: {:?}",
        assets.keys().collect::<Vec<_>>()
    );
    assert!(
        !assets.contains_key("unrelated_workspace.txt"),
        "unrelated root workspace files must NEVER be bundled: {:?}",
        assets.keys().collect::<Vec<_>>()
    );

    let _ = std::fs::remove_dir_all(&tmp);
}
