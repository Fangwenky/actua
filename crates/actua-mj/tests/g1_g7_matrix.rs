// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Explicit verification matrix for all 7 open-source robot import gaps (G1–G7)
//! plus watertight ISO flange CAD validation.

use actua_kernel::{
    analyze_manifold, compute_mass_properties, load_and_sanitize_robot_xml, load_mesh_file,
    EntitySpec, GeometryPrimitive, Pose, RobotActuatorSpec, RobotSpec, SceneSpec, SimKernel,
    MAX_ROBOT_MESH_ASSET_BYTES, MAX_ROBOT_XML_FILE_BYTES, MAX_ROBOT_XML_TOTAL_BYTES,
};
use actua_mj::MuJoCoKernel;
use std::fs;
use std::path::PathBuf;

const SIMPLE_OBJ: &str = "\
v 0.0 0.0 0.0
v 0.1 0.0 0.0
v 0.0 0.1 0.0
v 0.0 0.0 0.1
vn 0.0 0.0 -1.0
vn 0.0 -1.0 0.0
vn -1.0 0.0 0.0
vn 0.57735 0.57735 0.57735
f 1//1 3//1 2//1
f 1//2 2//2 4//2
f 2//4 3//4 4//4
f 3//3 1//3 4//3
";

const SIMPLE_DAE: &str = r##"<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <unit meter="1.0" name="meter"/>
    <up_axis>Z_UP</up_axis>
  </asset>
  <library_geometries>
    <geometry id="link-mesh" name="link">
      <mesh>
        <source id="pos">
          <float_array id="pos-arr" count="12">0 0 0  0.1 0 0  0 0.1 0  0 0 0.1</float_array>
        </source>
        <vertices id="verts">
          <input semantic="POSITION" source="#pos"/>
        </vertices>
        <triangles count="4">
          <input semantic="VERTEX" source="#verts" offset="0"/>
          <p>0 2 1  0 1 3  1 2 3  2 0 3</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
</COLLADA>"##;

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
}

fn make_robot_scene(
    name: &str,
    format: &str,
    xml_content: String,
    vfs_assets: std::collections::BTreeMap<String, Vec<u8>>,
    mimic_joints: Vec<actua_kernel::UrdfMimicJoint>,
    add_fallback_actuator: bool,
) -> SceneSpec {
    let mut rspec = RobotSpec {
        uri: format!("test://{name}"),
        format: format.to_string(),
        xml_content: Some(xml_content),
        vfs_assets,
        initial_pose_name: Some("home".to_string()),
        mimic_joints,
        ..RobotSpec::default()
    };
    if add_fallback_actuator {
        rspec.actuators.push(RobotActuatorSpec {
            target: None,
            mode: "position".to_string(),
            kp: 60.0,
            kd: 6.0,
            max_torque: 20.0,
            ctrl_range: None,
        });
    }
    SceneSpec {
        entities: vec![EntitySpec {
            name: name.to_string(),
            primitive: GeometryPrimitive::Robot {
                uri: format!("test://{name}"),
                format: format.to_string(),
            },
            is_static: false,
            material: Default::default(),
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
            robot: Some(rspec),
        }],
        ..SceneSpec::default()
    }
}

#[test]
fn g1_g2_g6_unnamed_mesh_vfs_budgets_and_include_meshdir_inheritance() {
    // G2: Verify updated budget constants
    assert_eq!(MAX_ROBOT_XML_FILE_BYTES, 16 * 1024 * 1024);
    assert_eq!(MAX_ROBOT_MESH_ASSET_BYTES, 32 * 1024 * 1024);
    assert_eq!(MAX_ROBOT_XML_TOTAL_BYTES, 128 * 1024 * 1024);

    let dir = std::env::temp_dir().join(format!("actua-g1-g6-test-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(dir.join("assets")).unwrap();
    fs::write(dir.join("assets/my_link_shell.obj"), SIMPLE_OBJ).unwrap();

    // G1 + G6: parent declares meshdir="assets", included file omits `name` on <mesh file="my_link_shell.obj"/>
    fs::write(
        dir.join("sub_meshes.xml"),
        r#"<mujocoinclude>
  <asset>
    <mesh file="my_link_shell.obj"/>
    <material name="ceramic_red" rgba="0.85 0.15 0.12 1" specular="0.6" shininess="0.5"/>
  </asset>
</mujocoinclude>"#,
    )
    .unwrap();
    let root_xml = dir.join("robot.xml");
    fs::write(
        &root_xml,
        r#"<mujoco model="g1_g6_bot">
  <compiler angle="radian" meshdir="assets"/>
  <include file="sub_meshes.xml"/>
  <worldbody>
    <body name="link0">
      <geom name="vis" type="mesh" mesh="my_link_shell" material="ceramic_red" contype="0" conaffinity="0" group="2"/>
      <geom name="col" type="box" size="0.05 0.05 0.05" contype="1" conaffinity="1" group="3"/>
    </body>
  </worldbody>
</mujoco>"#,
    )
    .unwrap();

    let san = load_and_sanitize_robot_xml(&root_xml, std::slice::from_ref(&dir)).unwrap();
    // G1: name="my_link_shell" injected into included XML
    let inc_bytes = san
        .vfs_assets
        .iter()
        .find(|(k, _)| k.ends_with(".xml"))
        .expect("included XML in VFS")
        .1;
    let inc_str = std::str::from_utf8(inc_bytes).unwrap();
    assert!(
        inc_str.contains("name=\"my_link_shell\""),
        "expected G1 auto-injected mesh name, got: {inc_str}"
    );

    // Compile in MuJoCo and verify G3 (material RGBA, visual/collision separation, smooth normals)
    let scene = make_robot_scene(
        "bot",
        "mjcf",
        san.xml_content,
        san.vfs_assets,
        vec![],
        false,
    );
    let kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    let snap = kernel.render_snapshot();
    assert_eq!(snap.meshes.len(), 1);
    assert_eq!(
        snap.meshes[0].normals.len(),
        snap.meshes[0].vertices.len(),
        "G3: smooth normals must match vertex count"
    );
    let vis = snap.geoms.iter().find(|g| g.name == "bot.vis").unwrap();
    let col = snap.geoms.iter().find(|g| g.name == "bot.col").unwrap();
    assert!(vis.is_visual && !vis.is_collision);
    assert!(!col.is_visual && col.is_collision);
    assert!(
        (vis.rgba[0] - 0.85).abs() < 0.01 && (vis.rgba[1] - 0.15).abs() < 0.01,
        "G3: mat_rgba must be applied instead of default gray, got {:?}",
        vis.rgba
    );

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn g4_g5_franka_panda_tendon_dedup_home_keyframe_and_ee_site() {
    let panda_xml = workspace_root().join("examples/robots/franka_emika_panda/panda.xml");
    let san = load_and_sanitize_robot_xml(&panda_xml, &[]).unwrap();
    let scene = make_robot_scene(
        "panda",
        "mjcf",
        san.xml_content,
        san.vfs_assets,
        san.mimic_joints,
        true, // even with fallback actuator spec, G4 must NOT duplicate Panda's 8 native actuators!
    );
    let mut kernel = MuJoCoKernel::from_scene(&scene).unwrap();

    // G4: Exactly 8 actuators (7 arm + 1 tendon split gripper), zero duplicates!
    let acts = kernel.actuator_states();
    assert_eq!(
        acts.len(),
        8,
        "G4: Panda must have exactly 8 native actuators (no duplicates), got: {:?}",
        acts.iter().map(|a| &a.name).collect::<Vec<_>>()
    );
    let grip_act = acts
        .iter()
        .find(|a| a.name == "panda.actuator8")
        .expect("panda.actuator8 missing");
    assert_eq!(
        grip_act.tendon.as_deref(),
        Some("panda.split"),
        "G4: actuator8 must expose mjTRN_TENDON 'panda.split'"
    );

    // G5: EE site must be on `panda.hand` (NOT movable finger!)
    let ee = kernel
        .site_state("panda.ee")
        .expect("panda.ee site missing");
    assert_eq!(
        ee.body, "panda.hand",
        "G5: panda.ee must attach to panda.hand, got {}",
        ee.body
    );

    // G5: Home keyframe qpos + ctrl synced -> steady standstill for 250 steps (0.5s) with zero fling/collapse
    let q0 = kernel.qpos();
    assert!(
        (q0[3] - (-std::f64::consts::FRAC_PI_2)).abs() < 1e-3,
        "G5: joint4 should start at home keyframe -1.57079, got {}",
        q0[3]
    );
    assert!(
        (grip_act.ctrl - 255.0).abs() < 1e-3,
        "G5: actuator8 ctrl should start at home keyframe 255.0, got {}",
        grip_act.ctrl
    );

    kernel.step_n(250).unwrap();
    let q1 = kernel.qpos();
    let max_drift = q0
        .iter()
        .zip(q1.iter())
        .map(|(a, b)| (a - b).abs())
        .fold(0.0f64, f64::max);
    assert!(
        max_drift < 0.05,
        "G5: Panda home keyframe drifted too much over 0.5s: max_drift={max_drift:.4} rad"
    );
}

#[test]
fn g7_urdf_compiler_injection_package_uri_sandbox_dae_conversion_and_mimic_equality() {
    let base = std::env::temp_dir().join(format!("actua-g7-test-{}", std::process::id()));
    let _ = fs::remove_dir_all(&base);
    let pkg_root = base.join("my_robot_pkg");
    let urdf_dir = pkg_root.join("urdf");
    let mesh_dir = pkg_root.join("meshes");
    let outside_dir = base.join("outside");
    fs::create_dir_all(&urdf_dir).unwrap();
    fs::create_dir_all(&mesh_dir).unwrap();
    fs::create_dir_all(&outside_dir).unwrap();

    fs::write(
        pkg_root.join("package.xml"),
        "<package><name>my_robot_pkg</name></package>",
    )
    .unwrap();
    fs::write(mesh_dir.join("finger.dae"), SIMPLE_DAE).unwrap();
    fs::write(outside_dir.join("secret.dae"), SIMPLE_DAE).unwrap();

    // 1. Valid URDF using package://, Collada .dae visual mesh, and <mimic> joint, WITHOUT <mujoco> tag
    let urdf_path = urdf_dir.join("gripper.urdf");
    fs::write(
        &urdf_path,
        r#"<robot name="test_gripper">
  <link name="palm">
    <inertial><mass value="1.0"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual>
      <geometry><mesh filename="package://my_robot_pkg/meshes/finger.dae"/></geometry>
      <material name="blue"><color rgba="0.1 0.4 0.9 1.0"/></material>
    </visual>
    <collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision>
  </link>
  <link name="finger_left">
    <inertial><mass value="0.1"/><inertia ixx="0.001" iyy="0.001" izz="0.001" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><box size="0.02 0.02 0.06"/></geometry></visual>
  </link>
  <link name="finger_right">
    <inertial><mass value="0.1"/><inertia ixx="0.001" iyy="0.001" izz="0.001" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><box size="0.02 0.02 0.06"/></geometry></visual>
  </link>
  <joint name="j_left" type="prismatic">
    <parent link="palm"/><child link="finger_left"/>
    <origin xyz="0 0.03 0.05"/>
    <axis xyz="0 1 0"/>
    <limit lower="0.0" upper="0.05" effort="20" velocity="1"/>
  </joint>
  <joint name="j_right" type="prismatic">
    <parent link="palm"/><child link="finger_right"/>
    <origin xyz="0 -0.03 0.05"/>
    <axis xyz="0 -1 0"/>
    <limit lower="0.0" upper="0.05" effort="20" velocity="1"/>
    <mimic joint="j_left" multiplier="1.0" offset="0.0"/>
  </joint>
</robot>"#,
    )
    .unwrap();

    // Allowed when pkg_root is the sandbox root
    let san = load_and_sanitize_robot_xml(&urdf_path, std::slice::from_ref(&pkg_root)).unwrap();
    // G7a: auto-injected <mujoco><compiler .../></mujoco>
    assert!(san.xml_content.contains("discardvisual=\"false\""));
    assert!(san.xml_content.contains("balanceinertia=\"true\""));
    // G7c: .dae converted in-memory to .obj VFS entry
    assert!(
        san.vfs_assets.keys().any(|k| k.ends_with(".obj")),
        "G7c: expected converted .obj key in VFS assets, got {:?}",
        san.vfs_assets.keys().collect::<Vec<_>>()
    );
    // G7d: <mimic> extracted
    assert_eq!(san.mimic_joints.len(), 1);
    assert_eq!(san.mimic_joints[0].joint, "j_right");
    assert_eq!(san.mimic_joints[0].mimic_joint, "j_left");

    // Compile in MuJoCo & verify mimic equality physically couples j_right to j_left!
    let scene = make_robot_scene(
        "g",
        "urdf",
        san.xml_content,
        san.vfs_assets,
        san.mimic_joints,
        true,
    );
    let mut kernel = MuJoCoKernel::from_scene(&scene).unwrap();
    // Visual .dae mesh must have been compiled into mjModel!
    let sg = kernel.extract_scene_graph("g7", "g7");
    assert!(
        !sg.meshes.is_empty(),
        "G7a+G7c: converted Collada visual mesh must appear in scene graph"
    );
    assert!(
        kernel.resolve_equality("g.mimic_j_right").is_some(),
        "G7d: mimic equality constraint must exist in mjModel"
    );
    // Drive j_left to 0.035m and step: j_right must track j_left via mjEQ_JOINT!
    let mut targets = std::collections::BTreeMap::new();
    targets.insert("g.j_left".to_string(), 0.035);
    kernel.set_joint_targets(&targets).unwrap();
    kernel.step_n(200).unwrap();
    let jstates = kernel.joint_states();
    let jl = jstates.iter().find(|j| j.name == "g.j_left").unwrap().qpos;
    let jr = jstates.iter().find(|j| j.name == "g.j_right").unwrap().qpos;
    assert!(
        jl > 0.015 && (jl - jr).abs() < 0.005,
        "G7d: j_right ({jr:.4}) must mimic j_left ({jl:.4}) via mjEQ_JOINT"
    );

    // G7b: Strictly block package:// or ../ escaping outside --root!
    let escape_urdf = urdf_dir.join("escape.urdf");
    fs::write(
        &escape_urdf,
        r#"<robot name="evil">
  <link name="l"><visual><geometry><mesh filename="../../outside/secret.dae"/></geometry></visual></link>
</robot>"#,
    )
    .unwrap();
    assert!(
        load_and_sanitize_robot_xml(&escape_urdf, std::slice::from_ref(&pkg_root)).is_err(),
        "G7b: ../ escape outside --root must be rejected"
    );
    // Also block package:// when sandbox_roots is narrower than pkg_root
    assert!(
        load_and_sanitize_robot_xml(&urdf_path, std::slice::from_ref(&urdf_dir)).is_err(),
        "G7b: package:// resolving outside configured --root must be rejected"
    );

    let _ = fs::remove_dir_all(&base);
}

#[test]
fn iso_flange_bracket_stl_is_strictly_watertight_and_within_spec() {
    let stl_path = workspace_root().join("examples/assets/iso_flange_bracket.stl");
    let meta = fs::metadata(&stl_path).expect("iso_flange_bracket.stl must exist");
    let size_bytes = meta.len();
    assert!(
        (220_000..=420_000).contains(&size_bytes),
        "expected STL size ~220-400 KB, got {size_bytes} bytes"
    );

    let mesh = load_mesh_file(&stl_path, 0.001).expect("load iso_flange_bracket.stl");
    let (open_edges, non_manifold, has_non_finite) = analyze_manifold(&mesh);
    assert_eq!(
        open_edges, 0,
        "iso_flange_bracket.stl must have 0 open edges"
    );
    assert_eq!(
        non_manifold, 0,
        "iso_flange_bracket.stl must have 0 non-manifold edges"
    );
    assert!(
        !has_non_finite,
        "iso_flange_bracket.stl must have all finite vertices"
    );
    let mass_props = compute_mass_properties(&mesh, 2700.0, None);
    assert!(
        mass_props.is_valid && mass_props.volume_m3 > 0.0,
        "iso_flange_bracket.stl must have positive signed volume and valid inertia, got {:?}",
        mass_props
    );
    assert!(
        (4500..=8000).contains(&mesh.triangles.len()),
        "expected triangle count in 4500..=8000, got {}",
        mesh.triangles.len()
    );

    // P2-2: Zero collinear / zero-area degenerate triangles (every triangle area > 1e-10 m^2)
    let mut min_triangle_area = f64::INFINITY;
    for &[i0, i1, i2] in &mesh.triangles {
        let a = mesh.vertices[i0 as usize];
        let b = mesh.vertices[i1 as usize];
        let c = mesh.vertices[i2 as usize];
        let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let cross = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let area = 0.5 * (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        if area < min_triangle_area {
            min_triangle_area = area;
        }
    }
    assert!(
        min_triangle_area > 1e-10,
        "iso_flange_bracket.stl must have 0 degenerate triangles (min_triangle_area > 1e-10 m^2), got {min_triangle_area:.3e}"
    );
}
