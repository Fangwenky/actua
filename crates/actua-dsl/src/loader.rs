// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Universal zero-boilerplate model loader (`load_any_model`) for `.actua`, `.xml`/`.mjcf`,
//! `.urdf`, and `.stl`/`.obj`/`.glb`/`.gltf`/`.3mf` files (SimArchitect §2.1).

use crate::compiler::{compile_dsl, look_at_quat, CompileOptions};
use crate::materials::lookup_material;
use actua_kernel::{
    is_path_within_sandbox, load_and_sanitize_robot_xml, load_mesh_file, AssetCache, CameraSpec,
    ColliderMode, ColliderSpec, EntitySpec, GeometryPrimitive, Integrator, Pose, RobotActuatorSpec,
    RobotSpec, SanitizedRobotXml, SceneSpec, WorldConfig,
};
use glam::DVec3;
use std::fs;
use std::path::{Path, PathBuf};

/// Detected input asset kind for `load_any_model`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModelInputKind {
    ActuaDsl,
    MjcfXml,
    UrdfXml,
    MeshAsset,
}

/// Auto-staging configuration for `load_any_model`.
#[derive(Debug, Clone)]
pub struct AutoStageOptions {
    pub sandbox_roots: Vec<PathBuf>,
    pub cache_dir: Option<PathBuf>,
    pub seed_override: Option<u64>,
    /// Keyframe name to apply on startup (defaults to `"home"` if present).
    pub keyframe_override: Option<String>,
    /// Whether to auto-stage a ground floor when loading bare robots/meshes (default `true`).
    pub auto_floor: bool,
    /// Optional unit override for bare mesh assets (`"m"`, `"mm"`, `"cm"`, `"in"`).
    /// When `None`, auto-detects `"mm"` if raw max dimension > 5.0 else `"m"`.
    pub unit_override: Option<String>,
}

impl Default for AutoStageOptions {
    fn default() -> Self {
        Self {
            sandbox_roots: Vec::new(),
            cache_dir: None,
            seed_override: None,
            keyframe_override: Some("home".to_string()),
            auto_floor: true,
            unit_override: None,
        }
    }
}

/// Compiled output of `load_any_model`, ready for `MuJoCoKernel` and `StudioSession`.
#[derive(Debug, Clone)]
pub struct LoadedModel {
    pub kind: ModelInputKind,
    pub scene_id: String,
    pub scene_name: String,
    pub dsl_source: String,
    pub scene: SceneSpec,
    /// Present when loading a self-contained MJCF scene that already includes its own ground plane.
    pub standalone_mjcf: Option<SanitizedRobotXml>,
    pub keyframe: Option<String>,
}

/// Detect the `ModelInputKind` of `path` by extension and (for `.xml`) root tag sniffing.
pub fn detect_model_kind(path: &Path) -> Result<ModelInputKind, String> {
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "actua" => Ok(ModelInputKind::ActuaDsl),
        "mjcf" => Ok(ModelInputKind::MjcfXml),
        "urdf" => Ok(ModelInputKind::UrdfXml),
        "stl" | "obj" | "glb" | "gltf" | "3mf" => Ok(ModelInputKind::MeshAsset),
        "xml" => {
            let head = read_xml_prefix(path, 4096)?;
            if xml_root_tag_is_robot(&head) {
                Ok(ModelInputKind::UrdfXml)
            } else {
                Ok(ModelInputKind::MjcfXml)
            }
        }
        other => Err(format!(
            "unsupported model file extension '.{other}' for '{}' (expected .actua, .xml, .mjcf, .urdf, .stl, .obj, .glb, .gltf)",
            path.display()
        )),
    }
}

/// Universal zero-boilerplate loader accepting `.actua`, `.xml`/`.mjcf`, `.urdf`, `.stl`, `.obj`, `.glb`.
pub fn load_any_model(path: &Path, opts: &AutoStageOptions) -> Result<LoadedModel, String> {
    let meta =
        fs::metadata(path).map_err(|e| format!("failed to access '{}': {e}", path.display()))?;
    if !meta.is_file() {
        return Err(format!("'{}' is not a regular file", path.display()));
    }
    let canon = fs::canonicalize(path)
        .map_err(|e| format!("failed to canonicalize '{}': {e}", path.display()))?;
    if !opts.sandbox_roots.is_empty() && !is_path_within_sandbox(&canon, &opts.sandbox_roots) {
        return Err(format!(
            "sandbox violation: '{}' escapes configured --root",
            path.display()
        ));
    }

    let kind = detect_model_kind(&canon)?;
    let stem = canon
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("actua_model");
    let scene_id = sanitize_identifier(stem);
    let scene_name = stem.replace('_', " ");

    match kind {
        ModelInputKind::ActuaDsl => load_actua_dsl(&canon, &scene_id, &scene_name, opts),
        ModelInputKind::MjcfXml => load_mjcf_model(&canon, &scene_id, &scene_name, opts),
        ModelInputKind::UrdfXml => load_urdf_model(&canon, &scene_id, &scene_name, opts),
        ModelInputKind::MeshAsset => load_mesh_model(&canon, &scene_id, &scene_name, opts),
    }
}

fn load_actua_dsl(
    canon: &Path,
    scene_id: &str,
    scene_name: &str,
    opts: &AutoStageOptions,
) -> Result<LoadedModel, String> {
    let src = fs::read_to_string(canon)
        .map_err(|e| format!("failed to read '{}': {e}", canon.display()))?;
    let base_dir = canon.parent().map(Path::to_path_buf);
    let cache_dir = opts.cache_dir.clone().or_else(|| {
        base_dir
            .as_ref()
            .map(|d| d.join(".actua-cache"))
            .or_else(|| Some(PathBuf::from(".actua-cache")))
    });
    let sandbox_roots = if !opts.sandbox_roots.is_empty() {
        opts.sandbox_roots.clone()
    } else {
        base_dir.clone().into_iter().collect()
    };
    let copts = CompileOptions {
        seed_override: opts.seed_override,
        base_dir,
        cache_dir,
        sandbox_roots,
        load_meshes: true,
        ..Default::default()
    };
    let scene = compile_dsl(&src, &copts).map_err(|e| e.to_string())?;
    Ok(LoadedModel {
        kind: ModelInputKind::ActuaDsl,
        scene_id: scene_id.to_string(),
        scene_name: scene_name.to_string(),
        dsl_source: src,
        scene,
        standalone_mjcf: None,
        keyframe: opts.keyframe_override.clone(),
    })
}

fn load_mjcf_model(
    canon: &Path,
    scene_id: &str,
    scene_name: &str,
    opts: &AutoStageOptions,
) -> Result<LoadedModel, String> {
    let sanitized =
        load_and_sanitize_robot_xml(canon, &opts.sandbox_roots).map_err(|e| e.to_string())?;
    let has_ground_plane = mjcf_contains_plane(&sanitized);

    if has_ground_plane || !opts.auto_floor {
        let mut world = WorldConfig::default();
        if let Some(seed) = opts.seed_override {
            world.seed = seed;
        }
        let scene = SceneSpec {
            world,
            ..SceneSpec::default()
        };
        let dsl_source = format!(
            "# Auto-loaded standalone MJCF: {}\n",
            canon
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("model.xml")
        );
        return Ok(LoadedModel {
            kind: ModelInputKind::MjcfXml,
            scene_id: scene_id.to_string(),
            scene_name: scene_name.to_string(),
            dsl_source,
            scene,
            standalone_mjcf: Some(sanitized),
            keyframe: opts.keyframe_override.clone(),
        });
    }

    let scene = build_robot_stage_scene(scene_id, canon, "mjcf", sanitized, opts);
    let dsl_source = format!(
        "# Auto-staged MJCF robot: {}\nworld {{ dt: 2ms; integrator: \"implicitfast\"; seed: {}; }}\nfloor = plane() | mat(\"concrete\")\n{scene_id} = robot(\"{}\", format=\"mjcf\") | pose(\"home\")\n",
        canon.file_name().and_then(|s| s.to_str()).unwrap_or("robot.xml"),
        scene.world.seed,
        canon.display().to_string().replace('\\', "/"),
    );

    Ok(LoadedModel {
        kind: ModelInputKind::MjcfXml,
        scene_id: scene_id.to_string(),
        scene_name: scene_name.to_string(),
        dsl_source,
        scene,
        standalone_mjcf: None,
        keyframe: opts.keyframe_override.clone(),
    })
}

fn load_urdf_model(
    canon: &Path,
    scene_id: &str,
    scene_name: &str,
    opts: &AutoStageOptions,
) -> Result<LoadedModel, String> {
    let sanitized =
        load_and_sanitize_robot_xml(canon, &opts.sandbox_roots).map_err(|e| e.to_string())?;
    let scene = build_robot_stage_scene(scene_id, canon, "urdf", sanitized, opts);
    let dsl_source = format!(
        "# Auto-staged URDF robot: {}\nworld {{ dt: 2ms; integrator: \"implicitfast\"; seed: {}; }}\nfloor = plane() | mat(\"concrete\")\n{scene_id} = robot(\"{}\", format=\"urdf\") | pose(\"home\")\n",
        canon.file_name().and_then(|s| s.to_str()).unwrap_or("robot.urdf"),
        scene.world.seed,
        canon.display().to_string().replace('\\', "/"),
    );

    Ok(LoadedModel {
        kind: ModelInputKind::UrdfXml,
        scene_id: scene_id.to_string(),
        scene_name: scene_name.to_string(),
        dsl_source,
        scene,
        standalone_mjcf: None,
        keyframe: opts.keyframe_override.clone(),
    })
}

fn build_robot_stage_scene(
    robot_name: &str,
    canon: &Path,
    format: &str,
    sanitized: SanitizedRobotXml,
    opts: &AutoStageOptions,
) -> SceneSpec {
    let mut world = WorldConfig {
        gravity: [0.0, 0.0, -9.81],
        dt_s: 0.002,
        integrator: Integrator::ImplicitFast,
        solver_iters: 50,
        control_rate_hz: Some(50.0),
        seed: opts.seed_override.unwrap_or(42),
    };
    if let Some(s) = opts.seed_override {
        world.seed = s;
    }

    let mut entities = Vec::new();
    if opts.auto_floor {
        let floor_mat = lookup_material("concrete").unwrap_or_default();
        entities.push(EntitySpec {
            name: "floor".to_string(),
            primitive: GeometryPrimitive::Plane { size: [5.0, 5.0] },
            is_static: true,
            material: floor_mat,
            mass_override: None,
            inertia_override: None,
            collider: ColliderSpec::default(),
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
        });
    }

    let uri = canon.to_string_lossy().into_owned();
    let robot_spec = RobotSpec {
        uri: uri.clone(),
        format: format.to_string(),
        resolved_path: Some(uri.clone()),
        xml_content: Some(sanitized.xml_content),
        vfs_assets: sanitized.vfs_assets,
        load_error: None,
        joint_groups: Default::default(),
        ee_site: Some("ee".to_string()),
        ee_body: None,
        ee_offset: [0.0, 0.0, 0.065],
        gripper: None,
        initial_pose_name: opts
            .keyframe_override
            .clone()
            .or_else(|| Some("home".to_string())),
        initial_qpos: Default::default(),
        // G4 ensures these fallback PD actuators are ONLY synthesized for unactuated joints
        // (e.g. URDF joints), NEVER duplicating native Menagerie MJCF actuators!
        actuators: vec![RobotActuatorSpec {
            target: None,
            mode: "position".to_string(),
            kp: 80.0,
            kd: 8.0,
            max_torque: 25.0,
            ctrl_range: None,
        }],
        mimic_joints: sanitized.mimic_joints,
    };

    entities.push(EntitySpec {
        name: robot_name.to_string(),
        primitive: GeometryPrimitive::Robot {
            uri,
            format: format.to_string(),
        },
        is_static: false,
        material: lookup_material("steel").unwrap_or_default(),
        mass_override: None,
        inertia_override: None,
        collider: ColliderSpec::default(),
        pose: Pose::identity(),
        initial_vel: [0.0; 3],
        initial_ang_vel: [0.0; 3],
        probes: vec![
            "qpos".to_string(),
            "qvel".to_string(),
            "ee_pose".to_string(),
        ],
        mount_parent: None,
        actuator: None,
        camera: None,
        source_span: None,
        mesh_analysis: None,
        robot: Some(robot_spec),
    });

    // Studio third-person camera aimed at robot workspace center
    let cam_pos = [1.05, -0.95, 0.85];
    let cam_q = look_at_quat(
        DVec3::from_array(cam_pos),
        DVec3::new(0.0, 0.0, 0.35),
        DVec3::Z,
    );
    let cam_quat = [cam_q.w, cam_q.x, cam_q.y, cam_q.z];
    entities.push(EntitySpec {
        name: "cam_front".to_string(),
        primitive: GeometryPrimitive::Camera,
        is_static: true,
        material: Default::default(),
        mass_override: None,
        inertia_override: None,
        collider: ColliderSpec::default(),
        pose: Pose {
            pos: cam_pos,
            quat: cam_quat,
        },
        initial_vel: [0.0; 3],
        initial_ang_vel: [0.0; 3],
        probes: Vec::new(),
        mount_parent: None,
        actuator: None,
        camera: Some(CameraSpec {
            res: [320, 240],
            fov_deg: 45.0,
            channels: vec!["rgb".to_string(), "depth".to_string()],
            near: 0.05,
            far: 8.0,
            mount_offset: [0.0; 3],
            mount_quat: [1.0, 0.0, 0.0, 0.0],
        }),
        source_span: None,
        mesh_analysis: None,
        robot: None,
    });

    SceneSpec {
        world,
        entities,
        ..SceneSpec::default()
    }
}

fn load_mesh_model(
    canon: &Path,
    scene_id: &str,
    scene_name: &str,
    opts: &AutoStageOptions,
) -> Result<LoadedModel, String> {
    // Auto-detect unit scale if not explicitly overridden: CAD STLs exported in mm typically
    // have dimensions > 5.0 (e.g. 120 mm), while meters assets are <= 5.0.
    let unit_scale = match opts.unit_override.as_deref() {
        Some("mm") => 0.001,
        Some("cm") => 0.01,
        Some("in") => 0.0254,
        Some("m") => 1.0,
        _ => {
            let probe = load_mesh_file(canon, 1.0).map_err(|e| e.to_string())?;
            let (mut mn, mut mx) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for v in &probe.vertices {
                for a in 0..3 {
                    mn[a] = mn[a].min(v[a]);
                    mx[a] = mx[a].max(v[a]);
                }
            }
            let max_dim = (mx[0] - mn[0]).max(mx[1] - mn[1]).max(mx[2] - mn[2]);
            if max_dim.is_finite() && max_dim > 5.0 {
                0.001
            } else {
                1.0
            }
        }
    };

    let mesh = load_mesh_file(canon, unit_scale).map_err(|e| e.to_string())?;
    let mat = lookup_material("aluminum").unwrap_or_default();
    let collider = ColliderSpec {
        mode: ColliderMode::Hull,
        max_hulls: 1,
        threshold: 0.04,
    };
    let cache = match opts
        .cache_dir
        .clone()
        .or_else(|| canon.parent().map(|d| d.join(".actua-cache")))
    {
        Some(dir) => AssetCache::new(dir),
        None => AssetCache::default_workspace_cache(),
    };
    let analysis = cache.analyze_and_decompose(&mesh, mat.density_kg_m3, None, &collider, true);

    let min_z = mesh
        .vertices
        .iter()
        .map(|v| v[2])
        .fold(f64::INFINITY, f64::min);
    let drop_clearance = 0.02; // 2 cm clean settling drop onto floor
    let z0 = if min_z.is_finite() {
        -min_z + drop_clearance
    } else {
        0.10
    };

    let world = WorldConfig {
        gravity: [0.0, 0.0, -9.81],
        dt_s: 0.001,
        integrator: Integrator::Rk4,
        solver_iters: 80,
        control_rate_hz: None,
        seed: opts.seed_override.unwrap_or(42),
    };

    let mut entities = Vec::new();
    if opts.auto_floor {
        let floor_mat = lookup_material("steel").unwrap_or_default();
        entities.push(EntitySpec {
            name: "floor".to_string(),
            primitive: GeometryPrimitive::Plane { size: [4.0, 4.0] },
            is_static: true,
            material: floor_mat,
            mass_override: None,
            inertia_override: None,
            collider: ColliderSpec::default(),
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
        });
    }

    let part_name = scene_id.to_string();
    entities.push(EntitySpec {
        name: part_name.clone(),
        primitive: GeometryPrimitive::Mesh {
            path: canon.to_string_lossy().into_owned(),
            unit_scale,
            repair: true,
            mesh: Some(mesh),
        },
        is_static: false,
        material: mat,
        mass_override: None,
        inertia_override: None,
        collider,
        pose: Pose::from_pos([0.0, 0.0, z0]),
        initial_vel: [0.0; 3],
        initial_ang_vel: [0.0; 3],
        probes: vec![
            "com".to_string(),
            "inertia".to_string(),
            "pos".to_string(),
            "vel".to_string(),
            "contact_force".to_string(),
        ],
        mount_parent: None,
        actuator: None,
        camera: None,
        source_span: None,
        mesh_analysis: Some(analysis),
        robot: None,
    });

    let unit_str = if (unit_scale - 0.001).abs() < 1e-9 {
        "mm"
    } else if (unit_scale - 0.01).abs() < 1e-9 {
        "cm"
    } else if (unit_scale - 0.0254).abs() < 1e-9 {
        "in"
    } else {
        "m"
    };
    let dsl_source = format!(
        "# Auto-staged CAD mesh: {}\nworld {{ dt: 1ms; solver_iters: 80; seed: {}; }}\nfloor = plane() | mat(\"steel\")\n{part_name} = mesh(\"{}\", unit=\"{unit_str}\", repair=\"auto\") | mat(\"aluminum\") | collider(\"coacd\", max_hulls=16) | at(0, 0, {z0:.4}m)\n",
        canon.file_name().and_then(|s| s.to_str()).unwrap_or("part.stl"),
        world.seed,
        canon.display().to_string().replace('\\', "/"),
    );

    Ok(LoadedModel {
        kind: ModelInputKind::MeshAsset,
        scene_id: scene_id.to_string(),
        scene_name: scene_name.to_string(),
        dsl_source,
        scene: SceneSpec {
            world,
            entities,
            ..SceneSpec::default()
        },
        standalone_mjcf: None,
        keyframe: None,
    })
}

fn read_xml_prefix(path: &Path, max_bytes: usize) -> Result<String, String> {
    use std::io::Read as _;
    let f =
        fs::File::open(path).map_err(|e| format!("failed to open '{}': {e}", path.display()))?;
    let mut buf = Vec::with_capacity(max_bytes.min(4096));
    f.take(max_bytes as u64)
        .read_to_end(&mut buf)
        .map_err(|e| format!("failed to read '{}': {e}", path.display()))?;
    Ok(String::from_utf8_lossy(&buf).into_owned())
}

fn xml_root_tag_is_robot(xml: &str) -> bool {
    let mut rest = xml.trim_start();
    loop {
        if rest.starts_with("<?") {
            if let Some(end) = rest.find("?>") {
                rest = rest[end + 2..].trim_start();
                continue;
            }
            break;
        }
        if rest.starts_with("<!--") {
            if let Some(end) = rest.find("-->") {
                rest = rest[end + 3..].trim_start();
                continue;
            }
            break;
        }
        break;
    }
    let lower = rest.to_ascii_lowercase();
    lower.starts_with("<robot ")
        || lower.starts_with("<robot>")
        || lower.starts_with("<robot\n")
        || lower.starts_with("<robot\t")
}

fn mjcf_contains_plane(sanitized: &SanitizedRobotXml) -> bool {
    let has_plane = |text: &str| {
        let l = text.to_ascii_lowercase();
        l.contains("type=\"plane\"") || l.contains("type='plane'")
    };
    if has_plane(&sanitized.xml_content) {
        return true;
    }
    sanitized.vfs_assets.iter().any(|(k, bytes)| {
        (k.ends_with(".xml") || k.ends_with(".mjcf"))
            && std::str::from_utf8(bytes).map(has_plane).unwrap_or(false)
    })
}

fn sanitize_identifier(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for (i, ch) in raw.chars().enumerate() {
        if ch.is_ascii_alphanumeric() || ch == '_' {
            if i == 0 && ch.is_ascii_digit() {
                out.push('_');
            }
            out.push(ch.to_ascii_lowercase());
        } else {
            out.push('_');
        }
    }
    if out.is_empty() {
        "actua_model".to_string()
    } else {
        out
    }
}
