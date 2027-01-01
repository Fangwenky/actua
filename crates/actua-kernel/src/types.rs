// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Shared domain types and compiled scene IR for Actua.
//!
//! These structures align strictly with `docs/alignment.md` and
//! `docs/prd/actua-v1-prd-and-protocols.md`.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// 1-indexed source location for diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct SourceSpan {
    pub line: usize,
    pub col: usize,
}

/// Severity level for Physics Lint & compiler diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LintSeverity {
    Error,
    Warn,
}

/// Unified error & lint diagnostic envelope matching PRD Section 3.3.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Diagnostic {
    pub code: String,
    pub severity: LintSeverity,
    pub category: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub entity: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub related_entity: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub span: Option<SourceSpan>,
    pub measured: serde_json::Value,
    pub limit: serde_json::Value,
    pub message: String,
    pub hint: String,
}

/// Supported numerical integrators.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Integrator {
    Euler,
    #[default]
    Rk4,
    Implicit,
    ImplicitFast,
    Discrete,
}

/// Global world simulation configuration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorldConfig {
    pub gravity: [f64; 3],
    pub dt_s: f64,
    pub integrator: Integrator,
    pub solver_iters: u32,
    pub control_rate_hz: Option<f64>,
    pub seed: u64,
}

impl Default for WorldConfig {
    fn default() -> Self {
        Self {
            gravity: [0.0, 0.0, -9.81],
            dt_s: 0.002,
            integrator: Integrator::Rk4,
            solver_iters: 50,
            control_rate_hz: None,
            seed: 42,
        }
    }
}

impl WorldConfig {
    /// Timestep in integer nanoseconds.
    pub fn dt_ns(&self) -> u64 {
        (self.dt_s * 1_000_000_000.0).round().max(1.0) as u64
    }
}

/// Parameter declaration from Actua DSL (`param name = val range(min..max)`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParamSpec {
    pub name: String,
    pub value: f64,
    pub unit: Option<String>,
    pub range: Option<(f64, f64)>,
}

/// 3D rigid pose using MuJoCo quaternion convention `[w, x, y, z]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    pub pos: [f64; 3],
    pub quat: [f64; 4],
}

impl Default for Pose {
    fn default() -> Self {
        Self::identity()
    }
}

impl Pose {
    pub fn identity() -> Self {
        Self {
            pos: [0.0, 0.0, 0.0],
            quat: [1.0, 0.0, 0.0, 0.0],
        }
    }

    pub fn from_pos(pos: [f64; 3]) -> Self {
        Self {
            pos,
            quat: [1.0, 0.0, 0.0, 0.0],
        }
    }
}

/// Physical & visual material parameters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaterialSpec {
    pub name: String,
    pub density_kg_m3: f64,
    pub mu_slide: f64,
    pub mu_spin: f64,
    pub mu_roll: f64,
    pub restitution: f64,
    pub rgba: [f32; 4],
}

impl Default for MaterialSpec {
    fn default() -> Self {
        Self {
            name: "default".to_string(),
            density_kg_m3: 1000.0,
            mu_slide: 0.5,
            mu_spin: 0.005,
            mu_roll: 0.0001,
            restitution: 0.2,
            rgba: [0.65, 0.70, 0.75, 1.0],
        }
    }
}

/// Collision shape generation mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ColliderMode {
    Exact,
    #[default]
    Hull,
    Coacd,
    Vhacd,
    Box,
}

/// Collider configuration for an entity.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ColliderSpec {
    pub mode: ColliderMode,
    pub max_hulls: usize,
    pub threshold: f64,
}

impl Default for ColliderSpec {
    fn default() -> Self {
        Self {
            mode: ColliderMode::Hull,
            max_hulls: 16,
            threshold: 0.04,
        }
    }
}

/// Raw indexed triangle mesh in meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TriangleMesh {
    pub vertices: Vec<[f64; 3]>,
    pub triangles: Vec<[u32; 3]>,
}

/// Single convex hull sub-mesh produced by convex hull or convex decomposition.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ConvexHullMesh {
    pub vertices: Vec<[f64; 3]>,
    pub triangles: Vec<[u32; 3]>,
    pub volume: f64,
}

/// Exact signed-tetrahedral mass, center of mass, and 3x3 inertia tensor.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MassProperties {
    pub volume_m3: f64,
    pub mass_kg: f64,
    pub com: [f64; 3],
    pub inertia_com: [[f64; 3]; 3],
    pub principal_inertia: [f64; 3],
    pub is_valid: bool,
}

/// Diagnostic & cached decomposition output from the mesh asset pipeline.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MeshAnalysis {
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub open_boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub is_watertight: bool,
    pub has_non_finite: bool,
    pub mesh_volume_m3: f64,
    pub single_hull_volume_m3: f64,
    pub hull_inflation_ratio: f64,
    pub repaired: bool,
    pub mass_props: MassProperties,
    pub hulls: Vec<ConvexHullMesh>,
    pub cache_hit: bool,
    pub content_sha256: String,
}

/// Sub-part within a composite multi-geom rigid-body `assembly`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SubPartSpec {
    pub name: String,
    pub primitive: GeometryPrimitive,
    pub material: MaterialSpec,
    pub collider: ColliderSpec,
    pub local_pose: Pose,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_analysis: Option<MeshAnalysis>,
}

/// Geometric primitive specification (all lengths in meters, angles in degrees).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum GeometryPrimitive {
    Plane {
        size: [f64; 2],
    },
    /// Full box dimensions `(lx, ly, lz)` in meters.
    Box {
        size: [f64; 3],
    },
    Sphere {
        radius: f64,
    },
    Cylinder {
        radius: f64,
        height: f64,
    },
    /// Right-triangle wedge ramp sloping down along `+X` from `x=-length/2` to `x=+length/2`.
    Ramp {
        length: f64,
        width: f64,
        angle_deg: f64,
    },
    Mesh {
        path: String,
        unit_scale: f64,
        repair: bool,
        mesh: Option<TriangleMesh>,
    },
    /// Composite multi-part rigid body compiled to a single MuJoCo `<body>` with multiple local `<geom>`s.
    Assembly {
        parts: Vec<SubPartSpec>,
    },
    Robot {
        uri: String,
        format: String,
    },
    Camera,
    RegionCircle {
        radius: f64,
    },
    RegionBox {
        size: [f64; 3],
    },
}

impl GeometryPrimitive {
    /// Analytical volume in cubic meters when applicable.
    pub fn analytical_volume(&self) -> Option<f64> {
        match self {
            GeometryPrimitive::Box { size } => Some(size[0] * size[1] * size[2]),
            GeometryPrimitive::Sphere { radius } => {
                Some((4.0 / 3.0) * std::f64::consts::PI * radius.powi(3))
            }
            GeometryPrimitive::Cylinder { radius, height } => {
                Some(std::f64::consts::PI * radius.powi(2) * height)
            }
            GeometryPrimitive::Ramp {
                length,
                width,
                angle_deg,
            } => {
                let rad = angle_deg.to_radians();
                let horiz = length * rad.cos();
                let height = length * rad.sin();
                Some(0.5 * horiz * height * width)
            }
            GeometryPrimitive::Assembly { parts } => {
                let mut total = 0.0;
                for p in parts {
                    if let Some(ref a) = p.mesh_analysis {
                        total += a.mass_props.volume_m3;
                    } else if let Some(v) = p.primitive.analytical_volume() {
                        total += v;
                    }
                }
                if total > 0.0 {
                    Some(total)
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    /// Whether this primitive participates in physical rigid-body collision.
    pub fn is_physical(&self) -> bool {
        !matches!(
            self,
            GeometryPrimitive::Camera
                | GeometryPrimitive::RegionCircle { .. }
                | GeometryPrimitive::RegionBox { .. }
        )
    }
}

/// Optional actuator configuration on an entity/robot.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ActuatorSpec {
    pub mode: String,
    pub kp: f64,
    pub kd: f64,
    pub max_torque: f64,
}

/// Parallel-jaw or fingered gripper semantic abstraction bound to a robot assembly.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GripperSpec {
    pub joints: Vec<String>,
    pub stroke_m: f64,
    pub open_pos: f64,
    pub close_pos: f64,
    #[serde(default)]
    pub pads: Vec<String>,
}

/// Actuator declaration targeting a robot joint group or individual joint.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RobotActuatorSpec {
    /// Target joint group or joint name (`None` applies to all robot joints without an override).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target: Option<String>,
    /// `"position"`, `"pd"`, `"joint_pos"`, `"torque"`, `"motor"`, or `"velocity"`.
    pub mode: String,
    pub kp: f64,
    pub kd: f64,
    pub max_torque: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ctrl_range: Option<[f64; 2]>,
}

/// URDF `<mimic>` joint constraint mapped to MuJoCo `mjEQ_JOINT` equality.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UrdfMimicJoint {
    /// Mimicking joint name (slave).
    pub joint: String,
    /// Target joint name being mimicked (master).
    pub mimic_joint: String,
    /// Linear multiplier (`q_joint = multiplier * q_mimic + offset`).
    pub multiplier: f64,
    /// Constant offset in radians (hinge) or meters (slide).
    pub offset: f64,
}

/// Imported URDF/MJCF robot assembly specification with Actua semantic bindings.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct RobotSpec {
    pub uri: String,
    pub format: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resolved_path: Option<String>,
    /// Self-contained URDF/MJCF XML payload captured after sandbox validation for deterministic replay.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub xml_content: Option<String>,
    /// Preloaded sandbox-validated nested XML/mesh/texture/hfield/skin buffers keyed by flat VFS names.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub vfs_assets: BTreeMap<String, Vec<u8>>,
    /// Explicit load/sanitization/sandbox error captured while reading the robot XML or nested assets.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub load_error: Option<String>,
    /// Named joint groups (e.g. `arm -> [...]`, `gripper -> [...]`).
    #[serde(default)]
    pub joint_groups: BTreeMap<String, Vec<String>>,
    /// End-effector site name bound to `<robot>.ee` (e.g. `"ee"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ee_site: Option<String>,
    /// Optional body/link name hosting the end-effector site if not already defined in URDF/MJCF.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ee_body: Option<String>,
    /// Local offset of the end-effector site relative to `ee_body`.
    #[serde(default)]
    pub ee_offset: [f64; 3],
    /// Optional parallel-jaw gripper abstraction.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper: Option<GripperSpec>,
    /// Named pose preset (e.g. `"home"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub initial_pose_name: Option<String>,
    /// Per-joint initial positions (radians for hinge, meters for slide).
    #[serde(default)]
    pub initial_qpos: BTreeMap<String, f64>,
    /// Per-group or robot-wide actuator declarations.
    #[serde(default)]
    pub actuators: Vec<RobotActuatorSpec>,
    /// URDF `<mimic>` joint constraints extracted from robot XML (G7d).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub mimic_joints: Vec<UrdfMimicJoint>,
}

fn default_identity_quat() -> [f64; 4] {
    [1.0, 0.0, 0.0, 0.0]
}

/// Camera configuration (fixed third-person or dynamically mounted on a robot link/site).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraSpec {
    pub res: [u32; 2],
    pub fov_deg: f64,
    pub channels: Vec<String>,
    pub near: f64,
    pub far: f64,
    /// Optional local translation offset relative to `mount_parent` anchor/site frame.
    #[serde(default)]
    pub mount_offset: [f64; 3],
    /// Optional local orientation `[w, x, y, z]` relative to `mount_parent` anchor/site frame.
    #[serde(default = "default_identity_quat")]
    pub mount_quat: [f64; 4],
}

/// Compiled entity in the kernel scene IR.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EntitySpec {
    pub name: String,
    pub primitive: GeometryPrimitive,
    pub is_static: bool,
    pub material: MaterialSpec,
    pub mass_override: Option<f64>,
    pub inertia_override: Option<[f64; 3]>,
    pub collider: ColliderSpec,
    pub pose: Pose,
    pub initial_vel: [f64; 3],
    pub initial_ang_vel: [f64; 3],
    pub probes: Vec<String>,
    pub mount_parent: Option<String>,
    pub actuator: Option<ActuatorSpec>,
    pub camera: Option<CameraSpec>,
    pub source_span: Option<SourceSpan>,
    pub mesh_analysis: Option<MeshAnalysis>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub robot: Option<RobotSpec>,
}

impl EntitySpec {
    /// Estimate the entity's effective mass in kilograms.
    pub fn estimated_mass_kg(&self) -> Option<f64> {
        if let Some(m) = self.mass_override {
            return Some(m);
        }
        if let Some(ref analysis) = self.mesh_analysis {
            return Some(analysis.mass_props.mass_kg);
        }
        if let GeometryPrimitive::Assembly { ref parts } = self.primitive {
            let mut total_mass = 0.0;
            for p in parts {
                if let Some(ref a) = p.mesh_analysis {
                    total_mass += a.mass_props.mass_kg;
                } else if let Some(v) = p.primitive.analytical_volume() {
                    total_mass += v * p.material.density_kg_m3;
                }
            }
            return (total_mass > 0.0).then_some(total_mass);
        }
        self.primitive
            .analytical_volume()
            .map(|v| v * self.material.density_kg_m3)
    }

    /// Estimate the entity's characteristic diagonal inertia (Ix, Iy, Iz) in kg*m^2.
    pub fn estimated_inertia(&self) -> Option<[f64; 3]> {
        if let Some(i) = self.inertia_override {
            return Some(i);
        }
        if let Some(ref analysis) = self.mesh_analysis {
            return Some(analysis.mass_props.principal_inertia);
        }
        let m = self.estimated_mass_kg()?;
        if m <= 0.0 || !m.is_finite() {
            return None;
        }
        match &self.primitive {
            GeometryPrimitive::Box { size: [x, y, z] } => Some([
                m * (y * y + z * z) / 12.0,
                m * (x * x + z * z) / 12.0,
                m * (x * x + y * y) / 12.0,
            ]),
            GeometryPrimitive::Sphere { radius } => {
                let i = 0.4 * m * radius * radius;
                Some([i, i, i])
            }
            GeometryPrimitive::Cylinder { radius, height } => {
                let ixy = m * (3.0 * radius * radius + height * height) / 12.0;
                let iz = 0.5 * m * radius * radius;
                Some([ixy, ixy, iz])
            }
            _ => Some([m * 0.01, m * 0.01, m * 0.01]),
        }
    }
}

/// Supported kinematic joint types.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum JointKind {
    Hinge,
    Slide,
    Ball,
    Free,
    Fixed,
    Weld,
}

/// Explicit joint connecting two entities.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointSpec {
    pub name: String,
    pub kind: JointKind,
    pub parent: String,
    pub child: String,
    pub anchor: [f64; 3],
    pub axis: [f64; 3],
    pub limit_min: Option<f64>,
    pub limit_max: Option<f64>,
    pub initial_q: f64,
    pub damping: f64,
    pub stiffness: f64,
    pub armature: f64,
    pub kp: Option<f64>,
    pub kd: Option<f64>,
    pub max_torque: Option<f64>,
    pub source_span: Option<SourceSpan>,
}

/// Semantic goal predicate parsed from DSL.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GoalSpec {
    pub name: String,
    pub expression: String,
    pub hold_s: Option<f64>,
}

/// Named surface or attachment anchor frame in world coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AnchorFrame {
    pub pos: [f64; 3],
    pub normal: [f64; 3],
    pub tangent: [f64; 3],
    pub quat: [f64; 4],
}

/// Unresolved semantic anchor or asset reference recorded during DSL compilation
/// so Physics Lint (`PHY-E006`) can report fuzzy Top-3 suggestions cleanly.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UnresolvedRef {
    pub entity: String,
    pub kind: String,
    pub target: String,
    pub span: Option<SourceSpan>,
}

/// Complete compiled scene intermediate representation consumed by `SimKernel`.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct SceneSpec {
    pub world: WorldConfig,
    pub params: BTreeMap<String, ParamSpec>,
    pub entities: Vec<EntitySpec>,
    pub joints: Vec<JointSpec>,
    pub goals: Vec<GoalSpec>,
    pub anchors: BTreeMap<String, AnchorFrame>,
    pub unresolved_refs: Vec<UnresolvedRef>,
}

impl SceneSpec {
    pub fn find_entity(&self, name: &str) -> Option<&EntitySpec> {
        self.entities.iter().find(|e| e.name == name)
    }

    pub fn find_entity_mut(&mut self, name: &str) -> Option<&mut EntitySpec> {
        self.entities.iter_mut().find(|e| e.name == name)
    }
}

/// Per-body t=0 static stability metrics (PRD Section 3.2 `define` output).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StaticStabilityReport {
    pub entity: String,
    pub mass_kg: f64,
    pub com: [f64; 3],
    pub support_margin_m: Option<f64>,
}
