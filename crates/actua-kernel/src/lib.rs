// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `actua-kernel`: Pluggable `SimKernel` trait, Physics Lint gate (7 ERROR + 6 WARN),
//! CoW transactional commit/rollback, and STL/OBJ/GLB asset + convex decomposition pipeline.

pub mod assets;
pub mod embodied;
pub mod goals;
pub mod kernel;
pub mod lint;
pub mod robot_xml;
pub mod spring;
pub mod types;

pub use assets::{
    analyze_manifold, compute_convex_hull, compute_mass_properties, compute_mesh_cache_key,
    decompose_convex, load_mesh_bytes, load_mesh_file, repair_mesh, AssetCache, AssetError,
    MeshFormat, MAX_MESH_TRIANGLES, MAX_MESH_VERTICES,
};
pub use embodied::{compute_embodied_metrics, EmbodiedJointSample, EmbodiedMetrics};
pub use goals::{
    canonical_pair, evaluate_goal_expression, validate_and_normalize_quat, GoalEvalContext,
};
pub use kernel::{
    ActuatorState, BodyState, CameraExtrinsics, ContactRecord, EnergySnapshot, EntityHandle,
    JointState, KernelError, KernelProvenance, Perturbation, RenderGeom, RenderGeomPrimitive,
    RenderMesh, RenderSnapshot, SimKernel, SimStateBlob, SiteState, StructuralOp,
};
pub use lint::{
    is_path_within_sandbox, is_valid_principal_inertia, lint_scene_static, lint_zero_step_kernel,
    DefineOutcome, LintConfig, LintReport, TransactionalWorld,
};
pub use robot_xml::{
    load_and_sanitize_robot_xml, verify_sanitized_xml, RobotXmlError, SanitizedRobotXml,
    MAX_ROBOT_XML_FILE_BYTES, MAX_ROBOT_XML_INCLUDE_DEPTH, MAX_ROBOT_XML_TOTAL_BYTES,
};
pub use spring::{
    blend_handoff_action, compute_spring_damper_force, HandoffBlendCurve, SpringDamperParams,
    DEFAULT_SPRING_KD, DEFAULT_SPRING_KP, DEFAULT_SPRING_MAX_FORCE_N,
};
pub use types::{
    ActuatorSpec, AnchorFrame, CameraSpec, ColliderMode, ColliderSpec, ConvexHullMesh, Diagnostic,
    EntitySpec, GeometryPrimitive, GoalSpec, GripperSpec, Integrator, JointKind, JointSpec,
    LintSeverity, MassProperties, MaterialSpec, MeshAnalysis, ParamSpec, Pose, RobotActuatorSpec,
    RobotSpec, SceneSpec, SourceSpan, StaticStabilityReport, TriangleMesh, UnresolvedRef,
    WorldConfig,
};
