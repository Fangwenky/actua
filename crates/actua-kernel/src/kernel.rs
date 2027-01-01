// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Pluggable `SimKernel` trait and runtime state/perturbation contracts.

use crate::types::{EntitySpec, JointKind, SceneSpec, StaticStabilityReport};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use thiserror::Error;

/// Stable semantic handle into a kernel object (body, geom, joint, actuator, equality).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct EntityHandle(pub u32);

/// Platform & engine provenance attached to authoritative runs and timeline roots.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct KernelProvenance {
    pub engine: String,
    pub version: String,
    /// e.g. `"linux-x86_64-mj4.2.0"` per `docs/alignment.md`.
    pub platform_tag: String,
    pub abi_hash: [u8; 32],
}

/// Serialized deterministic physics state blob (e.g. MuJoCo `mjSTATE_INTEGRATION`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SimStateBlob {
    pub bytes: Vec<u8>,
}

impl SimStateBlob {
    pub fn sha256(&self) -> [u8; 32] {
        let mut h = Sha256::new();
        h.update(&self.bytes);
        h.finalize().into()
    }

    pub fn sha256_hex(&self) -> String {
        hex::encode(self.sha256())
    }
}

/// Active contact pair read from the physics kernel.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactRecord {
    pub geom_a: String,
    pub geom_b: String,
    pub body_a: String,
    pub body_b: String,
    /// Signed distance in meters (`< 0.0` indicates penetration).
    pub dist_m: f64,
    pub pos: [f64; 3],
    pub normal: [f64; 3],
    pub normal_force_n: f64,
    pub tangent_force_n: f64,
}

/// Dynamic or static rigid body state at the current simulation step.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyState {
    pub name: String,
    pub pos: [f64; 3],
    pub quat: [f64; 4],
    pub lin_vel: [f64; 3],
    pub ang_vel: [f64; 3],
    pub mass_kg: f64,
    pub com: [f64; 3],
    pub up_world: [f64; 3],
}

/// Mechanical energy snapshot at the current step.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct EnergySnapshot {
    pub potential_j: f64,
    pub kinetic_j: f64,
    pub total_j: f64,
}

/// Live world-space kinematic frame of a named site (e.g. `arm.ee`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SiteState {
    pub name: String,
    pub body: String,
    pub pos: [f64; 3],
    pub quat: [f64; 4],
}

/// Live world-space camera extrinsics and intrinsics from the physics kernel.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraExtrinsics {
    pub name: String,
    pub body: String,
    /// World-space position `[x, y, z]` in meters.
    pub pos: [f64; 3],
    /// World-space orientation `[w, x, y, z]` (camera local +X right, +Y up, -Z forward).
    pub quat: [f64; 4],
    pub fovy_deg: f64,
    pub res: [u32; 2],
    pub near: f64,
    pub far: f64,
    pub channels: Vec<String>,
}

/// Live state of a single scalar joint (hinge or slide).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointState {
    pub name: String,
    pub body: String,
    pub kind: JointKind,
    pub qpos: f64,
    pub qvel: f64,
    pub qfrc_actuator: f64,
    pub limited: bool,
    pub range: [f64; 2],
}

/// Live state of a single actuator (joint or tendon transmission).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ActuatorState {
    pub name: String,
    pub joint: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tendon: Option<String>,
    pub ctrl: f64,
    pub force: f64,
    pub force_limited: bool,
    pub force_range: [f64; 2],
    pub ctrl_limited: bool,
    pub ctrl_range: [f64; 2],
}

fn default_metallic() -> f32 {
    0.15
}

fn default_roughness() -> f32 {
    0.55
}

fn default_true() -> bool {
    true
}

/// Renderable collision/visual primitive exported directly from the live physics kernel.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum RenderGeomPrimitive {
    Plane { half_size: [f32; 2] },
    Box { half_extents: [f32; 3] },
    Sphere { radius: f32 },
    Capsule { radius: f32, half_length: f32 },
    Cylinder { radius: f32, half_height: f32 },
    Ellipsoid { radii: [f32; 3] },
    Mesh { mesh_id: usize },
}

/// Single live world-space geom ready for headless RGB-D rendering (`wgpu` or CPU fallback).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RenderGeom {
    pub geom_id: u32,
    pub body_id: u32,
    pub name: String,
    pub body_name: String,
    pub pos: [f64; 3],
    pub quat: [f64; 4],
    pub primitive: RenderGeomPrimitive,
    pub rgba: [f32; 4],
    #[serde(default = "default_metallic")]
    pub metallic: f32,
    #[serde(default = "default_roughness")]
    pub roughness: f32,
    #[serde(default)]
    pub group: i32,
    #[serde(default = "default_true")]
    pub is_visual: bool,
    #[serde(default = "default_true")]
    pub is_collision: bool,
}

/// Indexed triangle mesh asset referenced by `RenderGeomPrimitive::Mesh`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RenderMesh {
    pub vertices: Vec<[f32; 3]>,
    #[serde(default)]
    pub normals: Vec<[f32; 3]>,
    pub indices: Vec<[u32; 3]>,
}

/// Exact live scene geometry & camera snapshot exported from `SimKernel` for RGB-D rendering.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct RenderSnapshot {
    pub geoms: Vec<RenderGeom>,
    pub meshes: Vec<RenderMesh>,
    pub cameras: Vec<CameraExtrinsics>,
}

/// Sub-10us in-place runtime perturbations (zero recompilation).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Perturbation {
    ApplyWrench {
        body: EntityHandle,
        force: [f64; 3],
        torque: [f64; 3],
    },
    ClearWrench {
        body: EntityHandle,
    },
    SetGeomFriction {
        geom: EntityHandle,
        friction: [f64; 3],
    },
    SetBodyMass {
        body: EntityHandle,
        mass_kg: f64,
    },
    SetBodyPose {
        body: EntityHandle,
        pos: [f64; 3],
        quat: [f64; 4],
    },
    SetBodyVelocity {
        body: EntityHandle,
        lin_vel: [f64; 3],
        ang_vel: [f64; 3],
    },
    SetEqualityActive {
        equality: EntityHandle,
        active: bool,
    },
    SetControl {
        actuator: EntityHandle,
        value: f64,
    },
    SetJointQpos {
        joint: EntityHandle,
        value: f64,
    },
}

/// Structural scene mutations routed through `mjSpec` + `mj_recompile`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum StructuralOp {
    AddEntity(Box<EntitySpec>),
    RemoveEntity { name: String },
    UpdateGeomSize { name: String, size: [f64; 3] },
}

/// Errors returned by `SimKernel` backends.
#[derive(Debug, Error)]
pub enum KernelError {
    #[error("scene compilation failed: {0}")]
    Compile(String),
    #[error("structural recompilation failed: {0}")]
    Recompile(String),
    #[error("invalid handle or unknown entity: {0}")]
    InvalidHandle(String),
    #[error("state snapshot mismatch: expected {expected} bytes, got {actual}")]
    StateSizeMismatch { expected: usize, actual: usize },
    #[error("numerical divergence detected: {0}")]
    Diverged(String),
    #[error("backend error: {0}")]
    Backend(String),
}

/// Pluggable physics engine abstraction (V1: MuJoCo 4.2.x via `actua-mj`).
pub trait SimKernel {
    fn provenance(&self) -> KernelProvenance;

    fn step(&mut self) -> Result<(), KernelError>;

    fn step_n(&mut self, steps: u64) -> Result<(), KernelError> {
        for _ in 0..steps {
            self.step()?;
        }
        Ok(())
    }

    fn forward(&mut self) -> Result<(), KernelError>;

    fn sim_time(&self) -> f64;
    fn dt(&self) -> f64;

    fn nq(&self) -> usize;
    fn nv(&self) -> usize;
    fn nbody(&self) -> usize;
    fn ngeom(&self) -> usize;
    fn nu(&self) -> usize;

    fn resolve_body(&self, name: &str) -> Option<EntityHandle>;
    fn resolve_geom(&self, name: &str) -> Option<EntityHandle>;
    fn resolve_joint(&self, name: &str) -> Option<EntityHandle>;
    fn resolve_actuator(&self, name: &str) -> Option<EntityHandle>;
    fn resolve_equality(&self, _name: &str) -> Option<EntityHandle> {
        None
    }

    /// Reset mutable model-level parameters (geom friction, body mass/inertia) back to baseline.
    ///
    /// Default implementation replays `baseline: &SceneSpec` values via `apply_perturbation`.
    /// Backends like `MuJoCoKernel` override this to restore exact compiled baseline buffers
    /// and recompute model constants (`mj_setConst`) for bit-exact branch isolation.
    fn reset_model_params(&mut self, baseline: &SceneSpec) -> Result<(), KernelError> {
        for entity in &baseline.entities {
            if let Some(geom) = self.resolve_geom(&entity.name) {
                self.apply_perturbation(&Perturbation::SetGeomFriction {
                    geom,
                    friction: [
                        entity.material.mu_slide,
                        entity.material.mu_spin,
                        entity.material.mu_roll,
                    ],
                })?;
            }
            if !entity.is_static {
                if let (Some(body), Some(mass_kg)) =
                    (self.resolve_body(&entity.name), entity.estimated_mass_kg())
                {
                    if mass_kg.is_finite() && mass_kg > 0.0 {
                        self.apply_perturbation(&Perturbation::SetBodyMass { body, mass_kg })?;
                    }
                }
            }
        }
        Ok(())
    }

    /// High-frequency in-place perturbation (`< 10 us` target, no recompilation).
    fn apply_perturbation(&mut self, perturbation: &Perturbation) -> Result<(), KernelError>;

    /// Structural scene edit preserving unremoved bodies' state via `mjSpec`/`mj_recompile`.
    fn apply_structural_edit(&mut self, op: StructuralOp) -> Result<(), KernelError>;

    /// Full deterministic state capture (`mjSTATE_INTEGRATION`).
    fn capture_state(&self) -> Result<SimStateBlob, KernelError>;

    /// Bit-exact state restoration.
    fn restore_state(&mut self, state: &SimStateBlob) -> Result<(), KernelError>;

    fn body_states(&self) -> Vec<BodyState>;
    fn body_state(&self, name: &str) -> Option<BodyState>;
    fn contacts(&self) -> Vec<ContactRecord>;
    fn energy(&self) -> EnergySnapshot;
    fn qpos(&self) -> Vec<f64>;
    fn qvel(&self) -> Vec<f64>;
    fn qfrc_actuator(&self) -> Vec<f64> {
        Vec::new()
    }
    fn sensordata(&self) -> Vec<f64> {
        Vec::new()
    }
    fn site_states(&self) -> Vec<SiteState> {
        Vec::new()
    }
    fn site_state(&self, name: &str) -> Option<SiteState> {
        self.site_states().into_iter().find(|s| s.name == name)
    }
    fn camera_extrinsics(&self) -> Vec<CameraExtrinsics> {
        Vec::new()
    }
    fn camera_extrinsic(&self, name: &str) -> Option<CameraExtrinsics> {
        self.camera_extrinsics()
            .into_iter()
            .find(|c| c.name == name)
    }
    fn joint_states(&self) -> Vec<JointState> {
        Vec::new()
    }
    fn actuator_states(&self) -> Vec<ActuatorState> {
        Vec::new()
    }
    fn render_snapshot(&self) -> RenderSnapshot {
        RenderSnapshot::default()
    }
    /// Update an existing `RenderSnapshot` in place, reusing cached static mesh geometry
    /// and refreshing only live geom world transforms and camera extrinsics.
    fn update_render_snapshot(&self, snap: &mut RenderSnapshot) {
        *snap = self.render_snapshot();
    }
    fn solver_max_iters(&self) -> u32;
    fn has_non_finite_state(&self) -> bool;

    fn static_stability(&self) -> Vec<StaticStabilityReport>;
    fn to_mjcf_xml(&self) -> Result<String, KernelError>;

    /// Rebuild a kernel instance from a `SceneSpec` (factory helper for transactions/replay).
    fn compile_scene(scene: &SceneSpec) -> Result<Self, KernelError>
    where
        Self: Sized;
}
