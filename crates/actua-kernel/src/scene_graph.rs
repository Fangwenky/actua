// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Frozen compiled scene graph schema (`schema_ver = "0.4.0"`) shared between
//! `actua-mj`, `actua-server` (`GET /api/scene-graph` + WS `0.4.0`), and `actua-cli`.
//!
//! All coordinates are MuJoCo native right-handed Z-up (`coordinate_frame = "mujoco_z_up"`)
//! and quaternions use `[w, x, y, z]` (`quat_order = "wxyz"`).

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

/// Frozen scene graph schema version (matches Studio WS `0.4.0`).
pub const SCENE_GRAPH_SCHEMA_VERSION: &str = "0.4.0";

/// Maximum serialized response size for `GET /api/scene-graph` (32 MiB).
pub const MAX_SCENE_GRAPH_JSON_BYTES: usize = 32 * 1024 * 1024;

/// Maximum per-mesh exported vertex count before protection triggers.
pub const MAX_SCENE_GRAPH_MESH_VERTICES: usize = 250_000;

/// Axis-aligned scene bounding box in MuJoCo native Z-up meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneBounds {
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub center: [f64; 3],
    pub radius: f64,
}

impl Default for SceneBounds {
    fn default() -> Self {
        Self {
            min: [-0.5, -0.5, 0.0],
            max: [0.5, 0.5, 1.0],
            center: [0.0, 0.0, 0.5],
            radius: 0.87,
        }
    }
}

/// Deduplicated triangle mesh buffer encoded as little-endian base64 typed arrays.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SceneGraphMesh {
    pub mesh_id: usize,
    pub name: String,
    pub sha256: String,
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub positions_f32_b64: String,
    pub normals_f32_b64: String,
    pub indices_u32_b64: String,
}

/// Rigid body node in the compiled MuJoCo kinematic hierarchy.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneGraphBody {
    pub body_id: usize,
    pub parent_id: i32,
    pub name: String,
    pub mass_kg: f64,
    pub is_dynamic: bool,
    pub is_robot_link: bool,
    pub initial_pos: [f64; 3],
    pub initial_quat_wxyz: [f64; 4],
}

/// Compiled geometric primitive or mesh attached to a body with visual/collision classification.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneGraphGeom {
    pub geom_id: usize,
    pub name: String,
    pub body_id: usize,
    pub body_name: String,
    /// Strictly one of `"plane" | "sphere" | "capsule" | "cylinder" | "box" | "ellipsoid" | "mesh"`.
    pub geom_type: String,
    pub size: [f64; 3],
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mesh_id: Option<usize>,
    pub group: i32,
    pub is_visual: bool,
    pub is_collision: bool,
    pub rgba: [f32; 4],
    pub metallic: f32,
    pub roughness: f32,
    pub local_pos: [f64; 3],
    pub local_quat_wxyz: [f64; 4],
}

/// Scalar kinematic joint (hinge or slide) with limits, axis, and actuator binding.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneGraphJoint {
    pub joint_id: usize,
    pub name: String,
    pub body_id: usize,
    pub body_name: String,
    /// `"hinge"` or `"slide"`.
    pub joint_type: String,
    pub axis: [f64; 3],
    pub limited: bool,
    pub range: [f64; 2],
    pub home_qpos: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub actuator_id: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ctrl_range: Option<[f64; 2]>,
}

/// Compiled actuator metadata (supporting both joint and tendon transmissions).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneGraphActuator {
    pub actuator_id: usize,
    pub name: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub joint_id: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub joint_name: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tendon_name: Option<String>,
    pub ctrl_limited: bool,
    pub ctrl_range: [f64; 2],
    pub force_limited: bool,
    pub force_range: [f64; 2],
    pub home_ctrl: f64,
}

/// Compiled camera mounted on a body (or world).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneGraphCamera {
    pub camera_id: usize,
    pub name: String,
    pub body_id: usize,
    pub body_name: String,
    pub fovy_deg: f64,
    pub res: [u32; 2],
    pub near: f64,
    pub far: f64,
    pub local_pos: [f64; 3],
    pub local_quat_wxyz: [f64; 4],
}

/// Named kinematic site (including end-effector targets).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneGraphSite {
    pub site_id: usize,
    pub name: String,
    pub body_id: usize,
    pub body_name: String,
    pub local_pos: [f64; 3],
    pub local_quat_wxyz: [f64; 4],
    pub is_ee: bool,
}

/// Complete compiled scene graph returned by `GET /api/scene-graph`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CompiledSceneGraph {
    pub schema_ver: String,
    pub scene_id: String,
    pub scene_name: String,
    pub scene_graph_hash: String,
    pub coordinate_frame: String,
    pub quat_order: String,
    pub bounds: SceneBounds,
    pub meshes: Vec<SceneGraphMesh>,
    pub bodies: Vec<SceneGraphBody>,
    pub geoms: Vec<SceneGraphGeom>,
    pub joints: Vec<SceneGraphJoint>,
    pub actuators: Vec<SceneGraphActuator>,
    pub cameras: Vec<SceneGraphCamera>,
    pub sites: Vec<SceneGraphSite>,
}

impl CompiledSceneGraph {
    /// Compute deterministic `sha256:<hex>` digest over structural topology and mesh hashes.
    pub fn recompute_hash(&mut self) {
        let mut h = Sha256::new();
        h.update(self.schema_ver.as_bytes());
        h.update(b"|");
        h.update(self.scene_id.as_bytes());
        h.update(b"|");
        for m in &self.meshes {
            h.update(m.sha256.as_bytes());
            h.update(b",");
        }
        for b in &self.bodies {
            h.update(b.name.as_bytes());
            h.update(b.parent_id.to_le_bytes());
        }
        for g in &self.geoms {
            h.update(g.name.as_bytes());
            h.update(g.geom_type.as_bytes());
            h.update((g.body_id as u64).to_le_bytes());
            h.update(g.group.to_le_bytes());
            h.update([u8::from(g.is_visual), u8::from(g.is_collision)]);
            for c in g.rgba {
                h.update(c.to_le_bytes());
            }
        }
        for j in &self.joints {
            h.update(j.name.as_bytes());
            h.update(j.joint_type.as_bytes());
        }
        for a in &self.actuators {
            h.update(a.name.as_bytes());
        }
        for s in &self.sites {
            h.update(s.name.as_bytes());
        }
        self.scene_graph_hash = format!("sha256:{}", hex::encode(h.finalize()));
    }

    /// Return a clone with collision-only geoms (`!is_visual`) filtered out when `include_collision == false`.
    pub fn filtered_for_collision(&self, include_collision: bool) -> Self {
        if include_collision {
            return self.clone();
        }
        let mut copy = self.clone();
        copy.geoms.retain(|g| g.is_visual);
        copy
    }
}

/// Pure-Rust RFC 4648 standard Base64 encoder.
pub fn encode_base64_std(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = if chunk.len() > 1 { chunk[1] as u32 } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] as u32 } else { 0 };
        let n = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        if chunk.len() > 1 {
            out.push(TABLE[((n >> 6) & 63) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(TABLE[(n & 63) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

/// Pure-Rust RFC 4648 standard Base64 decoder (ignores ASCII whitespace, rejects invalid input).
pub fn decode_base64_std(input: &str) -> Result<Vec<u8>, String> {
    let clean: Vec<u8> = input.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
    if clean.len() % 4 != 0 {
        return Err("invalid base64 length (must be a multiple of 4)".to_string());
    }
    let mut out = Vec::with_capacity((clean.len() / 4) * 3);
    for (idx, chunk) in clean.chunks_exact(4).enumerate() {
        let is_last = (idx + 1) * 4 == clean.len();
        let decode_val = |b: u8| -> Option<u32> {
            match b {
                b'A'..=b'Z' => Some((b - b'A') as u32),
                b'a'..=b'z' => Some((b - b'a' + 26) as u32),
                b'0'..=b'9' => Some((b - b'0' + 52) as u32),
                b'+' => Some(62),
                b'/' => Some(63),
                _ => None,
            }
        };
        let v0 = decode_val(chunk[0])
            .ok_or_else(|| format!("invalid base64 byte '{}'", chunk[0] as char))?;
        let v1 = decode_val(chunk[1])
            .ok_or_else(|| format!("invalid base64 byte '{}'", chunk[1] as char))?;
        let pad2 = chunk[2] == b'=';
        let pad3 = chunk[3] == b'=';
        if (pad2 || pad3) && !is_last {
            return Err("unexpected base64 padding before end of input".to_string());
        }
        if pad2 && !pad3 {
            return Err("malformed base64 padding".to_string());
        }
        let v2 = if pad2 {
            0
        } else {
            decode_val(chunk[2])
                .ok_or_else(|| format!("invalid base64 byte '{}'", chunk[2] as char))?
        };
        let v3 = if pad3 {
            0
        } else {
            decode_val(chunk[3])
                .ok_or_else(|| format!("invalid base64 byte '{}'", chunk[3] as char))?
        };
        let n = (v0 << 18) | (v1 << 12) | (v2 << 6) | v3;
        out.push(((n >> 16) & 0xFF) as u8);
        if !pad2 {
            out.push(((n >> 8) & 0xFF) as u8);
        }
        if !pad3 {
            out.push((n & 0xFF) as u8);
        }
    }
    Ok(out)
}

/// Encode a slice of `f32` values as little-endian bytes and then standard Base64.
pub fn encode_f32_le_b64(values: &[f32]) -> String {
    let mut bytes = Vec::with_capacity(values.len() * 4);
    for &v in values {
        bytes.extend_from_slice(&v.to_le_bytes());
    }
    encode_base64_std(&bytes)
}

/// Encode a slice of `u32` values as little-endian bytes and then standard Base64.
pub fn encode_u32_le_b64(values: &[u32]) -> String {
    let mut bytes = Vec::with_capacity(values.len() * 4);
    for &v in values {
        bytes.extend_from_slice(&v.to_le_bytes());
    }
    encode_base64_std(&bytes)
}
