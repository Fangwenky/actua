// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! `ACTB` v1 binary wire protocol codec (PRD Section 4.1–4.2 & SimQA PR #5 `verify_policy_bridge.py`).
//!
//! Frame header (12 bytes, little-endian):
//! `[4B Magic "ACTB"][1B Version=1][1B MsgType][2B Flags][4B PayloadLen][Payload]`

use actua_render::RgbdFrame;
use serde::{Deserialize, Serialize};
use std::io::{self, Read, Write};
use thiserror::Error;

pub const ACTB_MAGIC: [u8; 4] = *b"ACTB";
pub const ACTB_VERSION: u8 = 1;
pub const ACTB_HEADER_SIZE: usize = 12;
pub const MAX_ACTB_PAYLOAD_BYTES: usize = 64 * 1024 * 1024; // 64 MiB ceiling

pub const MSG_HELLO: u8 = 0x01;
pub const MSG_HELLO_ACK: u8 = 0x02;
pub const MSG_OBS_FRAME: u8 = 0x10;
pub const MSG_ACTION_CMD: u8 = 0x11;
pub const MSG_CTRL_EVENT: u8 = 0x20;
pub const MSG_RESET_REQ: u8 = 0x21;
pub const MSG_RESET_ACK: u8 = 0x22;

/// Fixed proprioception metadata header size (`<QQB3sHH` = 24 bytes).
pub const PROPRIO_META_SIZE: usize = 24;
/// Fixed per-camera blob header size (`<HHB3sII` = 16 bytes).
pub const CAMERA_BLOB_HEADER_SIZE: usize = 16;
/// Fixed action command prefix size (`<QQBBH` = 20 bytes).
pub const ACTION_CMD_PREFIX_SIZE: usize = 20;

#[derive(Debug, Error)]
pub enum ProtocolError {
    #[error("I/O error: {0}")]
    Io(#[from] io::Error),
    #[error("invalid ACTB frame magic: {0:?}")]
    InvalidMagic([u8; 4]),
    #[error("unsupported ACTB version: {0}")]
    UnsupportedVersion(u8),
    #[error("payload length {0} exceeds max {MAX_ACTB_PAYLOAD_BYTES}")]
    PayloadTooLarge(usize),
    #[error("malformed payload: {0}")]
    MalformedPayload(String),
    #[error("JSON codec error: {0}")]
    Json(#[from] serde_json::Error),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ClockMode {
    Lockstep,
    Paced,
}

impl ClockMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Lockstep => "lockstep",
            Self::Paced => "paced",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "lockstep" => Some(Self::Lockstep),
            "paced" => Some(Self::Paced),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DepthWireFormat {
    Depth16,
    Depth32Float,
}

impl DepthWireFormat {
    pub fn code(self) -> u8 {
        match self {
            Self::Depth16 => 1,
            Self::Depth32Float => 2,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Depth16 => "Depth16",
            Self::Depth32Float => "Depth32Float",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "Depth16" | "depth16" => Some(Self::Depth16),
            "Depth32Float" | "depth32float" => Some(Self::Depth32Float),
            _ => None,
        }
    }
}

/// Numeric control-state wire code inside `OBS_FRAME` metadata.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ControlStateCode {
    Idle = 0,
    PolicyAutonomous = 1,
    PolicyUnderPerturbation = 2,
    HumanPausedEdit = 3,
    HumanTakeover = 4,
    HandoffBlending = 5,
    FaultEstop = 6,
}

impl ControlStateCode {
    pub fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Idle,
            1 => Self::PolicyAutonomous,
            2 => Self::PolicyUnderPerturbation,
            3 => Self::HumanPausedEdit,
            4 => Self::HumanTakeover,
            5 => Self::HandoffBlending,
            _ => Self::FaultEstop,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "IDLE",
            Self::PolicyAutonomous => "POLICY_AUTONOMOUS",
            Self::PolicyUnderPerturbation => "POLICY_UNDER_PERTURBATION",
            Self::HumanPausedEdit => "HUMAN_PAUSED_EDIT",
            Self::HumanTakeover => "HUMAN_TAKEOVER",
            Self::HandoffBlending => "HANDOFF_BLENDING",
            Self::FaultEstop => "FAULT_ESTOP",
        }
    }
}

/// `0x01 HELLO` JSON payload sent by a Policy Bridge client.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HelloPayload {
    #[serde(default = "default_client_id")]
    pub client_id: String,
    #[serde(default = "default_proto_ver")]
    pub protocol_ver: u8,
    #[serde(default = "default_control_mode")]
    pub control_mode: String,
    #[serde(default)]
    pub requested_cameras: Vec<String>,
    #[serde(default = "default_clock_mode_str")]
    pub clock_mode: String,
    #[serde(default = "default_true")]
    pub supports_chunking: bool,
    #[serde(default)]
    pub depth_format: Option<String>,
}

fn default_client_id() -> String {
    "actua-client".to_string()
}
fn default_proto_ver() -> u8 {
    ACTB_VERSION
}
fn default_control_mode() -> String {
    "joint_pos".to_string()
}
fn default_clock_mode_str() -> String {
    "lockstep".to_string()
}
fn default_true() -> bool {
    true
}

/// `0x02 HELLO_ACK` JSON payload returned by `actua-bridge`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HelloAckPayload {
    pub session_id: String,
    pub branch: String,
    pub dt_ns: u64,
    pub control_period_steps: u64,
    pub dof_names: Vec<String>,
    pub action_limits: Vec<[f64; 2]>,
    pub cameras: Vec<String>,
    pub clock_mode: String,
    pub depth_format: String,
}

/// `0x20 CTRL_EVENT` JSON payload.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CtrlEventPayload {
    pub event_kind: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub new_state: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    #[serde(default)]
    pub reset_action_chunk: bool,
    #[serde(default)]
    pub sim_step: u64,
}

/// `0x21 RESET_REQ` JSON payload.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ResetReqPayload {
    #[serde(default)]
    pub branch: Option<String>,
    #[serde(default)]
    pub seed: Option<u64>,
    #[serde(default)]
    pub at_step: Option<u64>,
}

/// `0x22 RESET_ACK` JSON payload.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ResetAckPayload {
    pub ok: bool,
    pub branch: String,
    pub sim_step: u64,
    pub seed: u64,
    pub state_sha256: String,
}

/// Decoded `0x11 ACTION_CMD` payload (supports single-step and multi-step Action Chunks).
#[derive(Debug, Clone, PartialEq)]
pub struct ActionCmdPayload {
    pub seq_id: u64,
    pub target_step: u64,
    pub mode: u8,
    pub chunk_len: u8,
    pub dof: u16,
    /// Flat row-major joint targets of length `chunk_len * dof`.
    pub actions: Vec<Vec<f64>>,
    /// Per-chunk-step gripper targets of length `chunk_len`.
    pub grippers: Vec<f64>,
}

/// Parsed `ACTB` v1 frame header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameHeader {
    pub msg_type: u8,
    pub flags: u16,
    pub payload_len: u32,
}

/// Pack a 12-byte little-endian `ACTB` v1 header.
#[inline]
pub fn pack_header(msg_type: u8, flags: u16, payload_len: u32) -> [u8; ACTB_HEADER_SIZE] {
    let mut hdr = [0u8; ACTB_HEADER_SIZE];
    hdr[0..4].copy_from_slice(&ACTB_MAGIC);
    hdr[4] = ACTB_VERSION;
    hdr[5] = msg_type;
    hdr[6..8].copy_from_slice(&flags.to_le_bytes());
    hdr[8..12].copy_from_slice(&payload_len.to_le_bytes());
    hdr
}

/// Unpack and validate a 12-byte little-endian `ACTB` v1 header.
#[inline]
pub fn unpack_header(hdr: &[u8; ACTB_HEADER_SIZE]) -> Result<FrameHeader, ProtocolError> {
    let magic = [hdr[0], hdr[1], hdr[2], hdr[3]];
    if magic != ACTB_MAGIC {
        return Err(ProtocolError::InvalidMagic(magic));
    }
    let ver = hdr[4];
    if ver != ACTB_VERSION {
        return Err(ProtocolError::UnsupportedVersion(ver));
    }
    let msg_type = hdr[5];
    let flags = u16::from_le_bytes([hdr[6], hdr[7]]);
    let payload_len = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]);
    if (payload_len as usize) > MAX_ACTB_PAYLOAD_BYTES {
        return Err(ProtocolError::PayloadTooLarge(payload_len as usize));
    }
    Ok(FrameHeader {
        msg_type,
        flags,
        payload_len,
    })
}

/// Write an `ACTB` v1 frame to a synchronous stream using minimal syscalls.
pub fn write_frame<W: Write>(
    w: &mut W,
    msg_type: u8,
    flags: u16,
    payload: &[u8],
) -> Result<(), ProtocolError> {
    let hdr = pack_header(msg_type, flags, payload.len() as u32);
    if payload.is_empty() {
        w.write_all(&hdr)?;
    } else if payload.len() <= 65536 {
        let mut combined = Vec::with_capacity(ACTB_HEADER_SIZE + payload.len());
        combined.extend_from_slice(&hdr);
        combined.extend_from_slice(payload);
        w.write_all(&combined)?;
    } else {
        w.write_all(&hdr)?;
        w.write_all(payload)?;
    }
    Ok(())
}

/// Write an `ACTB` v1 frame whose payload already resides after a 12-byte reserved header slot.
#[inline]
pub fn write_framed_buf<W: Write>(
    w: &mut W,
    msg_type: u8,
    flags: u16,
    framed_buf: &mut [u8],
) -> Result<(), ProtocolError> {
    debug_assert!(framed_buf.len() >= ACTB_HEADER_SIZE);
    let payload_len = (framed_buf.len() - ACTB_HEADER_SIZE) as u32;
    let hdr = pack_header(msg_type, flags, payload_len);
    framed_buf[..ACTB_HEADER_SIZE].copy_from_slice(&hdr);
    w.write_all(framed_buf)?;
    Ok(())
}

/// Read an `ACTB` v1 frame into a reusable `payload_buf` (zero reallocations after warmup).
pub fn read_frame_into<R: Read>(
    r: &mut R,
    payload_buf: &mut Vec<u8>,
) -> Result<FrameHeader, ProtocolError> {
    let mut hdr_bytes = [0u8; ACTB_HEADER_SIZE];
    r.read_exact(&mut hdr_bytes)?;
    let hdr = unpack_header(&hdr_bytes)?;
    let len = hdr.payload_len as usize;
    payload_buf.resize(len, 0);
    if len > 0 {
        r.read_exact(payload_buf)?;
    }
    Ok(hdr)
}

/// Encode a complete `OBS_FRAME` (including 12-byte `ACTB` header prefix) into a reusable buffer.
///
/// Binary layout matches `tests/embodied_bench/verify_policy_bridge.py` verbatim:
/// - `[0..12]`: ACTB v1 header
/// - `[12..36]`: `PROPRIO_META` (`<QQB3sHH`): `sim_step`, `sim_time_ns`, `control_state`, pad[3], `dof`, `cam_count`
/// - `[36..]`: `qpos[dof]`, `qvel[dof]`, `qfrc[dof]`, `ee_pose[7]`, `gripper` (all LE `f64`)
/// - For each camera: `<HHB3sII` (`width`, `height`, `fmt_code`, pad[3], `rgb_len`, `depth_len`) + `rgb8` + `depth`
#[allow(clippy::too_many_arguments)]
pub fn encode_obs_frame_into(
    buf: &mut Vec<u8>,
    sim_step: u64,
    sim_time_ns: u64,
    control_state: ControlStateCode,
    qpos: &[f64],
    qvel: &[f64],
    qfrc: &[f64],
    ee_pose: [f64; 7],
    gripper: f64,
    cameras: &[RgbdFrame],
    depth_fmt: DepthWireFormat,
) {
    let dof = qpos.len();
    debug_assert_eq!(qvel.len(), dof);
    debug_assert_eq!(qfrc.len(), dof);

    let vec_bytes = (dof * 3 + 7 + 1) * 8;
    let cam_bytes: usize = cameras
        .iter()
        .map(|f| {
            let depth_len = match depth_fmt {
                DepthWireFormat::Depth16 => f.depth_u16_mm.len() * 2,
                DepthWireFormat::Depth32Float => f.depth_f32.len() * 4,
            };
            CAMERA_BLOB_HEADER_SIZE + f.rgb8.len() + depth_len
        })
        .sum();
    let total_len = ACTB_HEADER_SIZE + PROPRIO_META_SIZE + vec_bytes + cam_bytes;
    buf.clear();
    buf.reserve(total_len);

    // Reserve 12-byte ACTB header (filled at the end)
    buf.extend_from_slice(&[0u8; ACTB_HEADER_SIZE]);

    // PROPRIO_META (<QQB3sHH = 24 bytes)
    buf.extend_from_slice(&sim_step.to_le_bytes());
    buf.extend_from_slice(&sim_time_ns.to_le_bytes());
    buf.push(control_state as u8);
    buf.extend_from_slice(&[0u8; 3]);
    buf.extend_from_slice(&(dof as u16).to_le_bytes());
    buf.extend_from_slice(&(cameras.len() as u16).to_le_bytes());

    // PROPRIO_VEC: qpos[dof], qvel[dof], qfrc[dof], ee_pose[7], gripper
    for &v in qpos {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    for &v in qvel {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    for &v in qfrc {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    for v in ee_pose {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    buf.extend_from_slice(&gripper.to_le_bytes());

    // Camera blobs
    for frame in cameras {
        let rgb_len = frame.rgb8.len() as u32;
        let depth_len = match depth_fmt {
            DepthWireFormat::Depth16 => (frame.depth_u16_mm.len() * 2) as u32,
            DepthWireFormat::Depth32Float => (frame.depth_f32.len() * 4) as u32,
        };
        buf.extend_from_slice(&(frame.width as u16).to_le_bytes());
        buf.extend_from_slice(&(frame.height as u16).to_le_bytes());
        buf.push(depth_fmt.code());
        buf.extend_from_slice(&[0u8; 3]);
        buf.extend_from_slice(&rgb_len.to_le_bytes());
        buf.extend_from_slice(&depth_len.to_le_bytes());
        buf.extend_from_slice(&frame.rgb8);
        match depth_fmt {
            DepthWireFormat::Depth16 => {
                #[cfg(target_endian = "little")]
                {
                    let bytes: &[u8] = unsafe {
                        std::slice::from_raw_parts(
                            frame.depth_u16_mm.as_ptr() as *const u8,
                            frame.depth_u16_mm.len() * 2,
                        )
                    };
                    buf.extend_from_slice(bytes);
                }
                #[cfg(not(target_endian = "little"))]
                {
                    for &d in &frame.depth_u16_mm {
                        buf.extend_from_slice(&d.to_le_bytes());
                    }
                }
            }
            DepthWireFormat::Depth32Float => {
                #[cfg(target_endian = "little")]
                {
                    let bytes: &[u8] = unsafe {
                        std::slice::from_raw_parts(
                            frame.depth_f32.as_ptr() as *const u8,
                            frame.depth_f32.len() * 4,
                        )
                    };
                    buf.extend_from_slice(bytes);
                }
                #[cfg(not(target_endian = "little"))]
                {
                    for &d in &frame.depth_f32 {
                        buf.extend_from_slice(&d.to_le_bytes());
                    }
                }
            }
        }
    }

    let payload_len = (buf.len() - ACTB_HEADER_SIZE) as u32;
    let hdr = pack_header(MSG_OBS_FRAME, 0, payload_len);
    buf[..ACTB_HEADER_SIZE].copy_from_slice(&hdr);
}

/// Encode an `ACTION_CMD` binary payload (`<QQBBH` + `chunk_len * (dof + 1)` LE `f64`s).
///
/// A `chunk_len == 0` payload encodes a 20-byte continue-chunk tick (pops the next queued step
/// from a previously submitted multi-step Action Chunk).
pub fn encode_action_cmd(cmd: &ActionCmdPayload) -> Vec<u8> {
    let chunk_len = cmd.chunk_len as usize;
    let dof = cmd.dof as usize;
    let mut out = Vec::with_capacity(ACTION_CMD_PREFIX_SIZE + chunk_len * (dof + 1) * 8);
    out.extend_from_slice(&cmd.seq_id.to_le_bytes());
    out.extend_from_slice(&cmd.target_step.to_le_bytes());
    out.push(cmd.mode);
    out.push(cmd.chunk_len);
    out.extend_from_slice(&cmd.dof.to_le_bytes());
    for h in 0..chunk_len {
        let row = cmd.actions.get(h);
        for j in 0..dof {
            let v = row.and_then(|r| r.get(j)).copied().unwrap_or(0.0);
            out.extend_from_slice(&v.to_le_bytes());
        }
        let g = cmd.grippers.get(h).copied().unwrap_or(1.0);
        out.extend_from_slice(&g.to_le_bytes());
    }
    out
}

/// Decode an `ACTION_CMD` binary payload.
pub fn decode_action_cmd(payload: &[u8]) -> Result<ActionCmdPayload, ProtocolError> {
    if payload.len() < ACTION_CMD_PREFIX_SIZE {
        return Err(ProtocolError::MalformedPayload(format!(
            "ACTION_CMD too short: {} < {ACTION_CMD_PREFIX_SIZE}",
            payload.len()
        )));
    }
    let seq_id = u64::from_le_bytes(payload[0..8].try_into().unwrap());
    let target_step = u64::from_le_bytes(payload[8..16].try_into().unwrap());
    let mode = payload[16];
    let chunk_len = payload[17];
    let dof = u16::from_le_bytes(payload[18..20].try_into().unwrap());

    let stride_f64 = (dof as usize) + 1;
    let expected_bytes = (chunk_len as usize)
        .checked_mul(stride_f64)
        .and_then(|n| n.checked_mul(8))
        .and_then(|n| n.checked_add(ACTION_CMD_PREFIX_SIZE))
        .ok_or_else(|| ProtocolError::MalformedPayload("ACTION_CMD size overflow".into()))?;
    if payload.len() < expected_bytes {
        return Err(ProtocolError::MalformedPayload(format!(
            "ACTION_CMD payload len {} < expected {expected_bytes} (chunk_len={chunk_len}, dof={dof})",
            payload.len()
        )));
    }

    let mut actions = Vec::with_capacity(chunk_len as usize);
    let mut grippers = Vec::with_capacity(chunk_len as usize);
    let mut off = ACTION_CMD_PREFIX_SIZE;
    for _ in 0..chunk_len {
        let mut row = Vec::with_capacity(dof as usize);
        for _ in 0..dof {
            let v = f64::from_le_bytes(payload[off..off + 8].try_into().unwrap());
            off += 8;
            row.push(if v.is_finite() { v } else { 0.0 });
        }
        let g = f64::from_le_bytes(payload[off..off + 8].try_into().unwrap());
        off += 8;
        actions.push(row);
        grippers.push(if g.is_finite() { g } else { 0.0 });
    }

    Ok(ActionCmdPayload {
        seq_id,
        target_step,
        mode,
        chunk_len,
        dof,
        actions,
        grippers,
    })
}
