// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Headless RGB-D + Segmentation rendering API (`wgpu` GPU/Lavapipe + pure-Rust CPU fallback).
//!
//! Camera and depth contracts strictly match `tests/embodied_bench/verify_depth_reprojection.py`:
//! - Default camera convention: `opengl_mujoco` (+X right, +Y up, -Z forward).
//! - Image coordinates: `u in [0, width-1]` left->right, `v in [0, height-1]` top->bottom (no Y-flip).
//! - Pixel center sampling offset: `0.5` (`(u + 0.5, v + 0.5)`).
//! - `depth_f32`: planar optical-axis Z depth in meters (`-z_cam > 0`, NOT Euclidean radial distance;
//!   `0.0` indicates background / no hit within `[near, far]`).
//! - `depth_u16_mm`: millimeter-precision Depth16 (`depth_scale_m = 0.001`; `0` and `65535` are invalid;
//!   valid hits are quantized to `round(depth_m * 1000.0).clamp(1, 65534)`).

use crate::cpu_rgbd::render_cpu_rgbd;
use crate::geometry::{snapshot_from_scene, SceneGeometry};
use crate::png::encode_rgb8_png;
use crate::wgpu_backend::WgpuHeadlessBackend;
use actua_kernel::{BodyState, CameraExtrinsics, RenderSnapshot, SceneSpec};
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};

/// Explicit camera coordinate convention matching `verify_depth_reprojection.py`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum CameraConvention {
    /// MuJoCo / OpenGL / wgpu view space: +X right, +Y up, -Z forward.
    #[default]
    #[serde(rename = "opengl_mujoco")]
    OpenGlMuJoCo,
    /// OpenCV camera space: +X right, +Y down, +Z forward.
    #[serde(rename = "opencv")]
    OpenCv,
}

impl CameraConvention {
    pub fn as_str(self) -> &'static str {
        match self {
            CameraConvention::OpenGlMuJoCo => "opengl_mujoco",
            CameraConvention::OpenCv => "opencv",
        }
    }
}

/// Active headless rendering backend selected at runtime.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RenderBackendKind {
    /// Hardware GPU via `wgpu` (Vulkan / Metal / DX12).
    WgpuHardwareGpu,
    /// Software Vulkan adapter via `wgpu` (e.g. Mesa Lavapipe / SwiftShader).
    WgpuLavapipe,
    /// Pure-Rust CPU software metric-depth rasterizer fallback (zero GPU/Vulkan required).
    CpuFallback,
}

impl RenderBackendKind {
    pub fn as_str(self) -> &'static str {
        match self {
            RenderBackendKind::WgpuHardwareGpu => "wgpu_hardware_gpu",
            RenderBackendKind::WgpuLavapipe => "wgpu_lavapipe",
            RenderBackendKind::CpuFallback => "cpu_fallback",
        }
    }
}

/// Pinhole camera intrinsics (`pixel_center_offset = 0.5`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CameraIntrinsics {
    pub width: u32,
    pub height: u32,
    pub fovy_deg: f64,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub pixel_center_offset: f64,
}

impl CameraIntrinsics {
    pub fn from_fovy(width: u32, height: u32, fovy_deg: f64) -> Self {
        let w = width.max(1) as f64;
        let h = height.max(1) as f64;
        let half_rad = (fovy_deg.clamp(1.0, 175.0).to_radians()) * 0.5;
        let fy = (h * 0.5) / half_rad.tan();
        Self {
            width,
            height,
            fovy_deg,
            fx: fy,
            fy,
            cx: w * 0.5,
            cy: h * 0.5,
            pixel_center_offset: 0.5,
        }
    }
}

/// Live camera parameters for a single RGB-D render pass.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RgbdCamera {
    pub name: String,
    pub width: u32,
    pub height: u32,
    pub fovy_deg: f64,
    pub near: f64,
    pub far: f64,
    /// World-space position `[x, y, z]` in meters.
    pub pos: [f64; 3],
    /// World-space orientation quaternion `[w, x, y, z]` rotating camera-local vectors to world space.
    pub quat: [f64; 4],
    pub convention: CameraConvention,
    pub render_seg: bool,
}

impl RgbdCamera {
    /// Construct an `RgbdCamera` directly from live `SimKernel::camera_extrinsics()`.
    pub fn from_extrinsics(ext: &CameraExtrinsics) -> Self {
        let render_seg = ext
            .channels
            .iter()
            .any(|c| matches!(c.as_str(), "seg" | "segmentation" | "seg_id"));
        Self {
            name: ext.name.clone(),
            width: ext.res[0].max(1),
            height: ext.res[1].max(1),
            fovy_deg: ext.fovy_deg,
            near: ext.near.max(1e-4),
            far: ext.far.max(ext.near + 0.05),
            pos: ext.pos,
            quat: ext.quat,
            convention: CameraConvention::OpenGlMuJoCo,
            render_seg,
        }
    }

    pub fn intrinsics(&self) -> CameraIntrinsics {
        CameraIntrinsics::from_fovy(self.width, self.height, self.fovy_deg)
    }

    /// Back-project pixel `(u, v)` with planar optical-axis depth `depth_m > 0` into 3D world space.
    ///
    /// Strictly uses the `pixel_center_offset = 0.5` convention and `self.convention`
    /// (`opengl_mujoco` or `opencv`).
    pub fn unproject_pixel(&self, u: u32, v: u32, depth_m: f64) -> Option<[f64; 3]> {
        if !depth_m.is_finite() || depth_m <= 0.0 {
            return None;
        }
        let intr = self.intrinsics();
        let px = (u as f64) + intr.pixel_center_offset;
        let py = (v as f64) + intr.pixel_center_offset;
        let p_cam = match self.convention {
            CameraConvention::OpenGlMuJoCo => DVec3::new(
                ((px - intr.cx) / intr.fx) * depth_m,
                ((intr.cy - py) / intr.fy) * depth_m,
                -depth_m,
            ),
            CameraConvention::OpenCv => DVec3::new(
                ((px - intr.cx) / intr.fx) * depth_m,
                ((py - intr.cy) / intr.fy) * depth_m,
                depth_m,
            ),
        };
        let q = match actua_kernel::validate_and_normalize_quat(self.quat) {
            Ok(q) => DQuat::from_xyzw(q[1], q[2], q[3], q[0]),
            Err(_) => DQuat::IDENTITY,
        };
        let p_world = DVec3::from_array(self.pos) + q * p_cam;
        Some(p_world.to_array())
    }
}

/// Complete multi-channel headless RGB-D + optional segmentation frame.
#[derive(Debug, Clone)]
pub struct RgbdFrame {
    pub camera_name: String,
    pub width: u32,
    pub height: u32,
    pub backend: RenderBackendKind,
    pub convention: CameraConvention,
    pub intrinsics: CameraIntrinsics,
    /// Meters per `depth_u16_mm` unit (`0.001` = 1.0 mm).
    pub depth_scale_m: f64,
    /// Tightly packed RGB8 (`width * height * 3`), row-major top-to-bottom.
    pub rgb8: Vec<u8>,
    /// Linear planar optical-axis depth in meters (`width * height`, `0.0` = background/invalid).
    pub depth_f32: Vec<f32>,
    /// Millimeter-precision Depth16 (`width * height`, `0` = background/invalid, valid clamped `1..=65534`).
    pub depth_u16_mm: Vec<u16>,
    /// Optional per-pixel instance segmentation ID (`0` = background, `> 0` = entity/body ID).
    pub seg_id: Option<Vec<u32>>,
}

impl RgbdFrame {
    /// Encode `rgb8` framebuffer as a valid PNG byte stream.
    pub fn to_rgb_png(&self) -> Vec<u8> {
        encode_rgb8_png(self.width, self.height, &self.rgb8)
    }

    /// Encode linear metric depth as a standard grayscale PNG in `[min_m, max_m]`
    /// (`near = 0`, `far = 255`, invalid/background = `255`), matching `cameraPip.ts`.
    pub fn to_depth_png(&self, min_m: f32, max_m: f32) -> Vec<u8> {
        let span = (max_m - min_m).max(1e-4);
        let mut rgb = Vec::with_capacity(self.depth_f32.len() * 3);
        for &d in &self.depth_f32 {
            if d <= 0.0 || !d.is_finite() {
                rgb.extend_from_slice(&[255, 255, 255]);
            } else {
                let norm = ((d - min_m) / span).clamp(0.0, 1.0) * 255.0;
                let v = norm.round().clamp(0.0, 255.0) as u8;
                rgb.extend_from_slice(&[v, v, v]);
            }
        }
        encode_rgb8_png(self.width, self.height, &rgb)
    }
}

/// Quantize a planar metric depth in meters (`0.0` = background) to `Depth16` millimeters.
///
/// Matches `verify_depth_reprojection.py`: `0` and `65535` are invalid sentinels;
/// valid depths in `(0, 65.534]` meters map to `1..=65534`.
#[inline]
pub fn depth_m_to_u16_mm(depth_m: f32) -> u16 {
    if !depth_m.is_finite() || depth_m <= 0.0 {
        return 0;
    }
    let mm = (depth_m * 1000.0).round();
    if mm < 1.0 {
        1
    } else if mm >= 65535.0 {
        65534
    } else {
        mm as u16
    }
}

/// Stateful headless RGB-D renderer with automatic backend selection:
/// 1. `wgpu` Hardware GPU (Vulkan / Metal / DX12)
/// 2. `wgpu` Software Vulkan (Mesa Lavapipe / SwiftShader)
/// 3. Upgraded pure-Rust CPU metric-depth rasterizer fallback
pub struct RgbdRenderer {
    backend_kind: RenderBackendKind,
    wgpu: Option<WgpuHeadlessBackend>,
    adapter_name: String,
    graphics_api: String,
    device_type: String,
}

impl Default for RgbdRenderer {
    fn default() -> Self {
        Self::new()
    }
}

impl RgbdRenderer {
    /// Automatically probe `wgpu` (Hardware GPU -> Lavapipe) and fall back cleanly to pure-Rust CPU.
    pub fn new() -> Self {
        match WgpuHeadlessBackend::try_init() {
            Some(gpu) => {
                let kind = gpu.backend_kind();
                let name = gpu.adapter_name().to_string();
                let api = gpu.graphics_api().to_string();
                let dev_type = gpu.device_type().to_string();
                Self {
                    backend_kind: kind,
                    wgpu: Some(gpu),
                    adapter_name: name,
                    graphics_api: api,
                    device_type: dev_type,
                }
            }
            None => Self::new_cpu_only(),
        }
    }

    /// Construct a pure-Rust CPU fallback renderer directly (useful for deterministic parity tests).
    pub fn new_cpu_only() -> Self {
        Self {
            backend_kind: RenderBackendKind::CpuFallback,
            wgpu: None,
            adapter_name: "pure-rust-cpu-rasterizer".to_string(),
            graphics_api: "CpuFallback".to_string(),
            device_type: "Cpu".to_string(),
        }
    }

    pub fn backend(&self) -> RenderBackendKind {
        self.backend_kind
    }

    pub fn adapter_name(&self) -> &str {
        &self.adapter_name
    }

    pub fn graphics_api(&self) -> &str {
        &self.graphics_api
    }

    pub fn device_type(&self) -> &str {
        &self.device_type
    }

    /// Render a single RGB-D (+ optional SegID) frame from a live `RenderSnapshot`.
    pub fn render_rgbd(&mut self, snapshot: &RenderSnapshot, camera: &RgbdCamera) -> RgbdFrame {
        let geom = SceneGeometry::from_snapshot(snapshot);
        self.render_geometry(&geom, camera)
    }

    /// Render pre-tessellated `SceneGeometry` (avoids re-tessellation when rendering multiple cameras
    /// on the exact same simulation step!).
    pub fn render_geometry(&mut self, geom: &SceneGeometry, camera: &RgbdCamera) -> RgbdFrame {
        if let Some(ref mut gpu) = self.wgpu {
            if let Ok(frame) = gpu.render(geom, camera) {
                return frame;
            }
        }
        render_cpu_rgbd(geom, camera)
    }

    /// Render all live cameras present in `snapshot.cameras` in a single geometry tessellation pass.
    pub fn render_all_cameras(&mut self, snapshot: &RenderSnapshot) -> Vec<RgbdFrame> {
        let geom = SceneGeometry::from_snapshot(snapshot);
        snapshot
            .cameras
            .iter()
            .map(|ext| {
                let cam = RgbdCamera::from_extrinsics(ext);
                self.render_geometry(&geom, &cam)
            })
            .collect()
    }

    /// Convenience helper to render RGB-D directly from a `SceneSpec` + live `BodyState`s.
    pub fn render_scene_rgbd(
        &mut self,
        scene: &SceneSpec,
        bodies: &[BodyState],
        camera: &RgbdCamera,
    ) -> RgbdFrame {
        let snap = snapshot_from_scene(scene, bodies);
        self.render_rgbd(&snap, camera)
    }
}
