// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Trimmed-backend headless `wgpu` offscreen RGB-D + Segmentation rendering pipeline.
//!
//! - Zero window, zero `wgpu::Surface`, zero `winit`, zero `libosmesa`/`libGL`.
//! - Single MRT render pass outputting:
//!   - Attachment 0: `Rgba8UnormSrgb` color target
//!   - Attachment 1: `R32Uint` per-pixel instance segmentation ID
//!   - Depth target: `Depth32Float` (`COPY_SRC`) linearized to exact planar optical-axis meters
//! - Automatically prefers Hardware GPU (`WgpuHardwareGpu`) over software Vulkan (`WgpuLavapipe`),
//!   returning `None` cleanly when no Vulkan/Metal/DX12 adapter exists so `RgbdRenderer` falls back
//!   to the pure-Rust CPU rasterizer.

use crate::geometry::{GpuVertex, SceneGeometry};
use crate::rgbd::{depth_m_to_u16_mm, CameraConvention, RenderBackendKind, RgbdCamera, RgbdFrame};
use bytemuck::{Pod, Zeroable};
use glam::{DQuat, DVec3, Mat4, Vec3};

const SHADER_WGSL: &str = r#"
struct Uniforms {
    view_proj: mat4x4<f32>,
    cam_pos: vec4<f32>,
};

@group(0) @binding(0)
var<uniform> u: Uniforms;

struct VertexIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) seg_id: u32,
    @location(4) pbr: vec2<f32>,
    @location(5) flags: u32,
};

struct VertexOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) @interpolate(flat) seg_id: u32,
    @location(4) pbr: vec2<f32>,
    @location(5) @interpolate(flat) flags: u32,
};

struct FragmentOut {
    @location(0) color: vec4<f32>,
    @location(1) seg_id: u32,
};

fn aces_approx(x: vec3<f32>) -> vec3<f32> {
    let v = max(x * 1.06, vec3<f32>(0.0));
    return clamp((v * (2.51 * v + 0.03)) / (v * (2.43 * v + 0.59) + 0.14), vec3<f32>(0.0), vec3<f32>(1.0));
}

@vertex
fn vs_main(v: VertexIn) -> VertexOut {
    var out: VertexOut;
    out.clip_pos = u.view_proj * vec4<f32>(v.pos, 1.0);
    out.world_pos = v.pos;
    out.normal = v.normal;
    out.color = v.color;
    out.seg_id = v.seg_id;
    out.pbr = v.pbr;
    out.flags = v.flags;
    return out;
}

@fragment
fn fs_main(in: VertexOut) -> FragmentOut {
    let n_len = length(in.normal);
    var n = select(vec3<f32>(0.0, 0.0, 1.0), in.normal / n_len, n_len > 1e-6);
    let view_vec = u.cam_pos.xyz - in.world_pos;
    let v_len = length(view_vec);
    let v = select(vec3<f32>(0.0, 0.0, 1.0), view_vec / v_len, v_len > 1e-6);
    if (dot(n, v) < 0.0) {
        n = -n;
    }

    var out: FragmentOut;
    out.seg_id = in.seg_id;

    // Ground plane: crisp procedural engineering grid
    if ((in.flags & 1u) != 0u) {
        let gx = abs(fract(in.world_pos.x * 2.0 + 0.5) - 0.5);
        let gy = abs(fract(in.world_pos.y * 2.0 + 0.5) - 0.5);
        let major = smoothstep(0.014, 0.0, min(gx, gy));
        let mx = abs(fract(in.world_pos.x * 10.0 + 0.5) - 0.5);
        let my = abs(fract(in.world_pos.y * 10.0 + 0.5) - 0.5);
        let minor = smoothstep(0.025, 0.0, min(mx, my));
        let dist = length(in.world_pos.xy);
        let fade = clamp(1.0 - smoothstep(1.2, 5.0, dist), 0.0, 1.0);
        var floor_col = vec3<f32>(0.075, 0.095, 0.128);
        floor_col = mix(floor_col, vec3<f32>(0.125, 0.16, 0.215), minor * 0.35 * fade);
        floor_col = mix(floor_col, vec3<f32>(0.19, 0.25, 0.34), major * 0.65 * fade);
        out.color = vec4<f32>(floor_col, 1.0);
        return out;
    }

    let l_key = normalize(vec3<f32>(0.55, -0.45, 0.78));
    let l_fill = normalize(vec3<f32>(-0.65, 0.55, 0.45));
    let l_rim = normalize(vec3<f32>(-0.25, 0.85, 0.45));

    let ndl_key = max(dot(n, l_key), 0.0);
    let ndl_fill = max(dot(n, l_fill), 0.0);
    let ndv = max(dot(n, v), 0.0);

    let key_col = vec3<f32>(1.00, 0.98, 0.95) * (ndl_key * 0.78);
    let fill_col = vec3<f32>(0.80, 0.88, 1.00) * (ndl_fill * 0.30);
    let hemi = mix(vec3<f32>(0.14, 0.16, 0.20), vec3<f32>(0.24, 0.28, 0.34), clamp(n.z * 0.5 + 0.5, 0.0, 1.0));

    let fresnel = pow(1.0 - ndv, 3.0);
    let rim_gate = 0.35 + 0.65 * max(dot(n, l_rim), 0.0);
    let rim_col = vec3<f32>(0.75, 0.90, 1.00) * (fresnel * rim_gate * 0.28);

    let metal = clamp(in.pbr.x, 0.0, 1.0);
    let rough = clamp(in.pbr.y, 0.08, 0.98);
    let shininess = mix(128.0, 12.0, rough);
    let h_key = normalize(l_key + v);
    let spec_pow = pow(max(dot(n, h_key), 0.0), shininess);
    let spec_strength = (0.14 + 0.68 * metal) * (1.15 - 0.75 * rough);
    let spec_tint = mix(vec3<f32>(1.0), in.color.rgb, metal);
    let spec_col = spec_tint * (spec_pow * spec_strength);

    let diff_weight = 1.0 - 0.42 * metal;
    let lit = in.color.rgb * (hemi + (key_col + fill_col) * diff_weight) + spec_col + rim_col;
    out.color = vec4<f32>(aces_approx(lit), 1.0);
    return out;
}
"#;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct CameraUniform {
    view_proj: [[f32; 4]; 4],
    cam_pos: [f32; 4],
}

struct CachedTargets {
    width: u32,
    height: u32,
    row_bytes: u32,
    extent: wgpu::Extent3d,
    color_tex: wgpu::Texture,
    color_view: wgpu::TextureView,
    seg_tex: wgpu::Texture,
    seg_view: wgpu::TextureView,
    depth_tex: wgpu::Texture,
    depth_view: wgpu::TextureView,
    color_read: wgpu::Buffer,
    depth_read: wgpu::Buffer,
    seg_read: wgpu::Buffer,
}

pub struct WgpuHeadlessBackend {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pipeline: wgpu::RenderPipeline,
    uniform_buf: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
    cached_targets: Option<CachedTargets>,
    target_allocations: u64,
    cache_hits: u64,
    backend_kind: RenderBackendKind,
    adapter_name: String,
    graphics_api: String,
    device_type: String,
}

impl WgpuHeadlessBackend {
    /// Attempt to initialize a headless `wgpu` device (Hardware GPU first, then Lavapipe/CPU Vulkan).
    /// Returns `None` cleanly if no compatible Vulkan/Metal/DX12 adapter is present on the host.
    pub fn try_init() -> Option<Self> {
        let backends = wgpu::Backends::VULKAN | wgpu::Backends::METAL | wgpu::Backends::DX12;
        let desc = wgpu::InstanceDescriptor {
            backends,
            ..wgpu::InstanceDescriptor::new_without_display_handle()
        };
        let instance = wgpu::Instance::new(desc);

        // 1. Prefer hardware GPU first; 2. Fall back to software Vulkan (Mesa Lavapipe / SwiftShader).
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            force_fallback_adapter: false,
            compatible_surface: None,
            apply_limit_buckets: false,
        }))
        .ok()
        .or_else(|| {
            pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::LowPower,
                force_fallback_adapter: true,
                compatible_surface: None,
                apply_limit_buckets: false,
            }))
            .ok()
        })?;

        let info = adapter.get_info();
        let backend_kind = match info.device_type {
            wgpu::DeviceType::Cpu => RenderBackendKind::WgpuLavapipe,
            _ => RenderBackendKind::WgpuHardwareGpu,
        };
        let graphics_api = format!("{:?}", info.backend);
        let device_type = format!("{:?}", info.device_type);
        let adapter_name = format!("{} ({:?})", info.name, info.backend);

        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
            label: Some("actua_headless_rgbd_device"),
            ..Default::default()
        }))
        .ok()?;

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("actua_rgbd_uber_shader"),
            source: wgpu::ShaderSource::Wgsl(SHADER_WGSL.into()),
        });

        let bind_group_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("actua_rgbd_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });

        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("actua_rgbd_pipeline_layout"),
            bind_group_layouts: &[Some(&bind_group_layout)],
            immediate_size: 0,
        });

        let vertex_attrs = [
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 12,
                shader_location: 1,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x4,
                offset: 24,
                shader_location: 2,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Uint32,
                offset: 40,
                shader_location: 3,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x2,
                offset: 44,
                shader_location: 4,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Uint32,
                offset: 52,
                shader_location: 5,
            },
        ];

        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("actua_rgbd_pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_main"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<GpuVertex>() as wgpu::BufferAddress,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &vertex_attrs,
                })],
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                strip_index_format: None,
                front_face: wgpu::FrontFace::Ccw,
                cull_mode: None,
                unclipped_depth: false,
                polygon_mode: wgpu::PolygonMode::Fill,
                conservative: false,
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Less),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &[
                    Some(wgpu::ColorTargetState {
                        format: wgpu::TextureFormat::Rgba8UnormSrgb,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    }),
                    Some(wgpu::ColorTargetState {
                        format: wgpu::TextureFormat::R32Uint,
                        blend: None,
                        write_mask: wgpu::ColorWrites::ALL,
                    }),
                ],
            }),
            multiview_mask: None,
            cache: None,
        });

        let uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("actua_rgbd_uniform"),
            size: std::mem::size_of::<CameraUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("actua_rgbd_bg"),
            layout: &bind_group_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform_buf.as_entire_binding(),
            }],
        });

        Some(Self {
            device,
            queue,
            pipeline,
            uniform_buf,
            bind_group,
            cached_targets: None,
            target_allocations: 0,
            cache_hits: 0,
            backend_kind,
            adapter_name,
            graphics_api,
            device_type,
        })
    }

    pub fn backend_kind(&self) -> RenderBackendKind {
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

    pub fn target_allocations(&self) -> u64 {
        self.target_allocations
    }

    pub fn cache_hits(&self) -> u64 {
        self.cache_hits
    }

    fn ensure_targets(&mut self, w: u32, h: u32) -> &CachedTargets {
        let needs_alloc = self
            .cached_targets
            .as_ref()
            .is_none_or(|c| c.width != w || c.height != h);
        if needs_alloc {
            let extent = wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            };
            let color_tex = self.device.create_texture(&wgpu::TextureDescriptor {
                label: Some("actua_rgbd_color"),
                size: extent,
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba8UnormSrgb,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
                view_formats: &[],
                texture_binding_view_dimension: None,
            });
            let seg_tex = self.device.create_texture(&wgpu::TextureDescriptor {
                label: Some("actua_rgbd_seg"),
                size: extent,
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::R32Uint,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
                view_formats: &[],
                texture_binding_view_dimension: None,
            });
            let depth_tex = self.device.create_texture(&wgpu::TextureDescriptor {
                label: Some("actua_rgbd_depth"),
                size: extent,
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Depth32Float,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
                view_formats: &[],
                texture_binding_view_dimension: None,
            });

            let color_view = color_tex.create_view(&wgpu::TextureViewDescriptor::default());
            let seg_view = seg_tex.create_view(&wgpu::TextureViewDescriptor::default());
            let depth_view = depth_tex.create_view(&wgpu::TextureViewDescriptor::default());

            let row_bytes = align_to(w.saturating_mul(4), wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
            let readback_size = (row_bytes as u64) * (h as u64);

            let color_read = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("actua_rgbd_color_read"),
                size: readback_size,
                usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                mapped_at_creation: false,
            });
            let depth_read = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("actua_rgbd_depth_read"),
                size: readback_size,
                usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                mapped_at_creation: false,
            });
            let seg_read = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("actua_rgbd_seg_read"),
                size: readback_size,
                usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                mapped_at_creation: false,
            });

            self.cached_targets = Some(CachedTargets {
                width: w,
                height: h,
                row_bytes,
                extent,
                color_tex,
                color_view,
                seg_tex,
                seg_view,
                depth_tex,
                depth_view,
                color_read,
                depth_read,
                seg_read,
            });
            self.target_allocations += 1;
        } else {
            self.cache_hits += 1;
        }
        self.cached_targets.as_ref().expect("targets initialized")
    }

    pub fn render(
        &mut self,
        geom: &SceneGeometry,
        camera: &RgbdCamera,
    ) -> Result<RgbdFrame, String> {
        let w = camera.width;
        let h = camera.height;
        let intr = camera.intrinsics();
        if w == 0 || h == 0 {
            return Ok(RgbdFrame {
                camera_name: camera.name.clone(),
                width: w,
                height: h,
                backend: self.backend_kind,
                convention: camera.convention,
                intrinsics: intr,
                depth_scale_m: 0.001,
                rgb8: Vec::new(),
                depth_f32: Vec::new(),
                depth_u16_mm: Vec::new(),
                seg_id: camera.render_seg.then(Vec::new),
            });
        }

        let vp = compute_camera_view_proj(camera);
        let uniform = CameraUniform {
            view_proj: vp.to_cols_array_2d(),
            cam_pos: [
                camera.pos[0] as f32,
                camera.pos[1] as f32,
                camera.pos[2] as f32,
                1.0,
            ],
        };
        self.queue
            .write_buffer(&self.uniform_buf, 0, bytemuck::bytes_of(&uniform));

        let vbuf = if !geom.vertices.is_empty() {
            let bytes = bytemuck::cast_slice(&geom.vertices);
            let b = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("actua_rgbd_vbuf"),
                size: bytes.len() as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            self.queue.write_buffer(&b, 0, bytes);
            Some(b)
        } else {
            None
        };
        let ibuf = if !geom.indices.is_empty() {
            let bytes = bytemuck::cast_slice(&geom.indices);
            let b = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("actua_rgbd_ibuf"),
                size: bytes.len() as u64,
                usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            self.queue.write_buffer(&b, 0, bytes);
            Some(b)
        } else {
            None
        };

        let _ = self.ensure_targets(w, h);
        let targets = self.cached_targets.as_ref().expect("targets cached");
        let row_bytes = targets.row_bytes;
        let extent = targets.extent;

        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("actua_rgbd_encoder"),
            });
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("actua_rgbd_pass"),
                color_attachments: &[
                    Some(wgpu::RenderPassColorAttachment {
                        view: &targets.color_view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color {
                                r: 0.008,
                                g: 0.012,
                                b: 0.020,
                                a: 1.0,
                            }),
                            store: wgpu::StoreOp::Store,
                        },
                    }),
                    Some(wgpu::RenderPassColorAttachment {
                        view: &targets.seg_view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                            store: wgpu::StoreOp::Store,
                        },
                    }),
                ],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &targets.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            if let (Some(vb), Some(ib)) = (&vbuf, &ibuf) {
                pass.set_pipeline(&self.pipeline);
                pass.set_bind_group(0, &self.bind_group, &[]);
                pass.set_vertex_buffer(0, vb.slice(..));
                pass.set_index_buffer(ib.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..geom.indices.len() as u32, 0, 0..1);
            }
        }

        let copy_layout = wgpu::TexelCopyBufferLayout {
            offset: 0,
            bytes_per_row: Some(row_bytes),
            rows_per_image: Some(h),
        };
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &targets.color_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &targets.color_read,
                layout: copy_layout,
            },
            extent,
        );
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &targets.depth_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::DepthOnly,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &targets.depth_read,
                layout: copy_layout,
            },
            extent,
        );
        if camera.render_seg {
            encoder.copy_texture_to_buffer(
                wgpu::TexelCopyTextureInfo {
                    texture: &targets.seg_tex,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                wgpu::TexelCopyBufferInfo {
                    buffer: &targets.seg_read,
                    layout: copy_layout,
                },
                extent,
            );
        }

        self.queue.submit(Some(encoder.finish()));

        // Coalesce all 2–3 readbacks into a single `device.poll(Wait)` call.
        let mut read_bufs: Vec<&wgpu::Buffer> = vec![&targets.color_read, &targets.depth_read];
        if camera.render_seg {
            read_bufs.push(&targets.seg_read);
        }
        let mut mapped = map_read_buffers_coalesced(&self.device, &read_bufs)?;
        let seg_bytes = if camera.render_seg {
            mapped.pop()
        } else {
            None
        };
        let depth_bytes = mapped
            .pop()
            .ok_or_else(|| "missing depth readback buffer".to_string())?;
        let color_bytes = mapped
            .pop()
            .ok_or_else(|| "missing color readback buffer".to_string())?;

        let w_u = w as usize;
        let h_u = h as usize;
        let stride = row_bytes as usize;
        let near = camera.near.max(1e-4) as f32;
        let far = camera.far.max(camera.near + 0.05) as f32;

        let mut rgb8 = Vec::with_capacity(w_u * h_u * 3);
        let mut depth_f32 = Vec::with_capacity(w_u * h_u);
        let mut depth_u16_mm = Vec::with_capacity(w_u * h_u);
        let mut seg_out = seg_bytes.as_ref().map(|_| Vec::with_capacity(w_u * h_u));

        for y in 0..h_u {
            let row_off = y * stride;
            for x in 0..w_u {
                let off = row_off + x * 4;
                rgb8.push(color_bytes[off]);
                rgb8.push(color_bytes[off + 1]);
                rgb8.push(color_bytes[off + 2]);

                let z_ndc = f32::from_le_bytes([
                    depth_bytes[off],
                    depth_bytes[off + 1],
                    depth_bytes[off + 2],
                    depth_bytes[off + 3],
                ]);
                let linear_d = if z_ndc >= 1.0 - 1e-7 || !z_ndc.is_finite() {
                    0.0
                } else {
                    (near * far) / (far - z_ndc * (far - near))
                };
                depth_f32.push(linear_d);
                depth_u16_mm.push(depth_m_to_u16_mm(linear_d));

                if let (Some(ref sb), Some(ref mut sout)) = (&seg_bytes, &mut seg_out) {
                    let sid = u32::from_le_bytes([sb[off], sb[off + 1], sb[off + 2], sb[off + 3]]);
                    sout.push(sid);
                }
            }
        }

        Ok(RgbdFrame {
            camera_name: camera.name.clone(),
            width: w,
            height: h,
            backend: self.backend_kind,
            convention: camera.convention,
            intrinsics: intr,
            depth_scale_m: 0.001,
            rgb8,
            depth_f32,
            depth_u16_mm,
            seg_id: seg_out,
        })
    }
}

fn align_to(val: u32, align: u32) -> u32 {
    val.div_ceil(align) * align
}

fn map_read_buffers_coalesced(
    device: &wgpu::Device,
    bufs: &[&wgpu::Buffer],
) -> Result<Vec<Vec<u8>>, String> {
    let mut receivers = Vec::with_capacity(bufs.len());
    for buf in bufs {
        let slice = buf.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |res| {
            let _ = tx.send(res);
        });
        receivers.push(rx);
    }
    let _ = device.poll(wgpu::PollType::wait_indefinitely());

    let mut mapped = vec![false; bufs.len()];
    let mut first_err: Option<String> = None;
    for (i, rx) in receivers.into_iter().enumerate() {
        match rx.recv() {
            Ok(Ok(())) => mapped[i] = true,
            Ok(Err(e)) => {
                if first_err.is_none() {
                    first_err = Some(format!("map_async[{i}] failed: {e:?}"));
                }
            }
            Err(e) => {
                if first_err.is_none() {
                    first_err = Some(format!("map_async[{i}] recv failed: {e}"));
                }
            }
        }
    }
    if let Some(err) = first_err {
        for (i, buf) in bufs.iter().enumerate() {
            if mapped[i] {
                buf.unmap();
            }
        }
        return Err(err);
    }

    let mut out = Vec::with_capacity(bufs.len());
    for (i, buf) in bufs.iter().enumerate() {
        let slice = buf.slice(..);
        let res = slice
            .get_mapped_range()
            .map(|view| view.to_vec())
            .map_err(|e| format!("get_mapped_range[{i}] failed: {e:?}"));
        buf.unmap();
        match res {
            Ok(bytes) => out.push(bytes),
            Err(err) => {
                for rem_buf in bufs.iter().skip(i + 1) {
                    rem_buf.unmap();
                }
                return Err(err);
            }
        }
    }
    Ok(out)
}

fn compute_camera_view_proj(camera: &RgbdCamera) -> Mat4 {
    let aspect = (camera.width as f32) / (camera.height.max(1) as f32);
    let near = camera.near.max(1e-4) as f32;
    let far = camera.far.max(camera.near + 0.05) as f32;
    let fovy_deg = if camera.fovy_deg.is_finite() {
        camera.fovy_deg.clamp(1.0, 179.0) as f32
    } else {
        60.0
    };
    let proj = Mat4::perspective_rh(fovy_deg.to_radians(), aspect, near, far);

    let pos = DVec3::from_array(camera.pos);
    let q = match actua_kernel::validate_and_normalize_quat(camera.quat) {
        Ok(q) => DQuat::from_xyzw(q[1], q[2], q[3], q[0]),
        Err(_) => DQuat::IDENTITY,
    };
    let (eye, target, up) = match camera.convention {
        CameraConvention::OpenGlMuJoCo => {
            let fwd = q * (-DVec3::Z);
            let up_v = q * DVec3::Y;
            (
                Vec3::new(pos.x as f32, pos.y as f32, pos.z as f32),
                Vec3::new(
                    (pos.x + fwd.x) as f32,
                    (pos.y + fwd.y) as f32,
                    (pos.z + fwd.z) as f32,
                ),
                Vec3::new(up_v.x as f32, up_v.y as f32, up_v.z as f32),
            )
        }
        CameraConvention::OpenCv => {
            let fwd = q * DVec3::Z;
            let up_v = q * (-DVec3::Y);
            (
                Vec3::new(pos.x as f32, pos.y as f32, pos.z as f32),
                Vec3::new(
                    (pos.x + fwd.x) as f32,
                    (pos.y + fwd.y) as f32,
                    (pos.z + fwd.z) as f32,
                ),
                Vec3::new(up_v.x as f32, up_v.y as f32, up_v.z as f32),
            )
        }
    };
    proj * Mat4::look_at_rh(eye, target, up)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::GpuVertex;

    #[test]
    fn wgpu_target_cache_reuses_same_dimensions_and_reallocates_on_resize() {
        let Some(mut backend) = WgpuHeadlessBackend::try_init() else {
            // Gracefully skip on headless hosts without Vulkan/Metal/DX12 adapters.
            return;
        };
        let geom = SceneGeometry {
            vertices: vec![
                GpuVertex {
                    pos: [-0.2, -0.2, 0.0],
                    normal: [0.0, 0.0, 1.0],
                    color: [0.9, 0.2, 0.1, 1.0],
                    seg_id: 7,
                    metallic: 0.2,
                    roughness: 0.5,
                    flags: 0,
                },
                GpuVertex {
                    pos: [0.2, -0.2, 0.0],
                    normal: [0.0, 0.0, 1.0],
                    color: [0.9, 0.2, 0.1, 1.0],
                    seg_id: 7,
                    metallic: 0.2,
                    roughness: 0.5,
                    flags: 0,
                },
                GpuVertex {
                    pos: [0.0, 0.2, 0.0],
                    normal: [0.0, 0.0, 1.0],
                    color: [0.9, 0.2, 0.1, 1.0],
                    seg_id: 7,
                    metallic: 0.2,
                    roughness: 0.5,
                    flags: 0,
                },
            ],
            indices: vec![0, 1, 2],
            ..SceneGeometry::default()
        };
        let mut cam = RgbdCamera {
            name: "test_cam".into(),
            width: 64,
            height: 48,
            fovy_deg: 60.0,
            near: 0.05,
            far: 5.0,
            pos: [0.0, 0.0, 1.0],
            quat: [1.0, 0.0, 0.0, 0.0],
            convention: CameraConvention::OpenGlMuJoCo,
            render_seg: true,
        };

        let f1 = backend.render(&geom, &cam).expect("render 1");
        assert_eq!(backend.target_allocations(), 1);
        assert_eq!(backend.cache_hits(), 0);
        assert!(f1.seg_id.is_some());

        // Same dimensions -> target & staging buffers reused without reallocation!
        let f2 = backend.render(&geom, &cam).expect("render 2");
        assert_eq!(backend.target_allocations(), 1);
        assert_eq!(backend.cache_hits(), 1);
        assert_eq!(f1.rgb8, f2.rgb8);
        assert_eq!(f1.depth_u16_mm, f2.depth_u16_mm);
        assert_eq!(f1.seg_id, f2.seg_id);

        // Resized dimensions -> reallocates cleanly once, then caches again.
        cam.width = 96;
        cam.height = 64;
        cam.render_seg = false;
        let f3 = backend.render(&geom, &cam).expect("render 3");
        assert_eq!(f3.width, 96);
        assert_eq!(f3.height, 64);
        assert!(f3.seg_id.is_none());
        assert_eq!(backend.target_allocations(), 2);
        assert_eq!(backend.cache_hits(), 1);

        let _f4 = backend.render(&geom, &cam).expect("render 4");
        assert_eq!(backend.target_allocations(), 2);
        assert_eq!(backend.cache_hits(), 2);
    }
}
