// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Lowering compiler & semantic anchor layout solver for Actua DSL v0.1.
//!
//! Solves `on(surface, ...)` zero-penetration placement, degree-first `rot(...)`,
//! `facing(target)`, `mount(anchor)`, pipe modifiers, built-in physical materials,
//! and optional mesh asset loading + `.actua-cache/` convex decomposition.

use crate::ast::{
    AssemblyDecl, BinOp, CallArg, EntityDecl, Expr, JointDecl, ModifierDecl, Program,
    RobotBlockDecl, Statement,
};
use crate::materials::lookup_material;
use crate::parser::{parse_dsl, ParseError};
use actua_kernel::{
    is_path_within_sandbox, load_and_sanitize_robot_xml, load_mesh_bytes, load_mesh_file,
    ActuatorSpec, AnchorFrame, AssetCache, CameraSpec, ColliderMode, ColliderSpec, EntitySpec,
    GeometryPrimitive, GoalSpec, GripperSpec, Integrator, JointKind, JointSpec, MaterialSpec,
    MeshFormat, ParamSpec, Pose, RobotActuatorSpec, RobotSpec, SceneSpec, SourceSpan, SubPartSpec,
    UnresolvedRef, WorldConfig,
};
use glam::{DQuat, DVec3, EulerRot};
use std::collections::BTreeMap;
use std::path::PathBuf;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum CompileError {
    #[error(transparent)]
    Parse(#[from] ParseError),
    #[error("compile error at {line}:{col}: {message}")]
    Semantic {
        line: usize,
        col: usize,
        message: String,
    },
}

/// Options controlling DSL compilation and asset resolution.
#[derive(Debug, Clone, Default)]
pub struct CompileOptions {
    /// Parameter value overrides (e.g. for `simulate sweep` A/B runs).
    pub param_overrides: BTreeMap<String, f64>,
    /// Optional seed override.
    pub seed_override: Option<u64>,
    /// Base directory for resolving relative `mesh("...")` paths.
    pub base_dir: Option<PathBuf>,
    /// Directory for `.actua-cache/` convex decomposition cache.
    pub cache_dir: Option<PathBuf>,
    /// Optional allowed sandbox roots (`--root`) enforced BEFORE loading any mesh asset.
    pub sandbox_roots: Vec<PathBuf>,
    /// Whether to load existing mesh files from disk during compilation.
    pub load_meshes: bool,
}

/// Parse and compile Actua DSL v0.1 source into a kernel `SceneSpec`.
pub fn compile_dsl(src: &str, opts: &CompileOptions) -> Result<SceneSpec, CompileError> {
    let program = parse_dsl(src)?;
    compile_program(&program, opts)
}

/// Apply a DSL patch snippet on top of a base DSL source (replacing matching params/entities/world fields).
pub fn patch_dsl(
    base_src: &str,
    patch_src: &str,
    opts: &CompileOptions,
) -> Result<SceneSpec, CompileError> {
    let combined = format!("{base_src}\n# --- patch ---\n{patch_src}\n");
    compile_dsl(&combined, opts)
}

/// Compile a parsed AST `Program` into a `SceneSpec`.
pub fn compile_program(
    program: &Program,
    opts: &CompileOptions,
) -> Result<SceneSpec, CompileError> {
    let mut scene = SceneSpec::default();
    scene.anchors.insert(
        "world.origin".to_string(),
        AnchorFrame {
            pos: [0.0, 0.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            tangent: [1.0, 0.0, 0.0],
            quat: [1.0, 0.0, 0.0, 0.0],
        },
    );
    scene.anchors.insert(
        "world.up".to_string(),
        AnchorFrame {
            pos: [0.0, 0.0, 1.0],
            normal: [0.0, 0.0, 1.0],
            tangent: [1.0, 0.0, 0.0],
            quat: [1.0, 0.0, 0.0, 0.0],
        },
    );

    let mut env: BTreeMap<String, EvalVal> = BTreeMap::new();

    for stmt in &program.statements {
        match stmt {
            Statement::World(w) => {
                apply_world_fields(&mut scene.world, &w.fields, &env)?;
            }
            Statement::Param(p) => {
                let mut val = eval_expr(&p.value, &env, p.span)?;
                if let Some(&override_val) = opts.param_overrides.get(&p.name) {
                    val.num = override_val;
                }
                let range = match &p.range {
                    Some((lo_e, hi_e)) => {
                        let lo = eval_expr(lo_e, &env, p.span)?.to_si_number();
                        let hi = eval_expr(hi_e, &env, p.span)?.to_si_number();
                        Some((lo, hi))
                    }
                    None => None,
                };
                scene.params.insert(
                    p.name.clone(),
                    ParamSpec {
                        name: p.name.clone(),
                        value: val.num,
                        unit: val.unit.clone(),
                        range,
                    },
                );
                env.insert(p.name.clone(), val);
            }
            Statement::Entity(e) => {
                let compiled = compile_entity(e, &mut scene, &env, opts)?;
                register_entity_anchors(&compiled, &mut scene.anchors);
                if let Some(existing) = scene.find_entity_mut(&compiled.name) {
                    *existing = compiled;
                } else {
                    scene.entities.push(compiled);
                }
            }
            Statement::RobotBlock(rb) => {
                let decl = desugar_robot_block(rb)?;
                let compiled = compile_entity(&decl, &mut scene, &env, opts)?;
                register_entity_anchors(&compiled, &mut scene.anchors);
                if let Some(existing) = scene.find_entity_mut(&compiled.name) {
                    *existing = compiled;
                } else {
                    scene.entities.push(compiled);
                }
            }
            Statement::Assembly(asm) => {
                let compiled = compile_assembly(asm, &mut scene, &env, opts)?;
                register_entity_anchors(&compiled, &mut scene.anchors);
                if let Some(existing) = scene.find_entity_mut(&compiled.name) {
                    *existing = compiled;
                } else {
                    scene.entities.push(compiled);
                }
            }
            Statement::Joint(j) => {
                let compiled = compile_joint(j, &scene, &env)?;
                scene.joints.push(compiled);
            }
            Statement::Goal(g) => {
                let hold_s = match &g.hold {
                    Some(he) => Some(eval_expr(he, &env, g.span)?.to_si_number()),
                    None => None,
                };
                scene.goals.push(GoalSpec {
                    name: g.name.clone(),
                    expression: g.expr.to_canonical_string(),
                    hold_s,
                });
            }
            Statement::Assert(_) => {
                // Parsed & preserved cleanly; runtime assertions evaluated in simulate/observe.
            }
        }
    }

    if let Some(seed) = opts.seed_override {
        scene.world.seed = seed;
    }

    Ok(scene)
}

#[derive(Debug, Clone)]
struct EvalVal {
    num: f64,
    unit: Option<String>,
}

impl EvalVal {
    fn to_si_number(&self) -> f64 {
        convert_to_si(self.num, self.unit.as_deref())
    }

    /// Angle value in degrees (Actua DSL defaults bare angles to degrees!).
    fn to_degrees(&self) -> f64 {
        match self.unit.as_deref() {
            Some("rad") => self.num.to_degrees(),
            _ => self.num,
        }
    }
}

/// Convert numeric literal with Actua DSL unit suffix to SI base units (`m`, `kg`, `s`, `deg`, `Hz`, `N`).
pub fn convert_to_si(val: f64, unit: Option<&str>) -> f64 {
    match unit {
        None => val,
        Some("m") | Some("kg") | Some("s") | Some("Hz") | Some("N") | Some("m/s")
        | Some("m/s^2") | Some("kg/m^3") | Some("N*m") | Some("rad/s") => val,
        Some("mm") => val * 0.001,
        Some("cm") => val * 0.01,
        Some("in") => val * 0.0254,
        Some("g") => val * 0.001,
        Some("ms") => val * 0.001,
        Some("deg") | Some("deg/s") => val,
        Some("rad") => val,
        Some(_) => val,
    }
}

/// Normalize a non-SI unit tag to its SI base unit once its numeric value has been converted to SI.
fn normalize_to_si_unit(unit: Option<&str>) -> Option<String> {
    unit.map(|u| match u {
        "mm" | "cm" | "in" | "m" => "m".to_string(),
        "g" | "kg" => "kg".to_string(),
        "ms" | "s" => "s".to_string(),
        other => other.to_string(),
    })
}

fn eval_expr(
    expr: &Expr,
    env: &BTreeMap<String, EvalVal>,
    span: SourceSpan,
) -> Result<EvalVal, CompileError> {
    match expr {
        Expr::Number { value, unit } => Ok(EvalVal {
            num: *value,
            unit: unit.clone(),
        }),
        Expr::Path(parts) if parts.len() == 1 => {
            if let Some(v) = env.get(&parts[0]) {
                Ok(v.clone())
            } else {
                Err(CompileError::Semantic {
                    line: span.line,
                    col: span.col,
                    message: format!("undefined parameter '{}'", parts[0]),
                })
            }
        }
        Expr::UnaryNeg(inner) => {
            let v = eval_expr(inner, env, span)?;
            Ok(EvalVal {
                num: -v.num,
                unit: v.unit,
            })
        }
        Expr::Binary { op, left, right } => {
            let l = eval_expr(left, env, span)?;
            let r = eval_expr(right, env, span)?;
            let lv = l.to_si_number();
            let rv = r.to_si_number();
            let num = match op {
                BinOp::Add => lv + rv,
                BinOp::Sub => lv - rv,
                BinOp::Mul => lv * rv,
                BinOp::Div => lv / rv,
                _ => {
                    return Err(CompileError::Semantic {
                        line: span.line,
                        col: span.col,
                        message: "unsupported binary operator in numeric expression".to_string(),
                    })
                }
            };
            let result_unit = normalize_to_si_unit(l.unit.as_deref().or(r.unit.as_deref()));
            Ok(EvalVal {
                num,
                unit: result_unit,
            })
        }
        _ => Err(CompileError::Semantic {
            line: span.line,
            col: span.col,
            message: format!("expected numeric expression, found {expr:?}"),
        }),
    }
}

fn eval_string(expr: &Expr, span: SourceSpan) -> Result<String, CompileError> {
    match expr {
        Expr::Str(s) => Ok(s.clone()),
        Expr::Path(parts) => Ok(parts.join(".")),
        _ => Err(CompileError::Semantic {
            line: span.line,
            col: span.col,
            message: format!("expected string literal, found {expr:?}"),
        }),
    }
}

fn eval_vec3(
    expr: &Expr,
    env: &BTreeMap<String, EvalVal>,
    span: SourceSpan,
) -> Result<[f64; 3], CompileError> {
    match expr {
        Expr::Tuple(items) | Expr::List(items) if items.len() == 3 => Ok([
            eval_expr(&items[0], env, span)?.to_si_number(),
            eval_expr(&items[1], env, span)?.to_si_number(),
            eval_expr(&items[2], env, span)?.to_si_number(),
        ]),
        Expr::Tuple(items) | Expr::List(items) if items.len() == 2 => Ok([
            eval_expr(&items[0], env, span)?.to_si_number(),
            eval_expr(&items[1], env, span)?.to_si_number(),
            0.0,
        ]),
        _ => Err(CompileError::Semantic {
            line: span.line,
            col: span.col,
            message: format!("expected 2D/3D vector tuple, found {expr:?}"),
        }),
    }
}

fn apply_world_fields(
    world: &mut WorldConfig,
    fields: &[(String, Expr, SourceSpan)],
    env: &BTreeMap<String, EvalVal>,
) -> Result<(), CompileError> {
    for (key, val, span) in fields {
        match key.as_str() {
            "gravity" => match val {
                Expr::Tuple(_) | Expr::List(_) => {
                    world.gravity = eval_vec3(val, env, *span)?;
                }
                _ => {
                    let gz = eval_expr(val, env, *span)?.to_si_number();
                    world.gravity = [0.0, 0.0, gz];
                }
            },
            "dt" | "timestep" => {
                world.dt_s = eval_expr(val, env, *span)?.to_si_number();
            }
            "integrator" => {
                let s = eval_string(val, *span)?.to_ascii_lowercase();
                world.integrator = match s.as_str() {
                    "euler" => Integrator::Euler,
                    "rk4" => Integrator::Rk4,
                    "implicit" => Integrator::Implicit,
                    "implicitfast" => Integrator::ImplicitFast,
                    "discrete" => Integrator::Discrete,
                    other => {
                        return Err(CompileError::Semantic {
                            line: span.line,
                            col: span.col,
                            message: format!("unknown integrator '{other}'"),
                        })
                    }
                };
            }
            "solver_iters" | "iterations" => {
                world.solver_iters =
                    eval_expr(val, env, *span)?.to_si_number().round().max(1.0) as u32;
            }
            "control_rate" => {
                world.control_rate_hz = Some(eval_expr(val, env, *span)?.to_si_number());
            }
            "seed" => {
                world.seed = eval_expr(val, env, *span)?.to_si_number().round().max(0.0) as u64;
            }
            _ => {}
        }
    }
    Ok(())
}

fn find_arg<'a>(args: &'a [CallArg], name: &str, pos_idx: usize) -> Option<&'a CallArg> {
    args.iter()
        .find(|a| a.name.as_deref() == Some(name))
        .or_else(|| args.iter().filter(|a| a.name.is_none()).nth(pos_idx))
}

fn compile_entity(
    decl: &EntityDecl,
    scene: &mut SceneSpec,
    env: &BTreeMap<String, EvalVal>,
    opts: &CompileOptions,
) -> Result<EntitySpec, CompileError> {
    let mut is_static = false;
    let mut camera_spec: Option<CameraSpec> = None;
    let mut robot_spec: Option<RobotSpec> = None;

    let primitive = match decl.primitive.as_str() {
        "plane" => {
            is_static = true;
            let sx = find_arg(&decl.args, "sx", 0)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                .transpose()?
                .unwrap_or(10.0);
            let sy = find_arg(&decl.args, "sy", 1)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                .transpose()?
                .unwrap_or(sx);
            GeometryPrimitive::Plane { size: [sx, sy] }
        }
        "box" => {
            let x = find_arg(&decl.args, "x", 0)
                .or_else(|| find_arg(&decl.args, "length", 0))
                .ok_or_else(|| CompileError::Semantic {
                    line: decl.span.line,
                    col: decl.span.col,
                    message: "box() requires 3 dimensions".to_string(),
                })?;
            let y = find_arg(&decl.args, "y", 1)
                .or_else(|| find_arg(&decl.args, "width", 1))
                .ok_or_else(|| CompileError::Semantic {
                    line: decl.span.line,
                    col: decl.span.col,
                    message: "box() requires y dimension".to_string(),
                })?;
            let z = find_arg(&decl.args, "z", 2)
                .or_else(|| find_arg(&decl.args, "height", 2))
                .ok_or_else(|| CompileError::Semantic {
                    line: decl.span.line,
                    col: decl.span.col,
                    message: "box() requires z dimension".to_string(),
                })?;
            GeometryPrimitive::Box {
                size: [
                    eval_expr(&x.value, env, x.span)?.to_si_number(),
                    eval_expr(&y.value, env, y.span)?.to_si_number(),
                    eval_expr(&z.value, env, z.span)?.to_si_number(),
                ],
            }
        }
        "sphere" => {
            let r = find_arg(&decl.args, "radius", 0)
                .or_else(|| find_arg(&decl.args, "r", 0))
                .ok_or_else(|| CompileError::Semantic {
                    line: decl.span.line,
                    col: decl.span.col,
                    message: "sphere() requires radius".to_string(),
                })?;
            GeometryPrimitive::Sphere {
                radius: eval_expr(&r.value, env, r.span)?.to_si_number(),
            }
        }
        "cyl" | "cylinder" => {
            let r = find_arg(&decl.args, "radius", 0)
                .or_else(|| find_arg(&decl.args, "r", 0))
                .ok_or_else(|| CompileError::Semantic {
                    line: decl.span.line,
                    col: decl.span.col,
                    message: "cyl() requires radius".to_string(),
                })?;
            let h = find_arg(&decl.args, "height", 1)
                .or_else(|| find_arg(&decl.args, "h", 1))
                .ok_or_else(|| CompileError::Semantic {
                    line: decl.span.line,
                    col: decl.span.col,
                    message: "cyl() requires height".to_string(),
                })?;
            GeometryPrimitive::Cylinder {
                radius: eval_expr(&r.value, env, r.span)?.to_si_number(),
                height: eval_expr(&h.value, env, h.span)?.to_si_number(),
            }
        }
        "ramp" => {
            let length = find_arg(&decl.args, "length", 0)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                .transpose()?
                .unwrap_or(1.0);
            let width = find_arg(&decl.args, "width", 1)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                .transpose()?
                .unwrap_or(0.5);
            let angle_deg = find_arg(&decl.args, "angle", 2)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_degrees()))
                .transpose()?
                .unwrap_or(20.0);
            GeometryPrimitive::Ramp {
                length,
                width,
                angle_deg,
            }
        }
        "mesh" => {
            let path_arg =
                find_arg(&decl.args, "path", 0).ok_or_else(|| CompileError::Semantic {
                    line: decl.span.line,
                    col: decl.span.col,
                    message: "mesh() requires a file path".to_string(),
                })?;
            let path = eval_string(&path_arg.value, path_arg.span)?;
            let unit_scale = match find_arg(&decl.args, "unit", 1) {
                Some(a) => match eval_string(&a.value, a.span)?.as_str() {
                    "mm" => 0.001,
                    "cm" => 0.01,
                    "in" => 0.0254,
                    _ => 1.0,
                },
                None => 1.0,
            };
            let repair = match find_arg(&decl.args, "repair", 2) {
                Some(a) => match &a.value {
                    Expr::Bool(b) => *b,
                    Expr::Str(s) => s == "auto" || s == "true",
                    _ => false,
                },
                None => false,
            };
            GeometryPrimitive::Mesh {
                path,
                unit_scale,
                repair,
                mesh: None,
            }
        }
        "robot" => {
            let uri_arg = find_arg(&decl.args, "uri", 0).ok_or_else(|| CompileError::Semantic {
                line: decl.span.line,
                col: decl.span.col,
                message: "robot() requires a URI or file path".to_string(),
            })?;
            let uri = eval_string(&uri_arg.value, uri_arg.span)?;
            let format = find_arg(&decl.args, "format", 1)
                .map(|a| eval_string(&a.value, a.span))
                .transpose()?
                .unwrap_or_else(|| infer_robot_format(&uri));
            robot_spec = Some(RobotSpec {
                uri: uri.clone(),
                format: format.clone(),
                ..Default::default()
            });
            GeometryPrimitive::Robot { uri, format }
        }
        "camera" => {
            is_static = true;
            let res = if let Some(r) =
                find_arg(&decl.args, "res", 0).or_else(|| find_arg(&decl.args, "resolution", 99))
            {
                match &r.value {
                    Expr::Tuple(items) | Expr::List(items) if items.len() == 2 => [
                        eval_expr(&items[0], env, r.span)?.to_si_number() as u32,
                        eval_expr(&items[1], env, r.span)?.to_si_number() as u32,
                    ],
                    _ => [320, 240],
                }
            } else {
                [320, 240]
            };
            let fov_deg = find_arg(&decl.args, "fov", 1)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_degrees()))
                .transpose()?
                .unwrap_or(60.0);
            let channels = if let Some(ch) = find_arg(&decl.args, "channels", 2) {
                match &ch.value {
                    Expr::List(items) => items
                        .iter()
                        .filter_map(|e| eval_string(e, ch.span).ok())
                        .collect(),
                    _ => vec!["rgb".to_string()],
                }
            } else {
                vec!["rgb".to_string()]
            };
            let near = find_arg(&decl.args, "near", 3)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                .transpose()?
                .unwrap_or(0.02);
            let far = find_arg(&decl.args, "far", 4)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                .transpose()?
                .unwrap_or(10.0);
            camera_spec = Some(CameraSpec {
                res,
                fov_deg,
                channels,
                near,
                far,
                mount_offset: [0.0; 3],
                mount_quat: [1.0, 0.0, 0.0, 0.0],
            });
            GeometryPrimitive::Camera
        }
        "region_circle" => {
            is_static = true;
            let radius = find_arg(&decl.args, "radius", 0)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                .transpose()?
                .unwrap_or(0.1);
            GeometryPrimitive::RegionCircle { radius }
        }
        "region_box" => {
            is_static = true;
            let x = find_arg(&decl.args, "x", 0)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                .transpose()?
                .unwrap_or(0.1);
            let y = find_arg(&decl.args, "y", 1)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                .transpose()?
                .unwrap_or(x);
            let z = find_arg(&decl.args, "z", 2)
                .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                .transpose()?
                .unwrap_or(0.01);
            GeometryPrimitive::RegionBox { size: [x, y, z] }
        }
        other => {
            return Err(CompileError::Semantic {
                line: decl.span.line,
                col: decl.span.col,
                message: format!("unknown primitive '{other}'"),
            })
        }
    };

    let mut entity = EntitySpec {
        name: decl.name.clone(),
        primitive,
        is_static,
        material: MaterialSpec::default(),
        mass_override: None,
        inertia_override: None,
        collider: ColliderSpec::default(),
        pose: Pose::identity(),
        initial_vel: [0.0; 3],
        initial_ang_vel: [0.0; 3],
        probes: Vec::new(),
        mount_parent: None,
        actuator: None,
        camera: camera_spec,
        source_span: Some(decl.span),
        mesh_analysis: None,
        robot: robot_spec,
    };

    // Pass 1: apply non-spatial modifiers (static, mat, mass, collider, vel, actuator, probe)
    for m in &decl.modifiers {
        match m.name.as_str() {
            "static" | "fixed" => {
                entity.is_static = true;
            }
            "mat" => {
                if let Some(name_arg) = find_arg(&m.args, "name", 0) {
                    let mat_name = eval_string(&name_arg.value, name_arg.span)?;
                    if let Some(preset) = lookup_material(&mat_name) {
                        entity.material = preset;
                    } else {
                        entity.material.name = mat_name;
                    }
                }
                if let Some(mu) = find_arg(&m.args, "mu", 99) {
                    entity.material.mu_slide = eval_expr(&mu.value, env, mu.span)?.to_si_number();
                }
                if let Some(d) = find_arg(&m.args, "density", 99) {
                    entity.material.density_kg_m3 =
                        eval_expr(&d.value, env, d.span)?.to_si_number();
                }
                if let Some(r) = find_arg(&m.args, "restitution", 99) {
                    entity.material.restitution = eval_expr(&r.value, env, r.span)?.to_si_number();
                }
            }
            "mass" => {
                if let Some(a) = find_arg(&m.args, "value", 0) {
                    entity.mass_override = Some(eval_expr(&a.value, env, a.span)?.to_si_number());
                }
            }
            "collider" => {
                if let Some(mode_arg) = find_arg(&m.args, "mode", 0) {
                    let mode_str =
                        eval_string(&mode_arg.value, mode_arg.span)?.to_ascii_lowercase();
                    entity.collider.mode = match mode_str.as_str() {
                        "exact" => ColliderMode::Exact,
                        "hull" => ColliderMode::Hull,
                        "coacd" => ColliderMode::Coacd,
                        "vhacd" => ColliderMode::Vhacd,
                        "box" => ColliderMode::Box,
                        _ => ColliderMode::Hull,
                    };
                }
                if let Some(mh) = find_arg(&m.args, "max_hulls", 99) {
                    entity.collider.max_hulls = eval_expr(&mh.value, env, mh.span)?
                        .to_si_number()
                        .round()
                        .max(1.0) as usize;
                }
                if let Some(th) = find_arg(&m.args, "threshold", 99) {
                    entity.collider.threshold = eval_expr(&th.value, env, th.span)?.to_si_number();
                }
            }
            "vel" => {
                if m.args.len() == 3 && m.args.iter().all(|a| a.name.is_none()) {
                    entity.initial_vel = [
                        eval_expr(&m.args[0].value, env, m.args[0].span)?.to_si_number(),
                        eval_expr(&m.args[1].value, env, m.args[1].span)?.to_si_number(),
                        eval_expr(&m.args[2].value, env, m.args[2].span)?.to_si_number(),
                    ];
                } else {
                    if let Some(lin) = find_arg(&m.args, "lin", 0) {
                        entity.initial_vel = eval_vec3(&lin.value, env, lin.span)?;
                    }
                    if let Some(ang) = find_arg(&m.args, "ang", 1) {
                        entity.initial_ang_vel = eval_vec3(&ang.value, env, ang.span)?;
                    }
                }
            }
            "actuator" => {
                let mode = find_arg(&m.args, "mode", 0)
                    .map(|a| eval_string(&a.value, a.span))
                    .transpose()?
                    .unwrap_or_else(|| "position".to_string());
                let kp = find_arg(&m.args, "kp", 99)
                    .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                    .transpose()?
                    .unwrap_or(50.0);
                let kd = find_arg(&m.args, "kd", 99)
                    .or_else(|| find_arg(&m.args, "kv", 99))
                    .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                    .transpose()?
                    .unwrap_or(5.0);
                let max_torque = find_arg(&m.args, "max_torque", 99)
                    .or_else(|| find_arg(&m.args, "max_force", 99))
                    .or_else(|| find_arg(&m.args, "limit", 99))
                    .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                    .transpose()?
                    .unwrap_or(20.0);
                let target = find_arg(&m.args, "group", 99)
                    .or_else(|| find_arg(&m.args, "joint", 99))
                    .or_else(|| find_arg(&m.args, "target", 99))
                    .map(|a| eval_string(&a.value, a.span))
                    .transpose()?;
                let ctrl_range = if let Some(cr) =
                    find_arg(&m.args, "ctrl_range", 99).or_else(|| find_arg(&m.args, "range", 99))
                {
                    match &cr.value {
                        Expr::Tuple(items) | Expr::List(items) if items.len() == 2 => {
                            let lo = eval_expr(&items[0], env, cr.span)?;
                            let hi = eval_expr(&items[1], env, cr.span)?;
                            let to_rad_or_si = |v: EvalVal| {
                                if v.unit.as_deref() == Some("deg") {
                                    v.num.to_radians()
                                } else {
                                    v.to_si_number()
                                }
                            };
                            Some([to_rad_or_si(lo), to_rad_or_si(hi)])
                        }
                        _ => None,
                    }
                } else {
                    None
                };
                if let Some(ref mut r) = entity.robot {
                    r.actuators.push(RobotActuatorSpec {
                        target,
                        mode: mode.clone(),
                        kp,
                        kd,
                        max_torque,
                        ctrl_range,
                    });
                }
                entity.actuator = Some(ActuatorSpec {
                    mode,
                    kp,
                    kd,
                    max_torque,
                });
            }
            "group" | "groups" => {
                if let Some(ref mut r) = entity.robot {
                    if m.args.len() == 2 && m.args.iter().all(|a| a.name.is_none()) {
                        let gname = eval_string(&m.args[0].value, m.args[0].span)?;
                        let joints = eval_string_list(&m.args[1].value, m.args[1].span)?;
                        r.joint_groups.insert(gname, joints);
                    } else {
                        for a in &m.args {
                            if let Some(ref gname) = a.name {
                                let joints = eval_string_list(&a.value, a.span)?;
                                r.joint_groups.insert(gname.clone(), joints);
                            }
                        }
                    }
                }
            }
            "ee" => {
                if let Some(ref mut r) = entity.robot {
                    if let Some(site_arg) = find_arg(&m.args, "site", 0) {
                        r.ee_site = Some(eval_string(&site_arg.value, site_arg.span)?);
                    } else if r.ee_site.is_none() {
                        r.ee_site = Some("ee".to_string());
                    }
                    if let Some(body_arg) =
                        find_arg(&m.args, "body", 99).or_else(|| find_arg(&m.args, "link", 99))
                    {
                        r.ee_body = Some(eval_string(&body_arg.value, body_arg.span)?);
                    }
                    if let Some(off_arg) = find_arg(&m.args, "offset", 99) {
                        r.ee_offset = eval_vec3(&off_arg.value, env, off_arg.span)?;
                    }
                }
            }
            "gripper" => {
                if let Some(ref mut r) = entity.robot {
                    let joints = find_arg(&m.args, "joints", 0)
                        .map(|a| eval_string_list(&a.value, a.span))
                        .transpose()?
                        .unwrap_or_default();
                    let stroke_m = find_arg(&m.args, "stroke", 99)
                        .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                        .transpose()?
                        .unwrap_or(0.08);
                    let open_pos = find_arg(&m.args, "open", 99)
                        .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                        .transpose()?
                        .unwrap_or(stroke_m * 0.5);
                    let close_pos = find_arg(&m.args, "close", 99)
                        .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                        .transpose()?
                        .unwrap_or(0.0);
                    let pads = find_arg(&m.args, "pads", 99)
                        .map(|a| eval_string_list(&a.value, a.span))
                        .transpose()?
                        .unwrap_or_default();
                    if !joints.is_empty() && !r.joint_groups.contains_key("gripper") {
                        r.joint_groups.insert("gripper".to_string(), joints.clone());
                    }
                    r.gripper = Some(GripperSpec {
                        joints,
                        stroke_m,
                        open_pos,
                        close_pos,
                        pads,
                    });
                }
            }
            "pose" | "keyframe" => {
                if let Some(ref mut r) = entity.robot {
                    for a in &m.args {
                        if let Some(ref jname) = a.name {
                            let val = eval_expr(&a.value, env, a.span)?;
                            let q = match val.unit.as_deref() {
                                Some("deg") => val.num.to_radians(),
                                Some("rad") => val.num,
                                _ => val.to_si_number(),
                            };
                            r.initial_qpos.insert(jname.clone(), q);
                        } else if let Ok(preset) = eval_string(&a.value, a.span) {
                            r.initial_pose_name = Some(preset);
                        }
                    }
                }
            }
            "probe" => {
                for a in &m.args {
                    entity.probes.push(a.value.to_canonical_string());
                }
            }
            _ => {}
        }
    }

    // Optional mesh/robot loading before spatial anchor placement.
    // Enforce sandbox_roots (`--root`) BEFORE touching or loading any file from disk!
    match &mut entity.primitive {
        GeometryPrimitive::Mesh {
            ref mut path,
            unit_scale,
            repair,
            ref mut mesh,
        } => {
            if let Some(safe_path) = resolve_asset_path_multi(path, opts) {
                *path = safe_path.to_string_lossy().into_owned();
                if opts.load_meshes {
                    if let Ok(loaded) = load_mesh_file(&safe_path, *unit_scale) {
                        let cache = match &opts.cache_dir {
                            Some(dir) => AssetCache::new(dir),
                            None => AssetCache::default_workspace_cache(),
                        };
                        let analysis = cache.analyze_and_decompose(
                            &loaded,
                            entity.material.density_kg_m3,
                            entity.mass_override,
                            &entity.collider,
                            *repair,
                        );
                        *mesh = Some(loaded);
                        entity.mesh_analysis = Some(analysis);
                    }
                }
            } else if let Some(ref base) = opts.base_dir {
                let raw_p = PathBuf::from(&*path);
                if !raw_p.is_absolute() && !raw_p.has_root() && !has_windows_drive_prefix(path) {
                    *path = base.join(raw_p).to_string_lossy().into_owned();
                }
            }
        }
        GeometryPrimitive::Robot { ref uri, .. }
            if !uri.is_empty() && !uri.starts_with("builtin://") =>
        {
            if let Some(safe_path) = resolve_asset_path_multi(uri, opts) {
                if let Some(ref mut r) = entity.robot {
                    r.resolved_path = Some(safe_path.to_string_lossy().into_owned());
                    match load_and_sanitize_robot_xml(&safe_path, &opts.sandbox_roots) {
                        Ok(sanitized) => {
                            r.xml_content = Some(sanitized.xml_content);
                            r.vfs_assets = sanitized.vfs_assets;
                            r.mimic_joints = sanitized.mimic_joints;
                            r.load_error = None;
                        }
                        Err(err) => {
                            r.xml_content = None;
                            r.vfs_assets.clear();
                            r.mimic_joints.clear();
                            r.load_error = Some(err.to_string());
                        }
                    }
                }
            } else {
                if let Some(ref base) = opts.base_dir {
                    let raw_p = PathBuf::from(uri);
                    if !raw_p.is_absolute() && !raw_p.has_root() && !has_windows_drive_prefix(uri) {
                        if let Some(ref mut r) = entity.robot {
                            r.resolved_path = Some(base.join(raw_p).to_string_lossy().into_owned());
                        }
                    }
                }
                if !opts.sandbox_roots.is_empty() {
                    if let Some(ref mut r) = entity.robot {
                        r.load_error = Some(format!(
                            "robot asset '{uri}' is missing or outside allowed sandbox roots"
                        ));
                    }
                }
            }
        }
        _ => {}
    }

    // Pass 2: collect rotation first (so `on()` projects the rotated half-extent accurately!)
    let mut user_rot = DQuat::IDENTITY;
    for m in &decl.modifiers {
        if m.name == "rot" {
            let (rx_deg, ry_deg, rz_deg) = parse_rot_args(&m.args, env)?;
            let q = DQuat::from_euler(
                EulerRot::XYZ,
                rx_deg.to_radians(),
                ry_deg.to_radians(),
                rz_deg.to_radians(),
            );
            user_rot = (user_rot * q).normalize();
        }
    }
    entity.pose.quat = [user_rot.w, user_rot.x, user_rot.y, user_rot.z];

    // Pass 3: apply spatial placement modifiers (`at`, `on`, `mount`, `offset`, `facing`)
    for m in &decl.modifiers {
        match m.name.as_str() {
            "at" => {
                if m.args.len() == 3 && m.args.iter().all(|a| a.name.is_none()) {
                    entity.pose.pos = [
                        eval_expr(&m.args[0].value, env, m.args[0].span)?.to_si_number(),
                        eval_expr(&m.args[1].value, env, m.args[1].span)?.to_si_number(),
                        eval_expr(&m.args[2].value, env, m.args[2].span)?.to_si_number(),
                    ];
                } else if let Some(first) = m.args.first() {
                    if matches!(first.value, Expr::Tuple(_) | Expr::List(_)) {
                        entity.pose.pos = eval_vec3(&first.value, env, first.span)?;
                    }
                }
            }
            "on" | "on_top_of" | "resting_on" | "mount_on" => {
                let target_arg =
                    find_arg(&m.args, "surface", 0).ok_or_else(|| CompileError::Semantic {
                        line: m.span.line,
                        col: m.span.col,
                        message: format!("{}() requires a surface anchor target", m.name),
                    })?;
                let raw_target = eval_string(&target_arg.value, target_arg.span)?;
                let resolved_anchor = scene
                    .anchors
                    .get(&raw_target)
                    .copied()
                    .or_else(|| scene.anchors.get(&format!("{raw_target}.top")).copied());
                let Some(anchor) = resolved_anchor else {
                    scene.unresolved_refs.push(UnresolvedRef {
                        entity: entity.name.clone(),
                        kind: m.name.clone(),
                        target: raw_target,
                        span: Some(m.span),
                    });
                    continue;
                };

                let anchor_q = DQuat::from_xyzw(
                    anchor.quat[1],
                    anchor.quat[2],
                    anchor.quat[3],
                    anchor.quat[0],
                )
                .normalize();
                let combined_q = (anchor_q * user_rot).normalize();
                entity.pose.quat = [combined_q.w, combined_q.x, combined_q.y, combined_q.z];

                let normal = DVec3::from_array(anchor.normal).normalize_or_zero();
                let tangent = DVec3::from_array(anchor.tangent).normalize_or_zero();
                let mut base_pos = DVec3::from_array(anchor.pos);

                if let Some(at_arg) = find_arg(&m.args, "at", 99) {
                    let v = eval_vec3(&at_arg.value, env, at_arg.span)?;
                    base_pos.x = v[0];
                    base_pos.y = v[1];
                }
                if let Some(along_arg) = find_arg(&m.args, "along", 99) {
                    let dist = eval_expr(&along_arg.value, env, along_arg.span)?.to_si_number();
                    base_pos += tangent * dist;
                }
                if let Some(off_arg) = find_arg(&m.args, "offset", 99) {
                    let off = eval_vec3(&off_arg.value, env, off_arg.span)?;
                    base_pos += DVec3::from_array(off);
                }

                let default_clearance = if m.name == "mount_on" || entity.is_static {
                    0.0
                } else if m.name == "on_top_of" || m.name == "resting_on" {
                    0.00015
                } else {
                    0.0001
                };
                let clearance = find_arg(&m.args, "clearance", 99)
                    .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                    .transpose()?
                    .unwrap_or(default_clearance);

                // Support distance from entity origin to lowest point along surface normal
                let bottom_offset = bottom_extent_along_normal_entity(&entity, combined_q, normal);
                let final_pos = base_pos + normal * (bottom_offset + clearance);
                entity.pose.pos = final_pos.to_array();
            }
            "mount" => {
                let target_arg =
                    find_arg(&m.args, "anchor", 0).ok_or_else(|| CompileError::Semantic {
                        line: m.span.line,
                        col: m.span.col,
                        message: "mount() requires a parent anchor target".to_string(),
                    })?;
                let target_name = eval_string(&target_arg.value, target_arg.span)?;
                let Some(&anchor) = scene.anchors.get(&target_name) else {
                    scene.unresolved_refs.push(UnresolvedRef {
                        entity: entity.name.clone(),
                        kind: "mount".to_string(),
                        target: target_name,
                        span: Some(m.span),
                    });
                    continue;
                };
                entity.mount_parent = Some(target_name);
                let anchor_q = DQuat::from_xyzw(
                    anchor.quat[1],
                    anchor.quat[2],
                    anchor.quat[3],
                    anchor.quat[0],
                )
                .normalize();
                let mut pos = DVec3::from_array(anchor.pos);
                let mut local_off = [0.0; 3];
                if let Some(off_arg) = find_arg(&m.args, "offset", 99) {
                    let off = eval_vec3(&off_arg.value, env, off_arg.span)?;
                    local_off = off;
                    pos += anchor_q * DVec3::from_array(off);
                }
                let q = (anchor_q * user_rot).normalize();
                entity.pose.pos = pos.to_array();
                entity.pose.quat = [q.w, q.x, q.y, q.z];
                if let Some(ref mut cam) = entity.camera {
                    cam.mount_offset = local_off;
                    cam.mount_quat = [user_rot.w, user_rot.x, user_rot.y, user_rot.z];
                }
            }
            "offset" => {
                let off = if m.args.len() == 3 && m.args.iter().all(|a| a.name.is_none()) {
                    [
                        eval_expr(&m.args[0].value, env, m.args[0].span)?.to_si_number(),
                        eval_expr(&m.args[1].value, env, m.args[1].span)?.to_si_number(),
                        eval_expr(&m.args[2].value, env, m.args[2].span)?.to_si_number(),
                    ]
                } else if let Some(first) = m.args.first() {
                    eval_vec3(&first.value, env, first.span)?
                } else {
                    [0.0; 3]
                };
                entity.pose.pos[0] += off[0];
                entity.pose.pos[1] += off[1];
                entity.pose.pos[2] += off[2];
            }
            "facing" => {
                let target_arg =
                    find_arg(&m.args, "target", 0).ok_or_else(|| CompileError::Semantic {
                        line: m.span.line,
                        col: m.span.col,
                        message: "facing() requires a target reference".to_string(),
                    })?;
                let target_name = eval_string(&target_arg.value, target_arg.span)?;
                let target_pos = if let Some(anchor) = scene.anchors.get(&target_name) {
                    Some(DVec3::from_array(anchor.pos))
                } else {
                    scene
                        .find_entity(&target_name)
                        .map(|e| DVec3::from_array(e.pose.pos))
                };
                let Some(mut tgt) = target_pos else {
                    scene.unresolved_refs.push(UnresolvedRef {
                        entity: entity.name.clone(),
                        kind: "facing".to_string(),
                        target: target_name,
                        span: Some(m.span),
                    });
                    continue;
                };
                if let Some(off_arg) = find_arg(&m.args, "offset", 99) {
                    let off = eval_vec3(&off_arg.value, env, off_arg.span)?;
                    tgt += DVec3::from_array(off);
                }
                let eye = DVec3::from_array(entity.pose.pos);
                let q = look_at_quat(eye, tgt, DVec3::Z);
                entity.pose.quat = [q.w, q.x, q.y, q.z];
            }
            _ => {}
        }
    }

    Ok(entity)
}

fn parse_rot_args(
    args: &[CallArg],
    env: &BTreeMap<String, EvalVal>,
) -> Result<(f64, f64, f64), CompileError> {
    if args.iter().any(|a| a.name.is_some()) {
        let rx = find_arg(args, "rx", 99)
            .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_degrees()))
            .transpose()?
            .unwrap_or(0.0);
        let ry = find_arg(args, "ry", 99)
            .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_degrees()))
            .transpose()?
            .unwrap_or(0.0);
        let rz = find_arg(args, "rz", 99)
            .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_degrees()))
            .transpose()?
            .unwrap_or(0.0);
        Ok((rx, ry, rz))
    } else {
        let rx = args
            .first()
            .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_degrees()))
            .transpose()?
            .unwrap_or(0.0);
        let ry = args
            .get(1)
            .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_degrees()))
            .transpose()?
            .unwrap_or(0.0);
        let rz = args
            .get(2)
            .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_degrees()))
            .transpose()?
            .unwrap_or(0.0);
        Ok((rx, ry, rz))
    }
}

/// Computes distance from entity origin to its lowest point in the `-normal` direction,
/// including full support for `Assembly` sub-parts and real `Robot` base-link geometry probing.
fn bottom_extent_along_normal_entity(entity: &EntitySpec, q: DQuat, normal: DVec3) -> f64 {
    match &entity.primitive {
        GeometryPrimitive::Robot { .. } => probe_robot_base_min_z(entity.robot.as_ref()),
        other => bottom_extent_along_normal(other, q, normal),
    }
}

/// Computes distance from primitive origin to its lowest point in the `-normal` direction.
fn bottom_extent_along_normal(prim: &GeometryPrimitive, q: DQuat, normal: DVec3) -> f64 {
    let n_local = (q.inverse() * normal).normalize_or_zero();
    match prim {
        GeometryPrimitive::Box { size } => {
            0.5 * (size[0] * n_local.x.abs()
                + size[1] * n_local.y.abs()
                + size[2] * n_local.z.abs())
        }
        GeometryPrimitive::Sphere { radius } => *radius,
        GeometryPrimitive::Cylinder { radius, height } => {
            let radial = (n_local.x * n_local.x + n_local.y * n_local.y).sqrt();
            *radius * radial + 0.5 * height * n_local.z.abs()
        }
        // Ramp vertices sit on local z = 0..H, so bottom is already at z = 0!
        GeometryPrimitive::Ramp { .. } => 0.0,
        GeometryPrimitive::Mesh {
            mesh: Some(tri), ..
        } => {
            let mut min_proj = f64::INFINITY;
            for &v in &tri.vertices {
                let p = DVec3::from_array(v).dot(n_local);
                if p < min_proj {
                    min_proj = p;
                }
            }
            if min_proj.is_finite() {
                (-min_proj).max(0.0)
            } else {
                0.0
            }
        }
        GeometryPrimitive::Assembly { parts } => {
            let mut min_proj = f64::INFINITY;
            for part in parts {
                let pq = DQuat::from_xyzw(
                    part.local_pose.quat[1],
                    part.local_pose.quat[2],
                    part.local_pose.quat[3],
                    part.local_pose.quat[0],
                )
                .normalize();
                let part_world_q = (q * pq).normalize();
                let part_center = DVec3::from_array(part.local_pose.pos).dot(n_local);
                let part_bot = bottom_extent_along_normal(&part.primitive, part_world_q, normal);
                min_proj = min_proj.min(part_center - part_bot);
            }
            if min_proj.is_finite() {
                (-min_proj).max(0.0)
            } else {
                0.0
            }
        }
        GeometryPrimitive::Robot { .. } => 0.0,
        _ => 0.0,
    }
}

/// Probe the lowest Z extent (`(-min_z).max(0.0)`) of a robot's base link from its sanitized
/// XML & preloaded VFS mesh assets so `on_top_of`/`mount_on` seats robots flush without hover or penetration.
fn probe_robot_base_min_z(robot: Option<&RobotSpec>) -> f64 {
    let Some(r) = robot else {
        return 0.0;
    };
    let Some(ref xml) = r.xml_content else {
        return 0.0;
    };
    // Inspect the root body's direct `<geom .../>` tags (before nested child `<body>`s) or URDF first `<link>`.
    let mut min_z = f64::INFINITY;
    let body_slice = if let Some(wb_idx) = xml.find("<worldbody") {
        let after_wb = &xml[wb_idx..];
        if let Some(b_start) = after_wb.find("<body") {
            let b_after = &after_wb[b_start + 5..];
            // Stop at the first nested child `<body` or `</body>`
            let end = b_after
                .find("<body")
                .into_iter()
                .chain(b_after.find("</body>"))
                .min()
                .unwrap_or(b_after.len());
            &b_after[..end]
        } else {
            ""
        }
    } else if let Some(l_start) = xml.find("<link") {
        let l_after = &xml[l_start + 5..];
        let end = l_after.find("</link>").unwrap_or(l_after.len());
        &l_after[..end]
    } else {
        ""
    };

    // Parse base body offset if any (`pos="x y z"`)
    let mut cursor = 0usize;
    while let Some(rel) = body_slice[cursor..].find("<geom") {
        let g_start = cursor + rel;
        let Some(g_end_rel) = body_slice[g_start..].find('>') else {
            break;
        };
        let tag = &body_slice[g_start..g_start + g_end_rel + 1];
        cursor = g_start + g_end_rel + 1;

        let pos_z = extract_xml_vec(tag, "pos")
            .and_then(|v| v.get(2).copied())
            .filter(|v| v.is_finite())
            .unwrap_or(0.0);
        let gtype = extract_xml_attr(tag, "type").unwrap_or_default();
        match gtype.as_str() {
            "box" => {
                if let Some(hz) = extract_xml_vec(tag, "size")
                    .and_then(|sz| sz.get(2).copied())
                    .filter(|v| v.is_finite())
                {
                    min_z = min_z.min(pos_z - hz.abs());
                }
            }
            "cylinder" => {
                if let Some(sz) = extract_xml_vec(tag, "size") {
                    if let Some(hh) = sz
                        .get(1)
                        .copied()
                        .or_else(|| sz.first().copied())
                        .filter(|v| v.is_finite())
                    {
                        min_z = min_z.min(pos_z - hh.abs());
                    }
                }
            }
            "capsule" => {
                if let Some(sz) = extract_xml_vec(tag, "size") {
                    if let Some(r) = sz.first().copied().filter(|v| v.is_finite()) {
                        let hl = sz
                            .get(1)
                            .copied()
                            .filter(|v| v.is_finite())
                            .unwrap_or(0.0)
                            .abs();
                        min_z = min_z.min(pos_z - (r.abs() + hl));
                    }
                }
            }
            "sphere" => {
                if let Some(r) = extract_xml_vec(tag, "size")
                    .and_then(|sz| sz.first().copied())
                    .filter(|v| v.is_finite())
                {
                    min_z = min_z.min(pos_z - r.abs());
                }
            }
            "mesh" | "" => {
                if let Some(mesh_name) = extract_xml_attr(tag, "mesh") {
                    // Find matching VFS mesh asset by name stem
                    for (vfs_key, bytes) in &r.vfs_assets {
                        let stem = std::path::Path::new(vfs_key)
                            .file_stem()
                            .and_then(|s| s.to_str())
                            .unwrap_or("");
                        if stem == mesh_name || vfs_key == &mesh_name {
                            let fmt = match std::path::Path::new(vfs_key)
                                .extension()
                                .and_then(|s| s.to_str())
                                .map(|s| s.to_ascii_lowercase())
                                .as_deref()
                            {
                                Some("stl") => Some(MeshFormat::Stl),
                                Some("obj") => Some(MeshFormat::Obj),
                                _ => None,
                            };
                            if let Some(f) = fmt {
                                if let Ok(tri) = load_mesh_bytes(bytes, f, 1.0) {
                                    for v in &tri.vertices {
                                        if v[2].is_finite() {
                                            min_z = min_z.min(pos_z + v[2]);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            _ => {}
        }
    }

    if min_z.is_finite() && min_z < 0.0 && min_z > -2.0 {
        -min_z
    } else {
        0.0
    }
}

fn extract_xml_attr(tag: &str, attr: &str) -> Option<String> {
    let needle = format!("{attr}=\"");
    let start = tag.find(&needle)? + needle.len();
    let end = tag[start..].find('"')?;
    Some(tag[start..start + end].to_string())
}

fn extract_xml_vec(tag: &str, attr: &str) -> Option<Vec<f64>> {
    let val = extract_xml_attr(tag, attr)?;
    let nums: Vec<f64> = val
        .split_whitespace()
        .filter_map(|t| t.parse::<f64>().ok())
        .collect();
    if nums.is_empty() {
        None
    } else {
        Some(nums)
    }
}

fn desugar_robot_block(rb: &RobotBlockDecl) -> Result<EntityDecl, CompileError> {
    let mut source_expr: Option<(Expr, SourceSpan)> = None;
    let mut format_expr: Option<(Expr, SourceSpan)> = None;
    let mut mount_target: Option<(Expr, SourceSpan)> = None;
    let mut base_pos: Option<(Expr, SourceSpan)> = None;
    let mut base_rot: Option<(Expr, SourceSpan)> = None;
    let mut modifiers: Vec<ModifierDecl> = Vec::new();

    for (key, val, span) in &rb.fields {
        match key.as_str() {
            "source" | "uri" | "file" => source_expr = Some((val.clone(), *span)),
            "format" => format_expr = Some((val.clone(), *span)),
            "keyframe" | "pose" => {
                modifiers.push(ModifierDecl {
                    name: "keyframe".to_string(),
                    args: vec![CallArg {
                        name: None,
                        value: val.clone(),
                        span: *span,
                    }],
                    span: *span,
                });
            }
            "mount_on" | "on_top_of" | "resting_on" => {
                mount_target = Some((val.clone(), *span));
            }
            "base_pos" | "offset" => base_pos = Some((val.clone(), *span)),
            "base_rot" | "rot" => base_rot = Some((val.clone(), *span)),
            "ee" => {
                let args = match val {
                    Expr::Call { args, .. } => args.clone(),
                    other => vec![CallArg {
                        name: Some("site".to_string()),
                        value: other.clone(),
                        span: *span,
                    }],
                };
                modifiers.push(ModifierDecl {
                    name: "ee".to_string(),
                    args,
                    span: *span,
                });
            }
            "gripper" | "groups" | "actuator" => {
                if let Expr::Call { args, .. } = val {
                    modifiers.push(ModifierDecl {
                        name: key.clone(),
                        args: args.clone(),
                        span: *span,
                    });
                }
            }
            "probe" | "probes" => {
                let args = match val {
                    Expr::List(items) => items
                        .iter()
                        .map(|e| CallArg {
                            name: None,
                            value: e.clone(),
                            span: *span,
                        })
                        .collect(),
                    other => vec![CallArg {
                        name: None,
                        value: other.clone(),
                        span: *span,
                    }],
                };
                modifiers.push(ModifierDecl {
                    name: "probe".to_string(),
                    args,
                    span: *span,
                });
            }
            _ => {}
        }
    }

    let (src_val, src_span) = source_expr.ok_or_else(|| CompileError::Semantic {
        line: rb.span.line,
        col: rb.span.col,
        message: format!("robot \"{}\" block requires a 'source:' field", rb.name),
    })?;

    let mut args = vec![CallArg {
        name: None,
        value: src_val,
        span: src_span,
    }];
    if let Some((fmt_val, fmt_span)) = format_expr {
        args.push(CallArg {
            name: Some("format".to_string()),
            value: fmt_val,
            span: fmt_span,
        });
    }

    if let Some((rot_val, rot_span)) = base_rot {
        let rot_args = match rot_val {
            Expr::Tuple(items) | Expr::List(items) => items
                .into_iter()
                .map(|e| CallArg {
                    name: None,
                    value: e,
                    span: rot_span,
                })
                .collect(),
            other => vec![CallArg {
                name: None,
                value: other,
                span: rot_span,
            }],
        };
        modifiers.push(ModifierDecl {
            name: "rot".to_string(),
            args: rot_args,
            span: rot_span,
        });
    }

    if let Some((tgt_val, tgt_span)) = mount_target {
        let mut m_args = vec![CallArg {
            name: None,
            value: tgt_val,
            span: tgt_span,
        }];
        if let Some((pos_val, pos_span)) = base_pos {
            m_args.push(CallArg {
                name: Some("offset".to_string()),
                value: pos_val,
                span: pos_span,
            });
        }
        modifiers.push(ModifierDecl {
            name: "mount_on".to_string(),
            args: m_args,
            span: tgt_span,
        });
    } else if let Some((pos_val, pos_span)) = base_pos {
        modifiers.push(ModifierDecl {
            name: "at".to_string(),
            args: vec![CallArg {
                name: None,
                value: pos_val,
                span: pos_span,
            }],
            span: pos_span,
        });
    }

    Ok(EntityDecl {
        name: rb.name.clone(),
        primitive: "robot".to_string(),
        args,
        modifiers,
        span: rb.span,
    })
}

fn compile_assembly(
    asm: &AssemblyDecl,
    scene: &mut SceneSpec,
    env: &BTreeMap<String, EvalVal>,
    opts: &CompileOptions,
) -> Result<EntitySpec, CompileError> {
    if asm.parts.is_empty() {
        return Err(CompileError::Semantic {
            line: asm.span.line,
            col: asm.span.col,
            message: format!("assembly \"{}\" must declare at least one 'part'", asm.name),
        });
    }

    // Compile each `part` inside a local coordinate scene so parts can stack via `on_top_of(prev_part)`.
    let mut local_scene = SceneSpec::default();
    local_scene.anchors.insert(
        "world.origin".to_string(),
        AnchorFrame {
            pos: [0.0, 0.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            tangent: [1.0, 0.0, 0.0],
            quat: [1.0, 0.0, 0.0, 0.0],
        },
    );

    let mut sub_parts = Vec::with_capacity(asm.parts.len());
    for part_decl in &asm.parts {
        let compiled_part = compile_entity(part_decl, &mut local_scene, env, opts)?;
        register_entity_anchors(&compiled_part, &mut local_scene.anchors);
        sub_parts.push(SubPartSpec {
            name: compiled_part.name.clone(),
            primitive: compiled_part.primitive.clone(),
            material: compiled_part.material.clone(),
            collider: compiled_part.collider.clone(),
            local_pose: compiled_part.pose,
            mesh_analysis: compiled_part.mesh_analysis.clone(),
        });
        local_scene.entities.push(compiled_part);
    }

    let mut is_static = false;
    let mut mass_override = None;
    let mut probes = Vec::new();
    let mut place_modifiers: Vec<ModifierDecl> = Vec::new();

    for (key, val, span) in &asm.fields {
        match key.as_str() {
            "static" => {
                if let Expr::Bool(b) = val {
                    is_static = *b;
                }
            }
            "mass" => {
                mass_override = Some(eval_expr(val, env, *span)?.to_si_number());
            }
            "probe" | "probes" => match val {
                Expr::List(items) => {
                    for it in items {
                        probes.push(it.to_canonical_string());
                    }
                }
                other => probes.push(other.to_canonical_string()),
            },
            "place" => match val {
                Expr::Call { callee, args } => {
                    let cname = callee.last().cloned().unwrap_or_else(|| "on_top_of".into());
                    place_modifiers.push(ModifierDecl {
                        name: cname,
                        args: args.clone(),
                        span: *span,
                    });
                }
                other => {
                    place_modifiers.push(ModifierDecl {
                        name: "on_top_of".to_string(),
                        args: vec![CallArg {
                            name: None,
                            value: other.clone(),
                            span: *span,
                        }],
                        span: *span,
                    });
                }
            },
            "on_top_of" | "resting_on" | "mount_on" | "at" | "rot" => {
                let args = match val {
                    Expr::Call { args, .. } => args.clone(),
                    other => vec![CallArg {
                        name: None,
                        value: other.clone(),
                        span: *span,
                    }],
                };
                place_modifiers.push(ModifierDecl {
                    name: key.clone(),
                    args,
                    span: *span,
                });
            }
            _ => {}
        }
    }

    let primary_mat = sub_parts
        .first()
        .map(|p| p.material.clone())
        .unwrap_or_default();

    let mut entity = EntitySpec {
        name: asm.name.clone(),
        primitive: GeometryPrimitive::Assembly { parts: sub_parts },
        is_static,
        material: primary_mat,
        mass_override,
        inertia_override: None,
        collider: ColliderSpec::default(),
        pose: Pose::identity(),
        initial_vel: [0.0; 3],
        initial_ang_vel: [0.0; 3],
        probes,
        mount_parent: None,
        actuator: None,
        camera: None,
        source_span: Some(asm.span),
        mesh_analysis: None,
        robot: None,
    };

    // Collect rotation first
    let mut user_rot = DQuat::IDENTITY;
    for m in &place_modifiers {
        if m.name == "rot" {
            let (rx_deg, ry_deg, rz_deg) = parse_rot_args(&m.args, env)?;
            let q = DQuat::from_euler(
                EulerRot::XYZ,
                rx_deg.to_radians(),
                ry_deg.to_radians(),
                rz_deg.to_radians(),
            );
            user_rot = (user_rot * q).normalize();
        }
    }
    entity.pose.quat = [user_rot.w, user_rot.x, user_rot.y, user_rot.z];

    // Apply placement (`at`, `on_top_of`, `resting_on`, `mount_on`, `on`)
    for m in &place_modifiers {
        match m.name.as_str() {
            "at" => {
                if let Some(first) = m.args.first() {
                    entity.pose.pos = eval_vec3(&first.value, env, first.span)?;
                }
            }
            "on" | "on_top_of" | "resting_on" | "mount_on" => {
                let target_arg =
                    find_arg(&m.args, "surface", 0).ok_or_else(|| CompileError::Semantic {
                        line: m.span.line,
                        col: m.span.col,
                        message: format!("{}() requires a surface anchor target", m.name),
                    })?;
                let raw_target = eval_string(&target_arg.value, target_arg.span)?;
                let resolved_anchor = scene
                    .anchors
                    .get(&raw_target)
                    .copied()
                    .or_else(|| scene.anchors.get(&format!("{raw_target}.top")).copied());
                let Some(anchor) = resolved_anchor else {
                    scene.unresolved_refs.push(UnresolvedRef {
                        entity: entity.name.clone(),
                        kind: m.name.clone(),
                        target: raw_target,
                        span: Some(m.span),
                    });
                    continue;
                };
                let anchor_q = DQuat::from_xyzw(
                    anchor.quat[1],
                    anchor.quat[2],
                    anchor.quat[3],
                    anchor.quat[0],
                )
                .normalize();
                let combined_q = (anchor_q * user_rot).normalize();
                entity.pose.quat = [combined_q.w, combined_q.x, combined_q.y, combined_q.z];
                let normal = DVec3::from_array(anchor.normal).normalize_or_zero();
                let mut base_pos = DVec3::from_array(anchor.pos);
                if let Some(at_arg) = find_arg(&m.args, "at", 99) {
                    let v = eval_vec3(&at_arg.value, env, at_arg.span)?;
                    base_pos.x = v[0];
                    base_pos.y = v[1];
                }
                if let Some(off_arg) = find_arg(&m.args, "offset", 99) {
                    let off = eval_vec3(&off_arg.value, env, off_arg.span)?;
                    base_pos += DVec3::from_array(off);
                }
                let default_clearance = if m.name == "mount_on" || entity.is_static {
                    0.0
                } else {
                    0.00015
                };
                let clearance = find_arg(&m.args, "clearance", 99)
                    .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
                    .transpose()?
                    .unwrap_or(default_clearance);
                let bottom_offset = bottom_extent_along_normal_entity(&entity, combined_q, normal);
                entity.pose.pos = (base_pos + normal * (bottom_offset + clearance)).to_array();
            }
            _ => {}
        }
    }

    // Register transformed world-space anchors for every sub-part (`assembly.part.top`, etc.)
    let asm_pos = DVec3::from_array(entity.pose.pos);
    let asm_q = DQuat::from_xyzw(
        entity.pose.quat[1],
        entity.pose.quat[2],
        entity.pose.quat[3],
        entity.pose.quat[0],
    )
    .normalize();
    for (local_key, frame) in &local_scene.anchors {
        if local_key.starts_with("world.") {
            continue;
        }
        let fq = DQuat::from_xyzw(frame.quat[1], frame.quat[2], frame.quat[3], frame.quat[0])
            .normalize();
        let w_pos = asm_pos + asm_q * DVec3::from_array(frame.pos);
        let w_n = (asm_q * DVec3::from_array(frame.normal)).normalize_or_zero();
        let w_t = (asm_q * DVec3::from_array(frame.tangent)).normalize_or_zero();
        let w_q = (asm_q * fq).normalize();
        scene.anchors.insert(
            format!("{}.{local_key}", entity.name),
            AnchorFrame {
                pos: w_pos.to_array(),
                normal: w_n.to_array(),
                tangent: w_t.to_array(),
                quat: [w_q.w, w_q.x, w_q.y, w_q.z],
            },
        );
    }

    Ok(entity)
}

/// Compute MuJoCo camera/object look-at quaternion aligning local `-Z` toward `target` and `+Y` upward.
pub fn look_at_quat(eye: DVec3, target: DVec3, world_up: DVec3) -> DQuat {
    let forward = (target - eye).normalize_or_zero();
    if forward.length_squared() < 1e-12 {
        return DQuat::IDENTITY;
    }
    let up_ref = if forward.dot(world_up).abs() > 0.999 {
        DVec3::X
    } else {
        world_up
    };
    let right = forward.cross(up_ref).normalize();
    let cam_up = right.cross(forward).normalize();
    // OpenGL / MuJoCo camera looks along local -Z, with +X right, +Y up
    let rot_mat = glam::DMat3::from_cols(right, cam_up, -forward);
    DQuat::from_mat3(&rot_mat).normalize()
}

/// Register semantic anchors (`entity.top`, `ramp.slope`, `ramp.bottom_edge`, etc.) in world space.
fn register_entity_anchors(entity: &EntitySpec, anchors: &mut BTreeMap<String, AnchorFrame>) {
    let pos = DVec3::from_array(entity.pose.pos);
    let q = DQuat::from_xyzw(
        entity.pose.quat[1],
        entity.pose.quat[2],
        entity.pose.quat[3],
        entity.pose.quat[0],
    )
    .normalize();
    let up = q * DVec3::Z;
    let right = q * DVec3::X;
    let name = &entity.name;

    anchors.insert(
        format!("{name}.up"),
        AnchorFrame {
            pos: (pos + up).to_array(),
            normal: up.to_array(),
            tangent: right.to_array(),
            quat: entity.pose.quat,
        },
    );

    let mut insert =
        |suffix: &str, local_pos: DVec3, local_n: DVec3, local_t: DVec3, local_q: DQuat| {
            let wpos = pos + q * local_pos;
            let wn = (q * local_n).normalize_or_zero();
            let wt = (q * local_t).normalize_or_zero();
            let wq = (q * local_q).normalize();
            anchors.insert(
                format!("{name}.{suffix}"),
                AnchorFrame {
                    pos: wpos.to_array(),
                    normal: wn.to_array(),
                    tangent: wt.to_array(),
                    quat: [wq.w, wq.x, wq.y, wq.z],
                },
            );
        };

    insert("center", DVec3::ZERO, DVec3::Z, DVec3::X, DQuat::IDENTITY);

    match &entity.primitive {
        GeometryPrimitive::Plane { .. } => {
            insert("top", DVec3::ZERO, DVec3::Z, DVec3::X, DQuat::IDENTITY);
        }
        GeometryPrimitive::Box { size } => {
            let [hx, hy, hz] = [size[0] * 0.5, size[1] * 0.5, size[2] * 0.5];
            insert(
                "top",
                DVec3::new(0.0, 0.0, hz),
                DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert(
                "bottom",
                DVec3::new(0.0, 0.0, -hz),
                -DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert(
                "front",
                DVec3::new(hx, 0.0, 0.0),
                DVec3::X,
                DVec3::Z,
                DQuat::IDENTITY,
            );
            insert(
                "back",
                DVec3::new(-hx, 0.0, 0.0),
                -DVec3::X,
                DVec3::Z,
                DQuat::IDENTITY,
            );
            insert(
                "left",
                DVec3::new(0.0, hy, 0.0),
                DVec3::Y,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert(
                "right",
                DVec3::new(0.0, -hy, 0.0),
                -DVec3::Y,
                DVec3::X,
                DQuat::IDENTITY,
            );
        }
        GeometryPrimitive::Sphere { radius } => {
            insert(
                "top",
                DVec3::new(0.0, 0.0, *radius),
                DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert(
                "bottom",
                DVec3::new(0.0, 0.0, -*radius),
                -DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
        }
        GeometryPrimitive::Cylinder { height, .. } => {
            let hz = height * 0.5;
            insert(
                "top",
                DVec3::new(0.0, 0.0, hz),
                DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert(
                "bottom",
                DVec3::new(0.0, 0.0, -hz),
                -DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
        }
        GeometryPrimitive::Ramp {
            length, angle_deg, ..
        } => {
            let rad = angle_deg.to_radians();
            let lx = length * rad.cos();
            let h = length * rad.sin();
            let hx = lx * 0.5;
            let slope_n = DVec3::new(rad.sin(), 0.0, rad.cos());
            let slope_t = DVec3::new(rad.cos(), 0.0, -rad.sin());
            let slope_q = DQuat::from_rotation_y(rad);

            insert(
                "top",
                DVec3::new(-hx, 0.0, h),
                DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert(
                "top_edge",
                DVec3::new(-hx, 0.0, h),
                DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert("bottom", DVec3::ZERO, -DVec3::Z, DVec3::X, DQuat::IDENTITY);
            insert(
                "bottom_edge",
                DVec3::new(hx, 0.0, 0.0),
                DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert("slope", DVec3::new(-hx, 0.0, h), slope_n, slope_t, slope_q);
        }
        GeometryPrimitive::Mesh {
            mesh: Some(tri), ..
        } => {
            let (mut zmin, mut zmax) = (f64::INFINITY, f64::NEG_INFINITY);
            for v in &tri.vertices {
                zmin = zmin.min(v[2]);
                zmax = zmax.max(v[2]);
            }
            if zmin.is_finite() {
                insert(
                    "top",
                    DVec3::new(0.0, 0.0, zmax),
                    DVec3::Z,
                    DVec3::X,
                    DQuat::IDENTITY,
                );
                insert(
                    "bottom",
                    DVec3::new(0.0, 0.0, zmin),
                    -DVec3::Z,
                    DVec3::X,
                    DQuat::IDENTITY,
                );
            }
        }
        GeometryPrimitive::Assembly { parts } => {
            let mut zmin = f64::INFINITY;
            let mut zmax = f64::NEG_INFINITY;
            for p in parts {
                let pq = DQuat::from_xyzw(
                    p.local_pose.quat[1],
                    p.local_pose.quat[2],
                    p.local_pose.quat[3],
                    p.local_pose.quat[0],
                )
                .normalize();
                let bot = bottom_extent_along_normal(&p.primitive, pq, DVec3::Z);
                let top = bottom_extent_along_normal(&p.primitive, pq, -DVec3::Z);
                zmin = zmin.min(p.local_pose.pos[2] - bot);
                zmax = zmax.max(p.local_pose.pos[2] + top);
            }
            if zmin.is_finite() && zmax.is_finite() {
                insert(
                    "top",
                    DVec3::new(0.0, 0.0, zmax),
                    DVec3::Z,
                    DVec3::X,
                    DQuat::IDENTITY,
                );
                insert(
                    "bottom",
                    DVec3::new(0.0, 0.0, zmin),
                    -DVec3::Z,
                    DVec3::X,
                    DQuat::IDENTITY,
                );
            }
        }
        GeometryPrimitive::Robot { .. } => {
            insert("base", DVec3::ZERO, DVec3::Z, DVec3::X, DQuat::IDENTITY);
            insert(
                "ee",
                DVec3::new(0.25, 0.0, 0.30),
                DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert(
                "wrist_cam_mount",
                DVec3::new(0.22, 0.0, 0.34),
                DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert(
                "gripper_left",
                DVec3::new(0.25, 0.03, 0.28),
                DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert(
                "gripper_right",
                DVec3::new(0.25, -0.03, 0.28),
                DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
            insert(
                "gripper_fingers",
                DVec3::new(0.25, 0.0, 0.28),
                DVec3::Z,
                DVec3::X,
                DQuat::IDENTITY,
            );
        }
        _ => {}
    }
}

fn compile_joint(
    decl: &JointDecl,
    scene: &SceneSpec,
    env: &BTreeMap<String, EvalVal>,
) -> Result<JointSpec, CompileError> {
    let kind = match decl.kind.to_ascii_lowercase().as_str() {
        "hinge" | "revolute" => JointKind::Hinge,
        "slide" | "prismatic" => JointKind::Slide,
        "ball" | "spherical" => JointKind::Ball,
        "free" => JointKind::Free,
        "fixed" => JointKind::Fixed,
        "weld" => JointKind::Weld,
        other => {
            return Err(CompileError::Semantic {
                line: decl.span.line,
                col: decl.span.col,
                message: format!("unknown joint type '{other}'"),
            })
        }
    };

    let parent_arg = find_arg(&decl.args, "parent", 0).ok_or_else(|| CompileError::Semantic {
        line: decl.span.line,
        col: decl.span.col,
        message: "joint requires parent entity/anchor".to_string(),
    })?;
    let child_arg = find_arg(&decl.args, "child", 1).ok_or_else(|| CompileError::Semantic {
        line: decl.span.line,
        col: decl.span.col,
        message: "joint requires child entity/anchor".to_string(),
    })?;

    let parent_full = eval_string(&parent_arg.value, parent_arg.span)?;
    let child_full = eval_string(&child_arg.value, child_arg.span)?;
    let parent = parent_full
        .split('.')
        .next()
        .unwrap_or(&parent_full)
        .to_string();
    let child = child_full
        .split('.')
        .next()
        .unwrap_or(&child_full)
        .to_string();

    let anchor = if let Some(explicit_anchor) = find_arg(&decl.args, "anchor", 99) {
        eval_vec3(&explicit_anchor.value, env, explicit_anchor.span)?
    } else if let Some(child_entity) = scene.find_entity(&child) {
        // Resolve semantic anchor expression (e.g. `arm_link.bottom` or `base.top`) into child-local joint `pos`.
        let world_anchor = if child_full.contains('.') {
            scene.anchors.get(&child_full)
        } else {
            None
        }
        .or_else(|| {
            if parent_full.contains('.') {
                scene.anchors.get(&parent_full)
            } else {
                None
            }
        });
        if let Some(af) = world_anchor {
            let child_pos = DVec3::from_array(child_entity.pose.pos);
            let child_q = DQuat::from_xyzw(
                child_entity.pose.quat[1],
                child_entity.pose.quat[2],
                child_entity.pose.quat[3],
                child_entity.pose.quat[0],
            )
            .normalize();
            let local_anchor = child_q.inverse() * (DVec3::from_array(af.pos) - child_pos);
            local_anchor.to_array()
        } else {
            [0.0; 3]
        }
    } else {
        [0.0; 3]
    };
    let axis = find_arg(&decl.args, "axis", 99)
        .map(|a| eval_vec3(&a.value, env, a.span))
        .transpose()?
        .unwrap_or([0.0, 0.0, 1.0]);

    let (mut limit_min, mut limit_max) = (None, None);
    if let Some(lim) = find_arg(&decl.args, "limit", 99)
        .or_else(|| find_arg(&decl.args, "limits", 99))
        .or_else(|| find_arg(&decl.args, "range", 99))
    {
        if let Expr::Tuple(items) | Expr::List(items) = &lim.value {
            if items.len() == 2 {
                let lo = eval_expr(&items[0], env, lim.span)?;
                let hi = eval_expr(&items[1], env, lim.span)?;
                if kind == JointKind::Hinge {
                    limit_min = Some(if lo.unit.as_deref() == Some("rad") {
                        lo.num
                    } else {
                        lo.to_degrees().to_radians()
                    });
                    limit_max = Some(if hi.unit.as_deref() == Some("rad") {
                        hi.num
                    } else {
                        hi.to_degrees().to_radians()
                    });
                } else {
                    limit_min = Some(lo.to_si_number());
                    limit_max = Some(hi.to_si_number());
                }
            }
        }
    }
    if let Some(lo) = find_arg(&decl.args, "limit_min", 99) {
        let v = eval_expr(&lo.value, env, lo.span)?;
        limit_min = Some(
            if kind == JointKind::Hinge && v.unit.as_deref() != Some("rad") {
                v.to_degrees().to_radians()
            } else {
                v.to_si_number()
            },
        );
    }
    if let Some(hi) = find_arg(&decl.args, "limit_max", 99) {
        let v = eval_expr(&hi.value, env, hi.span)?;
        limit_max = Some(
            if kind == JointKind::Hinge && v.unit.as_deref() != Some("rad") {
                v.to_degrees().to_radians()
            } else {
                v.to_si_number()
            },
        );
    }

    let initial_q = find_arg(&decl.args, "q0", 99)
        .or_else(|| find_arg(&decl.args, "initial_q", 99))
        .map(|a| {
            eval_expr(&a.value, env, a.span).map(|v| {
                if kind == JointKind::Hinge && v.unit.as_deref() != Some("rad") {
                    v.to_degrees().to_radians()
                } else {
                    v.to_si_number()
                }
            })
        })
        .transpose()?
        .unwrap_or(0.0);

    let damping = find_arg(&decl.args, "damping", 99)
        .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
        .transpose()?
        .unwrap_or(0.0);
    let stiffness = find_arg(&decl.args, "stiffness", 99)
        .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
        .transpose()?
        .unwrap_or(0.0);
    let armature = find_arg(&decl.args, "armature", 99)
        .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
        .transpose()?
        .unwrap_or(0.0);
    let kp = find_arg(&decl.args, "kp", 99)
        .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
        .transpose()?;
    let kd = find_arg(&decl.args, "kd", 99)
        .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
        .transpose()?;
    let max_torque = find_arg(&decl.args, "max_torque", 99)
        .map(|a| eval_expr(&a.value, env, a.span).map(|v| v.to_si_number()))
        .transpose()?;

    Ok(JointSpec {
        name: decl.name.clone(),
        kind,
        parent,
        child,
        anchor,
        axis,
        limit_min,
        limit_max,
        initial_q,
        damping,
        stiffness,
        armature,
        kp,
        kd,
        max_torque,
        source_span: Some(decl.span),
    })
}

fn infer_robot_format(uri: &str) -> String {
    let lower = uri.to_ascii_lowercase();
    if lower.ends_with(".urdf") {
        "urdf".to_string()
    } else {
        "mjcf".to_string()
    }
}

fn eval_string_list(expr: &Expr, span: SourceSpan) -> Result<Vec<String>, CompileError> {
    match expr {
        Expr::List(items) | Expr::Tuple(items) => {
            items.iter().map(|item| eval_string(item, span)).collect()
        }
        _ => Ok(vec![eval_string(expr, span)?]),
    }
}

fn has_windows_drive_prefix(raw: &str) -> bool {
    let b = raw.as_bytes();
    b.len() >= 2 && b[0].is_ascii_alphabetic() && b[1] == b':'
}

fn is_drive_relative_windows_path(raw: &str) -> bool {
    if !has_windows_drive_prefix(raw) {
        return false;
    }
    let b = raw.as_bytes();
    b.len() == 2 || (b[2] != b'\\' && b[2] != b'/')
}

/// Resolve an asset file path across `base_dir` and ALL configured `sandbox_roots`,
/// strictly enforcing `is_path_within_sandbox` BEFORE returning any path to be read.
fn resolve_asset_path_multi(raw: &str, opts: &CompileOptions) -> Option<PathBuf> {
    if is_drive_relative_windows_path(raw) {
        return None;
    }
    let p = PathBuf::from(raw);
    if p.is_absolute() || p.has_root() || has_windows_drive_prefix(raw) {
        if p.exists() && is_path_within_sandbox(&p, &opts.sandbox_roots) {
            return Some(p);
        }
        return None;
    }

    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Some(ref base) = opts.base_dir {
        candidates.push(base.join(&p));
    }
    for root in &opts.sandbox_roots {
        let cand = root.join(&p);
        if !candidates.contains(&cand) {
            candidates.push(cand);
        }
    }
    if candidates.is_empty() {
        candidates.push(p);
    }

    for cand in candidates {
        if cand.exists() {
            if is_path_within_sandbox(&cand, &opts.sandbox_roots) {
                return Some(cand);
            }
            // Reject symlink/traversal escape immediately without falling through.
            return None;
        }
    }
    None
}
