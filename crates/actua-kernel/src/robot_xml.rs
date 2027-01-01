// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Sandbox-enforcing URDF/MJCF XML sanitizer & VFS asset bundler.
//!
//! Prevents XXE (`<!DOCTYPE` / `<!ENTITY`), nested `<include>` / `<mesh>` / `<texture>` /
//! `<hfield>` / `<skin>` / `<flexcomp>` / `<model>` host filesystem escapes, symlink escapes,
//! URI scheme escapes (`package://`, `file://`, etc.), include cycles, and memory DoS (> 16 MiB)
//! BEFORE any XML ever reaches MuJoCo's `mj_parseXML` / `mj_parseXMLString`.

use crate::collada::convert_dae_to_obj;
use crate::lint::is_path_within_sandbox;
use crate::types::UrdfMimicJoint;
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::io::Read;
use std::path::{Component, Path, PathBuf};
use thiserror::Error;

/// Maximum allowed size of any single URDF/MJCF XML text file (16 MiB).
pub const MAX_ROBOT_XML_FILE_BYTES: usize = 16 * 1024 * 1024;
/// Maximum allowed size of any single referenced binary mesh/texture asset (32 MiB).
pub const MAX_ROBOT_MESH_ASSET_BYTES: usize = 32 * 1024 * 1024;
/// Maximum total preloaded byte budget across root XML + all included XMLs + all assets (128 MiB).
pub const MAX_ROBOT_XML_TOTAL_BYTES: usize = 128 * 1024 * 1024;
/// Maximum `<include>` / `<model>` nesting depth.
pub const MAX_ROBOT_XML_INCLUDE_DEPTH: usize = 16;

/// Errors emitted while validating, sandboxing, or preloading URDF/MJCF XML and nested assets.
#[derive(Debug, Error)]
pub enum RobotXmlError {
    #[error("robot asset '{0}' is not a regular file")]
    NotAFile(String),
    #[error("robot asset '{path}' exceeds maximum size limit ({limit_bytes} bytes)")]
    TooLarge { path: String, limit_bytes: usize },
    #[error("robot XML '{path}' is not valid UTF-8: {detail}")]
    InvalidUtf8 { path: String, detail: String },
    #[error("failed to read robot asset '{path}': {detail}")]
    Io { path: String, detail: String },
    #[error("forbidden XML declaration ({kind}) in '{path}'")]
    ForbiddenDeclaration { path: String, kind: String },
    #[error("sandbox violation for nested reference '{reference}': {detail}")]
    SandboxViolation { reference: String, detail: String },
    #[error("unsupported or escaping URI '{uri}': {detail}")]
    UnsupportedUri { uri: String, detail: String },
    #[error("cyclic XML include detected at '{path}'")]
    IncludeCycle { path: String },
    #[error("XML include depth exceeded maximum ({max_depth}) at '{path}'")]
    IncludeDepthExceeded { max_depth: usize, path: String },
    #[error("malformed XML in '{path}': {detail}")]
    MalformedXml { path: String, detail: String },
    #[error("unpreloaded external reference <{tag} {attr}=\"{value}\"> rejected by sandbox")]
    UnpreloadedReference {
        tag: String,
        attr: String,
        value: String,
    },
}

/// Sanitized URDF/MJCF root XML plus all validated nested XML/asset buffers keyed by flat VFS names.
#[derive(Debug, Clone, PartialEq)]
pub struct SanitizedRobotXml {
    /// Rewritten root XML with all nested file references pointing to flat VFS keys
    /// and all `<compiler meshdir/assetdir/texturedir>` attributes removed.
    pub xml_content: String,
    /// Preloaded nested XML includes and binary/text assets (meshes, textures, hfields, skins),
    /// keyed by flat, slash-free VFS filenames ready for `mj_addBufferVFS`.
    pub vfs_assets: BTreeMap<String, Vec<u8>>,
    /// URDF `<mimic>` joint constraints extracted for MuJoCo `mjEQ_JOINT` conversion (G7d).
    pub mimic_joints: Vec<UrdfMimicJoint>,
}

/// Load a robot URDF/MJCF file from disk, enforce sandbox confinement on the root file and ALL
/// nested XML/asset references, reject `<!DOCTYPE`/`<!ENTITY`, enforce 16 MiB size and recursion
/// limits, and bundle all nested dependencies into flat VFS buffers.
///
/// When `sandbox_roots` is non-empty, every referenced file/directory must canonicalize inside
/// at least one configured root. When `sandbox_roots` is empty, nested references are confined to
/// the canonical parent directory of `root_path` so absolute/traversal host escapes are still blocked.
pub fn load_and_sanitize_robot_xml(
    root_path: &Path,
    sandbox_roots: &[PathBuf],
) -> Result<SanitizedRobotXml, RobotXmlError> {
    let meta = fs::metadata(root_path).map_err(|e| RobotXmlError::Io {
        path: root_path.display().to_string(),
        detail: e.to_string(),
    })?;
    if !meta.is_file() {
        return Err(RobotXmlError::NotAFile(root_path.display().to_string()));
    }

    let canon_root = fs::canonicalize(root_path).map_err(|e| RobotXmlError::Io {
        path: root_path.display().to_string(),
        detail: e.to_string(),
    })?;
    if !sandbox_roots.is_empty() && !is_path_within_sandbox(&canon_root, sandbox_roots) {
        return Err(RobotXmlError::SandboxViolation {
            reference: root_path.display().to_string(),
            detail: "robot XML path escapes configured --root sandbox".to_string(),
        });
    }

    let effective_roots: Vec<PathBuf> = if !sandbox_roots.is_empty() {
        sandbox_roots
            .iter()
            .filter_map(|r| fs::canonicalize(r).ok())
            .collect()
    } else {
        discover_default_package_roots(&canon_root)
    };

    if effective_roots.is_empty() {
        return Err(RobotXmlError::SandboxViolation {
            reference: root_path.display().to_string(),
            detail: "no valid sandbox root available".to_string(),
        });
    }

    let mut hash = Sha256::new();
    hash.update(canon_root.to_string_lossy().as_bytes());
    let digest = hex::encode(hash.finalize());
    let key_prefix = digest[..10].to_string();

    let mut ctx = SanitizeCtx {
        effective_roots,
        key_prefix,
        total_bytes: 0,
        next_inc_idx: 0,
        next_asset_idx: 0,
        vfs_assets: BTreeMap::new(),
        path_to_key: HashMap::new(),
        active_stack: HashSet::new(),
    };

    let sanitized_root = ctx.process_xml_file(&canon_root, 0, None)?;

    // Final defense-in-depth verification on the rewritten output before returning.
    verify_sanitized_xml(&sanitized_root, &ctx.vfs_assets)?;

    let mimic_joints = extract_urdf_mimic_joints(&sanitized_root);

    Ok(SanitizedRobotXml {
        xml_content: sanitized_root,
        vfs_assets: ctx.vfs_assets,
        mimic_joints,
    })
}

/// Discover default read-only root directory for a standalone robot file when `--root` is not set.
/// Recognizes standard ROS package layouts (`<pkg>/urdf/robot.urdf` + `<pkg>/meshes/...`) up to
/// 2 ancestor levels without ever escaping above the package root.
fn discover_default_package_roots(canon_root: &Path) -> Vec<PathBuf> {
    let Some(parent) = canon_root.parent() else {
        return Vec::new();
    };
    let mut roots = vec![parent.to_path_buf()];
    let parent_name = parent
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let mut cur = parent;
    for depth in 0..2 {
        if cur.join("package.xml").is_file() {
            if !roots.contains(&cur.to_path_buf()) {
                roots.push(cur.to_path_buf());
            }
            break;
        }
        let Some(anc) = cur.parent() else {
            break;
        };
        let is_std_subdir = depth == 0
            && matches!(
                parent_name.as_str(),
                "urdf" | "robots" | "mjcf" | "xml" | "xacro"
            );
        if anc.join("package.xml").is_file()
            || (is_std_subdir && (anc.join("meshes").is_dir() || anc.join("assets").is_dir()))
        {
            if !roots.contains(&anc.to_path_buf()) {
                roots.push(anc.to_path_buf());
            }
            break;
        }
        cur = anc;
    }
    roots
}

/// Extract URDF `<mimic joint="..." multiplier="..." offset="..."/>` joint coupling declarations.
pub fn extract_urdf_mimic_joints(xml: &str) -> Vec<UrdfMimicJoint> {
    let mut out = Vec::new();
    let mut pos = 0usize;
    let bytes = xml.as_bytes();
    let mut current_joint: Option<String> = None;

    while pos < bytes.len() {
        let Some(rel_lt) = xml[pos..].find('<') else {
            break;
        };
        let lt = pos + rel_lt;
        let rest = &xml[lt..];

        if rest.starts_with("<!--") {
            let Some(end) = rest.find("-->") else {
                break;
            };
            pos = lt + end + 3;
            continue;
        }
        if rest.starts_with("<![CDATA[") {
            let Some(end) = rest.find("]]>") else {
                break;
            };
            pos = lt + end + 3;
            continue;
        }
        if rest.starts_with("<?") {
            let Some(end) = rest.find("?>") else {
                break;
            };
            pos = lt + end + 2;
            continue;
        }
        if rest.starts_with("</") {
            let Some(end) = rest.find('>') else {
                break;
            };
            let close_name = rest[2..end].trim();
            if local_tag_name(close_name) == "joint" {
                current_joint = None;
            }
            pos = lt + end + 1;
            continue;
        }
        if rest.starts_with("<!") {
            break;
        }

        let Ok(parsed) = parse_start_tag(xml, lt, "<urdf>") else {
            break;
        };
        pos = parsed.end_offset;
        let tag_lower = local_tag_name(&parsed.name);

        if tag_lower == "joint" && !parsed.self_closing {
            current_joint = parsed
                .attrs
                .iter()
                .find(|a| a.name.eq_ignore_ascii_case("name"))
                .and_then(|a| unescape_xml_attr(&a.raw_value, "<urdf>").ok())
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty());
        } else if tag_lower == "mimic" {
            if let Some(ref jname) = current_joint {
                let mut mimic_joint: Option<String> = None;
                let mut multiplier: f64 = 1.0;
                let mut offset: f64 = 0.0;
                for attr in &parsed.attrs {
                    let aname = attr.name.to_ascii_lowercase();
                    let Ok(val) = unescape_xml_attr(&attr.raw_value, "<urdf>") else {
                        continue;
                    };
                    let trimmed = val.trim();
                    match aname.as_str() {
                        "joint" if !trimmed.is_empty() => mimic_joint = Some(trimmed.to_string()),
                        "multiplier" => {
                            if let Ok(v) = trimmed.parse::<f64>() {
                                if v.is_finite() {
                                    multiplier = v;
                                }
                            }
                        }
                        "offset" => {
                            if let Ok(v) = trimmed.parse::<f64>() {
                                if v.is_finite() {
                                    offset = v;
                                }
                            }
                        }
                        _ => {}
                    }
                }
                if let Some(mj) = mimic_joint {
                    if mj != *jname {
                        out.push(UrdfMimicJoint {
                            joint: jname.clone(),
                            mimic_joint: mj,
                            multiplier,
                            offset,
                        });
                    }
                }
            }
        }
    }

    out
}

/// Defense-in-depth validator run before handing ANY XML to MuJoCo.
///
/// Guarantees:
/// - No `<!DOCTYPE`, `<!ENTITY`, or other `<!...>` declarations (outside comments/CDATA).
/// - No `<compiler>` `meshdir` / `assetdir` / `texturedir` host directory attributes.
/// - Every `<include>`, `<model>`, `<mesh>`, `<texture>`, `<hfield>`, `<skin>`, `<flexcomp>`
///   external file reference is a flat, slash-free key ALREADY preloaded in `vfs_assets`.
/// - Every XML include stored in `vfs_assets` recursively satisfies the exact same invariants.
pub fn verify_sanitized_xml(
    xml: &str,
    vfs_assets: &BTreeMap<String, Vec<u8>>,
) -> Result<(), RobotXmlError> {
    let mut visited_keys: HashSet<String> = HashSet::new();
    verify_xml_inner(xml, "<root>", vfs_assets, &mut visited_keys, 0)
}

fn verify_xml_inner(
    xml: &str,
    label: &str,
    vfs_assets: &BTreeMap<String, Vec<u8>>,
    visited_keys: &mut HashSet<String>,
    depth: usize,
) -> Result<(), RobotXmlError> {
    if depth > MAX_ROBOT_XML_INCLUDE_DEPTH {
        return Err(RobotXmlError::IncludeDepthExceeded {
            max_depth: MAX_ROBOT_XML_INCLUDE_DEPTH,
            path: label.to_string(),
        });
    }
    check_forbidden_xml_constructs(xml, label)?;

    let mut pos = 0;
    let bytes = xml.as_bytes();
    while pos < bytes.len() {
        let Some(rel_lt) = xml[pos..].find('<') else {
            break;
        };
        let lt = pos + rel_lt;
        let rest = &xml[lt..];

        if rest.starts_with("<!--") {
            let end = rest
                .find("-->")
                .ok_or_else(|| RobotXmlError::MalformedXml {
                    path: label.to_string(),
                    detail: "unterminated XML comment".to_string(),
                })?;
            pos = lt + end + 3;
            continue;
        }
        if rest.starts_with("<![CDATA[") {
            let end = rest
                .find("]]>")
                .ok_or_else(|| RobotXmlError::MalformedXml {
                    path: label.to_string(),
                    detail: "unterminated CDATA section".to_string(),
                })?;
            pos = lt + end + 3;
            continue;
        }
        if rest.starts_with("<?") {
            let end = rest.find("?>").ok_or_else(|| RobotXmlError::MalformedXml {
                path: label.to_string(),
                detail: "unterminated processing instruction".to_string(),
            })?;
            pos = lt + end + 2;
            continue;
        }
        if rest.starts_with("<!") {
            return Err(RobotXmlError::ForbiddenDeclaration {
                path: label.to_string(),
                kind: "<! declaration".to_string(),
            });
        }
        if rest.starts_with("</") {
            let end = rest.find('>').ok_or_else(|| RobotXmlError::MalformedXml {
                path: label.to_string(),
                detail: "unterminated closing tag".to_string(),
            })?;
            pos = lt + end + 1;
            continue;
        }

        let parsed = parse_start_tag(xml, lt, label)?;
        pos = parsed.end_offset;

        let tag_lower = local_tag_name(&parsed.name);
        if tag_lower == "compiler" {
            for attr in &parsed.attrs {
                let aname = attr.name.to_ascii_lowercase();
                if matches!(aname.as_str(), "meshdir" | "assetdir" | "texturedir") {
                    let decoded = unescape_xml_attr(&attr.raw_value, label)?;
                    if !decoded.trim().is_empty() {
                        return Err(RobotXmlError::SandboxViolation {
                            reference: decoded,
                            detail: format!(
                                "unsanitized <compiler {aname}=...> attribute rejected"
                            ),
                        });
                    }
                }
            }
            continue;
        }

        for attr in &parsed.attrs {
            let aname = attr.name.to_ascii_lowercase();
            let Some(ref_kind) = classify_file_attr(&tag_lower, &aname) else {
                continue;
            };
            let decoded = unescape_xml_attr(&attr.raw_value, label)?;
            let trimmed = decoded.trim();
            if trimmed.is_empty() {
                continue;
            }
            if !is_safe_flat_vfs_key(trimmed) || !vfs_assets.contains_key(trimmed) {
                return Err(RobotXmlError::UnpreloadedReference {
                    tag: tag_lower.clone(),
                    attr: aname,
                    value: trimmed.to_string(),
                });
            }
            if ref_kind == RefKind::XmlInclude && visited_keys.insert(trimmed.to_string()) {
                let sub_bytes = &vfs_assets[trimmed];
                let sub_xml =
                    std::str::from_utf8(sub_bytes).map_err(|e| RobotXmlError::InvalidUtf8 {
                        path: trimmed.to_string(),
                        detail: e.to_string(),
                    })?;
                verify_xml_inner(sub_xml, trimmed, vfs_assets, visited_keys, depth + 1)?;
            }
        }
    }

    Ok(())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefKind {
    XmlInclude,
    MeshAsset,
    TextureAsset,
    GeneralAsset,
}

fn classify_file_attr(tag_lower: &str, attr_lower: &str) -> Option<RefKind> {
    match (tag_lower, attr_lower) {
        ("include", "file") | ("model", "file") => Some(RefKind::XmlInclude),
        ("mesh", "file") | ("mesh", "filename") | ("flexcomp", "file") => Some(RefKind::MeshAsset),
        (
            "texture",
            "file" | "filefront" | "fileback" | "fileleft" | "fileright" | "fileup" | "filedown",
        ) => Some(RefKind::TextureAsset),
        ("hfield", "file") | ("skin", "file") => Some(RefKind::GeneralAsset),
        _ => None,
    }
}

fn is_safe_flat_vfs_key(key: &str) -> bool {
    !key.is_empty()
        && !key.contains('/')
        && !key.contains('\\')
        && !key.contains(':')
        && !key.contains("..")
        && !key.contains('\0')
}

fn local_tag_name(raw: &str) -> String {
    let local = raw.rsplit(':').next().unwrap_or(raw);
    local.to_ascii_lowercase()
}

#[derive(Debug, Default, Clone)]
struct CompilerDirs {
    assetdir: Option<PathBuf>,
    meshdir: Option<PathBuf>,
    texturedir: Option<PathBuf>,
    strippath: Option<bool>,
}

struct SanitizeCtx {
    effective_roots: Vec<PathBuf>,
    key_prefix: String,
    total_bytes: usize,
    next_inc_idx: usize,
    next_asset_idx: usize,
    vfs_assets: BTreeMap<String, Vec<u8>>,
    path_to_key: HashMap<PathBuf, String>,
    active_stack: HashSet<PathBuf>,
}

impl SanitizeCtx {
    fn process_xml_file(
        &mut self,
        canon_path: &Path,
        depth: usize,
        parent_dirs: Option<&CompilerDirs>,
    ) -> Result<String, RobotXmlError> {
        if depth > MAX_ROBOT_XML_INCLUDE_DEPTH {
            return Err(RobotXmlError::IncludeDepthExceeded {
                max_depth: MAX_ROBOT_XML_INCLUDE_DEPTH,
                path: canon_path.display().to_string(),
            });
        }
        if !self.active_stack.insert(canon_path.to_path_buf()) {
            return Err(RobotXmlError::IncludeCycle {
                path: canon_path.display().to_string(),
            });
        }

        let res = self.process_xml_file_inner(canon_path, depth, parent_dirs);
        self.active_stack.remove(canon_path);
        res
    }

    fn process_xml_file_inner(
        &mut self,
        canon_path: &Path,
        depth: usize,
        parent_dirs: Option<&CompilerDirs>,
    ) -> Result<String, RobotXmlError> {
        let label = canon_path.display().to_string();
        let raw_bytes =
            read_bounded_file(canon_path, MAX_ROBOT_XML_FILE_BYTES, &mut self.total_bytes)?;
        let xml = String::from_utf8(raw_bytes).map_err(|e| RobotXmlError::InvalidUtf8 {
            path: label.clone(),
            detail: e.to_string(),
        })?;
        check_forbidden_xml_constructs(&xml, &label)?;

        let xml_dir = canon_path.parent().unwrap_or_else(|| Path::new("."));

        // Pass 1: Discover root tag type (URDF `<robot>` vs MJCF `<mujoco>`), whether URDF
        // already declares `<mujoco>` and/or `<compiler>`, and validate/inherit `<compiler>` dirs (G6 + G7a).
        let (is_urdf, has_mujoco_tag, has_compiler_tag, compiler_dirs) =
            self.collect_compiler_dirs(&xml, xml_dir, &label, parent_dirs)?;
        let urdf_strippath = compiler_dirs.strippath.unwrap_or(is_urdf);
        let mut urdf_mujoco_injected = !is_urdf || has_mujoco_tag;
        let mut urdf_compiler_injected = !is_urdf || !has_mujoco_tag || has_compiler_tag;

        // Pass 2: Rewrite tags, strip `<compiler meshdir/assetdir/texturedir>`, inject URDF
        // `<mujoco><compiler .../>` (G7a) & missing `<mesh name="..."/>` (G1), and preload all nested refs.
        let mut out = String::with_capacity(xml.len() + 256);
        let mut pos = 0;
        let bytes = xml.as_bytes();
        while pos < bytes.len() {
            let Some(rel_lt) = xml[pos..].find('<') else {
                out.push_str(&xml[pos..]);
                break;
            };
            let lt = pos + rel_lt;
            out.push_str(&xml[pos..lt]);
            let rest = &xml[lt..];

            if rest.starts_with("<!--") {
                let end = rest
                    .find("-->")
                    .ok_or_else(|| RobotXmlError::MalformedXml {
                        path: label.clone(),
                        detail: "unterminated XML comment".to_string(),
                    })?;
                out.push_str(&rest[..end + 3]);
                pos = lt + end + 3;
                continue;
            }
            if rest.starts_with("<![CDATA[") {
                let end = rest
                    .find("]]>")
                    .ok_or_else(|| RobotXmlError::MalformedXml {
                        path: label.clone(),
                        detail: "unterminated CDATA section".to_string(),
                    })?;
                out.push_str(&rest[..end + 3]);
                pos = lt + end + 3;
                continue;
            }
            if rest.starts_with("<?") {
                let end = rest.find("?>").ok_or_else(|| RobotXmlError::MalformedXml {
                    path: label.clone(),
                    detail: "unterminated processing instruction".to_string(),
                })?;
                out.push_str(&rest[..end + 2]);
                pos = lt + end + 2;
                continue;
            }
            if rest.starts_with("<!") {
                return Err(RobotXmlError::ForbiddenDeclaration {
                    path: label,
                    kind: "<! declaration".to_string(),
                });
            }
            if rest.starts_with("</") {
                let end = rest.find('>').ok_or_else(|| RobotXmlError::MalformedXml {
                    path: label.clone(),
                    detail: "unterminated closing tag".to_string(),
                })?;
                out.push_str(&rest[..end + 1]);
                pos = lt + end + 1;
                continue;
            }

            let parsed = parse_start_tag(&xml, lt, &label)?;
            pos = parsed.end_offset;

            let tag_lower = local_tag_name(&parsed.name);
            if tag_lower == "compiler" {
                let mut rebuilt = String::new();
                rebuilt.push('<');
                rebuilt.push_str(&parsed.name);
                let mut has_strippath = false;
                let mut has_discardvisual = false;
                let mut has_fusestatic = false;
                let mut has_balanceinertia = false;
                for attr in &parsed.attrs {
                    let aname = attr.name.to_ascii_lowercase();
                    if matches!(aname.as_str(), "meshdir" | "assetdir" | "texturedir") {
                        continue;
                    }
                    if is_urdf && aname == "strippath" {
                        has_strippath = true;
                        rebuilt.push_str(" strippath=\"false\"");
                        continue;
                    }
                    if aname == "discardvisual" {
                        has_discardvisual = true;
                    } else if aname == "fusestatic" {
                        has_fusestatic = true;
                    } else if aname == "balanceinertia" {
                        has_balanceinertia = true;
                    }
                    rebuilt.push(' ');
                    rebuilt.push_str(&attr.name);
                    rebuilt.push('=');
                    rebuilt.push(attr.quote);
                    rebuilt.push_str(&attr.raw_value);
                    rebuilt.push(attr.quote);
                }
                if is_urdf {
                    if !has_strippath {
                        rebuilt.push_str(" strippath=\"false\"");
                    }
                    if !has_discardvisual {
                        rebuilt.push_str(" discardvisual=\"false\"");
                    }
                    if !has_fusestatic {
                        rebuilt.push_str(" fusestatic=\"false\"");
                    }
                    if !has_balanceinertia {
                        rebuilt.push_str(" balanceinertia=\"true\"");
                    }
                }
                if parsed.self_closing {
                    rebuilt.push_str("/>");
                } else {
                    rebuilt.push('>');
                }
                out.push_str(&rebuilt);
                continue;
            }

            let has_name_attr = parsed
                .attrs
                .iter()
                .any(|a| a.name.eq_ignore_ascii_case("name"));
            let mut inferred_asset_name: Option<String> = None;

            let mut touched = false;
            let mut new_attrs: Vec<(String, char, String)> =
                Vec::with_capacity(parsed.attrs.len() + 1);
            for attr in &parsed.attrs {
                let aname = attr.name.to_ascii_lowercase();
                if let Some(ref_kind) = classify_file_attr(&tag_lower, &aname) {
                    let decoded = unescape_xml_attr(&attr.raw_value, &label)?;
                    let trimmed = decoded.trim();
                    if !trimmed.is_empty() {
                        // G1: Preserve MuJoCo's implicit file-stem asset naming before rewriting `file="..."`
                        // to flat VFS keys (applies to MJCF <mesh>/<texture>/<hfield>/<skin> lacking `name`).
                        if !is_urdf
                            && !has_name_attr
                            && inferred_asset_name.is_none()
                            && aname == "file"
                            && matches!(tag_lower.as_str(), "mesh" | "texture" | "hfield" | "skin")
                        {
                            if let Some(stem) = extract_asset_stem(trimmed) {
                                inferred_asset_name = Some(stem);
                            }
                        }

                        let vfs_key = match ref_kind {
                            RefKind::XmlInclude => {
                                let target =
                                    self.resolve_nested_path(trimmed, xml_dir, xml_dir, false)?;
                                self.preload_xml_include(&target, depth + 1, &compiler_dirs)?
                            }
                            RefKind::MeshAsset => {
                                let base = compiler_dirs
                                    .meshdir
                                    .as_deref()
                                    .or(compiler_dirs.assetdir.as_deref())
                                    .unwrap_or(xml_dir);
                                let target = self.resolve_nested_path(
                                    trimmed,
                                    xml_dir,
                                    base,
                                    urdf_strippath,
                                )?;
                                self.preload_binary_asset(&target)?
                            }
                            RefKind::TextureAsset => {
                                let base = compiler_dirs
                                    .texturedir
                                    .as_deref()
                                    .or(compiler_dirs.assetdir.as_deref())
                                    .unwrap_or(xml_dir);
                                let target = self.resolve_nested_path(
                                    trimmed,
                                    xml_dir,
                                    base,
                                    urdf_strippath,
                                )?;
                                self.preload_binary_asset(&target)?
                            }
                            RefKind::GeneralAsset => {
                                let base = compiler_dirs.assetdir.as_deref().unwrap_or(xml_dir);
                                let target = self.resolve_nested_path(
                                    trimmed,
                                    xml_dir,
                                    base,
                                    urdf_strippath,
                                )?;
                                self.preload_binary_asset(&target)?
                            }
                        };
                        touched = true;
                        new_attrs.push((attr.name.clone(), '"', vfs_key));
                        continue;
                    }
                }
                new_attrs.push((attr.name.clone(), attr.quote, attr.raw_value.clone()));
            }

            if let Some(stem) = inferred_asset_name {
                new_attrs.push(("name".to_string(), '"', escape_xml_attr(&stem)));
                touched = true;
            }

            // P2-3: If a URDF has `<mujoco/>` (self-closing) without `<compiler/>`, expand it to include `<compiler .../>`.
            if !urdf_compiler_injected && tag_lower == "mujoco" && parsed.self_closing {
                out.push('<');
                out.push_str(&parsed.name);
                for (name, quote, val) in new_attrs {
                    out.push(' ');
                    out.push_str(&name);
                    out.push('=');
                    out.push(quote);
                    out.push_str(&val);
                    out.push(quote);
                }
                out.push_str(
                    "><compiler strippath=\"false\" discardvisual=\"false\" fusestatic=\"false\" balanceinertia=\"true\"/></mujoco>",
                );
                urdf_compiler_injected = true;
                continue;
            }

            if !touched {
                out.push_str(&xml[lt..parsed.end_offset]);
            } else {
                out.push('<');
                out.push_str(&parsed.name);
                for (name, quote, val) in new_attrs {
                    out.push(' ');
                    out.push_str(&name);
                    out.push('=');
                    out.push(quote);
                    out.push_str(&val);
                    out.push(quote);
                }
                if parsed.self_closing {
                    out.push_str("/>");
                } else {
                    out.push('>');
                }
            }

            // G7a: Auto-inject MuJoCo compiler defaults into URDFs lacking a `<mujoco>` block.
            if !urdf_mujoco_injected && tag_lower == "robot" && !parsed.self_closing {
                out.push_str(
                    "\n  <mujoco><compiler strippath=\"false\" discardvisual=\"false\" fusestatic=\"false\" balanceinertia=\"true\"/></mujoco>",
                );
                urdf_mujoco_injected = true;
            } else if !urdf_compiler_injected && tag_lower == "mujoco" && !parsed.self_closing {
                // P2-3: URDF has `<mujoco>...</mujoco>` without `<compiler/>`: inject `<compiler .../>` inside `<mujoco>`.
                out.push_str(
                    "\n    <compiler strippath=\"false\" discardvisual=\"false\" fusestatic=\"false\" balanceinertia=\"true\"/>",
                );
                urdf_compiler_injected = true;
            }
        }

        Ok(out)
    }

    fn collect_compiler_dirs(
        &self,
        xml: &str,
        xml_dir: &Path,
        label: &str,
        parent_dirs: Option<&CompilerDirs>,
    ) -> Result<(bool, bool, bool, CompilerDirs), RobotXmlError> {
        let mut dirs = parent_dirs.cloned().unwrap_or_default();
        let mut root_tag_seen = false;
        let mut is_urdf = false;
        let mut has_mujoco_tag = false;
        let mut has_compiler_tag = false;

        let mut pos = 0;
        let bytes = xml.as_bytes();
        while pos < bytes.len() {
            let Some(rel_lt) = xml[pos..].find('<') else {
                break;
            };
            let lt = pos + rel_lt;
            let rest = &xml[lt..];

            if rest.starts_with("<!--") {
                let end = rest
                    .find("-->")
                    .ok_or_else(|| RobotXmlError::MalformedXml {
                        path: label.to_string(),
                        detail: "unterminated XML comment".to_string(),
                    })?;
                pos = lt + end + 3;
                continue;
            }
            if rest.starts_with("<![CDATA[") {
                let end = rest
                    .find("]]>")
                    .ok_or_else(|| RobotXmlError::MalformedXml {
                        path: label.to_string(),
                        detail: "unterminated CDATA section".to_string(),
                    })?;
                pos = lt + end + 3;
                continue;
            }
            if rest.starts_with("<?") {
                let end = rest.find("?>").ok_or_else(|| RobotXmlError::MalformedXml {
                    path: label.to_string(),
                    detail: "unterminated processing instruction".to_string(),
                })?;
                pos = lt + end + 2;
                continue;
            }
            if rest.starts_with("<!") {
                return Err(RobotXmlError::ForbiddenDeclaration {
                    path: label.to_string(),
                    kind: "<! declaration".to_string(),
                });
            }
            if rest.starts_with("</") {
                let end = rest.find('>').ok_or_else(|| RobotXmlError::MalformedXml {
                    path: label.to_string(),
                    detail: "unterminated closing tag".to_string(),
                })?;
                pos = lt + end + 1;
                continue;
            }

            let parsed = parse_start_tag(xml, lt, label)?;
            pos = parsed.end_offset;

            let tag_lower = local_tag_name(&parsed.name);
            if !root_tag_seen {
                root_tag_seen = true;
                is_urdf = tag_lower == "robot";
            } else if tag_lower == "mujoco" {
                has_mujoco_tag = true;
            }

            if tag_lower == "compiler" {
                has_compiler_tag = true;
                for attr in &parsed.attrs {
                    let aname = attr.name.to_ascii_lowercase();
                    let decoded = unescape_xml_attr(&attr.raw_value, label)?;
                    let trimmed = decoded.trim();
                    match aname.as_str() {
                        "assetdir" if !trimmed.is_empty() => {
                            dirs.assetdir = Some(self.resolve_compiler_dir(trimmed, xml_dir)?);
                        }
                        "meshdir" if !trimmed.is_empty() => {
                            dirs.meshdir = Some(self.resolve_compiler_dir(trimmed, xml_dir)?);
                        }
                        "texturedir" if !trimmed.is_empty() => {
                            dirs.texturedir = Some(self.resolve_compiler_dir(trimmed, xml_dir)?);
                        }
                        "strippath" if !trimmed.is_empty() => {
                            dirs.strippath = Some(trimmed.eq_ignore_ascii_case("true"));
                        }
                        _ => {}
                    }
                }
            }
        }

        Ok((is_urdf, has_mujoco_tag, has_compiler_tag, dirs))
    }

    fn resolve_compiler_dir(&self, raw: &str, xml_dir: &Path) -> Result<PathBuf, RobotXmlError> {
        if raw.contains("://") || raw.contains('\0') {
            return Err(RobotXmlError::UnsupportedUri {
                uri: raw.to_string(),
                detail: "URI scheme not allowed in <compiler> directory attribute".to_string(),
            });
        }
        if is_drive_relative_windows_path(raw) {
            return Err(RobotXmlError::SandboxViolation {
                reference: raw.to_string(),
                detail: "Windows drive-relative path rejected in <compiler> directory attribute"
                    .to_string(),
            });
        }
        let p = Path::new(raw);
        let cand = if p.is_absolute() || p.has_root() || has_windows_drive_prefix(raw) {
            p.to_path_buf()
        } else {
            xml_dir.join(p)
        };
        let canon = fs::canonicalize(&cand).map_err(|_| RobotXmlError::SandboxViolation {
            reference: raw.to_string(),
            detail: "compiler asset directory does not exist or cannot be resolved within sandbox"
                .to_string(),
        })?;
        if !self.is_within_effective_roots(&canon) {
            return Err(RobotXmlError::SandboxViolation {
                reference: raw.to_string(),
                detail: "compiler asset directory escapes configured --root sandbox".to_string(),
            });
        }
        Ok(canon)
    }

    fn resolve_nested_path(
        &self,
        raw: &str,
        xml_dir: &Path,
        base_dir: &Path,
        allow_strippath: bool,
    ) -> Result<PathBuf, RobotXmlError> {
        if raw.contains('\0') {
            return Err(RobotXmlError::SandboxViolation {
                reference: raw.to_string(),
                detail: "reference contains interior NUL byte".to_string(),
            });
        }

        let lower = raw.to_ascii_lowercase();
        if lower.starts_with("file://") {
            let rest = &raw[7..];
            let stripped = rest
                .strip_prefix("localhost/")
                .map(|s| format!("/{s}"))
                .unwrap_or_else(|| rest.to_string());
            let p = PathBuf::from(&stripped);
            if !p.is_absolute() && !p.has_root() {
                return Err(RobotXmlError::UnsupportedUri {
                    uri: raw.to_string(),
                    detail: "relative file:// URI rejected".to_string(),
                });
            }
            let canon = fs::canonicalize(&p).map_err(|_| RobotXmlError::SandboxViolation {
                reference: raw.to_string(),
                detail: "file:// URI target does not exist or escapes sandbox".to_string(),
            })?;
            if !self.is_within_effective_roots(&canon) {
                return Err(RobotXmlError::SandboxViolation {
                    reference: raw.to_string(),
                    detail: "file:// URI escapes configured --root sandbox".to_string(),
                });
            }
            return Ok(canon);
        }

        if lower.starts_with("package://") {
            let rest = &raw[10..];
            let Some((pkg, rel)) = rest.split_once('/') else {
                return Err(RobotXmlError::UnsupportedUri {
                    uri: raw.to_string(),
                    detail: "malformed package:// URI (expected package://<pkg>/<path>)"
                        .to_string(),
                });
            };
            if pkg.is_empty() || rel.is_empty() || has_parent_traversal(Path::new(rest)) {
                return Err(RobotXmlError::UnsupportedUri {
                    uri: raw.to_string(),
                    detail: "package:// URI contains empty segment or '..' traversal".to_string(),
                });
            }
            let mut candidates = Vec::new();
            for root in &self.effective_roots {
                candidates.push(root.join(pkg).join(rel));
                candidates.push(root.join(rel));
            }
            // G7b: Also walk ancestors of xml_dir strictly inside effective_roots to locate
            // matching ROS package roots (`<pkg>/` or directory containing `package.xml`).
            let mut cur_anc = Some(xml_dir);
            while let Some(anc) = cur_anc {
                if !self.is_within_effective_roots(anc) {
                    break;
                }
                candidates.push(anc.join(pkg).join(rel));
                if anc.file_name().and_then(|s| s.to_str()) == Some(pkg)
                    || anc.join("package.xml").is_file()
                {
                    candidates.push(anc.join(rel));
                }
                cur_anc = anc.parent();
            }
            candidates.push(base_dir.join(pkg).join(rel));
            candidates.push(base_dir.join(rel));
            if base_dir != xml_dir {
                candidates.push(xml_dir.join(pkg).join(rel));
                candidates.push(xml_dir.join(rel));
            }
            for cand in candidates {
                if fs::symlink_metadata(&cand).is_ok() {
                    let canon =
                        fs::canonicalize(&cand).map_err(|_| RobotXmlError::SandboxViolation {
                            reference: raw.to_string(),
                            detail: "dangling or escaping symlink in package:// URI".to_string(),
                        })?;
                    if self.is_within_effective_roots(&canon) {
                        return Ok(canon);
                    }
                    return Err(RobotXmlError::SandboxViolation {
                        reference: raw.to_string(),
                        detail: "package:// URI resolves outside configured --root sandbox"
                            .to_string(),
                    });
                }
            }
            return Err(RobotXmlError::UnsupportedUri {
                uri: raw.to_string(),
                detail: "package:// URI could not be resolved inside configured --root sandbox"
                    .to_string(),
            });
        }

        if raw.contains("://") {
            return Err(RobotXmlError::UnsupportedUri {
                uri: raw.to_string(),
                detail: "unsupported external URI scheme".to_string(),
            });
        }

        if is_drive_relative_windows_path(raw) {
            return Err(RobotXmlError::SandboxViolation {
                reference: raw.to_string(),
                detail: "Windows drive-relative path rejected".to_string(),
            });
        }

        let p = Path::new(raw);
        if p.is_absolute() || p.has_root() || has_windows_drive_prefix(raw) {
            let canon = fs::canonicalize(p).map_err(|_| RobotXmlError::SandboxViolation {
                reference: raw.to_string(),
                detail: "absolute path does not exist or escapes configured --root sandbox"
                    .to_string(),
            })?;
            if !self.is_within_effective_roots(&canon) {
                return Err(RobotXmlError::SandboxViolation {
                    reference: raw.to_string(),
                    detail: "absolute path escapes configured --root sandbox".to_string(),
                });
            }
            return Ok(canon);
        }

        let mut candidates: Vec<PathBuf> = vec![base_dir.join(p)];
        if allow_strippath {
            if let Some(fname) = p.file_name() {
                let stripped_cand = base_dir.join(fname);
                if !candidates.contains(&stripped_cand) {
                    candidates.push(stripped_cand);
                }
            }
        }
        if base_dir != xml_dir {
            let fallback = xml_dir.join(p);
            if !candidates.contains(&fallback) {
                candidates.push(fallback);
            }
        }

        for cand in candidates {
            if fs::symlink_metadata(&cand).is_ok() {
                let canon =
                    fs::canonicalize(&cand).map_err(|_| RobotXmlError::SandboxViolation {
                        reference: raw.to_string(),
                        detail: "dangling symlink or unreadable nested asset".to_string(),
                    })?;
                if self.is_within_effective_roots(&canon) {
                    return Ok(canon);
                }
                return Err(RobotXmlError::SandboxViolation {
                    reference: raw.to_string(),
                    detail: "nested asset symlink/path escapes configured --root sandbox"
                        .to_string(),
                });
            }
        }

        Err(RobotXmlError::SandboxViolation {
            reference: raw.to_string(),
            detail: "referenced nested file not found within configured --root sandbox".to_string(),
        })
    }

    fn preload_xml_include(
        &mut self,
        canon_path: &Path,
        next_depth: usize,
        parent_dirs: &CompilerDirs,
    ) -> Result<String, RobotXmlError> {
        if let Some(existing) = self.path_to_key.get(canon_path) {
            return Ok(existing.clone());
        }
        let sanitized_child = self.process_xml_file(canon_path, next_depth, Some(parent_dirs))?;
        let ext = safe_extension(canon_path, "xml");
        let key = format!(
            "actua_vfs_{}_inc_{}.{}",
            self.key_prefix, self.next_inc_idx, ext
        );
        self.next_inc_idx += 1;
        self.vfs_assets
            .insert(key.clone(), sanitized_child.into_bytes());
        self.path_to_key
            .insert(canon_path.to_path_buf(), key.clone());
        Ok(key)
    }

    fn preload_binary_asset(&mut self, canon_path: &Path) -> Result<String, RobotXmlError> {
        if let Some(existing) = self.path_to_key.get(canon_path) {
            return Ok(existing.clone());
        }
        let raw_data = read_bounded_file(
            canon_path,
            MAX_ROBOT_MESH_ASSET_BYTES,
            &mut self.total_bytes,
        )?;
        let raw_ext = safe_extension(canon_path, "bin");
        // G7c: Convert Collada (.dae) visual meshes to Wavefront (.obj) in memory before MuJoCo VFS load.
        let (data, ext) = if raw_ext == "dae" {
            let label = canon_path.display().to_string();
            let obj_bytes = convert_dae_to_obj(&raw_data, &label).map_err(|detail| {
                RobotXmlError::MalformedXml {
                    path: label.clone(),
                    detail,
                }
            })?;
            if obj_bytes.len() > MAX_ROBOT_MESH_ASSET_BYTES {
                return Err(RobotXmlError::TooLarge {
                    path: label,
                    limit_bytes: MAX_ROBOT_MESH_ASSET_BYTES,
                });
            }
            if obj_bytes.len() > raw_data.len() {
                self.total_bytes = self
                    .total_bytes
                    .saturating_add(obj_bytes.len() - raw_data.len());
                if self.total_bytes > MAX_ROBOT_XML_TOTAL_BYTES {
                    return Err(RobotXmlError::TooLarge {
                        path: label,
                        limit_bytes: MAX_ROBOT_XML_TOTAL_BYTES,
                    });
                }
            }
            (obj_bytes, "obj".to_string())
        } else {
            (raw_data, raw_ext)
        };
        let key = format!(
            "actua_vfs_{}_asset_{}.{}",
            self.key_prefix, self.next_asset_idx, ext
        );
        self.next_asset_idx += 1;
        self.vfs_assets.insert(key.clone(), data);
        self.path_to_key
            .insert(canon_path.to_path_buf(), key.clone());
        Ok(key)
    }

    fn is_within_effective_roots(&self, canon: &Path) -> bool {
        self.effective_roots.iter().any(|r| canon.starts_with(r))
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

fn has_parent_traversal(p: &Path) -> bool {
    p.components().any(|c| {
        matches!(
            c,
            Component::ParentDir | Component::RootDir | Component::Prefix(_)
        )
    })
}

fn safe_extension(path: &Path, default_ext: &str) -> String {
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .map(|s| {
            s.chars()
                .filter(|c| c.is_ascii_alphanumeric())
                .take(16)
                .collect::<String>()
                .to_ascii_lowercase()
        })
        .unwrap_or_default();
    if ext.is_empty() {
        default_ext.to_string()
    } else {
        ext
    }
}

fn extract_asset_stem(raw_path: &str) -> Option<String> {
    let fname = raw_path
        .rsplit(['/', '\\'])
        .next()
        .unwrap_or(raw_path)
        .trim();
    if fname.is_empty() {
        return None;
    }
    let stem = match fname.rfind('.') {
        Some(idx) if idx > 0 => &fname[..idx],
        _ => fname,
    };
    let trimmed = stem.trim();
    if trimmed.is_empty() {
        None
    } else {
        Some(trimmed.to_string())
    }
}

fn escape_xml_attr(val: &str) -> String {
    let mut out = String::with_capacity(val.len());
    for ch in val.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(ch),
        }
    }
    out
}

fn read_bounded_file(
    path: &Path,
    per_file_limit: usize,
    total_bytes: &mut usize,
) -> Result<Vec<u8>, RobotXmlError> {
    let label = path.display().to_string();
    let meta = fs::metadata(path).map_err(|e| RobotXmlError::Io {
        path: label.clone(),
        detail: e.to_string(),
    })?;
    if !meta.is_file() {
        return Err(RobotXmlError::NotAFile(label));
    }
    if meta.len() > per_file_limit as u64 {
        return Err(RobotXmlError::TooLarge {
            path: label,
            limit_bytes: per_file_limit,
        });
    }
    let file = fs::File::open(path).map_err(|e| RobotXmlError::Io {
        path: label.clone(),
        detail: e.to_string(),
    })?;
    let mut buf = Vec::with_capacity((meta.len() as usize).min(64 * 1024));
    file.take((per_file_limit as u64) + 1)
        .read_to_end(&mut buf)
        .map_err(|e| RobotXmlError::Io {
            path: label.clone(),
            detail: e.to_string(),
        })?;
    if buf.len() > per_file_limit {
        return Err(RobotXmlError::TooLarge {
            path: label,
            limit_bytes: per_file_limit,
        });
    }
    *total_bytes = total_bytes.saturating_add(buf.len());
    if *total_bytes > MAX_ROBOT_XML_TOTAL_BYTES {
        return Err(RobotXmlError::TooLarge {
            path: label,
            limit_bytes: MAX_ROBOT_XML_TOTAL_BYTES,
        });
    }
    Ok(buf)
}

fn check_forbidden_xml_constructs(xml: &str, label: &str) -> Result<(), RobotXmlError> {
    if xml.contains('\0') {
        return Err(RobotXmlError::MalformedXml {
            path: label.to_string(),
            detail: "XML contains interior NUL byte".to_string(),
        });
    }
    let lower = xml.to_ascii_lowercase();
    if lower.contains("<!doctype") {
        return Err(RobotXmlError::ForbiddenDeclaration {
            path: label.to_string(),
            kind: "<!DOCTYPE".to_string(),
        });
    }
    if lower.contains("<!entity") {
        return Err(RobotXmlError::ForbiddenDeclaration {
            path: label.to_string(),
            kind: "<!ENTITY".to_string(),
        });
    }
    Ok(())
}

#[derive(Debug)]
struct ParsedAttr {
    name: String,
    quote: char,
    raw_value: String,
}

#[derive(Debug)]
struct ParsedStartTag {
    name: String,
    attrs: Vec<ParsedAttr>,
    self_closing: bool,
    end_offset: usize,
}

fn parse_start_tag(xml: &str, start: usize, label: &str) -> Result<ParsedStartTag, RobotXmlError> {
    let bytes = xml.as_bytes();
    let mut i = start + 1; // skip '<'
    let name_start = i;
    while i < bytes.len() && !bytes[i].is_ascii_whitespace() && bytes[i] != b'>' && bytes[i] != b'/'
    {
        i += 1;
    }
    if i == name_start {
        return Err(RobotXmlError::MalformedXml {
            path: label.to_string(),
            detail: "empty XML tag name".to_string(),
        });
    }
    let name = xml[name_start..i].to_string();
    let mut attrs = Vec::new();

    loop {
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() {
            return Err(RobotXmlError::MalformedXml {
                path: label.to_string(),
                detail: format!("unterminated XML tag <{name}>"),
            });
        }
        if bytes[i] == b'>' {
            return Ok(ParsedStartTag {
                name,
                attrs,
                self_closing: false,
                end_offset: i + 1,
            });
        }
        if bytes[i] == b'/' {
            if i + 1 < bytes.len() && bytes[i + 1] == b'>' {
                return Ok(ParsedStartTag {
                    name,
                    attrs,
                    self_closing: true,
                    end_offset: i + 2,
                });
            }
            return Err(RobotXmlError::MalformedXml {
                path: label.to_string(),
                detail: format!("unexpected '/' inside tag <{name}>"),
            });
        }

        let aname_start = i;
        while i < bytes.len()
            && !bytes[i].is_ascii_whitespace()
            && bytes[i] != b'='
            && bytes[i] != b'>'
            && bytes[i] != b'/'
        {
            i += 1;
        }
        if i == aname_start {
            return Err(RobotXmlError::MalformedXml {
                path: label.to_string(),
                detail: format!("expected attribute name inside <{name}>"),
            });
        }
        let attr_name = xml[aname_start..i].to_string();

        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || bytes[i] != b'=' {
            return Err(RobotXmlError::MalformedXml {
                path: label.to_string(),
                detail: format!("expected '=' after attribute '{attr_name}' in <{name}>"),
            });
        }
        i += 1; // skip '='
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || (bytes[i] != b'"' && bytes[i] != b'\'') {
            return Err(RobotXmlError::MalformedXml {
                path: label.to_string(),
                detail: format!("expected quoted value for attribute '{attr_name}' in <{name}>"),
            });
        }
        let quote_byte = bytes[i];
        let quote = quote_byte as char;
        i += 1;
        let val_start = i;
        while i < bytes.len() && bytes[i] != quote_byte {
            i += 1;
        }
        if i >= bytes.len() {
            return Err(RobotXmlError::MalformedXml {
                path: label.to_string(),
                detail: format!("unterminated attribute value for '{attr_name}' in <{name}>"),
            });
        }
        let raw_value = xml[val_start..i].to_string();
        i += 1; // skip closing quote
        attrs.push(ParsedAttr {
            name: attr_name,
            quote,
            raw_value,
        });
    }
}

fn unescape_xml_attr(raw: &str, label: &str) -> Result<String, RobotXmlError> {
    if !raw.contains('&') {
        return Ok(raw.to_string());
    }
    let mut out = String::with_capacity(raw.len());
    let mut rest = raw;
    while let Some(amp) = rest.find('&') {
        out.push_str(&rest[..amp]);
        let after = &rest[amp + 1..];
        let Some(semi) = after.find(';') else {
            return Err(RobotXmlError::MalformedXml {
                path: label.to_string(),
                detail: "unterminated XML entity reference in attribute".to_string(),
            });
        };
        let ent = &after[..semi];
        match ent {
            "amp" => out.push('&'),
            "lt" => out.push('<'),
            "gt" => out.push('>'),
            "quot" => out.push('"'),
            "apos" => out.push('\''),
            _ if ent.starts_with("#x") || ent.starts_with("#X") => {
                let cp = u32::from_str_radix(&ent[2..], 16).map_err(|_| {
                    RobotXmlError::MalformedXml {
                        path: label.to_string(),
                        detail: format!("invalid hex char ref '&{ent};'"),
                    }
                })?;
                let ch = char::from_u32(cp).ok_or_else(|| RobotXmlError::MalformedXml {
                    path: label.to_string(),
                    detail: format!("invalid unicode scalar '&{ent};'"),
                })?;
                out.push(ch);
            }
            _ if ent.starts_with('#') => {
                let cp = ent[1..]
                    .parse::<u32>()
                    .map_err(|_| RobotXmlError::MalformedXml {
                        path: label.to_string(),
                        detail: format!("invalid decimal char ref '&{ent};'"),
                    })?;
                let ch = char::from_u32(cp).ok_or_else(|| RobotXmlError::MalformedXml {
                    path: label.to_string(),
                    detail: format!("invalid unicode scalar '&{ent};'"),
                })?;
                out.push(ch);
            }
            other => {
                return Err(RobotXmlError::ForbiddenDeclaration {
                    path: label.to_string(),
                    kind: format!("custom XML entity '&{other};'"),
                });
            }
        }
        rest = &after[semi + 1..];
    }
    out.push_str(rest);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    const TINY_OBJ: &str = "\
v 0 0 0
v 0.1 0 0
v 0 0.1 0
v 0 0 0.1
f 1 3 2
f 1 2 4
f 2 3 4
f 3 1 4
";

    #[test]
    fn robot_xml_blocks_doctype_entity_and_nested_host_escapes() {
        let base = std::env::temp_dir().join(format!("actua-robot-xml-sec-{}", std::process::id()));
        let _ = fs::remove_dir_all(&base);
        let root = base.join("root");
        let outside = base.join("outside");
        fs::create_dir_all(&root).unwrap();
        fs::create_dir_all(&outside).unwrap();
        fs::write(outside.join("secret.xml"), "<mujoco><worldbody/></mujoco>").unwrap();
        fs::write(outside.join("mug.obj"), TINY_OBJ).unwrap();

        let roots = vec![root.clone()];

        // 1. <!DOCTYPE ...> rejected
        let doctype_xml = root.join("doctype.xml");
        fs::write(
            &doctype_xml,
            "<!DOCTYPE foo [ <!ENTITY xxe SYSTEM \"file:///etc/passwd\"> ]><mujoco/>",
        )
        .unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&doctype_xml, &roots),
            Err(RobotXmlError::ForbiddenDeclaration { .. })
        ));

        // 2. <!ENTITY ...> rejected (mixed case)
        let entity_xml = root.join("entity.xml");
        fs::write(&entity_xml, "<!eNtItY x \"y\"><mujoco/>").unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&entity_xml, &roots),
            Err(RobotXmlError::ForbiddenDeclaration { .. })
        ));

        // 3. Nested <include file="/etc/passwd"/> rejected
        let inc_passwd = root.join("inc_passwd.xml");
        fs::write(
            &inc_passwd,
            "<mujoco><include file=\"/etc/passwd\"/></mujoco>",
        )
        .unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&inc_passwd, &roots),
            Err(RobotXmlError::SandboxViolation { .. })
        ));

        // 4. Numeric character reference obfuscation <include file="&#47;etc&#47;passwd"/> rejected
        let inc_charref = root.join("inc_charref.xml");
        fs::write(
            &inc_charref,
            "<mujoco><include file=\"&#47;etc&#47;passwd\"/></mujoco>",
        )
        .unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&inc_charref, &roots),
            Err(RobotXmlError::SandboxViolation { .. })
        ));

        // 5. Nested <include file="/outside/secret.xml"/> rejected
        let inc_out = root.join("inc_out.xml");
        fs::write(
            &inc_out,
            format!(
                "<mujoco><include file=\"{}\"/></mujoco>",
                outside.join("secret.xml").display()
            ),
        )
        .unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&inc_out, &roots),
            Err(RobotXmlError::SandboxViolation { .. })
        ));

        // 6. Nested <mesh filename="/outside/mug.obj"/> rejected
        let mesh_out = root.join("mesh_out.urdf");
        fs::write(
            &mesh_out,
            format!(
                "<robot name=\"r\"><link name=\"l\"><visual><geometry><mesh filename=\"{}\"/></geometry></visual></link></robot>",
                outside.join("mug.obj").display()
            ),
        )
        .unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&mesh_out, &roots),
            Err(RobotXmlError::SandboxViolation { .. })
        ));

        // 7. file:// and package:// escaping URIs rejected
        let file_uri = root.join("file_uri.urdf");
        fs::write(
            &file_uri,
            format!(
                "<robot name=\"r\"><link name=\"l\"><visual><geometry><mesh filename=\"file://{}\"/></geometry></visual></link></robot>",
                outside.join("mug.obj").display()
            ),
        )
        .unwrap();
        assert!(load_and_sanitize_robot_xml(&file_uri, &roots).is_err());

        let pkg_uri = root.join("pkg_uri.urdf");
        fs::write(
            &pkg_uri,
            "<robot name=\"r\"><link name=\"l\"><visual><geometry><mesh filename=\"package://evil/../outside/mug.obj\"/></geometry></visual></link></robot>",
        )
        .unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&pkg_uri, &roots),
            Err(RobotXmlError::UnsupportedUri { .. })
        ));

        // 8. <compiler meshdir="/outside"/> rejected
        let comp_out = root.join("comp_out.xml");
        fs::write(
            &comp_out,
            format!(
                "<mujoco><compiler meshdir=\"{}\"/><worldbody/></mujoco>",
                outside.display()
            ),
        )
        .unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&comp_out, &roots),
            Err(RobotXmlError::SandboxViolation { .. })
        ));

        // 9. Symlink escape inside nested <mesh> rejected
        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(outside.join("mug.obj"), root.join("evil_link.obj"))
                .unwrap();
            let sym_mesh = root.join("sym_mesh.xml");
            fs::write(
                &sym_mesh,
                "<mujoco><asset><mesh name=\"m\" file=\"evil_link.obj\"/></asset><worldbody/></mujoco>",
            )
            .unwrap();
            assert!(matches!(
                load_and_sanitize_robot_xml(&sym_mesh, &roots),
                Err(RobotXmlError::SandboxViolation { .. })
            ));
        }

        // 10. Include cycle rejected
        let cyc_a = root.join("cyc_a.xml");
        let cyc_b = root.join("cyc_b.xml");
        fs::write(&cyc_a, "<mujoco><include file=\"cyc_b.xml\"/></mujoco>").unwrap();
        fs::write(&cyc_b, "<mujoco><include file=\"cyc_a.xml\"/></mujoco>").unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&cyc_a, &roots),
            Err(RobotXmlError::IncludeCycle { .. })
        ));

        // 11. P2-1: directory path, non-UTF-8 file, and >16 MiB file rejected cleanly
        let subdir = root.join("a_dir");
        fs::create_dir_all(&subdir).unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&subdir, &roots),
            Err(RobotXmlError::NotAFile(_))
        ));

        let bad_utf8 = root.join("bad_utf8.xml");
        fs::write(&bad_utf8, [0xFFu8, 0xFE, 0x00, 0x80]).unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&bad_utf8, &roots),
            Err(RobotXmlError::InvalidUtf8 { .. })
        ));

        let huge_xml = root.join("huge.xml");
        {
            let f = fs::File::create(&huge_xml).unwrap();
            f.set_len((MAX_ROBOT_XML_FILE_BYTES as u64) + 1).unwrap();
        }
        assert!(matches!(
            load_and_sanitize_robot_xml(&huge_xml, &roots),
            Err(RobotXmlError::TooLarge { .. })
        ));

        // 12. Valid nested <include> + <mesh> strictly inside --root preloaded cleanly into VFS
        fs::create_dir_all(root.join("meshes")).unwrap();
        fs::write(root.join("meshes/part.obj"), TINY_OBJ).unwrap();
        fs::write(
            root.join("sub_assets.xml"),
            "<mujocoinclude><asset><mesh name=\"p\" file=\"part.obj\"/></asset></mujocoinclude>",
        )
        .unwrap();
        let valid_xml = root.join("valid_robot.xml");
        fs::write(
            &valid_xml,
            "<mujoco><compiler meshdir=\"meshes\" angle=\"radian\"/><include file=\"sub_assets.xml\"/><worldbody><body name=\"b\"><geom type=\"mesh\" mesh=\"p\"/></body></worldbody></mujoco>",
        )
        .unwrap();
        // Note: sub_assets.xml sits in root/ and doesn't define its own meshdir, so put sub_assets mesh path relative to root/
        fs::write(
            root.join("sub_assets.xml"),
            "<mujocoinclude><asset><mesh name=\"p\" file=\"meshes/part.obj\"/></asset></mujocoinclude>",
        )
        .unwrap();
        let sanitized = load_and_sanitize_robot_xml(&valid_xml, &roots).unwrap();
        assert!(!sanitized.xml_content.contains("meshdir="));
        assert!(!sanitized.xml_content.contains("sub_assets.xml"));
        assert_eq!(sanitized.vfs_assets.len(), 2);
        assert!(verify_sanitized_xml(&sanitized.xml_content, &sanitized.vfs_assets).is_ok());

        // 13. Windows drive-relative paths (`C:foo`, `d:bar/baz`) rejected in <compiler> and nested assets
        let comp_drive_rel = root.join("comp_drive_rel.xml");
        fs::write(
            &comp_drive_rel,
            "<mujoco><compiler meshdir=\"C:meshes\"/><worldbody/></mujoco>",
        )
        .unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&comp_drive_rel, &roots),
            Err(RobotXmlError::SandboxViolation { .. })
        ));

        let mesh_drive_rel = root.join("mesh_drive_rel.xml");
        fs::write(
            &mesh_drive_rel,
            "<mujoco><asset><mesh name=\"m\" file=\"d:bar/baz.obj\"/></asset><worldbody/></mujoco>",
        )
        .unwrap();
        assert!(matches!(
            load_and_sanitize_robot_xml(&mesh_drive_rel, &roots),
            Err(RobotXmlError::SandboxViolation { .. })
        ));

        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn urdf_with_mujoco_block_lacking_compiler_tag_injects_compiler_defaults() {
        let base = std::env::temp_dir().join(format!(
            "actua-urdf-mujoco-no-compiler-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&base);
        fs::create_dir_all(&base).unwrap();

        let urdf_open = base.join("with_mujoco_block.urdf");
        fs::write(
            &urdf_open,
            r#"<robot name="demo">
  <mujoco>
    <option gravity="0 0 -9.81"/>
  </mujoco>
  <link name="base_link"/>
</robot>"#,
        )
        .unwrap();
        let san_open =
            load_and_sanitize_robot_xml(&urdf_open, std::slice::from_ref(&base)).unwrap();
        assert!(
            san_open.xml_content.contains(
                r#"<compiler strippath="false" discardvisual="false" fusestatic="false" balanceinertia="true"/>"#
            ),
            "expected <compiler .../> injected inside <mujoco>, got:\n{}",
            san_open.xml_content
        );
        assert!(san_open
            .xml_content
            .contains(r#"<option gravity="0 0 -9.81"/>"#));

        let urdf_self = base.join("with_self_closing_mujoco.urdf");
        fs::write(
            &urdf_self,
            r#"<robot name="demo"><mujoco/><link name="base_link"/></robot>"#,
        )
        .unwrap();
        let san_self =
            load_and_sanitize_robot_xml(&urdf_self, std::slice::from_ref(&base)).unwrap();
        assert!(
            san_self.xml_content.contains(
                r#"<mujoco><compiler strippath="false" discardvisual="false" fusestatic="false" balanceinertia="true"/></mujoco>"#
            ),
            "expected self-closing <mujoco/> expanded with <compiler .../>, got:\n{}",
            san_self.xml_content
        );

        let _ = fs::remove_dir_all(&base);
    }
}
