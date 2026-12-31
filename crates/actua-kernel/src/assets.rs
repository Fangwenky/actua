// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Asset pipeline: STL (binary & ASCII), OBJ, and GLB mesh import, manifold analysis,
//! exact signed tetrahedral volume/CoM/3x3 inertia tensor integration, pure-Rust
//! Apache-2.0 convex hull & convex decomposition, and `.actua-cache/` SHA-256 caching.

use crate::types::{
    ColliderMode, ColliderSpec, ConvexHullMesh, MassProperties, MeshAnalysis, TriangleMesh,
};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::io::Cursor;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use thiserror::Error;

/// Upper bound on vertices accepted by mesh parsers to prevent crafted OOM allocations.
pub const MAX_MESH_VERTICES: usize = 2_000_000;
/// Upper bound on triangles accepted by mesh parsers to prevent crafted OOM allocations.
pub const MAX_MESH_TRIANGLES: usize = 4_000_000;

static CACHE_TMP_SEQ: AtomicU64 = AtomicU64::new(0);

#[derive(Debug, Error)]
pub enum AssetError {
    #[error("I/O error reading asset '{path}': {source}")]
    Io {
        path: String,
        source: std::io::Error,
    },
    #[error("unsupported mesh format: {0}")]
    UnsupportedFormat(String),
    #[error("mesh parse error: {0}")]
    Parse(String),
    #[error("mesh is empty or degenerate: {0}")]
    Degenerate(String),
}

/// Supported external mesh formats for Scenario B/C.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MeshFormat {
    Stl,
    Obj,
    Glb,
}

impl MeshFormat {
    pub fn from_path(path: &Path) -> Result<Self, AssetError> {
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .map(|e| e.to_ascii_lowercase())
            .unwrap_or_default();
        match ext.as_str() {
            "stl" => Ok(MeshFormat::Stl),
            "obj" => Ok(MeshFormat::Obj),
            "glb" => Ok(MeshFormat::Glb),
            other => Err(AssetError::UnsupportedFormat(other.to_string())),
        }
    }
}

/// Load a mesh file (STL binary/ASCII, OBJ, or GLB) and apply `unit_scale` (e.g. `0.001` for `mm`).
pub fn load_mesh_file(path: &Path, unit_scale: f64) -> Result<TriangleMesh, AssetError> {
    let format = MeshFormat::from_path(path)?;
    let bytes = fs::read(path).map_err(|source| AssetError::Io {
        path: path.display().to_string(),
        source,
    })?;
    load_mesh_bytes(&bytes, format, unit_scale)
}

/// Parse mesh bytes in STL (binary or ASCII), OBJ, or GLB format and scale to meters.
pub fn load_mesh_bytes(
    bytes: &[u8],
    format: MeshFormat,
    unit_scale: f64,
) -> Result<TriangleMesh, AssetError> {
    let mut mesh = match format {
        MeshFormat::Stl => parse_stl(bytes)?,
        MeshFormat::Obj => parse_obj(bytes)?,
        MeshFormat::Glb => parse_glb(bytes)?,
    };
    if (unit_scale - 1.0).abs() > f64::EPSILON {
        for v in &mut mesh.vertices {
            v[0] *= unit_scale;
            v[1] *= unit_scale;
            v[2] *= unit_scale;
        }
    }
    Ok(mesh)
}

fn parse_stl(bytes: &[u8]) -> Result<TriangleMesh, AssetError> {
    let mut cursor = Cursor::new(bytes);
    let indexed = stl_io::read_stl(&mut cursor)
        .map_err(|e| AssetError::Parse(format!("STL decode failed: {e}")))?;
    if indexed.vertices.len() > MAX_MESH_VERTICES {
        return Err(AssetError::Parse(format!(
            "STL vertex count {} exceeds limit {}",
            indexed.vertices.len(),
            MAX_MESH_VERTICES
        )));
    }
    if indexed.faces.len() > MAX_MESH_TRIANGLES {
        return Err(AssetError::Parse(format!(
            "STL triangle count {} exceeds limit {}",
            indexed.faces.len(),
            MAX_MESH_TRIANGLES
        )));
    }
    let vert_count = indexed.vertices.len();
    let vertices: Vec<[f64; 3]> = indexed
        .vertices
        .iter()
        .map(|v| [v[0] as f64, v[1] as f64, v[2] as f64])
        .collect();
    let mut triangles = Vec::with_capacity(indexed.faces.len());
    for f in &indexed.faces {
        if f.vertices[0] >= vert_count || f.vertices[1] >= vert_count || f.vertices[2] >= vert_count
        {
            return Err(AssetError::Parse(format!(
                "STL face index {:?} out of bounds for {} vertices",
                f.vertices, vert_count
            )));
        }
        let i0 = u32::try_from(f.vertices[0])
            .map_err(|_| AssetError::Parse("STL vertex index exceeds u32".into()))?;
        let i1 = u32::try_from(f.vertices[1])
            .map_err(|_| AssetError::Parse("STL vertex index exceeds u32".into()))?;
        let i2 = u32::try_from(f.vertices[2])
            .map_err(|_| AssetError::Parse("STL vertex index exceeds u32".into()))?;
        triangles.push([i0, i1, i2]);
    }
    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

fn parse_obj(bytes: &[u8]) -> Result<TriangleMesh, AssetError> {
    let mut reader = Cursor::new(bytes);
    let load_opts = tobj::LoadOptions {
        triangulate: true,
        single_index: true,
        ..Default::default()
    };
    let (models, _materials) = tobj::load_obj_buf(&mut reader, &load_opts, |_| {
        Ok((Vec::new(), Default::default()))
    })
    .map_err(|e| AssetError::Parse(format!("OBJ decode failed: {e}")))?;

    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    for model in models {
        let pos = &model.mesh.positions;
        if pos.len() % 3 != 0 {
            return Err(AssetError::Parse(
                "OBJ positions array length is not a multiple of 3".to_string(),
            ));
        }
        let local_verts = pos.len() / 3;
        let new_total_verts = vertices
            .len()
            .checked_add(local_verts)
            .ok_or_else(|| AssetError::Parse("OBJ vertex count overflow".to_string()))?;
        if new_total_verts > MAX_MESH_VERTICES {
            return Err(AssetError::Parse(format!(
                "OBJ vertex count {} exceeds limit {}",
                new_total_verts, MAX_MESH_VERTICES
            )));
        }
        let local_tris = model.mesh.indices.len() / 3;
        let new_total_tris = triangles
            .len()
            .checked_add(local_tris)
            .ok_or_else(|| AssetError::Parse("OBJ triangle count overflow".to_string()))?;
        if new_total_tris > MAX_MESH_TRIANGLES {
            return Err(AssetError::Parse(format!(
                "OBJ triangle count {} exceeds limit {}",
                new_total_tris, MAX_MESH_TRIANGLES
            )));
        }
        let base = u32::try_from(vertices.len())
            .map_err(|_| AssetError::Parse("OBJ base vertex index overflow".to_string()))?;
        let local_verts_u32 = u32::try_from(local_verts)
            .map_err(|_| AssetError::Parse("OBJ local vertex count overflow".to_string()))?;

        for chunk in pos.chunks_exact(3) {
            vertices.push([chunk[0] as f64, chunk[1] as f64, chunk[2] as f64]);
        }
        for tri in model.mesh.indices.chunks_exact(3) {
            if tri[0] >= local_verts_u32 || tri[1] >= local_verts_u32 || tri[2] >= local_verts_u32 {
                return Err(AssetError::Parse(format!(
                    "OBJ face index {:?} out of bounds for {} local vertices",
                    tri, local_verts_u32
                )));
            }
            let i0 = base
                .checked_add(tri[0])
                .ok_or_else(|| AssetError::Parse("OBJ triangle index overflow".to_string()))?;
            let i1 = base
                .checked_add(tri[1])
                .ok_or_else(|| AssetError::Parse("OBJ triangle index overflow".to_string()))?;
            let i2 = base
                .checked_add(tri[2])
                .ok_or_else(|| AssetError::Parse("OBJ triangle index overflow".to_string()))?;
            triangles.push([i0, i1, i2]);
        }
    }
    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

fn parse_glb(bytes: &[u8]) -> Result<TriangleMesh, AssetError> {
    let glb = gltf::Glb::from_slice(bytes)
        .map_err(|e| AssetError::Parse(format!("GLB container decode failed: {e}")))?;
    let doc = gltf::Document::from_json(
        gltf::json::Root::from_slice(&glb.json)
            .map_err(|e| AssetError::Parse(format!("GLB JSON parse failed: {e}")))?,
    )
    .map_err(|e| AssetError::Parse(format!("GLB document validation failed: {e}")))?;
    let bin = glb
        .bin
        .as_deref()
        .ok_or_else(|| AssetError::Parse("GLB missing embedded BIN buffer".to_string()))?;

    let mut vertices = Vec::new();
    let mut triangles = Vec::new();

    for mesh in doc.meshes() {
        for prim in mesh.primitives() {
            if prim.mode() != gltf::mesh::Mode::Triangles {
                return Err(AssetError::Parse(format!(
                    "unsupported GLB primitive mode {:?}; expected Triangles",
                    prim.mode()
                )));
            }
            let Some(pos_acc) = prim.get(&gltf::Semantic::Positions) else {
                continue;
            };
            let acc_vert_count = pos_acc.count();
            let new_total_verts = vertices
                .len()
                .checked_add(acc_vert_count)
                .ok_or_else(|| AssetError::Parse("GLB vertex count overflow".to_string()))?;
            if new_total_verts > MAX_MESH_VERTICES {
                return Err(AssetError::Parse(format!(
                    "GLB vertex count {} exceeds limit {}",
                    new_total_verts, MAX_MESH_VERTICES
                )));
            }
            if let Some(idx_acc) = prim.indices() {
                let acc_tri_count = idx_acc.count() / 3;
                let new_total_tris = triangles
                    .len()
                    .checked_add(acc_tri_count)
                    .ok_or_else(|| AssetError::Parse("GLB triangle count overflow".to_string()))?;
                if new_total_tris > MAX_MESH_TRIANGLES {
                    return Err(AssetError::Parse(format!(
                        "GLB triangle count {} exceeds limit {}",
                        new_total_tris, MAX_MESH_TRIANGLES
                    )));
                }
            } else {
                let acc_tri_count = acc_vert_count / 3;
                let new_total_tris = triangles
                    .len()
                    .checked_add(acc_tri_count)
                    .ok_or_else(|| AssetError::Parse("GLB triangle count overflow".to_string()))?;
                if new_total_tris > MAX_MESH_TRIANGLES {
                    return Err(AssetError::Parse(format!(
                        "GLB triangle count {} exceeds limit {}",
                        new_total_tris, MAX_MESH_TRIANGLES
                    )));
                }
            }

            let reader = prim.reader(|buf| match buf.source() {
                gltf::buffer::Source::Bin => Some(bin),
                _ => None,
            });
            let Some(positions) = reader.read_positions() else {
                continue;
            };
            let base = u32::try_from(vertices.len())
                .map_err(|_| AssetError::Parse("GLB base vertex index overflow".to_string()))?;
            let mut local_count = 0u32;
            for p in positions {
                if vertices.len() >= MAX_MESH_VERTICES {
                    return Err(AssetError::Parse(format!(
                        "GLB vertex count exceeds limit {}",
                        MAX_MESH_VERTICES
                    )));
                }
                vertices.push([p[0] as f64, p[1] as f64, p[2] as f64]);
                local_count = local_count
                    .checked_add(1)
                    .ok_or_else(|| AssetError::Parse("GLB local vertex overflow".to_string()))?;
            }
            if let Some(indices) = reader.read_indices() {
                let mut iter = indices.into_u32();
                while let (Some(a), Some(b), Some(c)) = (iter.next(), iter.next(), iter.next()) {
                    if a >= local_count || b >= local_count || c >= local_count {
                        return Err(AssetError::Parse(format!(
                            "GLB triangle index [{a}, {b}, {c}] out of bounds for {local_count} local vertices"
                        )));
                    }
                    if triangles.len() >= MAX_MESH_TRIANGLES {
                        return Err(AssetError::Parse(format!(
                            "GLB triangle count exceeds limit {}",
                            MAX_MESH_TRIANGLES
                        )));
                    }
                    let i0 = base.checked_add(a).ok_or_else(|| {
                        AssetError::Parse("GLB triangle index overflow".to_string())
                    })?;
                    let i1 = base.checked_add(b).ok_or_else(|| {
                        AssetError::Parse("GLB triangle index overflow".to_string())
                    })?;
                    let i2 = base.checked_add(c).ok_or_else(|| {
                        AssetError::Parse("GLB triangle index overflow".to_string())
                    })?;
                    triangles.push([i0, i1, i2]);
                }
            } else {
                let mut i = 0u32;
                while let Some(i2_local) = i.checked_add(2) {
                    if i2_local >= local_count {
                        break;
                    }
                    if triangles.len() >= MAX_MESH_TRIANGLES {
                        return Err(AssetError::Parse(format!(
                            "GLB triangle count exceeds limit {}",
                            MAX_MESH_TRIANGLES
                        )));
                    }
                    let i0 = base.checked_add(i).ok_or_else(|| {
                        AssetError::Parse("GLB triangle index overflow".to_string())
                    })?;
                    let i1 = base.checked_add(i + 1).ok_or_else(|| {
                        AssetError::Parse("GLB triangle index overflow".to_string())
                    })?;
                    let i2 = base.checked_add(i2_local).ok_or_else(|| {
                        AssetError::Parse("GLB triangle index overflow".to_string())
                    })?;
                    triangles.push([i0, i1, i2]);
                    i = match i.checked_add(3) {
                        Some(next) => next,
                        None => break,
                    };
                }
            }
        }
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Exact signed tetrahedral volume, center of mass, and 3x3 inertia tensor integration.
///
/// Uses Tonon/Eberly exact closed-form integration over signed tetrahedra shifted to
/// the computed center of mass for high numerical accuracy.
pub fn compute_mass_properties(
    mesh: &TriangleMesh,
    density_kg_m3: f64,
    mass_override: Option<f64>,
) -> MassProperties {
    if mesh.vertices.is_empty() || mesh.triangles.is_empty() {
        return MassProperties {
            volume_m3: 0.0,
            mass_kg: 0.0,
            com: [0.0; 3],
            inertia_com: [[0.0; 3]; 3],
            principal_inertia: [0.0; 3],
            is_valid: false,
        };
    }

    let mut signed_vol = 0.0;
    let mut com_acc = DVec3::ZERO;

    for &[i0, i1, i2] in &mesh.triangles {
        let Some(&p0) = mesh.vertices.get(i0 as usize) else {
            continue;
        };
        let Some(&p1) = mesh.vertices.get(i1 as usize) else {
            continue;
        };
        let Some(&p2) = mesh.vertices.get(i2 as usize) else {
            continue;
        };
        let v0 = DVec3::from_array(p0);
        let v1 = DVec3::from_array(p1);
        let v2 = DVec3::from_array(p2);
        let dv = v0.dot(v1.cross(v2)) / 6.0;
        signed_vol += dv;
        com_acc += dv * (v0 + v1 + v2);
    }

    let sign = if signed_vol < 0.0 { -1.0 } else { 1.0 };
    let volume = signed_vol.abs();
    if !volume.is_finite() || volume <= 1e-15 {
        return MassProperties {
            volume_m3: 0.0,
            mass_kg: 0.0,
            com: [0.0; 3],
            inertia_com: [[0.0; 3]; 3],
            principal_inertia: [0.0; 3],
            is_valid: false,
        };
    }

    let com = (com_acc / (4.0 * signed_vol)).to_array();
    let com_v = DVec3::from_array(com);

    // Second pass: exact covariance matrix C_ab = \int (x_a - c_a)(x_b - c_b) dV
    let mut cov = [[0.0f64; 3]; 3];
    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0 as usize),
            mesh.vertices.get(i1 as usize),
            mesh.vertices.get(i2 as usize),
        ) else {
            continue;
        };
        let p0 = DVec3::from_array(a) - com_v;
        let p1 = DVec3::from_array(b) - com_v;
        let p2 = DVec3::from_array(c) - com_v;
        let dv = sign * p0.dot(p1.cross(p2)) / 6.0;
        let q = [p0.to_array(), p1.to_array(), p2.to_array()];
        let w = dv / 20.0;
        for r in 0..3 {
            for col in r..3 {
                let term = 2.0 * (q[0][r] * q[0][col] + q[1][r] * q[1][col] + q[2][r] * q[2][col])
                    + q[0][r] * q[1][col]
                    + q[1][r] * q[0][col]
                    + q[0][r] * q[2][col]
                    + q[2][r] * q[0][col]
                    + q[1][r] * q[2][col]
                    + q[2][r] * q[1][col];
                cov[r][col] += w * term;
            }
        }
    }
    cov[1][0] = cov[0][1];
    cov[2][0] = cov[0][2];
    cov[2][1] = cov[1][2];

    let mass = mass_override.unwrap_or(volume * density_kg_m3);
    let rho = if mass > 0.0 { mass / volume } else { 0.0 };

    let inertia_com = [
        [
            rho * (cov[1][1] + cov[2][2]),
            -rho * cov[0][1],
            -rho * cov[0][2],
        ],
        [
            -rho * cov[0][1],
            rho * (cov[0][0] + cov[2][2]),
            -rho * cov[1][2],
        ],
        [
            -rho * cov[0][2],
            -rho * cov[1][2],
            rho * (cov[0][0] + cov[1][1]),
        ],
    ];

    let principal = symmetric_3x3_eigenvalues(inertia_com);
    let is_valid =
        mass.is_finite() && mass > 0.0 && crate::lint::is_valid_principal_inertia(principal);

    MassProperties {
        volume_m3: volume,
        mass_kg: mass,
        com,
        inertia_com,
        principal_inertia: principal,
        is_valid,
    }
}

/// Jacobi eigenvalue solver for a 3x3 symmetric matrix (returns sorted ascending eigenvalues).
pub fn symmetric_3x3_eigenvalues(mut a: [[f64; 3]; 3]) -> [f64; 3] {
    for _ in 0..32 {
        // Find largest off-diagonal element
        let (mut p, mut q) = (0, 1);
        let mut max_off = a[0][1].abs();
        if a[0][2].abs() > max_off {
            max_off = a[0][2].abs();
            p = 0;
            q = 2;
        }
        if a[1][2].abs() > max_off {
            max_off = a[1][2].abs();
            p = 1;
            q = 2;
        }
        if max_off < 1e-15 {
            break;
        }
        let app = a[p][p];
        let aqq = a[q][q];
        let apq = a[p][q];
        let tau = (aqq - app) / (2.0 * apq);
        let t = if tau >= 0.0 {
            1.0 / (tau + (1.0 + tau * tau).sqrt())
        } else {
            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;

        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;

        for r in 0..3 {
            if r != p && r != q {
                let arp = a[r][p];
                let arq = a[r][q];
                a[r][p] = c * arp - s * arq;
                a[p][r] = a[r][p];
                a[r][q] = s * arp + c * arq;
                a[q][r] = a[r][q];
            }
        }
    }
    let mut vals = [a[0][0], a[1][1], a[2][2]];
    vals.sort_by(|x, y| x.total_cmp(y));
    vals
}

/// Inspect mesh topology for open boundary edges, non-manifold edges, and non-finite coordinates.
pub fn analyze_manifold(mesh: &TriangleMesh) -> (usize, usize, bool) {
    let has_non_finite = mesh
        .vertices
        .iter()
        .any(|v| !v[0].is_finite() || !v[1].is_finite() || !v[2].is_finite());

    let mut edge_counts: HashMap<(u32, u32), usize> = HashMap::new();
    for &[a, b, c] in &mesh.triangles {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            if u == v {
                continue;
            }
            let key = if u < v { (u, v) } else { (v, u) };
            *edge_counts.entry(key).or_insert(0) += 1;
        }
    }
    let mut open_edges = 0usize;
    let mut non_manifold = 0usize;
    for &cnt in edge_counts.values() {
        if cnt == 1 {
            open_edges += 1;
        } else if cnt > 2 {
            non_manifold += 1;
        }
    }
    (open_edges, non_manifold, has_non_finite)
}

/// Weld near-coincident vertices, remove degenerate triangles, and orient outward if negative volume.
pub fn repair_mesh(mesh: &TriangleMesh) -> TriangleMesh {
    let quant = 1e6_f64; // 1 micrometer weld tolerance
    let mut vert_map: HashMap<(i64, i64, i64), u32> = HashMap::new();
    let mut new_verts: Vec<[f64; 3]> = Vec::new();
    let mut remap: Vec<u32> = Vec::with_capacity(mesh.vertices.len());

    for &v in &mesh.vertices {
        if !v.iter().all(|c| c.is_finite()) {
            remap.push(u32::MAX);
            continue;
        }
        let key = (
            (v[0] * quant).round() as i64,
            (v[1] * quant).round() as i64,
            (v[2] * quant).round() as i64,
        );
        let idx = *vert_map.entry(key).or_insert_with(|| {
            let id = new_verts.len() as u32;
            new_verts.push(v);
            id
        });
        remap.push(idx);
    }

    let mut new_tris: Vec<[u32; 3]> = Vec::new();
    let mut signed_vol = 0.0;
    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            remap.get(i0 as usize),
            remap.get(i1 as usize),
            remap.get(i2 as usize),
        ) else {
            continue;
        };
        if a == u32::MAX || b == u32::MAX || c == u32::MAX || a == b || b == c || c == a {
            continue;
        }
        let v0 = DVec3::from_array(new_verts[a as usize]);
        let v1 = DVec3::from_array(new_verts[b as usize]);
        let v2 = DVec3::from_array(new_verts[c as usize]);
        let cross = (v1 - v0).cross(v2 - v0);
        if cross.length_squared() <= 1e-24 {
            continue;
        }
        signed_vol += v0.dot(v1.cross(v2)) / 6.0;
        new_tris.push([a, b, c]);
    }

    if signed_vol < 0.0 {
        for t in &mut new_tris {
            t.swap(1, 2);
        }
    }

    TriangleMesh {
        vertices: new_verts,
        triangles: new_tris,
    }
}

/// Compute a 3D convex hull using deterministic incremental beneath-beyond construction.
pub fn compute_convex_hull(points: &[[f64; 3]]) -> Option<ConvexHullMesh> {
    // Deduplicate finite points deterministically
    let mut unique: Vec<DVec3> = Vec::new();
    let mut seen: BTreeMap<(i64, i64, i64), ()> = BTreeMap::new();
    for &p in points {
        if !p.iter().all(|c| c.is_finite()) {
            continue;
        }
        let key = (
            (p[0] * 1e6).round() as i64,
            (p[1] * 1e6).round() as i64,
            (p[2] * 1e6).round() as i64,
        );
        if seen.insert(key, ()).is_none() {
            unique.push(DVec3::from_array(p));
        }
    }
    if unique.len() < 4 {
        return None;
    }

    // 1. Find extreme pair along X (tie-breaking on Y/Z)
    let mut min_i = 0usize;
    let mut max_i = 0usize;
    for (i, p) in unique.iter().enumerate() {
        if (p.x, p.y, p.z) < (unique[min_i].x, unique[min_i].y, unique[min_i].z) {
            min_i = i;
        }
        if (p.x, p.y, p.z) > (unique[max_i].x, unique[max_i].y, unique[max_i].z) {
            max_i = i;
        }
    }
    if min_i == max_i {
        return None;
    }

    // 2. Find point farthest from line (min_i, max_i)
    let line_dir = unique[max_i] - unique[min_i];
    let mut p2_i = None;
    let mut best_line_d2 = 1e-18;
    for (i, &p) in unique.iter().enumerate() {
        if i == min_i || i == max_i {
            continue;
        }
        let d2 = (p - unique[min_i]).cross(line_dir).length_squared();
        if d2 > best_line_d2 {
            best_line_d2 = d2;
            p2_i = Some(i);
        }
    }
    let p2_i = p2_i?;

    // 3. Find point farthest from plane (min_i, max_i, p2_i)
    let base_normal = (unique[max_i] - unique[min_i])
        .cross(unique[p2_i] - unique[min_i])
        .normalize();
    let mut p3_i = None;
    let mut best_plane_d = 1e-10;
    for (i, &p) in unique.iter().enumerate() {
        if i == min_i || i == max_i || i == p2_i {
            continue;
        }
        let d = (p - unique[min_i]).dot(base_normal).abs();
        if d > best_plane_d {
            best_plane_d = d;
            p3_i = Some(i);
        }
    }
    let p3_i = p3_i?;

    let scale = unique.iter().map(|p| p.length()).fold(1.0f64, f64::max);
    let eps = 1e-9 * scale;

    // Build initial outward-oriented tetrahedron
    let mut faces: Vec<[usize; 3]> = vec![
        [min_i, max_i, p2_i],
        [min_i, max_i, p3_i],
        [min_i, p2_i, p3_i],
        [max_i, p2_i, p3_i],
    ];
    let center = (unique[min_i] + unique[max_i] + unique[p2_i] + unique[p3_i]) * 0.25;
    for f in &mut faces {
        let n = (unique[f[1]] - unique[f[0]]).cross(unique[f[2]] - unique[f[0]]);
        if n.dot(unique[f[0]] - center) < 0.0 {
            f.swap(1, 2);
        }
    }

    // 4. Incremental insertion
    for idx in 0..unique.len() {
        if idx == min_i || idx == max_i || idx == p2_i || idx == p3_i {
            continue;
        }
        let pt = unique[idx];
        let mut visible = Vec::new();
        let mut kept = Vec::with_capacity(faces.len());

        for &f in &faces {
            let a = unique[f[0]];
            let n = (unique[f[1]] - a).cross(unique[f[2]] - a);
            let n_len = n.length();
            if n_len > 1e-18 && (pt - a).dot(n / n_len) > eps {
                visible.push(f);
            } else {
                kept.push(f);
            }
        }

        if visible.is_empty() {
            continue;
        }

        // Horizon edges are directed edges (u, v) whose reverse (v, u) is NOT in visible faces.
        // Use BTreeMap for 100% deterministic face ordering across runs.
        let mut directed_edges: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for f in &visible {
            for (u, v) in [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])] {
                *directed_edges.entry((u, v)).or_insert(0) += 1;
            }
        }
        for &(u, v) in directed_edges.keys() {
            if !directed_edges.contains_key(&(v, u)) {
                let mut nf = [u, v, idx];
                let n = (unique[nf[1]] - unique[nf[0]]).cross(unique[nf[2]] - unique[nf[0]]);
                if n.dot(unique[nf[0]] - center) < 0.0 {
                    nf.swap(1, 2);
                }
                kept.push(nf);
            }
        }
        faces = kept;
    }

    // Compact vertex buffer and compute exact convex hull volume
    let mut old_to_new: HashMap<usize, u32> = HashMap::new();
    let mut out_verts: Vec<[f64; 3]> = Vec::new();
    let mut out_tris: Vec<[u32; 3]> = Vec::with_capacity(faces.len());
    let mut vol = 0.0;

    for f in faces {
        let mut tri = [0u32; 3];
        for (k, &old_idx) in f.iter().enumerate() {
            let new_id = *old_to_new.entry(old_idx).or_insert_with(|| {
                let id = out_verts.len() as u32;
                out_verts.push(unique[old_idx].to_array());
                id
            });
            tri[k] = new_id;
        }
        let v0 = DVec3::from_array(out_verts[tri[0] as usize]);
        let v1 = DVec3::from_array(out_verts[tri[1] as usize]);
        let v2 = DVec3::from_array(out_verts[tri[2] as usize]);
        vol += v0.dot(v1.cross(v2)) / 6.0;
        out_tris.push(tri);
    }

    let vol = vol.abs();
    if vol <= 1e-15 {
        return None;
    }

    Some(ConvexHullMesh {
        vertices: out_verts,
        triangles: out_tris,
        volume: vol,
    })
}

/// Pure-Rust Apache-2.0 approximate convex decomposition (VHACD/CoACD-style recursive plane splitting).
pub fn decompose_convex(mesh: &TriangleMesh, spec: &ColliderSpec) -> Vec<ConvexHullMesh> {
    match spec.mode {
        ColliderMode::Box => {
            if let Some(aabb_hull) = aabb_hull_for_points(&mesh.vertices) {
                return vec![aabb_hull];
            }
            return Vec::new();
        }
        ColliderMode::Hull | ColliderMode::Exact => {
            return compute_convex_hull(&mesh.vertices).into_iter().collect();
        }
        ColliderMode::Coacd | ColliderMode::Vhacd => {}
    }

    let max_hulls = spec.max_hulls.max(1);
    let threshold = spec.threshold.max(0.005);

    struct Part {
        tri_indices: Vec<usize>,
        hull: ConvexHullMesh,
    }

    let Some(root_hull) = compute_convex_hull(&mesh.vertices) else {
        return Vec::new();
    };
    if max_hulls == 1 || mesh.triangles.len() < 8 {
        return vec![root_hull];
    }

    let mesh_props = compute_mass_properties(mesh, 1000.0, None);
    let mesh_vol = mesh_props.volume_m3.max(1e-12);
    if (root_hull.volume - mesh_vol) / mesh_vol <= threshold {
        return vec![root_hull];
    }

    let mut centroids: Vec<[f64; 3]> = Vec::with_capacity(mesh.triangles.len());
    let mut valid_tri_indices: Vec<usize> = Vec::with_capacity(mesh.triangles.len());
    for (ti, &[a, b, c]) in mesh.triangles.iter().enumerate() {
        if let (Some(&va), Some(&vb), Some(&vc)) = (
            mesh.vertices.get(a as usize),
            mesh.vertices.get(b as usize),
            mesh.vertices.get(c as usize),
        ) {
            let centroid = [
                (va[0] + vb[0] + vc[0]) / 3.0,
                (va[1] + vb[1] + vc[1]) / 3.0,
                (va[2] + vb[2] + vc[2]) / 3.0,
            ];
            if centroid.iter().all(|v| v.is_finite()) {
                centroids.push(centroid);
                valid_tri_indices.push(ti);
                continue;
            }
        }
        centroids.push([0.0; 3]);
    }

    if valid_tri_indices.len() < 8 {
        return vec![root_hull];
    }

    let mut parts = vec![Part {
        tri_indices: valid_tri_indices,
        hull: root_hull,
    }];

    while parts.len() < max_hulls {
        // Pick largest-volume part to test for concavity reduction
        let mut best_part_idx = None;
        let mut best_split: Option<(Vec<usize>, ConvexHullMesh, Vec<usize>, ConvexHullMesh)> = None;
        let mut best_gain = 0.0;

        for (p_idx, part) in parts.iter().enumerate() {
            if part.tri_indices.len() < 8 {
                continue;
            }
            for axis in 0..3 {
                let mut coords: Vec<f64> = part
                    .tri_indices
                    .iter()
                    .map(|&ti| centroids[ti][axis])
                    .collect();
                coords.sort_by(|a, b| a.total_cmp(b));
                let n = coords.len();
                for frac in [0.25, 0.5, 0.75] {
                    let pivot_idx = (((n as f64) * frac) as usize).min(n.saturating_sub(1));
                    let pivot = coords[pivot_idx];
                    let mut left = Vec::new();
                    let mut right = Vec::new();
                    for &ti in &part.tri_indices {
                        if centroids[ti][axis] <= pivot {
                            left.push(ti);
                        } else {
                            right.push(ti);
                        }
                    }
                    if left.len() < 4 || right.len() < 4 {
                        continue;
                    }
                    let left_pts = gather_tri_points(mesh, &left);
                    let right_pts = gather_tri_points(mesh, &right);
                    let (Some(hl), Some(hr)) = (
                        compute_convex_hull(&left_pts),
                        compute_convex_hull(&right_pts),
                    ) else {
                        continue;
                    };
                    let gain = part.hull.volume - (hl.volume + hr.volume);
                    if gain > best_gain && gain / part.hull.volume > threshold * 0.5 {
                        best_gain = gain;
                        best_part_idx = Some(p_idx);
                        best_split = Some((left, hl, right, hr));
                    }
                }
            }
        }

        match (best_part_idx, best_split) {
            (Some(idx), Some((left, hl, right, hr))) => {
                parts.swap_remove(idx);
                parts.push(Part {
                    tri_indices: left,
                    hull: hl,
                });
                parts.push(Part {
                    tri_indices: right,
                    hull: hr,
                });
            }
            _ => break,
        }
    }

    parts.into_iter().map(|p| p.hull).collect()
}

fn gather_tri_points(mesh: &TriangleMesh, tri_indices: &[usize]) -> Vec<[f64; 3]> {
    let mut pts = Vec::with_capacity(tri_indices.len() * 3);
    for &ti in tri_indices {
        let Some(&[a, b, c]) = mesh.triangles.get(ti) else {
            continue;
        };
        if let (Some(&va), Some(&vb), Some(&vc)) = (
            mesh.vertices.get(a as usize),
            mesh.vertices.get(b as usize),
            mesh.vertices.get(c as usize),
        ) {
            pts.push(va);
            pts.push(vb);
            pts.push(vc);
        }
    }
    pts
}

fn aabb_hull_for_points(points: &[[f64; 3]]) -> Option<ConvexHullMesh> {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for &p in points {
        if !p.iter().all(|c| c.is_finite()) {
            continue;
        }
        for k in 0..3 {
            min[k] = min[k].min(p[k]);
            max[k] = max[k].max(p[k]);
        }
    }
    if !min[0].is_finite() || (max[0] - min[0]) <= 0.0 {
        return None;
    }
    let corners = [
        [min[0], min[1], min[2]],
        [max[0], min[1], min[2]],
        [max[0], max[1], min[2]],
        [min[0], max[1], min[2]],
        [min[0], min[1], max[2]],
        [max[0], min[1], max[2]],
        [max[0], max[1], max[2]],
        [min[0], max[1], max[2]],
    ];
    compute_convex_hull(&corners)
}

#[derive(Serialize, Deserialize)]
struct CachedHullBits {
    vertices_bits: Vec<[u64; 3]>,
    triangles: Vec<[u32; 3]>,
    volume_bits: u64,
}

#[derive(Serialize, Deserialize)]
struct CachedDecomposition {
    single_hull_volume_bits: u64,
    hulls: Vec<CachedHullBits>,
}

impl From<&ConvexHullMesh> for CachedHullBits {
    fn from(h: &ConvexHullMesh) -> Self {
        Self {
            vertices_bits: h
                .vertices
                .iter()
                .map(|v| [v[0].to_bits(), v[1].to_bits(), v[2].to_bits()])
                .collect(),
            triangles: h.triangles.clone(),
            volume_bits: h.volume.to_bits(),
        }
    }
}

impl From<CachedHullBits> for ConvexHullMesh {
    fn from(c: CachedHullBits) -> Self {
        Self {
            vertices: c
                .vertices_bits
                .into_iter()
                .map(|v| {
                    [
                        f64::from_bits(v[0]),
                        f64::from_bits(v[1]),
                        f64::from_bits(v[2]),
                    ]
                })
                .collect(),
            triangles: c.triangles,
            volume: f64::from_bits(c.volume_bits),
        }
    }
}

/// Content-addressed `.actua-cache/` manager keyed by SHA-256 of mesh geometry & collider params.
pub struct AssetCache {
    root: PathBuf,
}

impl AssetCache {
    pub fn new(root: impl Into<PathBuf>) -> Self {
        Self { root: root.into() }
    }

    pub fn default_workspace_cache() -> Self {
        Self::new(PathBuf::from(".actua-cache"))
    }

    pub fn cache_path(&self, key_hex: &str) -> PathBuf {
        self.root.join("convex").join(format!("{key_hex}.json"))
    }

    /// Analyze a mesh (manifold check, optional repair, exact tetrahedral mass/CoM/inertia,
    /// and cached convex decomposition under `.actua-cache/convex/<sha256>.json`).
    pub fn analyze_and_decompose(
        &self,
        raw_mesh: &TriangleMesh,
        density_kg_m3: f64,
        mass_override: Option<f64>,
        collider: &ColliderSpec,
        auto_repair: bool,
    ) -> MeshAnalysis {
        let (open_edges, non_manifold, has_non_finite) = analyze_manifold(raw_mesh);
        let is_watertight = open_edges == 0 && non_manifold == 0 && !has_non_finite;
        let (mesh, repaired) = if auto_repair && (!is_watertight || has_non_finite) {
            (repair_mesh(raw_mesh), true)
        } else {
            (raw_mesh.clone(), false)
        };

        let mass_props = compute_mass_properties(&mesh, density_kg_m3, mass_override);
        let content_sha256 = compute_mesh_cache_key(&mesh, collider);
        let path = self.cache_path(&content_sha256);

        let (single_hull_volume_m3, hulls, cache_hit) = if let Ok(data) = fs::read(&path) {
            if let Ok(cached) = serde_json::from_slice::<CachedDecomposition>(&data) {
                (
                    f64::from_bits(cached.single_hull_volume_bits),
                    cached.hulls.into_iter().map(ConvexHullMesh::from).collect(),
                    true,
                )
            } else {
                let (sv, h) = compute_and_store(&path, &mesh, collider);
                (sv, h, false)
            }
        } else {
            let (sv, h) = compute_and_store(&path, &mesh, collider);
            (sv, h, false)
        };

        let hull_inflation_ratio = if mass_props.volume_m3 > 1e-12 && single_hull_volume_m3 > 0.0 {
            ((single_hull_volume_m3 - mass_props.volume_m3) / mass_props.volume_m3).max(0.0)
        } else {
            0.0
        };

        MeshAnalysis {
            vertex_count: mesh.vertices.len(),
            triangle_count: mesh.triangles.len(),
            open_boundary_edges: open_edges,
            non_manifold_edges: non_manifold,
            is_watertight,
            has_non_finite,
            mesh_volume_m3: mass_props.volume_m3,
            single_hull_volume_m3,
            hull_inflation_ratio,
            repaired,
            mass_props,
            hulls,
            cache_hit,
            content_sha256,
        }
    }
}

fn compute_and_store(
    path: &Path,
    mesh: &TriangleMesh,
    collider: &ColliderSpec,
) -> (f64, Vec<ConvexHullMesh>) {
    let single_vol = compute_convex_hull(&mesh.vertices)
        .map(|h| h.volume)
        .unwrap_or(0.0);
    let hulls = decompose_convex(mesh, collider);
    if let Some(parent) = path.parent() {
        if fs::create_dir_all(parent).is_ok() {
            let payload = CachedDecomposition {
                single_hull_volume_bits: single_vol.to_bits(),
                hulls: hulls.iter().map(CachedHullBits::from).collect(),
            };
            if let Ok(json_bytes) = serde_json::to_vec(&payload) {
                let seq = CACHE_TMP_SEQ.fetch_add(1, Ordering::Relaxed);
                let tmp = path.with_extension(format!("json.{}.{seq}.tmp", std::process::id()));
                if fs::write(&tmp, json_bytes).is_ok() && fs::rename(&tmp, path).is_err() {
                    let _ = fs::remove_file(&tmp);
                }
            }
        }
    }
    (single_vol, hulls)
}

/// Canonical SHA-256 hash of mesh geometry and convex decomposition parameters.
pub fn compute_mesh_cache_key(mesh: &TriangleMesh, collider: &ColliderSpec) -> String {
    let mut hasher = Sha256::new();
    hasher.update(b"actua-mesh-v1");
    hasher.update((mesh.vertices.len() as u64).to_le_bytes());
    for v in &mesh.vertices {
        for c in v {
            hasher.update(c.to_bits().to_le_bytes());
        }
    }
    hasher.update((mesh.triangles.len() as u64).to_le_bytes());
    for t in &mesh.triangles {
        for idx in t {
            hasher.update(idx.to_le_bytes());
        }
    }
    hasher.update(format!(
        "{:?}:{}:{:.6}",
        collider.mode, collider.max_hulls, collider.threshold
    ));
    hex::encode(hasher.finalize())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn make_box_mesh(lx: f64, ly: f64, lz: f64, offset: [f64; 3]) -> TriangleMesh {
        let hx = lx * 0.5;
        let hy = ly * 0.5;
        let hz = lz * 0.5;
        let [ox, oy, oz] = offset;
        let vertices = vec![
            [ox - hx, oy - hy, oz - hz],
            [ox + hx, oy - hy, oz - hz],
            [ox + hx, oy + hy, oz - hz],
            [ox - hx, oy + hy, oz - hz],
            [ox - hx, oy - hy, oz + hz],
            [ox + hx, oy - hy, oz + hz],
            [ox + hx, oy + hy, oz + hz],
            [ox - hx, oy + hy, oz + hz],
        ];
        let triangles = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [2, 3, 7],
            [2, 7, 6],
            [0, 4, 7],
            [0, 7, 3],
            [1, 2, 6],
            [1, 6, 5],
        ];
        TriangleMesh {
            vertices,
            triangles,
        }
    }

    fn make_uv_sphere(radius: f64, rings: usize, sectors: usize) -> TriangleMesh {
        let mut vertices = Vec::new();
        vertices.push([0.0, 0.0, radius]);
        for r in 1..rings {
            let phi = PI * (r as f64) / (rings as f64);
            let sp = phi.sin();
            let cp = phi.cos();
            for s in 0..sectors {
                let theta = 2.0 * PI * (s as f64) / (sectors as f64);
                vertices.push([
                    radius * sp * theta.cos(),
                    radius * sp * theta.sin(),
                    radius * cp,
                ]);
            }
        }
        let bottom = vertices.len() as u32;
        vertices.push([0.0, 0.0, -radius]);

        let mut triangles = Vec::new();
        for s in 0..sectors {
            let next = (s + 1) % sectors;
            triangles.push([0, (1 + s) as u32, (1 + next) as u32]);
        }
        for r in 0..(rings - 2) {
            let row0 = 1 + r * sectors;
            let row1 = 1 + (r + 1) * sectors;
            for s in 0..sectors {
                let next = (s + 1) % sectors;
                let a = (row0 + s) as u32;
                let b = (row0 + next) as u32;
                let c = (row1 + s) as u32;
                let d = (row1 + next) as u32;
                triangles.push([a, c, d]);
                triangles.push([a, d, b]);
            }
        }
        let last_row = 1 + (rings - 2) * sectors;
        for s in 0..sectors {
            let next = (s + 1) % sectors;
            triangles.push([bottom, (last_row + next) as u32, (last_row + s) as u32]);
        }
        TriangleMesh {
            vertices,
            triangles,
        }
    }

    fn make_cylinder(radius: f64, height: f64, segs: usize) -> TriangleMesh {
        let hz = height * 0.5;
        let mut vertices = vec![[0.0, 0.0, -hz], [0.0, 0.0, hz]];
        for i in 0..segs {
            let th = 2.0 * PI * (i as f64) / (segs as f64);
            vertices.push([radius * th.cos(), radius * th.sin(), -hz]);
            vertices.push([radius * th.cos(), radius * th.sin(), hz]);
        }
        let mut triangles = Vec::new();
        for i in 0..segs {
            let next = (i + 1) % segs;
            let b0 = (2 + 2 * i) as u32;
            let t0 = (2 + 2 * i + 1) as u32;
            let b1 = (2 + 2 * next) as u32;
            let t1 = (2 + 2 * next + 1) as u32;
            triangles.push([0, b1, b0]);
            triangles.push([1, t0, t1]);
            triangles.push([b0, b1, t1]);
            triangles.push([b0, t1, t0]);
        }
        TriangleMesh {
            vertices,
            triangles,
        }
    }

    fn make_l_bracket_mesh() -> TriangleMesh {
        // Two disjoint solid boxes forming an L-shape (strongly concave)
        let mut a = make_box_mesh(0.20, 0.04, 0.04, [0.10, 0.0, 0.02]);
        let b = make_box_mesh(0.04, 0.04, 0.20, [0.02, 0.0, 0.14]);
        let base = a.vertices.len() as u32;
        a.vertices.extend(b.vertices);
        for t in b.triangles {
            a.triangles.push([t[0] + base, t[1] + base, t[2] + base]);
        }
        a
    }

    fn build_minimal_glb(mesh: &TriangleMesh) -> Vec<u8> {
        let mut bin = Vec::new();
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        for v in &mesh.vertices {
            for k in 0..3 {
                let f = v[k] as f32;
                min[k] = min[k].min(f);
                max[k] = max[k].max(f);
                bin.extend_from_slice(&f.to_le_bytes());
            }
        }
        let pos_len = bin.len();
        let idx_offset = bin.len();
        for t in &mesh.triangles {
            for &i in t {
                bin.extend_from_slice(&i.to_le_bytes());
            }
        }
        let idx_len = bin.len() - idx_offset;
        while bin.len() % 4 != 0 {
            bin.push(0);
        }

        let json_obj = serde_json::json!({
            "asset": { "version": "2.0" },
            "buffers": [{ "byteLength": bin.len() }],
            "bufferViews": [
                { "buffer": 0, "byteOffset": 0, "byteLength": pos_len },
                { "buffer": 0, "byteOffset": idx_offset, "byteLength": idx_len }
            ],
            "accessors": [
                {
                    "bufferView": 0,
                    "componentType": 5126,
                    "count": mesh.vertices.len(),
                    "type": "VEC3",
                    "min": min,
                    "max": max
                },
                {
                    "bufferView": 1,
                    "componentType": 5125,
                    "count": mesh.triangles.len() * 3,
                    "type": "SCALAR"
                }
            ],
            "meshes": [{
                "primitives": [{
                    "attributes": { "POSITION": 0 },
                    "indices": 1
                }]
            }]
        });
        let mut json_bytes = serde_json::to_vec(&json_obj).unwrap();
        while json_bytes.len() % 4 != 0 {
            json_bytes.push(b' ');
        }

        let total_len = 12 + 8 + json_bytes.len() + 8 + bin.len();
        let mut glb = Vec::with_capacity(total_len);
        glb.extend_from_slice(b"glTF");
        glb.extend_from_slice(&2u32.to_le_bytes());
        glb.extend_from_slice(&(total_len as u32).to_le_bytes());
        glb.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
        glb.extend_from_slice(&0x4E4F534Au32.to_le_bytes()); // JSON
        glb.extend_from_slice(&json_bytes);
        glb.extend_from_slice(&(bin.len() as u32).to_le_bytes());
        glb.extend_from_slice(&0x004E4942u32.to_le_bytes()); // BIN
        glb.extend_from_slice(&bin);
        glb
    }

    #[test]
    fn tetrahedral_mass_com_inertia_matches_analytical_box_sphere_cylinder() {
        // 1. Box: 0.4 x 0.6 x 0.8 m, offset [1.0, -2.0, 0.5], density 2500 kg/m^3
        let box_m = make_box_mesh(0.4, 0.6, 0.8, [1.0, -2.0, 0.5]);
        let props = compute_mass_properties(&box_m, 2500.0, None);
        let expected_v = 0.4 * 0.6 * 0.8;
        let expected_m = expected_v * 2500.0;
        assert!((props.volume_m3 - expected_v).abs() < 1e-12);
        assert!((props.mass_kg - expected_m).abs() < 1e-9);
        assert!((props.com[0] - 1.0).abs() < 1e-12);
        assert!((props.com[1] + 2.0).abs() < 1e-12);
        assert!((props.com[2] - 0.5).abs() < 1e-12);
        let ix = expected_m * (0.6_f64.powi(2) + 0.8_f64.powi(2)) / 12.0;
        let iy = expected_m * (0.4_f64.powi(2) + 0.8_f64.powi(2)) / 12.0;
        let iz = expected_m * (0.4_f64.powi(2) + 0.6_f64.powi(2)) / 12.0;
        assert!((props.inertia_com[0][0] - ix).abs() < 1e-9);
        assert!((props.inertia_com[1][1] - iy).abs() < 1e-9);
        assert!((props.inertia_com[2][2] - iz).abs() < 1e-9);
        assert!(props.is_valid);

        // 2. Sphere: r=0.25m, high tessellation -> matches 2/5 m r^2 within 1%
        let sph = make_uv_sphere(0.25, 32, 64);
        let sp = compute_mass_properties(&sph, 1000.0, None);
        let sp_v = (4.0 / 3.0) * PI * 0.25_f64.powi(3);
        let sp_i = 0.4 * sp.mass_kg * 0.25_f64.powi(2);
        assert!((sp.volume_m3 - sp_v).abs() / sp_v < 0.01);
        assert!((sp.inertia_com[0][0] - sp_i).abs() / sp_i < 0.01);
        assert!((sp.inertia_com[2][2] - sp_i).abs() / sp_i < 0.01);

        // 3. Cylinder: r=0.2m, h=0.6m -> matches Iz = 1/2 m r^2, Ix = 1/12 m (3 r^2 + h^2)
        let cyl = make_cylinder(0.2, 0.6, 96);
        let cp = compute_mass_properties(&cyl, 1500.0, None);
        let cyl_v = PI * 0.2_f64.powi(2) * 0.6;
        let cyl_iz = 0.5 * cp.mass_kg * 0.2_f64.powi(2);
        let cyl_ix = cp.mass_kg * (3.0 * 0.2_f64.powi(2) + 0.6_f64.powi(2)) / 12.0;
        assert!((cp.volume_m3 - cyl_v).abs() / cyl_v < 0.005);
        assert!((cp.inertia_com[2][2] - cyl_iz).abs() / cyl_iz < 0.005);
        assert!((cp.inertia_com[0][0] - cyl_ix).abs() / cyl_ix < 0.005);
    }

    #[test]
    fn import_stl_ascii_binary_obj_and_glb() {
        let box_m = make_box_mesh(0.2, 0.3, 0.4, [0.0, 0.0, 0.0]);

        // Binary STL via stl_io writer
        let stl_tris: Vec<stl_io::Triangle> = box_m
            .triangles
            .iter()
            .map(|&[a, b, c]| {
                let va = box_m.vertices[a as usize];
                let vb = box_m.vertices[b as usize];
                let vc = box_m.vertices[c as usize];
                stl_io::Triangle {
                    normal: stl_io::Normal::new([0.0, 0.0, 1.0]),
                    vertices: [
                        stl_io::Vertex::new([va[0] as f32, va[1] as f32, va[2] as f32]),
                        stl_io::Vertex::new([vb[0] as f32, vb[1] as f32, vb[2] as f32]),
                        stl_io::Vertex::new([vc[0] as f32, vc[1] as f32, vc[2] as f32]),
                    ],
                }
            })
            .collect();
        let mut bin_stl = Vec::new();
        stl_io::write_stl(&mut bin_stl, stl_tris.iter()).unwrap();
        let parsed_bin_stl = load_mesh_bytes(&bin_stl, MeshFormat::Stl, 1.0).unwrap();
        let p1 = compute_mass_properties(&parsed_bin_stl, 1000.0, None);
        assert!((p1.volume_m3 - 0.024).abs() < 1e-6);

        // ASCII STL
        let mut ascii_stl = String::from("solid box\n");
        for &[a, b, c] in &box_m.triangles {
            let va = box_m.vertices[a as usize];
            let vb = box_m.vertices[b as usize];
            let vc = box_m.vertices[c as usize];
            ascii_stl.push_str("  facet normal 0 0 1\n    outer loop\n");
            ascii_stl.push_str(&format!("      vertex {} {} {}\n", va[0], va[1], va[2]));
            ascii_stl.push_str(&format!("      vertex {} {} {}\n", vb[0], vb[1], vb[2]));
            ascii_stl.push_str(&format!("      vertex {} {} {}\n", vc[0], vc[1], vc[2]));
            ascii_stl.push_str("    endloop\n  endfacet\n");
        }
        ascii_stl.push_str("endsolid box\n");
        let parsed_ascii_stl = load_mesh_bytes(ascii_stl.as_bytes(), MeshFormat::Stl, 1.0).unwrap();
        let p2 = compute_mass_properties(&parsed_ascii_stl, 1000.0, None);
        assert!((p2.volume_m3 - 0.024).abs() < 1e-6);

        // OBJ (in mm -> unit_scale 0.001)
        let mut obj = String::new();
        for v in &box_m.vertices {
            obj.push_str(&format!(
                "v {} {} {}\n",
                v[0] * 1000.0,
                v[1] * 1000.0,
                v[2] * 1000.0
            ));
        }
        for &[a, b, c] in &box_m.triangles {
            obj.push_str(&format!("f {} {} {}\n", a + 1, b + 1, c + 1));
        }
        let parsed_obj = load_mesh_bytes(obj.as_bytes(), MeshFormat::Obj, 0.001).unwrap();
        let p3 = compute_mass_properties(&parsed_obj, 1000.0, None);
        assert!((p3.volume_m3 - 0.024).abs() < 1e-6);

        // GLB
        let glb_bytes = build_minimal_glb(&box_m);
        let parsed_glb = load_mesh_bytes(&glb_bytes, MeshFormat::Glb, 1.0).unwrap();
        let p4 = compute_mass_properties(&parsed_glb, 1000.0, None);
        assert!((p4.volume_m3 - 0.024).abs() < 1e-6);
    }

    #[test]
    fn concave_l_bracket_decomposition_and_sha256_cache() {
        let l_mesh = make_l_bracket_mesh();
        let tmp_cache =
            std::env::temp_dir().join(format!("actua-cache-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp_cache);

        let cache = AssetCache::new(&tmp_cache);
        let spec = ColliderSpec {
            mode: ColliderMode::Coacd,
            max_hulls: 8,
            threshold: 0.04,
        };

        let first = cache.analyze_and_decompose(&l_mesh, 1240.0, None, &spec, true);
        assert!(!first.cache_hit, "first run should populate .actua-cache");
        assert!(
            first.hull_inflation_ratio > 0.25,
            "L-bracket single hull should inflate > 25%, got {}",
            first.hull_inflation_ratio
        );
        assert!(
            first.hulls.len() >= 2,
            "CoACD should split concave L-bracket into >= 2 hulls, got {}",
            first.hulls.len()
        );
        let total_decomposed_vol: f64 = first.hulls.iter().map(|h| h.volume).sum();
        assert!(
            total_decomposed_vol < first.single_hull_volume_m3 * 0.85,
            "decomposed hull volume ({total_decomposed_vol}) must shrink significantly vs single hull ({})",
            first.single_hull_volume_m3
        );
        assert!(cache.cache_path(&first.content_sha256).exists());

        let second = cache.analyze_and_decompose(&l_mesh, 1240.0, None, &spec, true);
        assert!(second.cache_hit, "second run must hit SHA-256 cache");
        assert_eq!(first.content_sha256, second.content_sha256);
        assert_eq!(first.hulls, second.hulls);

        let _ = fs::remove_dir_all(&tmp_cache);
    }

    #[test]
    fn malformed_obj_and_glb_rejected_and_decompose_handles_oob_indices() {
        // 1. OBJ with out-of-bounds vertex index
        let bad_obj = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 9999\n";
        let err = load_mesh_bytes(bad_obj, MeshFormat::Obj, 1.0);
        assert!(
            err.is_err(),
            "OBJ with out-of-bounds face index must fail parsing"
        );

        // 2. GLB with non-triangle primitive mode (mode=1: Lines)
        let build_custom_glb = |mode: u32, claimed_vert_count: usize, indices: &[u32]| -> Vec<u8> {
            let mut bin = Vec::new();
            let verts = [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
            for v in &verts {
                for c in v {
                    bin.extend_from_slice(&c.to_le_bytes());
                }
            }
            let pos_len = bin.len();
            let idx_offset = bin.len();
            for &i in indices {
                bin.extend_from_slice(&i.to_le_bytes());
            }
            let idx_len = bin.len() - idx_offset;
            while bin.len() % 4 != 0 {
                bin.push(0);
            }
            let json_obj = serde_json::json!({
                "asset": { "version": "2.0" },
                "buffers": [{ "byteLength": bin.len() }],
                "bufferViews": [
                    { "buffer": 0, "byteOffset": 0, "byteLength": pos_len },
                    { "buffer": 0, "byteOffset": idx_offset, "byteLength": idx_len }
                ],
                "accessors": [
                    {
                        "bufferView": 0,
                        "componentType": 5126,
                        "count": claimed_vert_count,
                        "type": "VEC3",
                        "min": [0.0, 0.0, 0.0],
                        "max": [1.0, 1.0, 0.0]
                    },
                    {
                        "bufferView": 1,
                        "componentType": 5125,
                        "count": indices.len(),
                        "type": "SCALAR"
                    }
                ],
                "meshes": [{
                    "primitives": [{
                        "mode": mode,
                        "attributes": { "POSITION": 0 },
                        "indices": 1
                    }]
                }]
            });
            let mut json_bytes = serde_json::to_vec(&json_obj).unwrap();
            while json_bytes.len() % 4 != 0 {
                json_bytes.push(b' ');
            }
            let total_len = 12 + 8 + json_bytes.len() + 8 + bin.len();
            let mut glb = Vec::with_capacity(total_len);
            glb.extend_from_slice(b"glTF");
            glb.extend_from_slice(&2u32.to_le_bytes());
            glb.extend_from_slice(&(total_len as u32).to_le_bytes());
            glb.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
            glb.extend_from_slice(&0x4E4F534Au32.to_le_bytes());
            glb.extend_from_slice(&json_bytes);
            glb.extend_from_slice(&(bin.len() as u32).to_le_bytes());
            glb.extend_from_slice(&0x004E4942u32.to_le_bytes());
            glb.extend_from_slice(&bin);
            glb
        };

        let lines_glb = build_custom_glb(1, 3, &[0, 1, 2]);
        assert!(
            load_mesh_bytes(&lines_glb, MeshFormat::Glb, 1.0).is_err(),
            "GLB non-triangle mode must be rejected"
        );

        let oob_glb = build_custom_glb(4, 3, &[0, 1, 999]);
        assert!(
            load_mesh_bytes(&oob_glb, MeshFormat::Glb, 1.0).is_err(),
            "GLB with out-of-bounds triangle index must be rejected"
        );

        let oom_glb = build_custom_glb(4, MAX_MESH_VERTICES + 10, &[0, 1, 2]);
        assert!(
            load_mesh_bytes(&oom_glb, MeshFormat::Glb, 1.0).is_err(),
            "GLB exceeding MAX_MESH_VERTICES must be rejected before allocation"
        );

        // 3. decompose_convex with corrupted OOB triangle indices must never panic
        let mut corrupt = make_l_bracket_mesh();
        corrupt.triangles.push([0, 1, 999_999]);
        corrupt.triangles.push([u32::MAX, 2, 3]);
        let hulls = decompose_convex(
            &corrupt,
            &ColliderSpec {
                mode: ColliderMode::Coacd,
                max_hulls: 4,
                threshold: 0.04,
            },
        );
        assert!(!hulls.is_empty());
    }

    #[test]
    fn concurrent_actua_cache_writes_are_race_free() {
        use std::sync::Arc;
        use std::thread;

        let mesh = Arc::new(make_l_bracket_mesh());
        let tmp_cache = std::env::temp_dir().join(format!(
            "actua-concurrent-cache-test-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp_cache);

        let mut handles = Vec::new();
        for _ in 0..8 {
            let m = Arc::clone(&mesh);
            let dir = tmp_cache.clone();
            handles.push(thread::spawn(move || {
                let cache = AssetCache::new(dir);
                let spec = ColliderSpec {
                    mode: ColliderMode::Coacd,
                    max_hulls: 8,
                    threshold: 0.04,
                };
                cache.analyze_and_decompose(&m, 1240.0, None, &spec, true)
            }));
        }

        let results: Vec<MeshAnalysis> = handles.into_iter().map(|h| h.join().unwrap()).collect();
        let expected_sha = &results[0].content_sha256;
        for r in &results {
            assert_eq!(&r.content_sha256, expected_sha);
            assert_eq!(r.hulls, results[0].hulls);
        }

        // Verify no leftover .tmp files remain after concurrent writes
        let convex_dir = tmp_cache.join("convex");
        let tmp_leftovers: Vec<_> = fs::read_dir(&convex_dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .filter(|e| e.file_name().to_string_lossy().ends_with(".tmp"))
            .collect();
        assert!(
            tmp_leftovers.is_empty(),
            "leftover temp files after concurrent writes: {tmp_leftovers:?}"
        );

        let _ = fs::remove_dir_all(&tmp_cache);
    }
}
