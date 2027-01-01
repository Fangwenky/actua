// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Compiled scene-graph extraction (`CompiledSceneGraph` v0.4.0), visual/collision
//! classification (SimArchitect §1.2), smooth + 35°-crease mesh normal extraction &
//! SHA-256 deduplication (SimArchitect §1.3).

use crate::MuJoCoKernel;
use actua_kernel::{
    encode_f32_le_b64, encode_u32_le_b64, CompiledSceneGraph, RenderMesh, SceneBounds,
    SceneGraphActuator, SceneGraphBody, SceneGraphCamera, SceneGraphGeom, SceneGraphJoint,
    SceneGraphMesh, SceneGraphSite, SimKernel, MAX_SCENE_GRAPH_MESH_VERTICES,
    SCENE_GRAPH_SCHEMA_VERSION,
};
use actua_mujoco_sys as sys;
use glam::{DQuat, DVec3, Vec3};
use sha2::{Digest, Sha256};
use std::collections::{HashMap, HashSet};
use std::ffi::CStr;

/// 35-degree hard-edge crease angle cosine threshold (`cos(35°) ≈ 0.819152`).
const CREASE_COS_THRESHOLD: f32 = 0.819_152_04;

/// Classified visual/collision & PBR properties for a single MuJoCo geom.
#[derive(Debug, Clone, Copy)]
pub(crate) struct ClassifiedGeom {
    pub group: i32,
    pub is_visual: bool,
    pub is_collision: bool,
    pub rgba: [f32; 4],
    pub metallic: f32,
    pub roughness: f32,
}

/// Deterministic visual/collision & PBR material classification (SimArchitect §1.2).
///
/// # Safety
/// `model` must be a valid non-null compiled `mjModel`.
pub(crate) unsafe fn classify_all_geoms(model: *const sys::mjModel) -> Vec<ClassifiedGeom> {
    let ngeom = unsafe { sys::actua_mj_model_ngeom(model).max(0) as usize };
    let nbody = unsafe { sys::actua_mj_model_nbody(model).max(0) as usize };
    let nmat = unsafe { sys::actua_mj_model_nmat(model).max(0) as usize };
    if ngeom == 0 {
        return Vec::new();
    }

    let gbody = unsafe { sys::actua_mj_model_geom_bodyid(model) };
    let ggroup = unsafe { sys::actua_mj_model_geom_group(model) };
    let gcontype = unsafe { sys::actua_mj_model_geom_contype(model) };
    let gconaff = unsafe { sys::actua_mj_model_geom_conaffinity(model) };
    let gmatid = unsafe { sys::actua_mj_model_geom_matid(model) };
    let grgba = unsafe { sys::actua_mj_model_geom_rgba(model) };

    let mrgba = unsafe { sys::actua_mj_model_mat_rgba(model) };
    let mmetal = unsafe { sys::actua_mj_model_mat_metallic(model) };
    let mrough = unsafe { sys::actua_mj_model_mat_roughness(model) };
    let mspec = unsafe { sys::actua_mj_model_mat_specular(model) };
    let mshin = unsafe { sys::actua_mj_model_mat_shininess(model) };

    let mut raw: Vec<(usize, i32, bool, [f32; 4], f32, f32)> = Vec::with_capacity(ngeom);
    let mut body_has_visual_only = vec![false; nbody.max(1)];

    for gid in 0..ngeom {
        let bid = unsafe { (*gbody.add(gid)).max(0) as usize };
        let group = unsafe { *ggroup.add(gid) };
        let contype = unsafe { *gcontype.add(gid) };
        let conaff = unsafe { *gconaff.add(gid) };
        let is_collision = contype != 0 || conaff != 0;
        let matid = unsafe { *gmatid.add(gid) };

        let (rgba, metallic, roughness) =
            if matid >= 0 && (matid as usize) < nmat && !mrgba.is_null() {
                let mi = matid as usize;
                let rgba = unsafe {
                    [
                        *mrgba.add(mi * 4),
                        *mrgba.add(mi * 4 + 1),
                        *mrgba.add(mi * 4 + 2),
                        *mrgba.add(mi * 4 + 3),
                    ]
                };
                let raw_metal = if !mmetal.is_null() {
                    unsafe { *mmetal.add(mi) }
                } else {
                    -1.0
                };
                let raw_rough = if !mrough.is_null() {
                    unsafe { *mrough.add(mi) }
                } else {
                    -1.0
                };
                let spec = if !mspec.is_null() {
                    unsafe { *mspec.add(mi) }
                } else {
                    0.5
                };
                let shin = if !mshin.is_null() {
                    unsafe { *mshin.add(mi) }
                } else {
                    0.5
                };
                let metallic = if raw_metal >= 0.0 && raw_metal.is_finite() {
                    raw_metal.clamp(0.0, 1.0)
                } else {
                    (spec * 0.4).clamp(0.0, 0.9)
                };
                let roughness = if raw_rough >= 0.0 && raw_rough.is_finite() {
                    raw_rough.clamp(0.02, 1.0)
                } else {
                    (1.0 - shin * 0.75).clamp(0.15, 0.95)
                };
                (rgba, metallic, roughness)
            } else {
                let rgba = unsafe {
                    [
                        *grgba.add(gid * 4),
                        *grgba.add(gid * 4 + 1),
                        *grgba.add(gid * 4 + 2),
                        *grgba.add(gid * 4 + 3),
                    ]
                };
                (rgba, 0.15, 0.55)
            };

        if !is_collision && group <= 2 && rgba[3] > 0.001 && bid < body_has_visual_only.len() {
            body_has_visual_only[bid] = true;
        }
        raw.push((bid, group, is_collision, rgba, metallic, roughness));
    }

    raw.into_iter()
        .map(|(bid, group, is_collision, rgba, metallic, roughness)| {
            let is_visual = if !is_collision {
                group <= 2 && rgba[3] > 0.001
            } else if group >= 3 || (bid < body_has_visual_only.len() && body_has_visual_only[bid])
            {
                false
            } else {
                rgba[3] > 0.001
            };
            ClassifiedGeom {
                group,
                is_visual,
                is_collision,
                rgba,
                metallic,
                roughness,
            }
        })
        .collect()
}

/// Extract a compiled MuJoCo mesh with deduplicated `(vertex, normal)` buffers,
/// preserving smooth OBJ normals or generating 35° hard-edge crease-split normals.
///
/// # Safety
/// `model` must be a valid non-null compiled `mjModel` and `mid < nmesh`.
pub(crate) unsafe fn extract_render_mesh(model: *const sys::mjModel, mid: usize) -> RenderMesh {
    let vadr = unsafe { *sys::actua_mj_model_mesh_vertadr(model).add(mid) }.max(0) as usize;
    let vn = unsafe { *sys::actua_mj_model_mesh_vertnum(model).add(mid) }.max(0) as usize;
    let fadr = unsafe { *sys::actua_mj_model_mesh_faceadr(model).add(mid) }.max(0) as usize;
    let fnm = unsafe { *sys::actua_mj_model_mesh_facenum(model).add(mid) }.max(0) as usize;
    let nadr = unsafe { *sys::actua_mj_model_mesh_normaladr(model).add(mid) }.max(0) as usize;
    let nn = unsafe { *sys::actua_mj_model_mesh_normalnum(model).add(mid) }.max(0) as usize;

    let verts = unsafe { sys::actua_mj_model_mesh_vert(model) };
    let faces = unsafe { sys::actua_mj_model_mesh_face(model) };
    let norms = unsafe { sys::actua_mj_model_mesh_normal(model) };
    let fnorms = unsafe { sys::actua_mj_model_mesh_facenormal(model) };

    if vn == 0 || fnm == 0 || verts.is_null() || faces.is_null() {
        return RenderMesh {
            vertices: Vec::new(),
            normals: Vec::new(),
            indices: Vec::new(),
        };
    }

    let read_vert = |local_vi: usize| -> [f32; 3] {
        let base = (vadr + local_vi) * 3;
        unsafe { [*verts.add(base), *verts.add(base + 1), *verts.add(base + 2)] }
    };

    // Case 1: Model has explicit normals (e.g. OBJ with `vn` / `mesh_facenormal`).
    // Verify that stored normals do not smooth across hard >35° creases (e.g. MuJoCo's
    // averaged vertex normals on vertex-only convex hulls like ramp wedges); if any triangle
    // deviates from its geometric face normal by >35°, fall through to Case 2 crease splitting.
    if nn > 0 && !norms.is_null() && !fnorms.is_null() {
        let mut key_to_idx: HashMap<(i32, i32), u32> = HashMap::with_capacity(vn.min(65536));
        let mut out_verts: Vec<[f32; 3]> =
            Vec::with_capacity(vn.min(MAX_SCENE_GRAPH_MESH_VERTICES));
        let mut out_norms: Vec<[f32; 3]> =
            Vec::with_capacity(vn.min(MAX_SCENE_GRAPH_MESH_VERTICES));
        let mut out_faces: Vec<[u32; 3]> = Vec::with_capacity(fnm);
        let mut needs_crease_split = false;

        for fi in 0..fnm {
            let fbase = (fadr + fi) * 3;
            let mut tri = [0u32; 3];
            let mut tri_pos = [Vec3::ZERO; 3];
            let mut tri_nrm = [Vec3::Z; 3];
            let mut valid = true;
            for c in 0..3 {
                let vi = unsafe { *faces.add(fbase + c) };
                let ni = unsafe { *fnorms.add(fbase + c) };
                if vi < 0 || (vi as usize) >= vn {
                    valid = false;
                    break;
                }
                let safe_ni = if ni >= 0 && (ni as usize) < nn {
                    ni
                } else {
                    -1
                };
                if let Some(&existing) = key_to_idx.get(&(vi, safe_ni)) {
                    tri[c] = existing;
                    tri_pos[c] = Vec3::from_array(out_verts[existing as usize]);
                    tri_nrm[c] = Vec3::from_array(out_norms[existing as usize]);
                } else {
                    if out_verts.len() >= MAX_SCENE_GRAPH_MESH_VERTICES {
                        valid = false;
                        break;
                    }
                    let idx = out_verts.len() as u32;
                    let vp = read_vert(vi as usize);
                    out_verts.push(vp);
                    let n_vec = if safe_ni >= 0 {
                        let nb = (nadr + safe_ni as usize) * 3;
                        let n = unsafe {
                            Vec3::new(*norms.add(nb), *norms.add(nb + 1), *norms.add(nb + 2))
                        };
                        let len = n.length();
                        if len > 1e-8 && n.is_finite() {
                            (n / len).to_array()
                        } else {
                            [0.0, 0.0, 1.0]
                        }
                    } else {
                        [0.0, 0.0, 1.0]
                    };
                    out_norms.push(n_vec);
                    key_to_idx.insert((vi, safe_ni), idx);
                    tri[c] = idx;
                    tri_pos[c] = Vec3::from_array(vp);
                    tri_nrm[c] = Vec3::from_array(n_vec);
                }
            }
            if valid {
                let face_n = (tri_pos[1] - tri_pos[0])
                    .cross(tri_pos[2] - tri_pos[0])
                    .normalize_or_zero();
                if face_n.length_squared() > 1e-8
                    && tri_nrm
                        .iter()
                        .any(|&n| n.dot(face_n) < CREASE_COS_THRESHOLD)
                {
                    needs_crease_split = true;
                    break;
                }
                out_faces.push(tri);
            }
        }
        if !needs_crease_split {
            return RenderMesh {
                vertices: out_verts,
                normals: out_norms,
                indices: out_faces,
            };
        }
    }

    // Case 2: No normals stored (e.g. binary STL / convex hull) -> 35° crease-split smooth normals
    let mut raw_verts = Vec::with_capacity(vn);
    for i in 0..vn {
        raw_verts.push(Vec3::from_array(read_vert(i)));
    }

    let mut raw_faces: Vec<[usize; 3]> = Vec::with_capacity(fnm);
    let mut face_weighted_n: Vec<Vec3> = Vec::with_capacity(fnm);
    let mut face_unit_n: Vec<Vec3> = Vec::with_capacity(fnm);
    let mut vert_faces: Vec<Vec<usize>> = vec![Vec::new(); vn];

    for fi in 0..fnm {
        let fbase = (fadr + fi) * 3;
        let a = unsafe { *faces.add(fbase) };
        let b = unsafe { *faces.add(fbase + 1) };
        let c = unsafe { *faces.add(fbase + 2) };
        if a < 0 || b < 0 || c < 0 || (a as usize) >= vn || (b as usize) >= vn || (c as usize) >= vn
        {
            continue;
        }
        let (ia, ib, ic) = (a as usize, b as usize, c as usize);
        let cross = (raw_verts[ib] - raw_verts[ia]).cross(raw_verts[ic] - raw_verts[ia]);
        let unit = cross.normalize_or_zero();
        let fidx = raw_faces.len();
        raw_faces.push([ia, ib, ic]);
        face_weighted_n.push(cross);
        face_unit_n.push(unit);
        vert_faces[ia].push(fidx);
        vert_faces[ib].push(fidx);
        vert_faces[ic].push(fidx);
    }

    let mut key_to_idx: HashMap<(usize, i32, i32, i32), u32> =
        HashMap::with_capacity(vn.min(65536));
    let mut out_verts: Vec<[f32; 3]> = Vec::with_capacity(vn.min(MAX_SCENE_GRAPH_MESH_VERTICES));
    let mut out_norms: Vec<[f32; 3]> = Vec::with_capacity(vn.min(MAX_SCENE_GRAPH_MESH_VERTICES));
    let mut out_faces: Vec<[u32; 3]> = Vec::with_capacity(raw_faces.len());

    for (fi, &[ia, ib, ic]) in raw_faces.iter().enumerate() {
        let nf = face_unit_n[fi];
        let mut tri = [0u32; 3];
        let mut valid = true;
        for (corner_idx, &vi) in [ia, ib, ic].iter().enumerate() {
            let mut acc = Vec3::ZERO;
            if nf.length_squared() > 1e-12 {
                for &adj_f in &vert_faces[vi] {
                    let nf2 = face_unit_n[adj_f];
                    if nf.dot(nf2) >= CREASE_COS_THRESHOLD {
                        acc += face_weighted_n[adj_f];
                    }
                }
            }
            let n_smooth = if acc.length_squared() > 1e-12 {
                acc.normalize()
            } else if nf.length_squared() > 1e-12 {
                nf
            } else {
                Vec3::Z
            };
            let qx = (n_smooth.x * 10000.0).round() as i32;
            let qy = (n_smooth.y * 10000.0).round() as i32;
            let qz = (n_smooth.z * 10000.0).round() as i32;
            if let Some(&existing) = key_to_idx.get(&(vi, qx, qy, qz)) {
                tri[corner_idx] = existing;
            } else {
                if out_verts.len() >= MAX_SCENE_GRAPH_MESH_VERTICES {
                    valid = false;
                    break;
                }
                let idx = out_verts.len() as u32;
                out_verts.push(raw_verts[vi].to_array());
                out_norms.push(n_smooth.to_array());
                key_to_idx.insert((vi, qx, qy, qz), idx);
                tri[corner_idx] = idx;
            }
        }
        if valid {
            out_faces.push(tri);
        }
    }

    RenderMesh {
        vertices: out_verts,
        normals: out_norms,
        indices: out_faces,
    }
}

/// Returns `true` if `site_name` is an end-effector site name.
pub(crate) fn is_ee_site_name(site_name: &str) -> bool {
    let local = site_name.rsplit('.').next().unwrap_or(site_name);
    matches!(
        local.to_ascii_lowercase().as_str(),
        "ee" | "attachment_site" | "gripperframe" | "tool0" | "grip_site" | "tcp" | "ee_site"
    )
}

impl MuJoCoKernel {
    /// Extract the full compiled scene graph (`schema_ver = "0.4.0"`) in MuJoCo native Z-up coordinates.
    pub fn extract_scene_graph(
        &self,
        scene_id: impl Into<String>,
        scene_name: impl Into<String>,
    ) -> CompiledSceneGraph {
        unsafe {
            let nbody = sys::actua_mj_model_nbody(self.model).max(0) as usize;
            let ngeom = sys::actua_mj_model_ngeom(self.model).max(0) as usize;
            let nmesh = sys::actua_mj_model_nmesh(self.model).max(0) as usize;
            let njnt = sys::actua_mj_model_njnt(self.model).max(0) as usize;
            let nu = sys::actua_mj_model_nu(self.model).max(0) as usize;
            let ncam = sys::actua_mj_model_ncam(self.model).max(0) as usize;
            let nsite = sys::actua_mj_model_nsite(self.model).max(0) as usize;

            // 1. Extract & deduplicate mesh buffers by content SHA-256
            let mut meshes: Vec<SceneGraphMesh> = Vec::new();
            let mut raw_meshes_for_bounds: Vec<Vec<[f32; 3]>> = Vec::new();
            let mut hash_to_dedup_id: HashMap<String, usize> = HashMap::new();
            let mut mj_mesh_to_dedup: Vec<Option<usize>> = vec![None; nmesh];

            for (mid, dedup_slot) in mj_mesh_to_dedup.iter_mut().enumerate().take(nmesh) {
                let rm = extract_render_mesh(self.model, mid);
                if rm.vertices.is_empty() || rm.indices.is_empty() {
                    continue;
                }
                let mut pos_flat = Vec::with_capacity(rm.vertices.len() * 3);
                for v in &rm.vertices {
                    pos_flat.extend_from_slice(v);
                }
                let mut norm_flat = Vec::with_capacity(rm.normals.len() * 3);
                for n in &rm.normals {
                    norm_flat.extend_from_slice(n);
                }
                let mut idx_flat = Vec::with_capacity(rm.indices.len() * 3);
                for tri in &rm.indices {
                    idx_flat.extend_from_slice(tri);
                }

                let mut hasher = Sha256::new();
                for &f in &pos_flat {
                    hasher.update(f.to_le_bytes());
                }
                for &f in &norm_flat {
                    hasher.update(f.to_le_bytes());
                }
                for &u in &idx_flat {
                    hasher.update(u.to_le_bytes());
                }
                let digest_bytes = hasher.finalize();
                let mut digest = String::with_capacity(64);
                for b in digest_bytes {
                    use std::fmt::Write as _;
                    let _ = write!(digest, "{b:02x}");
                }

                if let Some(&dedup_id) = hash_to_dedup_id.get(&digest) {
                    *dedup_slot = Some(dedup_id);
                } else {
                    let dedup_id = meshes.len();
                    let name_ptr = sys::mj_id2name(self.model, sys::mjOBJ_MESH, mid as i32);
                    let mname = if name_ptr.is_null() {
                        format!("mesh_{mid}")
                    } else {
                        CStr::from_ptr(name_ptr).to_string_lossy().into_owned()
                    };
                    meshes.push(SceneGraphMesh {
                        mesh_id: dedup_id,
                        name: mname,
                        sha256: digest.clone(),
                        vertex_count: rm.vertices.len(),
                        triangle_count: rm.indices.len(),
                        positions_f32_b64: encode_f32_le_b64(&pos_flat),
                        normals_f32_b64: encode_f32_le_b64(&norm_flat),
                        indices_u32_b64: encode_u32_le_b64(&idx_flat),
                    });
                    raw_meshes_for_bounds.push(rm.vertices);
                    hash_to_dedup_id.insert(digest, dedup_id);
                    *dedup_slot = Some(dedup_id);
                }
            }

            // 2. Determine which bodies are robot links (robot prefix or hinge/slide kinematic chain)
            let bparent = sys::actua_mj_model_body_parentid(self.model);
            let bdof = sys::actua_mj_model_body_dofnum(self.model);
            let bjntnum = sys::actua_mj_model_body_jntnum(self.model);
            let bjntadr = sys::actua_mj_model_body_jntadr(self.model);
            let jtype_ptr = sys::actua_mj_model_jnt_type(self.model);

            let robot_prefixes: Vec<String> = self
                .scene
                .entities
                .iter()
                .filter(|e| e.robot.is_some())
                .map(|e| format!("{}.", e.name))
                .collect();

            let mut body_has_articulated_jnt = vec![false; nbody];
            for (bid, has_jnt) in body_has_articulated_jnt
                .iter_mut()
                .enumerate()
                .take(nbody)
                .skip(1)
            {
                let jn = *bjntnum.add(bid);
                let ja = *bjntadr.add(bid);
                if jn > 0 && ja >= 0 {
                    for k in 0..(jn as usize) {
                        let jt = *jtype_ptr.add(ja as usize + k);
                        if jt == sys::mjJNT_HINGE || jt == sys::mjJNT_SLIDE {
                            *has_jnt = true;
                            break;
                        }
                    }
                }
            }

            // Propagate robot-link flag down kinematic chains and to immediate base body
            let mut is_robot_link = vec![false; nbody];
            for (bid, link_flag) in is_robot_link.iter_mut().enumerate().take(nbody).skip(1) {
                let bname = self
                    .body_id_to_name
                    .get(bid)
                    .map(String::as_str)
                    .unwrap_or("");
                if robot_prefixes.iter().any(|p| bname.starts_with(p)) {
                    *link_flag = true;
                    continue;
                }
                let mut cur = bid;
                let mut hops = 0usize;
                while cur > 0 && hops < nbody {
                    if body_has_articulated_jnt[cur] {
                        *link_flag = true;
                        break;
                    }
                    let par = *bparent.add(cur);
                    if par <= 0 || par as usize == cur {
                        break;
                    }
                    cur = par as usize;
                    hops += 1;
                }
            }
            // Mark parent base body of articulated chains as robot link too (if not world)
            for (bid, &has_jnt) in body_has_articulated_jnt
                .iter()
                .enumerate()
                .take(nbody)
                .skip(1)
            {
                if has_jnt {
                    let par = *bparent.add(bid);
                    if par > 0 && (par as usize) < nbody {
                        is_robot_link[par as usize] = true;
                    }
                }
            }

            let xpos = sys::actua_mj_data_xpos(self.data);
            let xquat = sys::actua_mj_data_xquat(self.data);
            let masses = sys::actua_mj_model_body_mass(self.model);

            let mut bodies = Vec::with_capacity(nbody);
            for (bid, &link_flag) in is_robot_link.iter().enumerate().take(nbody) {
                let parent_id = if bid == 0 { -1 } else { *bparent.add(bid) };
                let name = self.body_id_to_name.get(bid).cloned().unwrap_or_else(|| {
                    if bid == 0 {
                        "world".to_string()
                    } else {
                        format!("body_{bid}")
                    }
                });
                let dofnum = *bdof.add(bid);
                let mass_kg = *masses.add(bid);
                let initial_pos = [
                    *xpos.add(bid * 3),
                    *xpos.add(bid * 3 + 1),
                    *xpos.add(bid * 3 + 2),
                ];
                let initial_quat_wxyz = [
                    *xquat.add(bid * 4),
                    *xquat.add(bid * 4 + 1),
                    *xquat.add(bid * 4 + 2),
                    *xquat.add(bid * 4 + 3),
                ];
                bodies.push(SceneGraphBody {
                    body_id: bid,
                    parent_id,
                    name,
                    mass_kg,
                    is_dynamic: dofnum > 0,
                    is_robot_link: link_flag,
                    initial_pos,
                    initial_quat_wxyz,
                });
            }

            // 3. Classify & export geoms + compute non-plane visual foreground AABB
            let classified = classify_all_geoms(self.model);
            let gtype = sys::actua_mj_model_geom_type(self.model);
            let gbody = sys::actua_mj_model_geom_bodyid(self.model);
            let gdata = sys::actua_mj_model_geom_dataid(self.model);
            let gsize = sys::actua_mj_model_geom_size(self.model);
            let gpos = sys::actua_mj_model_geom_pos(self.model);
            let gquat = sys::actua_mj_model_geom_quat(self.model);
            let gxpos = sys::actua_mj_data_geom_xpos(self.data);
            let gxmat = sys::actua_mj_data_geom_xmat(self.data);

            let mut geoms = Vec::with_capacity(ngeom);
            let mut bmin = DVec3::splat(f64::INFINITY);
            let mut bmax = DVec3::splat(f64::NEG_INFINITY);
            let mut has_fg = false;

            for (gid, &cls) in classified.iter().enumerate().take(ngeom) {
                let gt = *gtype.add(gid);
                let geom_type_str = match gt {
                    sys::mjGEOM_PLANE => "plane",
                    sys::mjGEOM_SPHERE => "sphere",
                    sys::mjGEOM_CAPSULE => "capsule",
                    sys::mjGEOM_ELLIPSOID => "ellipsoid",
                    sys::mjGEOM_CYLINDER => "cylinder",
                    sys::mjGEOM_BOX => "box",
                    sys::mjGEOM_MESH => "mesh",
                    _ => continue,
                };
                let bid = (*gbody.add(gid)).max(0) as usize;
                let size = [
                    *gsize.add(gid * 3),
                    *gsize.add(gid * 3 + 1),
                    *gsize.add(gid * 3 + 2),
                ];
                let mesh_id = if gt == sys::mjGEOM_MESH {
                    let mid = *gdata.add(gid);
                    if mid < 0 || (mid as usize) >= mj_mesh_to_dedup.len() {
                        continue;
                    }
                    let Some(dedup) = mj_mesh_to_dedup[mid as usize] else {
                        continue;
                    };
                    Some(dedup)
                } else {
                    None
                };

                let local_pos = [
                    *gpos.add(gid * 3),
                    *gpos.add(gid * 3 + 1),
                    *gpos.add(gid * 3 + 2),
                ];
                let local_quat_wxyz = [
                    *gquat.add(gid * 4),
                    *gquat.add(gid * 4 + 1),
                    *gquat.add(gid * 4 + 2),
                    *gquat.add(gid * 4 + 3),
                ];
                let gname = self
                    .geom_id_to_name
                    .get(gid)
                    .cloned()
                    .unwrap_or_else(|| format!("geom_{gid}"));
                let bname = self
                    .body_id_to_name
                    .get(bid)
                    .cloned()
                    .unwrap_or_else(|| format!("body_{bid}"));

                // Accumulate foreground bounds (skip ground planes & non-visual collision shells)
                if cls.is_visual && gt != sys::mjGEOM_PLANE {
                    let wpos = DVec3::new(
                        *gxpos.add(gid * 3),
                        *gxpos.add(gid * 3 + 1),
                        *gxpos.add(gid * 3 + 2),
                    );
                    let m = std::slice::from_raw_parts(gxmat.add(gid * 9), 9);
                    let wq_arr = crate::xmat_row_major_to_quat_wxyz(m);
                    let wq = DQuat::from_xyzw(wq_arr[1], wq_arr[2], wq_arr[3], wq_arr[0]);

                    let mut push_pt = |p: DVec3| {
                        bmin = bmin.min(p);
                        bmax = bmax.max(p);
                        has_fg = true;
                    };

                    match gt {
                        sys::mjGEOM_MESH => {
                            if let Some(did) = mesh_id {
                                for v in &raw_meshes_for_bounds[did] {
                                    let p = wpos
                                        + wq * DVec3::new(v[0] as f64, v[1] as f64, v[2] as f64);
                                    push_pt(p);
                                }
                            }
                        }
                        sys::mjGEOM_SPHERE => {
                            let r = DVec3::splat(size[0].abs());
                            push_pt(wpos - r);
                            push_pt(wpos + r);
                        }
                        sys::mjGEOM_BOX | sys::mjGEOM_ELLIPSOID => {
                            for sx in [-size[0], size[0]] {
                                for sy in [-size[1], size[1]] {
                                    for sz in [-size[2], size[2]] {
                                        push_pt(wpos + wq * DVec3::new(sx, sy, sz));
                                    }
                                }
                            }
                        }
                        sys::mjGEOM_CYLINDER => {
                            let (r, hh) = (size[0], size[1]);
                            for sx in [-r, r] {
                                for sy in [-r, r] {
                                    for sz in [-hh, hh] {
                                        push_pt(wpos + wq * DVec3::new(sx, sy, sz));
                                    }
                                }
                            }
                        }
                        sys::mjGEOM_CAPSULE => {
                            let (r, hl) = (size[0], size[1]);
                            let hz = hl + r;
                            for sx in [-r, r] {
                                for sy in [-r, r] {
                                    for sz in [-hz, hz] {
                                        push_pt(wpos + wq * DVec3::new(sx, sy, sz));
                                    }
                                }
                            }
                        }
                        _ => {}
                    }
                }

                geoms.push(SceneGraphGeom {
                    geom_id: gid,
                    name: gname,
                    body_id: bid,
                    body_name: bname,
                    geom_type: geom_type_str.to_string(),
                    size,
                    mesh_id,
                    group: cls.group,
                    is_visual: cls.is_visual,
                    is_collision: cls.is_collision,
                    rgba: cls.rgba,
                    metallic: cls.metallic,
                    roughness: cls.roughness,
                    local_pos,
                    local_quat_wxyz,
                });
            }

            let bounds = if has_fg && bmin.is_finite() && bmax.is_finite() {
                let center = (bmin + bmax) * 0.5;
                let radius = ((bmax - bmin) * 0.5).length().max(0.1);
                SceneBounds {
                    min: bmin.to_array(),
                    max: bmax.to_array(),
                    center: center.to_array(),
                    radius,
                }
            } else {
                SceneBounds::default()
            };

            // 4. Actuators (supporting both joint and tendon transmissions, G4)
            let act_trntype = sys::actua_mj_model_actuator_trntype(self.model);
            let act_trnid = sys::actua_mj_model_actuator_trnid(self.model);
            let act_crange = sys::actua_mj_model_actuator_ctrlrange(self.model);
            let act_frange = sys::actua_mj_model_actuator_forcerange(self.model);
            let cur_ctrl = sys::actua_mj_data_ctrl(self.data);

            let mut joint_to_actuator: HashMap<usize, (usize, Option<[f64; 2]>)> = HashMap::new();
            let mut actuators = Vec::with_capacity(nu);
            for aid in 0..nu {
                let nptr = sys::mj_id2name(self.model, sys::mjOBJ_ACTUATOR, aid as i32);
                let aname = if nptr.is_null() {
                    format!("actuator_{aid}")
                } else {
                    CStr::from_ptr(nptr).to_string_lossy().into_owned()
                };
                let ttype = *act_trntype.add(aid);
                let target_id = *act_trnid.add(aid * 2);
                let ctrl_limited =
                    sys::actua_mj_model_actuator_ctrllimited_at(self.model, aid as i32) != 0;
                let ctrl_range = [*act_crange.add(aid * 2), *act_crange.add(aid * 2 + 1)];
                let force_limited =
                    sys::actua_mj_model_actuator_forcelimited_at(self.model, aid as i32) != 0;
                let force_range = [*act_frange.add(aid * 2), *act_frange.add(aid * 2 + 1)];
                let home_ctrl = self
                    .home_ctrl
                    .get(aid)
                    .copied()
                    .unwrap_or_else(|| *cur_ctrl.add(aid));

                let (joint_id, joint_name, tendon_name) = if (ttype == sys::mjTRN_JOINT
                    || ttype == sys::mjTRN_JOINTINPARENT)
                    && target_id >= 0
                {
                    let jid = target_id as usize;
                    let jptr = sys::mj_id2name(self.model, sys::mjOBJ_JOINT, target_id);
                    let jn = if jptr.is_null() {
                        format!("joint_{jid}")
                    } else {
                        CStr::from_ptr(jptr).to_string_lossy().into_owned()
                    };
                    joint_to_actuator.entry(jid).or_insert((
                        aid,
                        if ctrl_limited && ctrl_range[1] > ctrl_range[0] {
                            Some(ctrl_range)
                        } else {
                            None
                        },
                    ));
                    (Some(jid), Some(jn), None)
                } else if ttype == sys::mjTRN_TENDON && target_id >= 0 {
                    let tptr = sys::mj_id2name(self.model, sys::mjOBJ_TENDON, target_id);
                    let tn = if tptr.is_null() {
                        format!("tendon_{target_id}")
                    } else {
                        CStr::from_ptr(tptr).to_string_lossy().into_owned()
                    };
                    (None, None, Some(tn))
                } else {
                    (None, None, None)
                };

                actuators.push(SceneGraphActuator {
                    actuator_id: aid,
                    name: aname,
                    joint_id,
                    joint_name,
                    tendon_name,
                    ctrl_limited,
                    ctrl_range,
                    force_limited,
                    force_range,
                    home_ctrl,
                });
            }

            // 5. Scalar hinge/slide joints with local axis, range, home_qpos, and actuator binding
            let jbody = sys::actua_mj_model_jnt_bodyid(self.model);
            let jqadr = sys::actua_mj_model_jnt_qposadr(self.model);
            let jaxis = sys::actua_mj_model_jnt_axis(self.model);
            let jrange = sys::actua_mj_model_jnt_range(self.model);
            let cur_qpos = sys::actua_mj_data_qpos(self.data);

            let mut joints = Vec::new();
            for jid in 0..njnt {
                let jt = *jtype_ptr.add(jid);
                let jtype_str = match jt {
                    sys::mjJNT_HINGE => "hinge",
                    sys::mjJNT_SLIDE => "slide",
                    _ => continue,
                };
                let nptr = sys::mj_id2name(self.model, sys::mjOBJ_JOINT, jid as i32);
                let jname = if nptr.is_null() {
                    format!("joint_{jid}")
                } else {
                    CStr::from_ptr(nptr).to_string_lossy().into_owned()
                };
                let bid = (*jbody.add(jid)).max(0) as usize;
                let bname = self
                    .body_id_to_name
                    .get(bid)
                    .cloned()
                    .unwrap_or_else(|| format!("body_{bid}"));
                let axis = [
                    *jaxis.add(jid * 3),
                    *jaxis.add(jid * 3 + 1),
                    *jaxis.add(jid * 3 + 2),
                ];
                let limited = sys::actua_mj_model_jnt_limited_at(self.model, jid as i32) != 0;
                let range = [*jrange.add(jid * 2), *jrange.add(jid * 2 + 1)];
                let qadr = (*jqadr.add(jid)).max(0) as usize;
                let home_qpos = self
                    .home_qpos
                    .get(qadr)
                    .copied()
                    .unwrap_or_else(|| *cur_qpos.add(qadr));
                let (actuator_id, ctrl_range) = match joint_to_actuator.get(&jid) {
                    Some(&(aid, cr)) => (Some(aid), cr),
                    None => (None, None),
                };
                joints.push(SceneGraphJoint {
                    joint_id: jid,
                    name: jname,
                    body_id: bid,
                    body_name: bname,
                    joint_type: jtype_str.to_string(),
                    axis,
                    limited,
                    range,
                    home_qpos,
                    actuator_id,
                    ctrl_range,
                });
            }

            // 6. Cameras
            let cam_body = sys::actua_mj_model_cam_bodyid(self.model);
            let cam_fovy = sys::actua_mj_model_cam_fovy(self.model);
            let cam_pos = sys::actua_mj_model_cam_pos(self.model);
            let cam_quat = sys::actua_mj_model_cam_quat(self.model);
            let mut cameras = Vec::with_capacity(ncam);
            for cid in 0..ncam {
                let nptr = sys::mj_id2name(self.model, sys::mjOBJ_CAMERA, cid as i32);
                let cname = if nptr.is_null() {
                    format!("cam_{cid}")
                } else {
                    CStr::from_ptr(nptr).to_string_lossy().into_owned()
                };
                let bid = (*cam_body.add(cid)).max(0) as usize;
                let bname = self
                    .body_id_to_name
                    .get(bid)
                    .cloned()
                    .unwrap_or_else(|| format!("body_{bid}"));
                let cam_spec = self
                    .scene
                    .find_entity(&cname)
                    .and_then(|e| e.camera.as_ref());
                cameras.push(SceneGraphCamera {
                    camera_id: cid,
                    name: cname,
                    body_id: bid,
                    body_name: bname,
                    fovy_deg: *cam_fovy.add(cid),
                    res: cam_spec.map(|c| c.res).unwrap_or([224, 224]),
                    near: cam_spec.map(|c| c.near).unwrap_or(0.02),
                    far: cam_spec.map(|c| c.far).unwrap_or(10.0),
                    local_pos: [
                        *cam_pos.add(cid * 3),
                        *cam_pos.add(cid * 3 + 1),
                        *cam_pos.add(cid * 3 + 2),
                    ],
                    local_quat_wxyz: [
                        *cam_quat.add(cid * 4),
                        *cam_quat.add(cid * 4 + 1),
                        *cam_quat.add(cid * 4 + 2),
                        *cam_quat.add(cid * 4 + 3),
                    ],
                });
            }

            // 7. Sites (marking EE sites)
            let site_body = sys::actua_mj_model_site_bodyid(self.model);
            let site_pos = sys::actua_mj_model_site_pos(self.model);
            let site_quat = sys::actua_mj_model_site_quat(self.model);
            let explicit_ee_sites: HashSet<String> = self
                .scene
                .entities
                .iter()
                .filter_map(|e| {
                    e.robot
                        .as_ref()
                        .and_then(|r| r.ee_site.as_deref().map(|s| format!("{}.{s}", e.name)))
                })
                .collect();

            let mut sites = Vec::with_capacity(nsite);
            for sid in 0..nsite {
                let nptr = sys::mj_id2name(self.model, sys::mjOBJ_SITE, sid as i32);
                let sname = if nptr.is_null() {
                    format!("site_{sid}")
                } else {
                    CStr::from_ptr(nptr).to_string_lossy().into_owned()
                };
                let bid = (*site_body.add(sid)).max(0) as usize;
                let bname = self
                    .body_id_to_name
                    .get(bid)
                    .cloned()
                    .unwrap_or_else(|| format!("body_{bid}"));
                let is_ee = explicit_ee_sites.contains(&sname) || is_ee_site_name(&sname);
                sites.push(SceneGraphSite {
                    site_id: sid,
                    name: sname,
                    body_id: bid,
                    body_name: bname,
                    local_pos: [
                        *site_pos.add(sid * 3),
                        *site_pos.add(sid * 3 + 1),
                        *site_pos.add(sid * 3 + 2),
                    ],
                    local_quat_wxyz: [
                        *site_quat.add(sid * 4),
                        *site_quat.add(sid * 4 + 1),
                        *site_quat.add(sid * 4 + 2),
                        *site_quat.add(sid * 4 + 3),
                    ],
                    is_ee,
                });
            }

            let mut sg = CompiledSceneGraph {
                schema_ver: SCENE_GRAPH_SCHEMA_VERSION.to_string(),
                scene_id: scene_id.into(),
                scene_name: scene_name.into(),
                scene_graph_hash: String::new(),
                coordinate_frame: "mujoco_z_up".to_string(),
                quat_order: "wxyz".to_string(),
                bounds,
                meshes,
                bodies,
                geoms,
                joints,
                actuators,
                cameras,
                sites,
            };
            sg.recompute_hash();
            sg
        }
    }

    /// Compact `nbody * 7` f32 world poses `[px, py, pz, qw, qx, qy, qz]` in MuJoCo native Z-up
    /// for WS `0.4.0` `body_poses_f32_b64`.
    pub fn body_poses_f32(&self) -> Vec<f32> {
        unsafe {
            let nbody = sys::actua_mj_model_nbody(self.model).max(0) as usize;
            let xpos = sys::actua_mj_data_xpos(self.data);
            let xquat = sys::actua_mj_data_xquat(self.data);
            let mut out = Vec::with_capacity(nbody * 7);
            for bid in 0..nbody {
                out.push(*xpos.add(bid * 3) as f32);
                out.push(*xpos.add(bid * 3 + 1) as f32);
                out.push(*xpos.add(bid * 3 + 2) as f32);
                out.push(*xquat.add(bid * 4) as f32);
                out.push(*xquat.add(bid * 4 + 1) as f32);
                out.push(*xquat.add(bid * 4 + 2) as f32);
                out.push(*xquat.add(bid * 4 + 3) as f32);
            }
            out
        }
    }

    /// Compact scalar joint positions matching `CompiledSceneGraph.joints[]` order
    /// for WS `0.4.0` `joint_qpos_f32_b64`.
    pub fn joint_qpos_f32(&self) -> Vec<f32> {
        unsafe {
            let njnt = sys::actua_mj_model_njnt(self.model).max(0) as usize;
            let jtype = sys::actua_mj_model_jnt_type(self.model);
            let jqadr = sys::actua_mj_model_jnt_qposadr(self.model);
            let qpos = sys::actua_mj_data_qpos(self.data);
            let mut out = Vec::new();
            for jid in 0..njnt {
                let jt = *jtype.add(jid);
                if jt != sys::mjJNT_HINGE && jt != sys::mjJNT_SLIDE {
                    continue;
                }
                let qadr = (*jqadr.add(jid)).max(0) as usize;
                out.push(*qpos.add(qadr) as f32);
            }
            out
        }
    }

    /// Compact millimeter-precision assembly feedback (`observe.measure`) using live `mj_geomDistance`
    /// (`distmax = 0.5m` pruning), active contacts, and dynamic body stability metrics.
    pub fn measure_assembly_report(&self) -> serde_json::Value {
        let contacts = self.contacts();
        let bodies = self.body_states();

        // 1. Top active contacts (deduplicated by body pair, worst penetration + peak normal force)
        let mut contact_map: std::collections::BTreeMap<(String, String), (f64, f64)> =
            std::collections::BTreeMap::new();
        for c in &contacts {
            let (a, b) = if c.body_a <= c.body_b {
                (c.body_a.clone(), c.body_b.clone())
            } else {
                (c.body_b.clone(), c.body_a.clone())
            };
            let pen_mm = (-c.dist_m).max(0.0) * 1000.0;
            let entry = contact_map.entry((a, b)).or_insert((0.0, 0.0));
            entry.0 = entry.0.max(pen_mm);
            entry.1 = entry.1.max(c.normal_force_n);
        }

        let mut contacts_mm: Vec<serde_json::Value> = contact_map
            .iter()
            .take(4)
            .map(|((a, b), (pen, fn_n))| {
                serde_json::json!({
                    "pair": [a, b],
                    "pen_mm": (pen * 100.0).round() / 100.0,
                    "fn_N": (fn_n * 100.0).round() / 100.0,
                })
            })
            .collect();
        contacts_mm.truncate(4);

        // 2. Minimum non-contacting clearances between distinct bodies via `mj_geomDistance`
        let mut clearances: Vec<(f64, String, String)> = Vec::new();
        unsafe {
            let ngeom = sys::actua_mj_model_ngeom(self.model).max(0) as usize;
            let gbody = sys::actua_mj_model_geom_bodyid(self.model);
            let gtype = sys::actua_mj_model_geom_type(self.model);
            let gct = sys::actua_mj_model_geom_contype(self.model);
            let gca = sys::actua_mj_model_geom_conaffinity(self.model);
            let bparent = sys::actua_mj_model_body_parentid(self.model);
            let bdof = sys::actua_mj_model_body_dofnum(self.model);

            // Collect collision geoms (skip planes & visual-only geoms) and prioritize dynamic
            // workpieces + end-effector/gripper links before capping at 48 geoms (P2-6).
            let mut col_geoms: Vec<(u8, i32, usize, &str)> = Vec::new();
            for gid in 0..ngeom {
                if *gtype.add(gid) == sys::mjGEOM_PLANE {
                    continue;
                }
                if *gct.add(gid) == 0 && *gca.add(gid) == 0 {
                    continue;
                }
                let bid = (*gbody.add(gid)).max(0) as usize;
                let bname = self
                    .body_id_to_name
                    .get(bid)
                    .map(String::as_str)
                    .unwrap_or("world");
                let is_dynamic = *bdof.add(bid) > 0;
                let lower = bname.to_ascii_lowercase();
                let is_ee_or_gripper = lower.contains("finger")
                    || lower.contains("gripper")
                    || lower.contains("hand")
                    || lower.contains("jaw")
                    || lower.contains("wrist")
                    || lower.contains("pad")
                    || lower.ends_with(".ee");
                let priority: u8 = if is_dynamic && !bname.contains('.') {
                    0 // Dynamic standalone workpieces (e.g. cup, flange_bracket, slider)
                } else if is_ee_or_gripper {
                    1 // End-effector & gripper fingertips
                } else if is_dynamic {
                    2 // Other articulated robot links
                } else {
                    3 // Static environment fixtures / tables / ramps
                };
                col_geoms.push((priority, gid as i32, bid, bname));
            }
            col_geoms.sort_by_key(|&(prio, gid, _, _)| (prio, gid));
            // Limit O(N^2) pair budget on very dense scenes
            let max_geoms = col_geoms.len().min(48);
            let mut pair_best: std::collections::BTreeMap<(String, String), f64> =
                std::collections::BTreeMap::new();
            for i in 0..max_geoms {
                let (_, g1, b1, n1) = col_geoms[i];
                let p1 = *bparent.add(b1);
                for &(_, g2, b2, n2) in col_geoms.iter().take(max_geoms).skip(i + 1) {
                    if b1 == b2 {
                        continue;
                    }
                    // Skip parent-child links (always touching at joint!)
                    let p2 = *bparent.add(b2);
                    if p1 == b2 as i32 || p2 == b1 as i32 {
                        continue;
                    }
                    // Skip internal sibling links of the same robot namespace (e.g. `arm.link1` vs `arm.link2`)
                    if let (Some((ns1, _)), Some((ns2, _))) =
                        (n1.split_once('.'), n2.split_once('.'))
                    {
                        if ns1 == ns2 {
                            continue;
                        }
                    }
                    let mut fromto = [0.0f64; 6];
                    let dist_m = sys::actua_mj_geom_distance(
                        self.model,
                        self.data,
                        g1,
                        g2,
                        0.5,
                        fromto.as_mut_ptr(),
                    );
                    if (0.0..0.499).contains(&dist_m) {
                        let key = if n1 <= n2 {
                            (n1.to_string(), n2.to_string())
                        } else {
                            (n2.to_string(), n1.to_string())
                        };
                        if !contact_map.contains_key(&key) {
                            let entry = pair_best.entry(key).or_insert(f64::INFINITY);
                            if dist_m < *entry {
                                *entry = dist_m;
                            }
                        }
                    }
                }
            }
            for ((a, b), d) in pair_best {
                clearances.push((d * 1000.0, a, b));
            }
        }
        clearances.sort_by(|x, y| x.0.total_cmp(&y.0));
        let min_clearances_mm: Vec<serde_json::Value> = clearances
            .into_iter()
            .take(3)
            .map(|(gap_mm, a, b)| {
                serde_json::json!({
                    "pair": [a, b],
                    "gap_mm": (gap_mm * 10.0).round() / 10.0,
                })
            })
            .collect();

        // 3. Dynamic non-robot body stability (only bodies with dofnum > 0)
        let mut stability: Vec<serde_json::Value> = Vec::new();
        let dynamic_bodies: std::collections::HashSet<&str> = unsafe {
            let nbody = sys::actua_mj_model_nbody(self.model).max(0) as usize;
            let bdof = sys::actua_mj_model_body_dofnum(self.model);
            let mut set = std::collections::HashSet::new();
            for bid in 1..nbody {
                if *bdof.add(bid) > 0 {
                    if let Some(name) = self.body_id_to_name.get(bid) {
                        set.insert(name.as_str());
                    }
                }
            }
            set
        };
        for b in &bodies {
            if b.mass_kg <= 0.0 || b.name.contains('.') || !dynamic_bodies.contains(b.name.as_str())
            {
                continue;
            }
            let tilt_deg = b.up_world[2].clamp(-1.0, 1.0).acos().to_degrees();
            let speed = (b.lin_vel[0].powi(2) + b.lin_vel[1].powi(2) + b.lin_vel[2].powi(2)).sqrt();
            let resting_on = contacts
                .iter()
                .find_map(|c| {
                    if c.body_a == b.name {
                        Some(c.body_b.as_str())
                    } else if c.body_b == b.name {
                        Some(c.body_a.as_str())
                    } else {
                        None
                    }
                })
                .unwrap_or("none");
            stability.push(serde_json::json!({
                "entity": b.name,
                "resting_on": resting_on,
                "com_mm": [
                    (b.com[0] * 10000.0).round() / 10.0,
                    (b.com[1] * 10000.0).round() / 10.0,
                    (b.com[2] * 10000.0).round() / 10.0,
                ],
                "tilt_deg": (tilt_deg * 10.0).round() / 10.0,
                "stable": speed < 0.05 && tilt_deg < 15.0,
            }));
            if stability.len() >= 3 {
                break;
            }
        }

        serde_json::json!({
            "min_clearances_mm": min_clearances_mm,
            "contacts_mm": contacts_mm,
            "stability": stability,
        })
    }
}
