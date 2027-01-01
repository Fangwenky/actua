// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Pure-Rust lightweight Collada (`.dae`) to Wavefront (`.obj`) in-memory converter.
//!
//! Enables standard ROS2 URDF visual meshes (e.g. `franka_description`, `ur_description`)
//! to load cleanly into MuJoCo's VFS without any C++ Assimp/Collada dependencies, while
//! enforcing strict XXE (`<!DOCTYPE`/`<!ENTITY`) and OOM bounds.

use std::collections::HashMap;
use std::fmt::Write as _;

/// Maximum Collada XML input size accepted (32 MiB).
pub const MAX_DAE_INPUT_BYTES: usize = 32 * 1024 * 1024;
/// Maximum total float scalars accepted across all `<float_array>` nodes.
const MAX_DAE_FLOATS: usize = 3_000_000;
/// Maximum output triangles accepted per `.dae` mesh.
const MAX_DAE_TRIANGLES: usize = 500_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum UpAxis {
    Z,
    Y,
    X,
}

#[inline]
fn transform_axis(v: [f64; 3], up: UpAxis) -> [f64; 3] {
    match up {
        UpAxis::Z => v,
        // +90 deg around X maps +Y -> +Z and +Z -> -Y (right-handed).
        UpAxis::Y => [v[0], -v[2], v[1]],
        // +90 deg around Y maps +X -> +Z and +Z -> -X (right-handed).
        UpAxis::X => [-v[2], v[1], v[0]],
    }
}

/// Convert raw Collada `.dae` XML bytes into Wavefront `.obj` ASCII bytes in memory.
pub fn convert_dae_to_obj(bytes: &[u8], label: &str) -> Result<Vec<u8>, String> {
    if bytes.len() > MAX_DAE_INPUT_BYTES {
        return Err(format!(
            "Collada '{label}' exceeds maximum size limit ({MAX_DAE_INPUT_BYTES} bytes)"
        ));
    }
    let xml = std::str::from_utf8(bytes)
        .map_err(|e| format!("Collada '{label}' is not valid UTF-8: {e}"))?;
    if xml.contains('\0') {
        return Err(format!("Collada '{label}' contains interior NUL byte"));
    }
    let lower = xml.to_ascii_lowercase();
    if lower.contains("<!doctype") || lower.contains("<!entity") {
        return Err(format!(
            "Collada '{label}' rejected: forbidden <!DOCTYPE>/<!ENTITY> declaration"
        ));
    }

    let unit_scale = parse_unit_meter(xml).unwrap_or(1.0);
    if !unit_scale.is_finite() || unit_scale <= 0.0 || unit_scale > 1000.0 {
        return Err(format!(
            "Collada '{label}' has invalid <unit meter=\"{unit_scale}\">"
        ));
    }
    let up_axis = parse_up_axis(xml);

    let mut obj = String::with_capacity(4096);
    obj.push_str("# Converted from Collada (.dae) by Actua\n");

    let mut total_verts: usize = 0;
    let mut total_norms: usize = 0;
    let mut total_tris: usize = 0;
    let mut total_floats: usize = 0;

    let mut search_pos = 0usize;
    while let Some(mesh_slice) = find_next_element_body(xml, "mesh", &mut search_pos) {
        let mut sources: HashMap<String, Vec<f64>> = HashMap::new();
        let mut src_pos = 0usize;
        while let Some((src_attrs, src_body)) =
            find_next_element_with_attrs(mesh_slice, "source", &mut src_pos)
        {
            if let Some(id) = get_attr(&src_attrs, "id") {
                let mut fa_pos = 0usize;
                if let Some(fa_body) = find_next_element_body(src_body, "float_array", &mut fa_pos)
                {
                    let mut vals = Vec::new();
                    for tok in fa_body.split_whitespace() {
                        total_floats += 1;
                        if total_floats > MAX_DAE_FLOATS {
                            return Err(format!(
                                "Collada '{label}' exceeds maximum float count ({MAX_DAE_FLOATS})"
                            ));
                        }
                        let v = tok.parse::<f64>().unwrap_or(0.0);
                        vals.push(if v.is_finite() { v } else { 0.0 });
                    }
                    sources.insert(id, vals);
                }
            }
        }

        // Map <vertices id="..."> -> (position_source_id, optional_normal_source_id)
        let mut vertices_map: HashMap<String, (Option<String>, Option<String>)> = HashMap::new();
        let mut v_pos = 0usize;
        while let Some((v_attrs, v_body)) =
            find_next_element_with_attrs(mesh_slice, "vertices", &mut v_pos)
        {
            if let Some(vid) = get_attr(&v_attrs, "id") {
                let mut pos_src = None;
                let mut norm_src = None;
                for inp in collect_start_tag_attrs(v_body, "input") {
                    let sem = get_attr(&inp, "semantic")
                        .unwrap_or_default()
                        .to_ascii_uppercase();
                    let src =
                        get_attr(&inp, "source").map(|s| s.trim_start_matches('#').to_string());
                    if sem == "POSITION" {
                        pos_src = src;
                    } else if sem == "NORMAL" {
                        norm_src = src;
                    }
                }
                vertices_map.insert(vid, (pos_src, norm_src));
            }
        }

        // Process <triangles>, <polylist>, and <polygons> primitive groups
        for prim_tag in ["triangles", "polylist", "polygons"] {
            let mut p_pos = 0usize;
            while let Some((_p_attrs, p_body)) =
                find_next_element_with_attrs(mesh_slice, prim_tag, &mut p_pos)
            {
                let inputs = collect_start_tag_attrs(p_body, "input");
                let mut vert_offset: Option<usize> = None;
                let mut norm_offset: Option<usize> = None;
                let mut vert_source_id: Option<String> = None;
                let mut norm_source_id: Option<String> = None;
                let mut max_offset: usize = 0;

                for inp in &inputs {
                    let sem = get_attr(inp, "semantic")
                        .unwrap_or_default()
                        .to_ascii_uppercase();
                    let off = get_attr(inp, "offset")
                        .and_then(|s| s.parse::<usize>().ok())
                        .unwrap_or(0);
                    max_offset = max_offset.max(off);
                    let src =
                        get_attr(inp, "source").map(|s| s.trim_start_matches('#').to_string());
                    match sem.as_str() {
                        "VERTEX" => {
                            vert_offset = Some(off);
                            if let Some(ref vid) = src {
                                if let Some((ps, ns)) = vertices_map.get(vid) {
                                    vert_source_id = ps.clone();
                                    if norm_source_id.is_none() && ns.is_some() {
                                        norm_source_id = ns.clone();
                                        norm_offset = Some(off);
                                    }
                                } else {
                                    vert_source_id = Some(vid.clone());
                                }
                            }
                        }
                        "NORMAL" => {
                            norm_offset = Some(off);
                            norm_source_id = src;
                        }
                        _ => {}
                    }
                }

                let (Some(v_off), Some(v_src_id)) = (vert_offset, vert_source_id) else {
                    continue;
                };
                let Some(pos_floats) = sources.get(&v_src_id) else {
                    continue;
                };
                let pos_count = pos_floats.len() / 3;
                if pos_count < 3 {
                    continue;
                }

                let v_base_1 = total_verts + 1;
                for i in 0..pos_count {
                    let raw = [
                        pos_floats[i * 3] * unit_scale,
                        pos_floats[i * 3 + 1] * unit_scale,
                        pos_floats[i * 3 + 2] * unit_scale,
                    ];
                    let p = transform_axis(raw, up_axis);
                    let _ = writeln!(obj, "v {:.6} {:.6} {:.6}", p[0], p[1], p[2]);
                }
                total_verts += pos_count;

                let norm_info = norm_offset.and_then(|n_off| {
                    let n_src_id = norm_source_id.as_ref()?;
                    let n_floats = sources.get(n_src_id)?;
                    let n_count = n_floats.len() / 3;
                    if n_count == 0 {
                        return None;
                    }
                    let n_base_1 = total_norms + 1;
                    for i in 0..n_count {
                        let raw = [n_floats[i * 3], n_floats[i * 3 + 1], n_floats[i * 3 + 2]];
                        let mut n = transform_axis(raw, up_axis);
                        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                        if len > 1e-12 {
                            n[0] /= len;
                            n[1] /= len;
                            n[2] /= len;
                        } else {
                            n = [0.0, 0.0, 1.0];
                        }
                        let _ = writeln!(obj, "vn {:.6} {:.6} {:.6}", n[0], n[1], n[2]);
                    }
                    total_norms += n_count;
                    Some((n_off, n_base_1, n_count))
                });

                let stride = max_offset + 1;
                let mut vc_pos = 0usize;
                let vcounts: Option<Vec<usize>> =
                    find_next_element_body(p_body, "vcount", &mut vc_pos).map(|s| {
                        s.split_whitespace()
                            .filter_map(|t| t.parse::<usize>().ok())
                            .collect()
                    });

                let mut p_tag_pos = 0usize;
                while let Some(p_indices_str) = find_next_element_body(p_body, "p", &mut p_tag_pos)
                {
                    let indices: Vec<usize> = p_indices_str
                        .split_whitespace()
                        .filter_map(|t| t.parse::<usize>().ok())
                        .collect();

                    let poly_sizes: Vec<usize> = if prim_tag == "triangles" {
                        let n_verts_in_p = indices.len() / stride;
                        vec![3; n_verts_in_p / 3]
                    } else if let Some(ref vc) = vcounts {
                        vc.clone()
                    } else {
                        // <polygons> has one polygon per <p>
                        let n_verts_in_p = indices.len() / stride;
                        if n_verts_in_p >= 3 {
                            vec![n_verts_in_p]
                        } else {
                            Vec::new()
                        }
                    };

                    let mut cursor = 0usize;
                    for poly_n in poly_sizes {
                        if poly_n < 3 || cursor + poly_n * stride > indices.len() {
                            cursor = cursor.saturating_add(poly_n * stride);
                            continue;
                        }
                        // Fan triangulation: (0, k, k+1)
                        for k in 1..(poly_n - 1) {
                            total_tris += 1;
                            if total_tris > MAX_DAE_TRIANGLES {
                                return Err(format!(
                                    "Collada '{label}' exceeds maximum triangle count ({MAX_DAE_TRIANGLES})"
                                ));
                            }
                            let c0 = cursor;
                            let c1 = cursor + k * stride;
                            let c2 = cursor + (k + 1) * stride;
                            let v0 = indices[c0 + v_off];
                            let v1 = indices[c1 + v_off];
                            let v2 = indices[c2 + v_off];
                            if v0 >= pos_count || v1 >= pos_count || v2 >= pos_count {
                                continue;
                            }
                            if let Some((n_off, n_base_1, n_count)) = norm_info {
                                let n0 = indices[c0 + n_off];
                                let n1 = indices[c1 + n_off];
                                let n2 = indices[c2 + n_off];
                                if n0 < n_count && n1 < n_count && n2 < n_count {
                                    let _ = writeln!(
                                        obj,
                                        "f {}//{} {}//{} {}//{}",
                                        v_base_1 + v0,
                                        n_base_1 + n0,
                                        v_base_1 + v1,
                                        n_base_1 + n1,
                                        v_base_1 + v2,
                                        n_base_1 + n2
                                    );
                                    continue;
                                }
                            }
                            let _ = writeln!(
                                obj,
                                "f {} {} {}",
                                v_base_1 + v0,
                                v_base_1 + v1,
                                v_base_1 + v2
                            );
                        }
                        cursor += poly_n * stride;
                    }
                }
            }
        }
    }

    if total_tris == 0 {
        return Err(format!(
            "Collada '{label}' contained no convertible triangle geometry"
        ));
    }

    Ok(obj.into_bytes())
}

fn parse_unit_meter(xml: &str) -> Option<f64> {
    let mut pos = 0usize;
    let body = find_next_element_body(xml, "asset", &mut pos)?;
    for attrs in collect_start_tag_attrs(body, "unit") {
        if let Some(m) = get_attr(&attrs, "meter") {
            if let Ok(v) = m.parse::<f64>() {
                return Some(v);
            }
        }
    }
    None
}

fn parse_up_axis(xml: &str) -> UpAxis {
    let mut pos = 0usize;
    let Some(body) = find_next_element_body(xml, "asset", &mut pos) else {
        return UpAxis::Z;
    };
    let mut up_pos = 0usize;
    let Some(axis_str) = find_next_element_body(body, "up_axis", &mut up_pos) else {
        return UpAxis::Z;
    };
    match axis_str.trim().to_ascii_uppercase().as_str() {
        "Y_UP" => UpAxis::Y,
        "X_UP" => UpAxis::X,
        _ => UpAxis::Z,
    }
}

fn find_next_element_body<'a>(xml: &'a str, tag: &str, cursor: &mut usize) -> Option<&'a str> {
    find_next_element_with_attrs(xml, tag, cursor).map(|(_, body)| body)
}

fn find_next_element_with_attrs<'a>(
    xml: &'a str,
    tag: &str,
    cursor: &mut usize,
) -> Option<(String, &'a str)> {
    let open_pat = format!("<{tag}");
    let close_pat = format!("</{tag}>");
    while *cursor < xml.len() {
        let rel = xml[*cursor..].find(&open_pat)?;
        let start = *cursor + rel;
        let after_name = start + open_pat.len();
        let next_b = xml.as_bytes().get(after_name).copied()?;
        if !next_b.is_ascii_whitespace() && next_b != b'>' && next_b != b'/' {
            *cursor = after_name;
            continue;
        }
        let gt_rel = xml[after_name..].find('>')?;
        let gt = after_name + gt_rel;
        let attr_str = xml[after_name..gt].trim();
        if attr_str.ends_with('/') {
            *cursor = gt + 1;
            continue;
        }
        let body_start = gt + 1;
        let close_rel = xml[body_start..].find(&close_pat)?;
        let body_end = body_start + close_rel;
        *cursor = body_end + close_pat.len();
        return Some((attr_str.to_string(), &xml[body_start..body_end]));
    }
    None
}

fn collect_start_tag_attrs(xml: &str, tag: &str) -> Vec<String> {
    let open_pat = format!("<{tag}");
    let mut out = Vec::new();
    let mut cursor = 0usize;
    while cursor < xml.len() {
        let Some(rel) = xml[cursor..].find(&open_pat) else {
            break;
        };
        let start = cursor + rel;
        let after_name = start + open_pat.len();
        let Some(&next_b) = xml.as_bytes().get(after_name) else {
            break;
        };
        if !next_b.is_ascii_whitespace() && next_b != b'>' && next_b != b'/' {
            cursor = after_name;
            continue;
        }
        let Some(gt_rel) = xml[after_name..].find('>') else {
            break;
        };
        let gt = after_name + gt_rel;
        let attrs = xml[after_name..gt].trim().trim_end_matches('/').trim();
        out.push(attrs.to_string());
        cursor = gt + 1;
    }
    out
}

fn get_attr(attrs: &str, name: &str) -> Option<String> {
    let bytes = attrs.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        let k_start = i;
        while i < bytes.len()
            && !bytes[i].is_ascii_whitespace()
            && bytes[i] != b'='
            && bytes[i] != b'/'
        {
            i += 1;
        }
        if i == k_start {
            break;
        }
        let key = &attrs[k_start..i];
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || bytes[i] != b'=' {
            break;
        }
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || (bytes[i] != b'"' && bytes[i] != b'\'') {
            break;
        }
        let q = bytes[i];
        i += 1;
        let v_start = i;
        while i < bytes.len() && bytes[i] != q {
            i += 1;
        }
        if i >= bytes.len() {
            break;
        }
        let val = &attrs[v_start..i];
        i += 1;
        if key.eq_ignore_ascii_case(name) {
            return Some(val.to_string());
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE_DAE: &str = r##"<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <unit meter="0.01" name="centimeter"/>
    <up_axis>Z_UP</up_axis>
  </asset>
  <library_geometries>
    <geometry id="tet-mesh" name="tet">
      <mesh>
        <source id="tet-positions">
          <float_array id="tet-positions-array" count="12">0 0 0 10 0 0 0 10 0 0 0 10</float_array>
        </source>
        <source id="tet-normals">
          <float_array id="tet-normals-array" count="6">0 0 -1 0.57735 0.57735 0.57735</float_array>
        </source>
        <vertices id="tet-vertices">
          <input semantic="POSITION" source="#tet-positions"/>
        </vertices>
        <polylist count="2">
          <input semantic="VERTEX" source="#tet-vertices" offset="0"/>
          <input semantic="NORMAL" source="#tet-normals" offset="1"/>
          <vcount>3 3</vcount>
          <p>0 0 2 0 1 0  1 1 2 1 3 1</p>
        </polylist>
      </mesh>
    </geometry>
  </library_geometries>
</COLLADA>"##;

    #[test]
    fn converts_collada_polylist_with_unit_scaling_and_normals_to_obj() {
        let obj_bytes = convert_dae_to_obj(SAMPLE_DAE.as_bytes(), "tet.dae").unwrap();
        let obj_str = String::from_utf8(obj_bytes).unwrap();
        assert!(obj_str.contains("v 0.100000 0.000000 0.000000"));
        assert!(obj_str.contains("vn 0.000000 0.000000 -1.000000"));
        assert!(obj_str.contains("f 1//1 3//1 2//1"));
        assert!(obj_str.contains("f 2//2 3//2 4//2"));
    }

    #[test]
    fn rejects_collada_xxe_doctype() {
        let evil = b"<!DOCTYPE x [ <!ENTITY e SYSTEM \"file:///etc/passwd\"> ]><COLLADA/>";
        assert!(convert_dae_to_obj(evil, "evil.dae").is_err());
    }
}
