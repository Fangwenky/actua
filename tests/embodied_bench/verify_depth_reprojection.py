#!/usr/bin/env python3
"""Multi-view RGB-D depth reprojection consistency validator for Actua Phase 2 (M2).

Aligned with PRD Section 1.3 (Phase 2 Gate #3) and Section 4:
  - Hard Gate: `< 2.0 mm` (`0.002 m`) closest-point / surface reprojection error
    between back-projected 3D world points and physical collider geometry surfaces.

Camera Frame Conventions (explicitly documented to eliminate SimCore ambiguity):
  1. `opengl_mujoco` (default — MuJoCo / OpenGL / wgpu view space):
       Camera local +X = right, +Y = up, -Z = forward.
       Image coordinates: u in [0, width-1] left->right, v in [0, height-1] top->bottom.
       Given planar optical-axis depth d > 0 (positive distance along -Z_cam, NOT radial range):
         x_cam = ((u + pixel_offset) - cx) / fx * d
         y_cam = (cy - (v + pixel_offset)) / fy * d
         z_cam = -d
  2. `opencv` (computer-vision convention):
       Camera local +X = right, +Y = down, +Z = forward.
       Given planar optical-axis depth d > 0 (positive distance along +Z_cam):
         x_cam = ((u + pixel_offset) - cx) / fx * d
         y_cam = ((v + pixel_offset) - cy) / fy * d
         z_cam = +d
  3. World transform `T_wc`: `p_world = R_wc @ p_cam + t_wc`, where `quat_wxyz = [w, x, y, z]`
     (MuJoCo quaternion ordering) rotates camera-local vectors into world coordinates.

Depth Buffer Encodings Supported:
  - `Depth32Float`: IEEE-754 float32 planar metric depth in meters.
  - `Depth16`: uint16 planar depth multiplied by configurable `depth_scale_m`
    (e.g. `0.001` = 1.0 mm/unit or `0.0001` = 0.1 mm/unit; `0` and `65535` = invalid).

Analytical Collider Primitives Supported (pure Python math, zero heavy deps):
  - `plane`, `box`, `sphere`, `cylinder` (local Z axis), `capsule` (local Z axis).
"""

from __future__ import annotations

import argparse
import base64
import datetime as dt
import json
import math
import statistics
import struct
import sys
from pathlib import Path
from typing import Any

Vec3 = tuple[float, float, float]
Mat3 = tuple[Vec3, Vec3, Vec3]

DEFAULT_MAX_ERROR_MM = 2.0


# ---------------------------------------------------------------------------
# Pure-Python 3D vector / matrix / quaternion math
# ---------------------------------------------------------------------------

def v_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def v_scale(a: Vec3, s: float) -> Vec3:
    return (a[0] * s, a[1] * s, a[2] * s)


def v_dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def v_cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def v_norm(a: Vec3) -> float:
    return math.sqrt(v_dot(a, a))


def v_normalize(a: Vec3) -> Vec3:
    n = v_norm(a)
    if n <= 1e-15:
        raise ValueError("Cannot normalize zero-length vector")
    return (a[0] / n, a[1] / n, a[2] / n)


def quat_wxyz_to_mat3(q: tuple[float, float, float, float]) -> Mat3:
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n <= 1e-15:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    w, x, y, z = w / n, x / n, y / n, z / n
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def mat3_to_quat_wxyz(m: Mat3) -> tuple[float, float, float, float]:
    r00, r01, r02 = m[0]
    r10, r11, r12 = m[1]
    r20, r21, r22 = m[2]
    tr = r00 + r11 + r22
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        return (0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s)
    if r00 > r11 and r00 > r22:
        s = math.sqrt(1.0 + r00 - r11 - r22) * 2.0
        return ((r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s)
    if r11 > r22:
        s = math.sqrt(1.0 + r11 - r00 - r22) * 2.0
        return ((r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s)
    s = math.sqrt(1.0 + r22 - r00 - r11) * 2.0
    return ((r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s)


def mat3_mul_vec(m: Mat3, v: Vec3) -> Vec3:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def mat3_t_mul_vec(m: Mat3, v: Vec3) -> Vec3:
    return (
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    )


def look_at_extrinsics(
    eye: Vec3,
    target: Vec3,
    up_hint: Vec3 = (0.0, 0.0, 1.0),
    convention: str = "opengl_mujoco",
) -> dict[str, Any]:
    """Build world-from-camera (T_wc) extrinsics facing `target` from `eye`."""
    forward = v_normalize(v_sub(target, eye))
    right = v_normalize(v_cross(forward, up_hint))
    true_up = v_cross(right, forward)

    if convention == "opengl_mujoco":
        # Columns of R_wc: [+X=right, +Y=true_up, +Z=-forward]
        neg_f = v_scale(forward, -1.0)
        r_wc: Mat3 = (
            (right[0], true_up[0], neg_f[0]),
            (right[1], true_up[1], neg_f[1]),
            (right[2], true_up[2], neg_f[2]),
        )
    elif convention == "opencv":
        # Columns of R_wc: [+X=right, +Y=-true_up (down), +Z=+forward]
        down = v_scale(true_up, -1.0)
        r_wc = (
            (right[0], down[0], forward[0]),
            (right[1], down[1], forward[1]),
            (right[2], down[2], forward[2]),
        )
    else:
        raise ValueError(f"Unsupported camera convention: {convention!r}")

    q = mat3_to_quat_wxyz(r_wc)
    return {
        "pos": list(eye),
        "quat_wxyz": list(q),
        "convention": convention,
    }


def intrinsics_from_fovy(
    width: int,
    height: int,
    fovy_deg: float,
    pixel_center_offset: float = 0.5,
) -> dict[str, Any]:
    fy = (height / 2.0) / math.tan(math.radians(fovy_deg) / 2.0)
    return {
        "width": width,
        "height": height,
        "fovy_deg": fovy_deg,
        "fx": fy,
        "fy": fy,
        "cx": width / 2.0,
        "cy": height / 2.0,
        "pixel_center_offset": pixel_center_offset,
    }


def resolve_intrinsics(cam: dict[str, Any]) -> tuple[int, int, float, float, float, float, float]:
    intr = cam.get("intrinsics", cam)
    w = int(intr["width"])
    h = int(intr["height"])
    offset = float(intr.get("pixel_center_offset", 0.5))
    if "fx" in intr and "fy" in intr:
        fx = float(intr["fx"])
        fy = float(intr["fy"])
    elif "fovy_deg" in intr:
        fy = (h / 2.0) / math.tan(math.radians(float(intr["fovy_deg"])) / 2.0)
        fx = float(intr.get("fx", fy))
    else:
        raise ValueError("Camera intrinsics require either (fx, fy) or fovy_deg")
    cx = float(intr.get("cx", w / 2.0))
    cy = float(intr.get("cy", h / 2.0))
    return w, h, fx, fy, cx, cy, offset


def resolve_extrinsics(cam: dict[str, Any]) -> tuple[Vec3, Mat3, str]:
    ext = cam.get("extrinsics", cam)
    convention = str(ext.get("convention", cam.get("convention", "opengl_mujoco")))
    if "matrix_4x4" in ext:
        m4 = ext["matrix_4x4"]
        pos = (float(m4[0][3]), float(m4[1][3]), float(m4[2][3]))
        r_wc: Mat3 = (
            (float(m4[0][0]), float(m4[0][1]), float(m4[0][2])),
            (float(m4[1][0]), float(m4[1][1]), float(m4[1][2])),
            (float(m4[2][0]), float(m4[2][1]), float(m4[2][2])),
        )
        return pos, r_wc, convention
    p = ext["pos"]
    q = ext.get("quat_wxyz", [1.0, 0.0, 0.0, 0.0])
    pos = (float(p[0]), float(p[1]), float(p[2]))
    r_wc = quat_wxyz_to_mat3((float(q[0]), float(q[1]), float(q[2]), float(q[3])))
    return pos, r_wc, convention


# ---------------------------------------------------------------------------
# Analytical Collider Surface Distance (unsigned distance to collider surface)
# ---------------------------------------------------------------------------

def collider_pose(col: dict[str, Any]) -> tuple[Vec3, Mat3]:
    p = col.get("pos", [0.0, 0.0, 0.0])
    q = col.get("quat_wxyz", [1.0, 0.0, 0.0, 0.0])
    pos = (float(p[0]), float(p[1]), float(p[2]))
    rot = quat_wxyz_to_mat3((float(q[0]), float(q[1]), float(q[2]), float(q[3])))
    return pos, rot


def point_to_collider_surface_dist(p_world: Vec3, col: dict[str, Any], pos: Vec3, rot: Mat3) -> float:
    p = mat3_t_mul_vec(rot, v_sub(p_world, pos))
    kind = col["type"]

    if kind == "plane":
        n_raw = col.get("normal", [0.0, 0.0, 1.0])
        n = v_normalize((float(n_raw[0]), float(n_raw[1]), float(n_raw[2])))
        if "half_extents" in col:
            hx, hy = float(col["half_extents"][0]), float(col["half_extents"][1])
            dx = max(abs(p[0]) - hx, 0.0)
            dy = max(abs(p[1]) - hy, 0.0)
            dz = abs(p[2])
            return math.sqrt(dx * dx + dy * dy + dz * dz)
        return abs(v_dot(p, n))

    if kind == "sphere":
        r = float(col["radius"])
        return abs(v_norm(p) - r)

    if kind == "box":
        hx, hy, hz = (float(col["half_extents"][0]), float(col["half_extents"][1]), float(col["half_extents"][2]))
        qx = abs(p[0]) - hx
        qy = abs(p[1]) - hy
        qz = abs(p[2]) - hz
        out = math.sqrt(max(qx, 0.0) ** 2 + max(qy, 0.0) ** 2 + max(qz, 0.0) ** 2)
        inside = min(max(qx, qy, qz), 0.0)
        return abs(out + inside)

    if kind == "cylinder":
        r = float(col["radius"])
        hh = float(col["half_height"])
        dr = math.hypot(p[0], p[1]) - r
        dz = abs(p[2]) - hh
        out = math.hypot(max(dr, 0.0), max(dz, 0.0))
        inside = min(max(dr, dz), 0.0)
        return abs(out + inside)

    if kind == "capsule":
        r = float(col["radius"])
        hh = float(col["half_height"])
        zc = max(-hh, min(hh, p[2]))
        d = math.sqrt(p[0] * p[0] + p[1] * p[1] + (p[2] - zc) ** 2) - r
        return abs(d)

    raise ValueError(f"Unsupported collider primitive type: {kind!r}")


# ---------------------------------------------------------------------------
# Analytical Ray-Primitive Intersections (for synthetic self-test ground truth)
# ---------------------------------------------------------------------------

def ray_intersect_collider(ro_w: Vec3, rd_w: Vec3, col: dict[str, Any], pos: Vec3, rot: Mat3) -> float | None:
    ro = mat3_t_mul_vec(rot, v_sub(ro_w, pos))
    rd = mat3_t_mul_vec(rot, rd_w)
    kind = col["type"]
    eps = 1e-9

    if kind == "plane":
        n_raw = col.get("normal", [0.0, 0.0, 1.0])
        n = v_normalize((float(n_raw[0]), float(n_raw[1]), float(n_raw[2])))
        denom = v_dot(rd, n)
        if abs(denom) < eps:
            return None
        t = -v_dot(ro, n) / denom
        if t <= eps:
            return None
        if "half_extents" in col:
            hx, hy = float(col["half_extents"][0]), float(col["half_extents"][1])
            hit = v_add(ro, v_scale(rd, t))
            if abs(hit[0]) > hx + 1e-9 or abs(hit[1]) > hy + 1e-9:
                return None
        return t

    if kind == "sphere":
        r = float(col["radius"])
        b = v_dot(ro, rd)
        c = v_dot(ro, ro) - r * r
        disc = b * b - c
        if disc < 0.0:
            return None
        s = math.sqrt(disc)
        t0 = -b - s
        if t0 > eps:
            return t0
        t1 = -b + s
        return t1 if t1 > eps else None

    if kind == "box":
        hx, hy, hz = (float(col["half_extents"][0]), float(col["half_extents"][1]), float(col["half_extents"][2]))
        tmin = -math.inf
        tmax = math.inf
        for i, h in enumerate((hx, hy, hz)):
            if abs(rd[i]) < 1e-12:
                if abs(ro[i]) > h:
                    return None
            else:
                inv = 1.0 / rd[i]
                t1 = (-h - ro[i]) * inv
                t2 = (h - ro[i]) * inv
                if t1 > t2:
                    t1, t2 = t2, t1
                tmin = max(tmin, t1)
                tmax = min(tmax, t2)
                if tmin > tmax:
                    return None
        if tmin > eps:
            return tmin
        return tmax if tmax > eps else None

    if kind == "cylinder":
        r = float(col["radius"])
        hh = float(col["half_height"])
        best: float | None = None
        # Lateral surface: (ro.x + t*rd.x)^2 + (ro.y + t*rd.y)^2 = r^2
        a = rd[0] * rd[0] + rd[1] * rd[1]
        b = 2.0 * (ro[0] * rd[0] + ro[1] * rd[1])
        c = ro[0] * ro[0] + ro[1] * ro[1] - r * r
        if a > 1e-12:
            disc = b * b - 4.0 * a * c
            if disc >= 0.0:
                sq = math.sqrt(disc)
                for t in ((-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a)):
                    if t > eps:
                        z = ro[2] + t * rd[2]
                        if -hh - 1e-9 <= z <= hh + 1e-9:
                            if best is None or t < best:
                                best = t
        # End caps z = +/- hh
        if abs(rd[2]) > 1e-12:
            for z_cap in (-hh, hh):
                t = (z_cap - ro[2]) / rd[2]
                if t > eps and (best is None or t < best):
                    x = ro[0] + t * rd[0]
                    y = ro[1] + t * rd[1]
                    if x * x + y * y <= r * r + 1e-9:
                        best = t
        return best

    if kind == "capsule":
        r = float(col["radius"])
        hh = float(col["half_height"])
        best = None
        # Cylindrical midsection
        a = rd[0] * rd[0] + rd[1] * rd[1]
        b = 2.0 * (ro[0] * rd[0] + ro[1] * rd[1])
        c = ro[0] * ro[0] + ro[1] * ro[1] - r * r
        if a > 1e-12:
            disc = b * b - 4.0 * a * c
            if disc >= 0.0:
                sq = math.sqrt(disc)
                for t in ((-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a)):
                    if t > eps:
                        z = ro[2] + t * rd[2]
                        if -hh <= z <= hh and (best is None or t < best):
                            best = t
        # Hemispherical caps centered at (0, 0, +/- hh)
        for zc in (-hh, hh):
            oc = (ro[0], ro[1], ro[2] - zc)
            sb = v_dot(oc, rd)
            sc = v_dot(oc, oc) - r * r
            disc = sb * sb - sc
            if disc >= 0.0:
                sq = math.sqrt(disc)
                for t in (-sb - sq, -sb + sq):
                    if t > eps and (best is None or t < best):
                        best = t
        return best

    raise ValueError(f"Unsupported collider primitive type: {kind!r}")


def render_synthetic_depth(
    cam: dict[str, Any],
    colliders: list[dict[str, Any]],
    *,
    depth_format: str = "Depth32Float",
    depth_scale_m: float = 0.0001,
) -> bytes:
    """Ray-cast exact planar optical-axis depth buffer for a camera and collider scene."""
    w, h, fx, fy, cx, cy, offset = resolve_intrinsics(cam)
    cam_pos, r_wc, convention = resolve_extrinsics(cam)
    near = float(cam.get("near", 0.03))
    far = float(cam.get("far", 5.0))
    prepped = [(col, *collider_pose(col)) for col in colliders]

    out_f32: list[float] = []
    for v in range(h):
        for u in range(w):
            x_n = ((u + offset) - cx) / fx
            if convention == "opengl_mujoco":
                y_n = (cy - (v + offset)) / fy
                ray_cam = v_normalize((x_n, y_n, -1.0))
                z_axis_cos = -ray_cam[2]
            else:
                y_n = ((v + offset) - cy) / fy
                ray_cam = v_normalize((x_n, y_n, 1.0))
                z_axis_cos = ray_cam[2]

            ray_w = mat3_mul_vec(r_wc, ray_cam)
            best_t: float | None = None
            for col, pos, rot in prepped:
                t_hit = ray_intersect_collider(cam_pos, ray_w, col, pos, rot)
                if t_hit is not None:
                    z_planar = t_hit * z_axis_cos
                    if near <= z_planar <= far and (best_t is None or t_hit < best_t):
                        best_t = t_hit
            if best_t is None:
                out_f32.append(0.0)
            else:
                out_f32.append(best_t * z_axis_cos)

    if depth_format == "Depth32Float":
        return struct.pack(f"<{len(out_f32)}f", *out_f32)
    if depth_format == "Depth16":
        u16_vals = [
            0 if d <= 0.0 else min(65534, max(1, int(round(d / depth_scale_m))))
            for d in out_f32
        ]
        return struct.pack(f"<{len(u16_vals)}H", *u16_vals)
    raise ValueError(f"Unsupported depth_format: {depth_format!r}")


# ---------------------------------------------------------------------------
# Depth Buffer Decoding & Back-Projection Verification
# ---------------------------------------------------------------------------

def decode_depth_meters(
    cam: dict[str, Any],
    base_dir: Path | None = None,
) -> tuple[list[float], str]:
    w, h, *_ = resolve_intrinsics(cam)
    expected = w * h
    fmt = str(cam.get("depth_format", "Depth32Float"))
    depth_scale_m = float(cam.get("depth_scale_m", 0.001))

    if "depth_values" in cam:
        raw_vals = cam["depth_values"]
        if len(raw_vals) != expected:
            raise ValueError(f"depth_values length {len(raw_vals)} != {expected}")
        if fmt == "Depth16":
            return [0.0 if (v <= 0 or v >= 65535) else float(v) * depth_scale_m for v in raw_vals], fmt
        return [float(v) for v in raw_vals], fmt

    raw_bytes: bytes | None = None
    if "depth_bytes" in cam and isinstance(cam["depth_bytes"], (bytes, bytearray)):
        raw_bytes = bytes(cam["depth_bytes"])
    elif "depth_b64" in cam:
        raw_bytes = base64.b64decode(cam["depth_b64"])
    elif "depth_file" in cam:
        p = Path(cam["depth_file"])
        if not p.is_absolute() and base_dir is not None:
            p = base_dir / p
        raw_bytes = p.read_bytes()

    if raw_bytes is None:
        raise ValueError(f"Camera {cam.get('name', '<unnamed>')} has no depth_bytes, depth_b64, depth_file, or depth_values")

    if fmt == "Depth32Float":
        if len(raw_bytes) != expected * 4:
            raise ValueError(f"Depth32Float byte size {len(raw_bytes)} != {expected * 4}")
        return list(struct.unpack(f"<{expected}f", raw_bytes)), fmt
    if fmt == "Depth16":
        if len(raw_bytes) != expected * 2:
            raise ValueError(f"Depth16 byte size {len(raw_bytes)} != {expected * 2}")
        u16 = struct.unpack(f"<{expected}H", raw_bytes)
        return [0.0 if (v == 0 or v == 65535) else v * depth_scale_m for v in u16], fmt
    raise ValueError(f"Unsupported depth_format: {fmt!r}")


def backproject_camera(
    cam: dict[str, Any],
    colliders: list[dict[str, Any]],
    *,
    base_dir: Path | None = None,
    stride: int = 1,
    flip_y: bool = False,
) -> tuple[dict[str, Any], list[Vec3], list[float]]:
    w, h, fx, fy, cx, cy, offset = resolve_intrinsics(cam)
    cam_pos, r_wc, convention = resolve_extrinsics(cam)
    near = float(cam.get("near", 0.03))
    far = float(cam.get("far", 10.0))
    depths, fmt = decode_depth_meters(cam, base_dir=base_dir)
    prepped = [(col, *collider_pose(col)) for col in colliders]

    errors_m: list[float] = []
    world_points: list[Vec3] = []
    for v in range(0, h, stride):
        v_src = (h - 1 - v) if flip_y else v
        row_off = v_src * w
        for u in range(0, w, stride):
            d = depths[row_off + u]
            if not math.isfinite(d) or d < near or d >= far:
                continue
            x_cam = ((u + offset) - cx) / fx * d
            if convention == "opengl_mujoco":
                y_cam = (cy - (v + offset)) / fy * d
                z_cam = -d
            elif convention == "opencv":
                y_cam = ((v + offset) - cy) / fy * d
                z_cam = d
            else:
                raise ValueError(f"Unsupported convention: {convention!r}")

            p_w = v_add(cam_pos, mat3_mul_vec(r_wc, (x_cam, y_cam, z_cam)))
            min_err = min(point_to_collider_surface_dist(p_w, col, pos, rot) for col, pos, rot in prepped)
            errors_m.append(min_err)
            world_points.append(p_w)

    if not errors_m:
        raise ValueError(f"Camera {cam.get('name', '<unnamed>')} produced 0 valid depth pixels within [{near}, {far}]m")

    s_err = sorted(errors_m)
    p99_idx = min(len(s_err) - 1, int(math.floor(0.99 * (len(s_err) - 1))))
    stats = {
        "camera": cam.get("name", "camera"),
        "convention": convention,
        "depth_format": fmt,
        "depth_scale_m": cam.get("depth_scale_m") if fmt == "Depth16" else None,
        "resolution": [w, h],
        "valid_pixels": len(errors_m),
        "max_error_mm": round(s_err[-1] * 1000.0, 6),
        "p99_error_mm": round(s_err[p99_idx] * 1000.0, 6),
        "mean_error_mm": round(statistics.fmean(s_err) * 1000.0, 6),
    }
    return stats, world_points, depths


def compute_multiview_consistency(
    cam_a: dict[str, Any],
    points_a: list[Vec3],
    cam_b: dict[str, Any],
    depths_b: list[float],
) -> dict[str, Any]:
    """Project 3D world points from camera A into camera B and measure depth agreement on co-visible pixels."""
    w, h, fx, fy, cx, cy, offset = resolve_intrinsics(cam_b)
    cam_pos, r_wc, convention = resolve_extrinsics(cam_b)
    near = float(cam_b.get("near", 0.03))
    far = float(cam_b.get("far", 10.0))

    diffs_m: list[float] = []
    for pw in points_a:
        pc = mat3_t_mul_vec(r_wc, v_sub(pw, cam_pos))
        if convention == "opengl_mujoco":
            d_proj = -pc[2]
            if d_proj < near or d_proj >= far:
                continue
            u_f = (pc[0] / d_proj) * fx + cx - offset
            v_f = cy - (pc[1] / d_proj) * fy - offset
        else:
            d_proj = pc[2]
            if d_proj < near or d_proj >= far:
                continue
            u_f = (pc[0] / d_proj) * fx + cx - offset
            v_f = (pc[1] / d_proj) * fy + cy - offset

        u = int(round(u_f))
        v = int(round(v_f))
        if 0 <= u < w and 0 <= v < h:
            d_obs = depths_b[v * w + u]
            if math.isfinite(d_obs) and near <= d_obs < far:
                diff = abs(d_proj - d_obs)
                # Ignore occluded points (> 15mm behind front surface in view B)
                if diff < 0.015:
                    diffs_m.append(diff)

    if not diffs_m:
        return {"pair": [cam_a.get("name"), cam_b.get("name")], "covisible_points": 0, "p50_diff_mm": None}
    s = sorted(diffs_m)
    return {
        "pair": [cam_a.get("name"), cam_b.get("name")],
        "covisible_points": len(s),
        "p50_diff_mm": round(s[len(s) // 2] * 1000.0, 4),
        "mean_diff_mm": round(statistics.fmean(s) * 1000.0, 4),
    }


def evaluate_scene(
    scene: dict[str, Any],
    *,
    max_error_mm: float = DEFAULT_MAX_ERROR_MM,
    base_dir: Path | None = None,
    stride: int = 1,
) -> dict[str, Any]:
    colliders = scene["colliders"]
    cameras = scene["cameras"]
    per_camera: list[dict[str, Any]] = []
    cam_points: list[tuple[dict[str, Any], list[Vec3], list[float]]] = []

    for cam in cameras:
        stats, pts, depths = backproject_camera(cam, colliders, base_dir=base_dir, stride=stride)
        stats["passed"] = stats["max_error_mm"] < max_error_mm
        per_camera.append(stats)
        cam_points.append((cam, pts, depths))

    cross_views: list[dict[str, Any]] = []
    if len(cam_points) >= 2:
        c0, p0, d0 = cam_points[0]
        c1, p1, d1 = cam_points[1]
        cross_views.append(compute_multiview_consistency(c0, p0, c1, d1))
        cross_views.append(compute_multiview_consistency(c1, p1, c0, d0))

    overall_max_mm = max(c["max_error_mm"] for c in per_camera)
    passed = all(c["passed"] for c in per_camera)
    return {
        "gate_max_error_mm": max_error_mm,
        "overall_max_error_mm": overall_max_mm,
        "passed": passed,
        "per_camera": per_camera,
        "multiview_cross_consistency": cross_views,
    }


def build_scenario_c_scene() -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Synthetic Scenario C tabletop grasping scene (table + mug + rotated box + sphere + capsule)."""
    yaw30 = math.radians(30.0)
    q_yaw30 = [math.cos(yaw30 / 2.0), 0.0, 0.0, math.sin(yaw30 / 2.0)]
    pitch40 = math.radians(40.0)
    q_pitch40 = [math.cos(pitch40 / 2.0), 0.0, math.sin(pitch40 / 2.0), 0.0]

    colliders = [
        {"name": "floor", "type": "plane", "pos": [0.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0]},
        {"name": "table", "type": "box", "pos": [0.0, 0.0, 0.375], "half_extents": [0.60, 0.40, 0.375]},
        {"name": "cup", "type": "cylinder", "pos": [0.12, -0.06, 0.805], "radius": 0.042, "half_height": 0.055},
        {"name": "target_block", "type": "box", "pos": [0.02, 0.14, 0.785], "half_extents": [0.04, 0.03, 0.035], "quat_wxyz": q_yaw30},
        {"name": "ee_marker", "type": "sphere", "pos": [0.10, -0.05, 0.98], "radius": 0.025},
        {"name": "arm_forearm", "type": "capsule", "pos": [-0.14, -0.04, 0.96], "radius": 0.022, "half_height": 0.09, "quat_wxyz": q_pitch40},
    ]

    cam_wrist = {
        "name": "cam_wrist",
        "intrinsics": intrinsics_from_fovy(48, 48, 65.0),
        "extrinsics": look_at_extrinsics((0.02, -0.18, 1.12), (0.10, -0.04, 0.81), convention="opengl_mujoco"),
        "near": 0.03,
        "far": 2.5,
    }
    cam_front = {
        "name": "cam_front",
        "intrinsics": intrinsics_from_fovy(64, 48, 55.0),
        "extrinsics": look_at_extrinsics((0.65, 0.0, 1.30), (0.05, 0.0, 0.82), convention="opengl_mujoco"),
        "near": 0.05,
        "far": 3.5,
    }
    return colliders, [cam_wrist, cam_front]


def run_self_test(max_error_mm: float = DEFAULT_MAX_ERROR_MM) -> tuple[dict[str, Any], int]:
    colliders, base_cams = build_scenario_c_scene()

    # Test 1: Depth32Float (exact analytical back-projection -> < 1e-6 m, gate < 2.0 mm)
    cams_f32 = []
    for c in base_cams:
        buf = render_synthetic_depth(c, colliders, depth_format="Depth32Float")
        cams_f32.append({**c, "depth_format": "Depth32Float", "depth_bytes": buf})
    res_f32 = evaluate_scene({"colliders": colliders, "cameras": cams_f32}, max_error_mm=max_error_mm)
    f32_exact_ok = res_f32["passed"] and res_f32["overall_max_error_mm"] < 1e-3  # < 1 micron!

    # Test 2: Depth16 at 1.0mm scale (0.001m) and 0.1mm scale (0.0001m)
    cams_d16_1mm = []
    for c in base_cams:
        buf = render_synthetic_depth(c, colliders, depth_format="Depth16", depth_scale_m=0.001)
        cams_d16_1mm.append({**c, "depth_format": "Depth16", "depth_scale_m": 0.001, "depth_bytes": buf})
    res_d16_1mm = evaluate_scene({"colliders": colliders, "cameras": cams_d16_1mm}, max_error_mm=max_error_mm)

    cams_d16_01mm = []
    for c in base_cams:
        buf = render_synthetic_depth(c, colliders, depth_format="Depth16", depth_scale_m=0.0001)
        cams_d16_01mm.append({**c, "depth_format": "Depth16", "depth_scale_m": 0.0001, "depth_bytes": buf})
    res_d16_01mm = evaluate_scene({"colliders": colliders, "cameras": cams_d16_01mm}, max_error_mm=max_error_mm)

    # Test 3: OpenCV (+Z forward) camera convention parity
    cam_cv = {
        "name": "cam_front_opencv",
        "intrinsics": intrinsics_from_fovy(48, 36, 55.0),
        "extrinsics": look_at_extrinsics((0.65, 0.0, 1.30), (0.05, 0.0, 0.82), convention="opencv"),
        "near": 0.05,
        "far": 3.5,
    }
    cam_cv["depth_format"] = "Depth32Float"
    cam_cv["depth_bytes"] = render_synthetic_depth(cam_cv, colliders, depth_format="Depth32Float")
    res_cv = evaluate_scene({"colliders": colliders, "cameras": [cam_cv]}, max_error_mm=max_error_mm)
    cv_ok = res_cv["passed"] and res_cv["overall_max_error_mm"] < 1e-3

    # Negative Test A: Inject +5.0 mm camera extrinsic offset -> must FAIL < 2.0 mm gate
    bad_ext_cam = dict(cams_f32[0])
    bad_ext = dict(bad_ext_cam["extrinsics"])
    p = list(bad_ext["pos"])
    p[2] += 0.005  # +5 mm Z offset
    bad_ext["pos"] = p
    bad_ext_cam["extrinsics"] = bad_ext
    res_neg_offset = evaluate_scene({"colliders": colliders, "cameras": [bad_ext_cam]}, max_error_mm=max_error_mm)
    neg_offset_caught = (not res_neg_offset["passed"]) and res_neg_offset["overall_max_error_mm"] >= 4.0

    # Negative Test B: Flipped Y depth buffer readback bug -> must FAIL < 2.0 mm gate
    flip_stats, _, _ = backproject_camera(cams_f32[0], colliders, flip_y=True)
    neg_flip_caught = flip_stats["max_error_mm"] >= max_error_mm

    all_passed = all(
        [
            f32_exact_ok,
            res_d16_1mm["passed"],
            res_d16_01mm["passed"],
            cv_ok,
            neg_offset_caught,
            neg_flip_caught,
        ]
    )

    report = {
        "tool": "verify_depth_reprojection",
        "mode": "self_test",
        "gate_max_error_mm": max_error_mm,
        "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "depth32float_opengl": res_f32,
        "depth16_1mm_opengl": res_d16_1mm,
        "depth16_0p1mm_opengl": res_d16_01mm,
        "depth32float_opencv": res_cv,
        "negative_tests": {
            "extrinsic_5mm_offset_caught": neg_offset_caught,
            "extrinsic_5mm_measured_max_mm": res_neg_offset["overall_max_error_mm"],
            "flipped_y_axis_caught": neg_flip_caught,
            "flipped_y_measured_max_mm": flip_stats["max_error_mm"],
        },
        "passed": all_passed,
    }

    print(
        f"  [{'PASS' if f32_exact_ok else 'FAIL'}] Depth32Float (opengl_mujoco, 2 cams): "
        f"max_err={res_f32['overall_max_error_mm']:.6f} mm (gate < {max_error_mm:.1f} mm)"
    )
    print(
        f"  [{'PASS' if res_d16_1mm['passed'] else 'FAIL'}] Depth16 (scale=1.0mm, 2 cams): "
        f"max_err={res_d16_1mm['overall_max_error_mm']:.4f} mm (gate < {max_error_mm:.1f} mm)"
    )
    print(
        f"  [{'PASS' if res_d16_01mm['passed'] else 'FAIL'}] Depth16 (scale=0.1mm, 2 cams): "
        f"max_err={res_d16_01mm['overall_max_error_mm']:.4f} mm (gate < {max_error_mm:.1f} mm)"
    )
    print(
        f"  [{'PASS' if cv_ok else 'FAIL'}] Depth32Float (opencv +Z convention): "
        f"max_err={res_cv['overall_max_error_mm']:.6f} mm"
    )
    print(
        f"  [{'PASS' if neg_offset_caught else 'FAIL'}] Negative test (5mm extrinsic offset caught): "
        f"max_err={res_neg_offset['overall_max_error_mm']:.3f} mm"
    )
    print(
        f"  [{'PASS' if neg_flip_caught else 'FAIL'}] Negative test (flipped Y readback caught): "
        f"max_err={flip_stats['max_error_mm']:.3f} mm"
    )
    print(f"{'PASS' if all_passed else 'FAIL'}: Depth reprojection consistency self-test completed.")
    return report, (0 if all_passed else 1)


def render_markdown(report: dict[str, Any]) -> str:
    verdict = "PASS" if report["passed"] else "FAIL"
    gate = report["gate_max_error_mm"]
    if report["mode"] == "self_test":
        f32 = report["depth32float_opengl"]
        d16_1 = report["depth16_1mm_opengl"]
        d16_01 = report["depth16_0p1mm_opengl"]
        cv = report["depth32float_opencv"]
        neg = report["negative_tests"]
        lines = [
            f"### Multi-View Depth Reprojection Gate (`< {gate:.1f} mm`) — **{verdict}**",
            "",
            "| Test Profile | Convention | Max Error (mm) | Gate | Status |",
            "| :--- | :--- | ---: | :---: | :---: |",
            f"| Dual-Cam `Depth32Float` | `opengl_mujoco` | `{f32['overall_max_error_mm']:.6f}` | `< {gate:.1f} mm` | `{'PASS' if f32['passed'] else 'FAIL'}` |",
            f"| Dual-Cam `Depth16` (`1.0 mm` scale) | `opengl_mujoco` | `{d16_1['overall_max_error_mm']:.4f}` | `< {gate:.1f} mm` | `{'PASS' if d16_1['passed'] else 'FAIL'}` |",
            f"| Dual-Cam `Depth16` (`0.1 mm` scale) | `opengl_mujoco` | `{d16_01['overall_max_error_mm']:.4f}` | `< {gate:.1f} mm` | `{'PASS' if d16_01['passed'] else 'FAIL'}` |",
            f"| Single-Cam `Depth32Float` | `opencv` | `{cv['overall_max_error_mm']:.6f}` | `< {gate:.1f} mm` | `{'PASS' if cv['passed'] else 'FAIL'}` |",
            f"| Negative: `+5 mm` Extrinsic Offset | `opengl_mujoco` | `{neg['extrinsic_5mm_measured_max_mm']:.3f}` | must fail | `{'PASS' if neg['extrinsic_5mm_offset_caught'] else 'FAIL'}` |",
            f"| Negative: Flipped Y Readback | `opengl_mujoco` | `{neg['flipped_y_measured_max_mm']:.3f}` | must fail | `{'PASS' if neg['flipped_y_axis_caught'] else 'FAIL'}` |",
            "",
        ]
        return "\n".join(lines)

    res = report["result"]
    lines = [
        f"### Multi-View Depth Reprojection Gate (`< {gate:.1f} mm`) — **{verdict}**",
        "",
        "| Camera | Format | Valid Pixels | Mean (mm) | P99 (mm) | Max (mm) | Status |",
        "| :--- | :--- | ---: | ---: | ---: | ---: | :---: |",
    ]
    for c in res["per_camera"]:
        lines.append(
            f"| `{c['camera']}` | `{c['depth_format']}` | {c['valid_pixels']} | "
            f"`{c['mean_error_mm']:.4f}` | `{c['p99_error_mm']:.4f}` | `{c['max_error_mm']:.4f}` | "
            f"`{'PASS' if c['passed'] else 'FAIL'}` |"
        )
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Verify multi-view RGB-D depth back-projection accuracy (< 2.0 mm vs physical colliders)."
    )
    parser.add_argument("--self-test", action="store_true", help="Run synthetic multi-view Depth32Float/Depth16 & negative self-tests.")
    parser.add_argument("--scene-fixture", type=Path, default=None, help="Path to JSON scene fixture with colliders and camera depth buffers.")
    parser.add_argument("--max-error-mm", type=float, default=DEFAULT_MAX_ERROR_MM, help="Hard max reprojection error gate in mm (default: 2.0).")
    parser.add_argument("--stride", type=int, default=1, help="Pixel sampling stride for large depth buffers (default: 1).")
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON report.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Write Markdown report.")
    args = parser.parse_args()

    if args.self_test:
        report, rc = run_self_test(max_error_mm=args.max_error_mm)
    elif args.scene_fixture:
        scene = json.loads(args.scene_fixture.read_text(encoding="utf-8"))
        res = evaluate_scene(
            scene,
            max_error_mm=args.max_error_mm,
            base_dir=args.scene_fixture.parent,
            stride=max(1, args.stride),
        )
        report = {
            "tool": "verify_depth_reprojection",
            "mode": "fixture",
            "fixture": str(args.scene_fixture),
            "gate_max_error_mm": args.max_error_mm,
            "timestamp_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
            "result": res,
            "passed": res["passed"],
        }
        rc = 0 if res["passed"] else 1
        print(
            f"{'PASS' if res['passed'] else 'FAIL'}: Depth reprojection max_error={res['overall_max_error_mm']:.4f} mm "
            f"(gate < {args.max_error_mm:.1f} mm)."
        )
    else:
        print("ERROR: Provide --self-test or --scene-fixture <path>.", file=sys.stderr)
        return 2

    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    if args.markdown_out:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(render_markdown(report), encoding="utf-8")

    return rc


if __name__ == "__main__":
    raise SystemExit(main())
