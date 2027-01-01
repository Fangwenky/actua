// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

fn main() {
    println!("cargo:rerun-if-env-changed=MUJOCO_STATIC_DIR");
    println!("cargo:rerun-if-env-changed=MUJOCO_DIR");
    println!("cargo:rerun-if-env-changed=ACTUA_MUJOCO_CACHE_DIR");
    println!("cargo:rerun-if-env-changed=XDG_CACHE_HOME");
    println!("cargo:rerun-if-env-changed=HOME");
    println!("cargo:rerun-if-env-changed=LOCALAPPDATA");
    println!("cargo:rerun-if-env-changed=USERPROFILE");
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_LIB_DIR");
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_FRAMEWORK_DIR");
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_BIN_DIR");
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_LINK_MODE");

    if env::var("DEP_MUJOCO_LINK_MODE")
        .map(|v| v == "static")
        .unwrap_or(false)
    {
        return;
    }
    if let Ok(static_dir) = env::var("MUJOCO_STATIC_DIR") {
        if !static_dir.is_empty() {
            return;
        }
    }

    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    match target_os.as_str() {
        "linux" => {
            // Emit relocatable $ORIGIN entries strictly BEFORE the local host cache path so
            // packaged CLI binaries always prefer their bundled libmujoco.so over any host copy.
            println!("cargo:rustc-link-arg-bins=-Wl,-rpath,$ORIGIN");
            println!("cargo:rustc-link-arg-bins=-Wl,-rpath,$ORIGIN/../lib");
            if let Some(dir) = resolve_runtime_dir(&target_os) {
                println!("cargo:rustc-link-arg-bins=-Wl,-rpath,{}", dir.display());
                println!("cargo:rustc-link-arg-tests=-Wl,-rpath,{}", dir.display());
            }
        }
        "macos" => {
            // Emit relocatable @executable_path entries strictly BEFORE the local host cache path
            // so packaged CLI binaries always prefer their bundled mujoco.framework.
            println!("cargo:rustc-link-arg-bins=-Wl,-rpath,@executable_path");
            println!("cargo:rustc-link-arg-bins=-Wl,-rpath,@executable_path/../Frameworks");
            println!("cargo:rustc-link-arg-tests=-Wl,-rpath,@executable_path");
            if let Some(dir) = resolve_runtime_dir(&target_os) {
                println!("cargo:rustc-link-arg-bins=-Wl,-rpath,{}", dir.display());
                println!("cargo:rustc-link-arg-tests=-Wl,-rpath,{}", dir.display());
            }
        }
        "windows" => {
            if let Some(bin_dir) = resolve_windows_bin_dir() {
                stage_windows_mujoco_dll(&bin_dir);
            }
        }
        _ => {}
    }
}

fn resolve_runtime_dir(target_os: &str) -> Option<PathBuf> {
    if target_os == "macos" {
        if let Ok(fw_dir) = env::var("DEP_MUJOCO_FRAMEWORK_DIR") {
            if !fw_dir.is_empty() {
                return Some(PathBuf::from(fw_dir));
            }
        }
    }
    if let Ok(dep_dir) = env::var("DEP_MUJOCO_LIB_DIR") {
        if !dep_dir.is_empty() {
            return Some(PathBuf::from(dep_dir));
        }
    }
    if let Ok(mj_dir) = env::var("MUJOCO_DIR") {
        if !mj_dir.is_empty() {
            return Some(find_lib_subdir(Path::new(&mj_dir), target_os));
        }
    }
    if let Ok(cache) = env::var("ACTUA_MUJOCO_CACHE_DIR") {
        if !cache.is_empty() {
            return Some(find_lib_subdir(Path::new(&cache), target_os));
        }
    }
    for base in cache_base_dirs(target_os) {
        if let Some(found) = discover_latest_mujoco_lib(&base, target_os) {
            return Some(found);
        }
    }
    None
}

fn resolve_windows_bin_dir() -> Option<PathBuf> {
    if let Ok(bin_dir) = env::var("DEP_MUJOCO_BIN_DIR") {
        if !bin_dir.is_empty() {
            let p = PathBuf::from(bin_dir);
            if p.join("mujoco.dll").is_file() {
                return Some(p);
            }
        }
    }
    for root in candidate_roots("windows") {
        if let Some(found) = [root.join("bin"), root.join("lib"), root]
            .into_iter()
            .find(|sub| sub.join("mujoco.dll").is_file())
        {
            return Some(found);
        }
    }
    None
}

fn candidate_roots(target_os: &str) -> Vec<PathBuf> {
    let mut roots = Vec::new();
    if let Ok(mj_dir) = env::var("MUJOCO_DIR") {
        if !mj_dir.is_empty() {
            roots.push(PathBuf::from(mj_dir));
        }
    }
    if let Ok(cache) = env::var("ACTUA_MUJOCO_CACHE_DIR") {
        if !cache.is_empty() {
            roots.push(PathBuf::from(cache));
        }
    }
    for base in cache_base_dirs(target_os) {
        if let Ok(rd) = fs::read_dir(&base) {
            let mut dirs: Vec<PathBuf> = rd
                .filter_map(|e| e.ok().map(|de| de.path()))
                .filter(|p| {
                    p.is_dir()
                        && p.file_name()
                            .and_then(|n| n.to_str())
                            .map(|n| n.starts_with("mujoco-"))
                            .unwrap_or(false)
                })
                .collect();
            dirs.sort();
            if let Some(latest) = dirs.pop() {
                roots.push(latest);
            }
        }
    }
    roots
}

fn find_lib_subdir(root: &Path, target_os: &str) -> PathBuf {
    if target_os == "macos" && root.join("mujoco.framework").is_dir() {
        return root.to_path_buf();
    }
    for candidate in [root.join("lib"), root.join("lib64"), root.join("bin")] {
        if candidate.is_dir() {
            return candidate;
        }
    }
    root.join("lib")
}

fn cache_base_dirs(target_os: &str) -> Vec<PathBuf> {
    let mut out = Vec::new();
    if target_os == "windows" {
        if let Ok(local_app) = env::var("LOCALAPPDATA") {
            if !local_app.is_empty() {
                out.push(PathBuf::from(local_app).join("actua"));
            }
        }
        if let Ok(profile) = env::var("USERPROFILE") {
            if !profile.is_empty() {
                out.push(PathBuf::from(profile).join(".cache").join("actua"));
            }
        }
    }
    if let Ok(xdg) = env::var("XDG_CACHE_HOME") {
        if !xdg.is_empty() {
            out.push(PathBuf::from(xdg).join("actua"));
        }
    }
    if let Ok(home) = env::var("HOME") {
        if !home.is_empty() {
            out.push(PathBuf::from(home).join(".cache").join("actua"));
        }
    }
    out
}

fn discover_latest_mujoco_lib(actua_cache_dir: &Path, target_os: &str) -> Option<PathBuf> {
    let mut dirs: Vec<PathBuf> = fs::read_dir(actua_cache_dir)
        .ok()?
        .filter_map(|e| e.ok().map(|de| de.path()))
        .filter(|p| {
            p.is_dir()
                && p.file_name()
                    .and_then(|n| n.to_str())
                    .map(|n| n.starts_with("mujoco-"))
                    .unwrap_or(false)
        })
        .collect();
    dirs.sort();
    dirs.pop().map(|d| find_lib_subdir(&d, target_os))
}

fn stage_windows_mujoco_dll(bin_dir: &Path) {
    let src_dll = bin_dir.join("mujoco.dll");
    if !src_dll.is_file() {
        return;
    }
    let Ok(out_dir_str) = env::var("OUT_DIR") else {
        return;
    };
    let out_dir = PathBuf::from(out_dir_str);
    let Some(profile_dir) = out_dir
        .ancestors()
        .find(|p| p.file_name().and_then(|n| n.to_str()) == Some("build"))
        .and_then(|p| p.parent())
    else {
        return;
    };

    for dest_dir in [profile_dir.to_path_buf(), profile_dir.join("deps")] {
        if fs::create_dir_all(&dest_dir).is_err() {
            continue;
        }
        let dst_dll = dest_dir.join("mujoco.dll");
        let up_to_date = match (fs::metadata(&src_dll), fs::metadata(&dst_dll)) {
            (Ok(sm), Ok(dm)) if sm.len() == dm.len() => match (sm.modified(), dm.modified()) {
                (Ok(st), Ok(dt)) => dt >= st,
                _ => true,
            },
            _ => false,
        };
        if up_to_date {
            continue;
        }
        let tmp_dst = dest_dir.join(format!("mujoco.dll.{}.tmp", std::process::id()));
        if fs::copy(&src_dll, &tmp_dst).is_ok() {
            if fs::rename(&tmp_dst, &dst_dll).is_err() {
                let _ = fs::remove_file(&tmp_dst);
                if !dst_dll.is_file() {
                    let _ = fs::copy(&src_dll, &dst_dll);
                }
            }
        } else if !dst_dll.is_file() {
            let _ = fs::copy(&src_dll, &dst_dll);
        }
    }
}
