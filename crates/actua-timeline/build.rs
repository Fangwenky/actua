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
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_LIB_DIR");
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_FRAMEWORK_DIR");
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
    if !matches!(target_os.as_str(), "linux" | "macos") {
        return;
    }
    if let Some(dir) = resolve_runtime_dir(&target_os) {
        println!("cargo:rustc-link-arg-tests=-Wl,-rpath,{}", dir.display());
        if target_os == "macos" {
            println!("cargo:rustc-link-arg-tests=-Wl,-rpath,@executable_path");
        }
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
    for base in cache_base_dirs() {
        if let Some(found) = discover_latest_mujoco_lib(&base, target_os) {
            return Some(found);
        }
    }
    None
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

fn cache_base_dirs() -> Vec<PathBuf> {
    let mut out = Vec::new();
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
