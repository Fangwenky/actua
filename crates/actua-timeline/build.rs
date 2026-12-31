// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

use std::env;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-env-changed=MUJOCO_STATIC_DIR");
    println!("cargo:rerun-if-env-changed=MUJOCO_DIR");
    println!("cargo:rerun-if-env-changed=ACTUA_MUJOCO_CACHE_DIR");
    println!("cargo:rerun-if-env-changed=XDG_CACHE_HOME");
    println!("cargo:rerun-if-env-changed=HOME");
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_LIB_DIR");

    if let Ok(static_dir) = env::var("MUJOCO_STATIC_DIR") {
        if !static_dir.is_empty() {
            return;
        }
    }

    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if !matches!(target_os.as_str(), "linux" | "macos") {
        return;
    }

    let lib_dir = if let Ok(dep_dir) = env::var("DEP_MUJOCO_LIB_DIR") {
        if !dep_dir.is_empty() {
            Some(PathBuf::from(dep_dir))
        } else {
            resolve_lib_dir()
        }
    } else {
        resolve_lib_dir()
    };

    if let Some(dir) = lib_dir {
        // Emit unconditionally so cold-cache parallel builds with actua-mujoco-sys
        // always bake the correct runtime rpath into actua-timeline test binaries.
        println!("cargo:rustc-link-arg-tests=-Wl,-rpath,{}", dir.display());
    }
}

fn resolve_lib_dir() -> Option<PathBuf> {
    if let Ok(mj_dir) = env::var("MUJOCO_DIR") {
        if !mj_dir.is_empty() {
            let root = PathBuf::from(mj_dir);
            for candidate in [root.join("lib"), root.join("lib64"), root.join("bin")] {
                if candidate.is_dir() {
                    return Some(candidate);
                }
            }
            return Some(root.join("lib"));
        }
    }
    if let Ok(cache) = env::var("ACTUA_MUJOCO_CACHE_DIR") {
        if !cache.is_empty() {
            return Some(PathBuf::from(cache).join("lib"));
        }
    }
    if let Ok(xdg) = env::var("XDG_CACHE_HOME") {
        if !xdg.is_empty() {
            return Some(
                PathBuf::from(xdg)
                    .join("actua")
                    .join("mujoco-4.2.0")
                    .join("lib"),
            );
        }
    }
    if let Ok(home) = env::var("HOME") {
        if !home.is_empty() {
            return Some(
                PathBuf::from(home)
                    .join(".cache")
                    .join("actua")
                    .join("mujoco-4.2.0")
                    .join("lib"),
            );
        }
    }
    None
}
