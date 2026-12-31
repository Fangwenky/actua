// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

use std::env;
use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-env-changed=MUJOCO_STATIC_DIR");
    println!("cargo:rerun-if-env-changed=MUJOCO_DIR");
    println!("cargo:rerun-if-env-changed=ACTUA_MUJOCO_CACHE_DIR");

    if env::var_os("MUJOCO_STATIC_DIR").is_some() {
        return;
    }
    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if !matches!(target_os.as_str(), "linux" | "macos") {
        return;
    }
    let lib_dir = if let Ok(mj_dir) = env::var("MUJOCO_DIR") {
        PathBuf::from(mj_dir).join("lib")
    } else if let Ok(cache) = env::var("ACTUA_MUJOCO_CACHE_DIR") {
        PathBuf::from(cache).join("lib")
    } else if let Ok(xdg) = env::var("XDG_CACHE_HOME") {
        PathBuf::from(xdg)
            .join("actua")
            .join("mujoco-4.2.0")
            .join("lib")
    } else if let Ok(home) = env::var("HOME") {
        PathBuf::from(home)
            .join(".cache")
            .join("actua")
            .join("mujoco-4.2.0")
            .join("lib")
    } else {
        return;
    };
    if lib_dir.is_dir() {
        println!("cargo:rustc-link-arg-bins=-Wl,-rpath,{}", lib_dir.display());
        println!(
            "cargo:rustc-link-arg-tests=-Wl,-rpath,{}",
            lib_dir.display()
        );
    }
}
