// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

use std::env;

fn main() {
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_LIB_DIR");
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_FRAMEWORK_DIR");
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_LINK_MODE");

    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    let link_mode = env::var("DEP_MUJOCO_LINK_MODE").unwrap_or_else(|_| "dynamic".to_string());
    if link_mode == "static" {
        return;
    }

    match target_os.as_str() {
        "linux" => {
            if let Ok(lib_dir) = env::var("DEP_MUJOCO_LIB_DIR") {
                if !lib_dir.is_empty() {
                    println!("cargo:rustc-link-arg=-Wl,-rpath,{lib_dir}");
                }
            }
        }
        "macos" => {
            let dir = env::var("DEP_MUJOCO_FRAMEWORK_DIR")
                .ok()
                .filter(|v| !v.is_empty())
                .or_else(|| {
                    env::var("DEP_MUJOCO_LIB_DIR")
                        .ok()
                        .filter(|v| !v.is_empty())
                });
            if let Some(dir) = dir {
                println!("cargo:rustc-link-arg=-Wl,-rpath,@executable_path");
                println!("cargo:rustc-link-arg=-Wl,-rpath,{dir}");
            }
        }
        _ => {}
    }
}
