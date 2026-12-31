// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

use std::env;

fn main() {
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_LIB_DIR");
    println!("cargo:rerun-if-env-changed=DEP_MUJOCO_LINK_MODE");

    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    let link_mode = env::var("DEP_MUJOCO_LINK_MODE").unwrap_or_else(|_| "dynamic".to_string());
    if link_mode == "dynamic" {
        if let Ok(lib_dir) = env::var("DEP_MUJOCO_LIB_DIR") {
            if matches!(target_os.as_str(), "linux" | "macos") {
                println!("cargo:rustc-link-arg=-Wl,-rpath,{lib_dir}");
            }
        }
    }
}
