// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

use sha2::{Digest, Sha256};
use std::env;
use std::fs;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::Command;

const MUJOCO_VERSION: &str = "4.2.0";

// Official Apache-2.0 MuJoCo 4.2.0 release archive SHA-256 digests from
// https://github.com/google-deepmind/mujoco/releases/tag/4.2.0
const SHA256_LINUX_X86_64: &str =
    "dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152";
const SHA256_LINUX_AARCH64: &str =
    "0c4d33b02f9089bfa3b935b5801e53fedd5907aed27a776e8ace91b0f8c18db8";
const SHA256_WINDOWS_X86_64: &str =
    "3e423ba77687a34cdca54d25db443542708c746a46373e7e0673006c699872ff";

enum LinkMode {
    Static,
    Dynamic,
}

struct ResolvedMuJoCo {
    include_dir: PathBuf,
    lib_dir: PathBuf,
    link_mode: LinkMode,
}

fn main() {
    println!("cargo:rerun-if-env-changed=MUJOCO_STATIC_DIR");
    println!("cargo:rerun-if-env-changed=MUJOCO_DIR");
    println!("cargo:rerun-if-env-changed=MUJOCO_SOURCE_DIR");
    println!("cargo:rerun-if-env-changed=ACTUA_MUJOCO_CACHE_DIR");
    println!("cargo:rerun-if-changed=csrc/actua_mj_bridge.c");

    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    let target_arch = env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();

    let resolved = resolve_mujoco(&target_os, &target_arch);

    let header_check = resolved.include_dir.join("mujoco").join("mujoco.h");
    if !header_check.exists() {
        panic!(
            "actua-mujoco-sys: expected MuJoCo header at {} (resolved include_dir={})",
            header_check.display(),
            resolved.include_dir.display()
        );
    }

    // Compile the tiny ABI-safe C accessor bridge against the real MuJoCo 4.2.x headers.
    cc::Build::new()
        .file("csrc/actua_mj_bridge.c")
        .include(&resolved.include_dir)
        .flag_if_supported("-std=c11")
        .warnings(true)
        .compile("actua_mj_bridge");

    println!(
        "cargo:rustc-link-search=native={}",
        resolved.lib_dir.display()
    );

    match resolved.link_mode {
        LinkMode::Static => {
            println!("cargo:rustc-link-lib=static=mujoco");
            link_static_sublibs(&resolved.lib_dir, &target_os);
            println!("cargo:link_mode=static");
        }
        LinkMode::Dynamic => {
            println!("cargo:rustc-link-lib=dylib=mujoco");
            emit_rpath(&resolved.lib_dir, &target_os);
            println!("cargo:link_mode=dynamic");
        }
    }

    // Export DEP_MUJOCO_* metadata to direct downstream crates (links = "mujoco").
    println!("cargo:lib_dir={}", resolved.lib_dir.display());
    println!("cargo:include_dir={}", resolved.include_dir.display());
    println!("cargo:mujoco_version={MUJOCO_VERSION}");
}

fn resolve_mujoco(target_os: &str, target_arch: &str) -> ResolvedMuJoCo {
    // 1. Highest priority: MUJOCO_STATIC_DIR (precompiled static archives for single-binary builds)
    if let Ok(static_dir) = env::var("MUJOCO_STATIC_DIR") {
        if !static_dir.is_empty() {
            let root = PathBuf::from(&static_dir);
            let lib_dir = find_lib_dir(&root);
            let include_dir = find_include_dir(&root);
            return ResolvedMuJoCo {
                include_dir,
                lib_dir,
                link_mode: LinkMode::Static,
            };
        }
    }

    // 2. Optional feature hook: build static libmujoco.a from source via CMake
    if env::var_os("CARGO_FEATURE_STATIC_FROM_SOURCE").is_some() {
        return build_static_from_source();
    }

    // 3. Explicit MUJOCO_DIR override
    if let Ok(mj_dir) = env::var("MUJOCO_DIR") {
        if !mj_dir.is_empty() {
            let root = PathBuf::from(&mj_dir);
            let lib_dir = find_lib_dir(&root);
            let include_dir = find_include_dir(&root);
            return ResolvedMuJoCo {
                include_dir,
                lib_dir,
                link_mode: LinkMode::Dynamic,
            };
        }
    }

    // 4. Default: cached official Apache-2.0 MuJoCo 4.2.0 prebuilt archive with SHA-256 verification
    let cache_dir = default_cache_dir();
    if !verify_cache_integrity(&cache_dir, target_os) {
        download_and_extract_prebuilt(&cache_dir, target_os, target_arch);
    }

    let lib_dir = find_lib_dir(&cache_dir);
    let include_dir = find_include_dir(&cache_dir);
    ResolvedMuJoCo {
        include_dir,
        lib_dir,
        link_mode: LinkMode::Dynamic,
    }
}

fn verify_cache_integrity(cache_dir: &Path, target_os: &str) -> bool {
    let inc_mj = find_include_dir(cache_dir).join("mujoco");
    let required_headers = [
        "mujoco.h",
        "mjmodel.h",
        "mjdata.h",
        "mjtype.h",
        "mjspec.h",
        "mjexport.h",
    ];
    for header in required_headers {
        let p = inc_mj.join(header);
        let ok = fs::metadata(&p)
            .map(|m| m.is_file() && m.len() > 0)
            .unwrap_or(false);
        if !ok {
            return false;
        }
    }
    let lib_dir = find_lib_dir(cache_dir);
    let expected_lib = expected_shared_lib_path(&lib_dir, target_os);
    fs::metadata(&expected_lib)
        .map(|m| m.is_file() && m.len() > 0)
        .unwrap_or(false)
}

fn default_cache_dir() -> PathBuf {
    if let Ok(custom) = env::var("ACTUA_MUJOCO_CACHE_DIR") {
        if !custom.is_empty() {
            return PathBuf::from(custom);
        }
    }
    if let Ok(xdg) = env::var("XDG_CACHE_HOME") {
        if !xdg.is_empty() {
            return PathBuf::from(xdg)
                .join("actua")
                .join(format!("mujoco-{MUJOCO_VERSION}"));
        }
    }
    if let Ok(home) = env::var("HOME") {
        if !home.is_empty() {
            return PathBuf::from(home)
                .join(".cache")
                .join("actua")
                .join(format!("mujoco-{MUJOCO_VERSION}"));
        }
    }
    PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR not set"))
        .join(format!("mujoco-{MUJOCO_VERSION}"))
}

fn find_lib_dir(root: &Path) -> PathBuf {
    for candidate in [root.join("lib"), root.join("lib64"), root.join("bin")] {
        if candidate.is_dir() {
            return candidate;
        }
    }
    root.join("lib")
}

fn find_include_dir(root: &Path) -> PathBuf {
    let inc = root.join("include");
    if inc.is_dir() {
        inc
    } else {
        root.to_path_buf()
    }
}

fn expected_shared_lib_path(lib_dir: &Path, target_os: &str) -> PathBuf {
    match target_os {
        "linux" => lib_dir.join("libmujoco.so"),
        "macos" => lib_dir.join("libmujoco.dylib"),
        "windows" => lib_dir.join("mujoco.lib"),
        _ => lib_dir.join("libmujoco.so"),
    }
}

fn download_and_extract_prebuilt(cache_dir: &Path, target_os: &str, target_arch: &str) {
    let (asset_name, expected_sha256, is_zip) = match (target_os, target_arch) {
        ("linux", "x86_64") => (
            format!("mujoco-{MUJOCO_VERSION}-linux-x86_64.tar.gz"),
            SHA256_LINUX_X86_64,
            false,
        ),
        ("linux", "aarch64") => (
            format!("mujoco-{MUJOCO_VERSION}-linux-aarch64.tar.gz"),
            SHA256_LINUX_AARCH64,
            false,
        ),
        ("windows", "x86_64") => (
            format!("mujoco-{MUJOCO_VERSION}-windows-x86_64.zip"),
            SHA256_WINDOWS_X86_64,
            true,
        ),
        _ => {
            panic!(
                "actua-mujoco-sys: automatic prebuilt download is not configured for {target_os}/{target_arch}. \
                 Set MUJOCO_DIR or MUJOCO_STATIC_DIR to a local MuJoCo {MUJOCO_VERSION} installation."
            );
        }
    };

    let url = format!(
        "https://github.com/google-deepmind/mujoco/releases/download/{MUJOCO_VERSION}/{asset_name}"
    );

    let parent = cache_dir
        .parent()
        .expect("cache_dir must have a parent directory");
    fs::create_dir_all(parent).expect("failed to create MuJoCo cache parent directory");

    let pid = std::process::id();
    let archive_path = parent.join(format!("{asset_name}.{pid}.download"));
    let staging_dir = parent.join(format!("mujoco-{MUJOCO_VERSION}.staging.{pid}"));

    if staging_dir.exists() {
        let _ = fs::remove_dir_all(&staging_dir);
    }
    fs::create_dir_all(&staging_dir).expect("failed to create staging directory");

    let status = Command::new("curl")
        .args(["-fSL", "--retry", "3", "-o"])
        .arg(&archive_path)
        .arg(&url)
        .status()
        .expect("failed to invoke curl to download official MuJoCo 4.2.0 archive");

    if !status.success() {
        let _ = fs::remove_file(&archive_path);
        let _ = fs::remove_dir_all(&staging_dir);
        panic!("actua-mujoco-sys: curl download failed for {url} (exit={status})");
    }

    let actual_sha256 = sha256_file(&archive_path);
    if !actual_sha256.eq_ignore_ascii_case(expected_sha256) {
        let _ = fs::remove_file(&archive_path);
        let _ = fs::remove_dir_all(&staging_dir);
        panic!(
            "actua-mujoco-sys: SHA-256 verification FAILED for {asset_name}!\n  expected: {expected_sha256}\n  actual:   {actual_sha256}"
        );
    }

    let extract_status = if is_zip {
        Command::new("tar")
            .arg("-xf")
            .arg(&archive_path)
            .arg("-C")
            .arg(&staging_dir)
            .status()
    } else {
        Command::new("tar")
            .arg("-xzf")
            .arg(&archive_path)
            .arg("--strip-components=1")
            .arg("-C")
            .arg(&staging_dir)
            .status()
    }
    .expect("failed to invoke tar to extract MuJoCo archive");

    let _ = fs::remove_file(&archive_path);

    if !extract_status.success() {
        let _ = fs::remove_dir_all(&staging_dir);
        panic!("actua-mujoco-sys: failed to extract {asset_name} (exit={extract_status})");
    }

    if !verify_cache_integrity(&staging_dir, target_os) {
        let _ = fs::remove_dir_all(&staging_dir);
        panic!(
            "actua-mujoco-sys: extracted archive {asset_name} failed integrity verification (missing headers or shared library)"
        );
    }

    if cache_dir.exists() {
        if verify_cache_integrity(cache_dir, target_os) {
            // Another parallel build already populated a complete cache_dir.
            let _ = fs::remove_dir_all(&staging_dir);
            return;
        }
        // Existing cache_dir is incomplete/corrupted: quarantine and replace atomically.
        let broken = parent.join(format!("mujoco-{MUJOCO_VERSION}.broken.{pid}"));
        let _ = fs::remove_dir_all(&broken);
        if fs::rename(cache_dir, &broken).is_ok() {
            let _ = fs::remove_dir_all(&broken);
        } else {
            let _ = fs::remove_dir_all(cache_dir);
        }
    }

    if fs::rename(&staging_dir, cache_dir).is_err() {
        let _ = fs::remove_dir_all(&staging_dir);
        if !verify_cache_integrity(cache_dir, target_os) {
            panic!(
                "actua-mujoco-sys: failed to move extracted MuJoCo cache into {}",
                cache_dir.display()
            );
        }
    }
}

fn sha256_file(path: &Path) -> String {
    let mut file = fs::File::open(path).expect("failed to open downloaded archive for SHA-256");
    let mut hasher = Sha256::new();
    let mut buf = [0u8; 64 * 1024];
    loop {
        let n = file.read(&mut buf).expect("failed to read archive");
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
    }
    hex::encode(hasher.finalize())
}

fn build_static_from_source() -> ResolvedMuJoCo {
    let cmake_check = Command::new("cmake").arg("--version").output();
    if cmake_check.is_err() || !cmake_check.unwrap().status.success() {
        panic!(
            "actua-mujoco-sys: feature `static-from-source` requires `cmake` on PATH. \
             Install CMake or disable `static-from-source` to use the official verified prebuilt archive."
        );
    }

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR not set"));
    let src_dir = if let Ok(dir) = env::var("MUJOCO_SOURCE_DIR") {
        PathBuf::from(dir)
    } else {
        panic!(
            "actua-mujoco-sys: feature `static-from-source` requires MUJOCO_SOURCE_DIR pointing to \
             a MuJoCo {MUJOCO_VERSION} source checkout."
        );
    };

    let build_dir = out_dir.join("mujoco-static-build");
    let install_dir = out_dir.join("mujoco-static-install");

    let cfg = Command::new("cmake")
        .arg("-S")
        .arg(&src_dir)
        .arg("-B")
        .arg(&build_dir)
        .args([
            "-DCMAKE_BUILD_TYPE=Release",
            "-DBUILD_SHARED_LIBS=OFF",
            "-DMUJOCO_BUILD_SIMULATE=OFF",
            "-DMUJOCO_BUILD_EXAMPLES=OFF",
            "-DMUJOCO_BUILD_TESTS=OFF",
            "-DMUJOCO_BUILD_STUDIO=OFF",
            "-DMUJOCO_USE_FILAMENT=OFF",
        ])
        .arg(format!("-DCMAKE_INSTALL_PREFIX={}", install_dir.display()))
        .status()
        .expect("failed to invoke cmake configure");
    assert!(
        cfg.success(),
        "cmake configure for MuJoCo static build failed"
    );

    let bld = Command::new("cmake")
        .arg("--build")
        .arg(&build_dir)
        .args(["--config", "Release", "--target", "install"])
        .status()
        .expect("failed to invoke cmake build");
    assert!(bld.success(), "cmake build for MuJoCo static build failed");

    ResolvedMuJoCo {
        include_dir: find_include_dir(&install_dir),
        lib_dir: find_lib_dir(&install_dir),
        link_mode: LinkMode::Static,
    }
}

fn link_static_sublibs(lib_dir: &Path, target_os: &str) {
    // Link MuJoCo internal static dependencies if present in MUJOCO_STATIC_DIR/lib
    for sub in [
        "lodepng",
        "qhullstatic_r",
        "tinyxml2",
        "tinyobjloader",
        "ccd",
    ] {
        let a_path = lib_dir.join(format!("lib{sub}.a"));
        let lib_path = lib_dir.join(format!("{sub}.lib"));
        if a_path.exists() || lib_path.exists() {
            println!("cargo:rustc-link-lib=static={sub}");
        }
    }
    match target_os {
        "linux" => {
            println!("cargo:rustc-link-lib=dylib=stdc++");
            println!("cargo:rustc-link-lib=dylib=m");
            println!("cargo:rustc-link-lib=dylib=pthread");
            println!("cargo:rustc-link-lib=dylib=dl");
        }
        "macos" => {
            println!("cargo:rustc-link-lib=dylib=c++");
        }
        _ => {}
    }
}

fn emit_rpath(lib_dir: &Path, target_os: &str) {
    match target_os {
        "linux" | "macos" => {
            println!("cargo:rustc-link-arg=-Wl,-rpath,{}", lib_dir.display());
        }
        _ => {}
    }
}
