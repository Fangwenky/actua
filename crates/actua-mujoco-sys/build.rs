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
const SHA256_MACOS_ARM64: &str = "88957351b58ed052e06d1c905083f745796ea2b61119800ff3b32c311047f5bf";
const SHA256_WINDOWS_X86_64: &str =
    "3e423ba77687a34cdca54d25db443542708c746a46373e7e0673006c699872ff";

#[derive(Clone, Copy, PartialEq, Eq)]
enum LinkMode {
    Static,
    Dynamic,
    Framework,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ArchiveKind {
    TarGz,
    MacOsDmg,
    WindowsZip,
}

struct ResolvedMuJoCo {
    include_dir: PathBuf,
    lib_dir: PathBuf,
    framework_dir: Option<PathBuf>,
    bin_dir: Option<PathBuf>,
    link_mode: LinkMode,
}

fn main() {
    println!("cargo:rerun-if-env-changed=MUJOCO_STATIC_DIR");
    println!("cargo:rerun-if-env-changed=MUJOCO_DIR");
    println!("cargo:rerun-if-env-changed=MUJOCO_SOURCE_DIR");
    println!("cargo:rerun-if-env-changed=ACTUA_MUJOCO_CACHE_DIR");
    println!("cargo:rerun-if-env-changed=XDG_CACHE_HOME");
    println!("cargo:rerun-if-env-changed=HOME");
    println!("cargo:rerun-if-env-changed=LOCALAPPDATA");
    println!("cargo:rerun-if-env-changed=USERPROFILE");
    println!("cargo:rerun-if-changed=csrc/actua_mj_bridge.c");

    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    let target_arch = env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    let target_env = env::var("CARGO_CFG_TARGET_ENV").unwrap_or_default();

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
    let mut cc_build = cc::Build::new();
    cc_build
        .file("csrc/actua_mj_bridge.c")
        .include(&resolved.include_dir)
        .warnings(true);
    if target_env == "msvc" {
        cc_build.flag_if_supported("/std:c11");
    } else {
        cc_build.flag_if_supported("-std=c11");
    }
    if target_os == "macos" {
        if let Some(ref fw_dir) = resolved.framework_dir {
            cc_build.flag(format!("-F{}", fw_dir.display()));
        }
    }
    cc_build.compile("actua_mj_bridge");

    match resolved.link_mode {
        LinkMode::Static => {
            println!(
                "cargo:rustc-link-search=native={}",
                resolved.lib_dir.display()
            );
            println!("cargo:rustc-link-lib=static=mujoco");
            link_static_sublibs(&resolved.lib_dir, &target_os);
            println!("cargo:link_mode=static");
        }
        LinkMode::Framework => {
            let fw_dir = resolved
                .framework_dir
                .as_deref()
                .unwrap_or(&resolved.lib_dir);
            println!("cargo:rustc-link-search=framework={}", fw_dir.display());
            println!("cargo:rustc-link-lib=framework=mujoco");
            emit_rpath(fw_dir, &target_os);
            println!("cargo:framework_dir={}", fw_dir.display());
            println!("cargo:link_mode=framework");
        }
        LinkMode::Dynamic => {
            println!(
                "cargo:rustc-link-search=native={}",
                resolved.lib_dir.display()
            );
            println!("cargo:rustc-link-lib=dylib=mujoco");
            emit_rpath(&resolved.lib_dir, &target_os);
            println!("cargo:link_mode=dynamic");
        }
    }

    if target_os == "windows" && resolved.link_mode == LinkMode::Dynamic {
        if let Some(ref bin_dir) = resolved.bin_dir {
            // Expose `<cache>/bin` (containing `mujoco.dll`) as a native search path so
            // Cargo automatically adds it to `PATH` for `cargo test` / `cargo run` across
            // all workspace crates (including new `target/<profile>/build/<pkg>/<hash>/out` layouts).
            println!("cargo:rustc-link-search=native={}", bin_dir.display());
            println!("cargo:bin_dir={}", bin_dir.display());
            stage_windows_mujoco_dll(bin_dir);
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
                framework_dir: None,
                bin_dir: None,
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
            return resolve_existing_root(&root, target_os);
        }
    }

    // 4. Default: cached official Apache-2.0 MuJoCo 4.2.0 prebuilt archive with SHA-256 verification
    let cache_dir = default_cache_dir(target_os);
    if !verify_cache_integrity(&cache_dir, target_os) {
        download_and_extract_prebuilt(&cache_dir, target_os, target_arch);
    }

    resolve_existing_root(&cache_dir, target_os)
}

fn resolve_existing_root(root: &Path, target_os: &str) -> ResolvedMuJoCo {
    if target_os == "macos" && has_macos_framework(root) {
        let include_dir = ensure_framework_include_dir(root);
        return ResolvedMuJoCo {
            include_dir,
            lib_dir: root.to_path_buf(),
            framework_dir: Some(root.to_path_buf()),
            bin_dir: None,
            link_mode: LinkMode::Framework,
        };
    }

    let lib_dir = find_lib_dir(root);
    let include_dir = find_include_dir(root);
    let bin_dir = if target_os == "windows" {
        find_windows_bin_dir(root)
    } else {
        None
    };
    ResolvedMuJoCo {
        include_dir,
        lib_dir,
        framework_dir: None,
        bin_dir,
        link_mode: LinkMode::Dynamic,
    }
}

fn has_macos_framework(root: &Path) -> bool {
    find_macos_framework_binary(root).is_some()
}

fn find_macos_framework_binary(root: &Path) -> Option<PathBuf> {
    let fw = root.join("mujoco.framework");
    for direct in [
        fw.join("mujoco"),
        fw.join("Versions").join("A").join("mujoco"),
        fw.join("Versions").join("Current").join("mujoco"),
    ] {
        if fs::metadata(&direct)
            .map(|m| m.is_file() && m.len() > 0)
            .unwrap_or(false)
        {
            return Some(direct);
        }
    }
    // MuJoCo 4.2.0 macOS framework ships `mujoco.tbd` + `Versions/A/libmujoco.4.2.0.dylib`.
    for dir in [
        fw.join("Versions").join("A"),
        fw.join("Versions").join("Current"),
        fw,
    ] {
        if let Ok(entries) = fs::read_dir(&dir) {
            for entry in entries.flatten() {
                let p = entry.path();
                let name = entry.file_name();
                let name_str = name.to_string_lossy();
                if name_str.starts_with("libmujoco")
                    && name_str.ends_with(".dylib")
                    && fs::metadata(&p)
                        .map(|m| m.is_file() && m.len() > 0)
                        .unwrap_or(false)
                {
                    return Some(p);
                }
            }
        }
    }
    None
}

fn find_framework_headers_dir(root: &Path) -> Option<PathBuf> {
    let fw = root.join("mujoco.framework");
    [
        fw.join("Headers"),
        fw.join("Versions").join("Current").join("Headers"),
        fw.join("Versions").join("A").join("Headers"),
    ]
    .into_iter()
    .find(|candidate| candidate.join("mujoco.h").is_file())
}

fn ensure_framework_include_dir(root: &Path) -> PathBuf {
    let existing = root.join("include");
    if existing.join("mujoco").join("mujoco.h").is_file() {
        return existing;
    }
    // Synthesize `<OUT_DIR>/mujoco-fw-include/mujoco` pointing at `mujoco.framework/Headers`
    // so `#include <mujoco/mujoco.h>` resolves cleanly even for read-only MUJOCO_DIR mounts.
    let out_inc =
        PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR not set")).join("mujoco-fw-include");
    let mj_inc = out_inc.join("mujoco");
    if mj_inc.join("mujoco.h").is_file() {
        return out_inc;
    }
    let headers = find_framework_headers_dir(root).unwrap_or_else(|| {
        panic!(
            "actua-mujoco-sys: mujoco.framework under {} is missing Headers/mujoco.h",
            root.display()
        )
    });
    fs::create_dir_all(&out_inc).expect("failed to create framework include shim dir");
    link_or_copy_headers_dir(&headers, &mj_inc);
    out_inc
}

fn link_or_copy_headers_dir(src_headers: &Path, dst_mujoco_dir: &Path) {
    if dst_mujoco_dir.exists() || fs::symlink_metadata(dst_mujoco_dir).is_ok() {
        let _ = fs::remove_file(dst_mujoco_dir);
        let _ = fs::remove_dir_all(dst_mujoco_dir);
    }
    #[cfg(unix)]
    {
        if std::os::unix::fs::symlink(src_headers, dst_mujoco_dir).is_ok() {
            return;
        }
    }
    fs::create_dir_all(dst_mujoco_dir).expect("failed to create include/mujoco directory");
    let entries = fs::read_dir(src_headers).expect("failed to read framework Headers directory");
    for entry in entries.flatten() {
        let p = entry.path();
        if p.is_file() {
            let dst = dst_mujoco_dir.join(entry.file_name());
            fs::copy(&p, &dst).expect("failed to copy MuJoCo header file");
        }
    }
}

fn verify_cache_integrity(cache_dir: &Path, target_os: &str) -> bool {
    let required_headers = [
        "mujoco.h",
        "mjmodel.h",
        "mjdata.h",
        "mjtype.h",
        "mjspec.h",
        "mjexport.h",
    ];
    let inc_mj = find_include_dir(cache_dir).join("mujoco");
    let headers_ok = required_headers.iter().all(|header| {
        let p = inc_mj.join(header);
        fs::metadata(&p)
            .map(|m| m.is_file() && m.len() > 0)
            .unwrap_or(false)
    });
    if !headers_ok {
        return false;
    }

    match target_os {
        "macos" => {
            if let Some(bin) = find_macos_framework_binary(cache_dir) {
                let fw = cache_dir.join("mujoco.framework");
                let has_link_entry = fw.join("mujoco.tbd").exists()
                    || fw.join("Versions").join("A").join("mujoco.tbd").exists()
                    || fw.join("mujoco").exists();
                has_link_entry
                    && fs::metadata(&bin)
                        .map(|m| m.is_file() && m.len() > 0)
                        .unwrap_or(false)
            } else {
                let lib_dir = find_lib_dir(cache_dir);
                fs::metadata(lib_dir.join("libmujoco.dylib"))
                    .map(|m| m.is_file() && m.len() > 0)
                    .unwrap_or(false)
            }
        }
        "windows" => {
            let lib_ok = fs::metadata(find_lib_dir(cache_dir).join("mujoco.lib"))
                .map(|m| m.is_file() && m.len() > 0)
                .unwrap_or(false);
            let dll_ok = find_windows_bin_dir(cache_dir)
                .map(|b| {
                    fs::metadata(b.join("mujoco.dll"))
                        .map(|m| m.is_file() && m.len() > 0)
                        .unwrap_or(false)
                })
                .unwrap_or(false);
            lib_ok && dll_ok
        }
        _ => {
            let lib_dir = find_lib_dir(cache_dir);
            let expected_lib = expected_shared_lib_path(&lib_dir, target_os);
            fs::metadata(&expected_lib)
                .map(|m| m.is_file() && m.len() > 0)
                .unwrap_or(false)
        }
    }
}

fn default_cache_dir(target_os: &str) -> PathBuf {
    if let Ok(custom) = env::var("ACTUA_MUJOCO_CACHE_DIR") {
        if !custom.is_empty() {
            return PathBuf::from(custom);
        }
    }
    if target_os == "windows" {
        if let Ok(local_app) = env::var("LOCALAPPDATA") {
            if !local_app.is_empty() {
                return PathBuf::from(local_app)
                    .join("actua")
                    .join(format!("mujoco-{MUJOCO_VERSION}"));
            }
        }
        if let Ok(profile) = env::var("USERPROFILE") {
            if !profile.is_empty() {
                return PathBuf::from(profile)
                    .join(".cache")
                    .join("actua")
                    .join(format!("mujoco-{MUJOCO_VERSION}"));
            }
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

fn find_windows_bin_dir(root: &Path) -> Option<PathBuf> {
    [root.join("bin"), root.join("lib"), root.to_path_buf()]
        .into_iter()
        .find(|candidate| candidate.join("mujoco.dll").is_file())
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
    let (asset_name, expected_sha256, kind) = match (target_os, target_arch) {
        ("linux", "x86_64") => (
            format!("mujoco-{MUJOCO_VERSION}-linux-x86_64.tar.gz"),
            SHA256_LINUX_X86_64,
            ArchiveKind::TarGz,
        ),
        ("linux", "aarch64") => (
            format!("mujoco-{MUJOCO_VERSION}-linux-aarch64.tar.gz"),
            SHA256_LINUX_AARCH64,
            ArchiveKind::TarGz,
        ),
        ("macos", "aarch64") => (
            format!("mujoco-{MUJOCO_VERSION}-macos-arm64.dmg"),
            SHA256_MACOS_ARM64,
            ArchiveKind::MacOsDmg,
        ),
        ("windows", "x86_64") => (
            format!("mujoco-{MUJOCO_VERSION}-windows-x86_64.zip"),
            SHA256_WINDOWS_X86_64,
            ArchiveKind::WindowsZip,
        ),
        _ => {
            panic!(
                "actua-mujoco-sys: automatic prebuilt download is not published by MuJoCo {MUJOCO_VERSION} for {target_os}/{target_arch}. \
                 Set MUJOCO_DIR or MUJOCO_STATIC_DIR (or enable feature `static-from-source` with MUJOCO_SOURCE_DIR) \
                 to use a local MuJoCo {MUJOCO_VERSION} installation."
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

    // RAII guard ensures partial downloads and staging directories are ALWAYS cleaned up
    // on panic or abnormal error across Linux, macOS DMG, and Windows ZIP extraction.
    let mut temp_guard = TempArtifactsGuard {
        archive_path: Some(archive_path.clone()),
        staging_dir: Some(staging_dir.clone()),
    };

    download_file(&url, &archive_path, target_os);

    let actual_sha256 = sha256_file(&archive_path);
    if !actual_sha256.eq_ignore_ascii_case(expected_sha256) {
        panic!(
            "actua-mujoco-sys: SHA-256 verification FAILED for {asset_name}!\n  expected: {expected_sha256}\n  actual:   {actual_sha256}"
        );
    }

    match kind {
        ArchiveKind::TarGz => {
            let status = Command::new("tar")
                .arg("-xzf")
                .arg(&archive_path)
                .arg("--strip-components=1")
                .arg("-C")
                .arg(&staging_dir)
                .status()
                .expect("failed to invoke tar to extract MuJoCo .tar.gz archive");
            if !status.success() {
                panic!("actua-mujoco-sys: failed to extract {asset_name} (exit={status})");
            }
        }
        ArchiveKind::MacOsDmg => {
            extract_macos_dmg(&archive_path, &staging_dir, parent, pid);
        }
        ArchiveKind::WindowsZip => {
            extract_windows_zip(&archive_path, &staging_dir);
            unwrap_single_subdir_if_needed(&staging_dir);
        }
    }

    // Archive extracted cleanly; remove downloaded archive immediately.
    temp_guard.remove_archive_now();

    if !verify_cache_integrity(&staging_dir, target_os) {
        panic!(
            "actua-mujoco-sys: extracted archive {asset_name} failed integrity verification (missing headers or library)"
        );
    }

    if cache_dir.exists() {
        if verify_cache_integrity(cache_dir, target_os) {
            // Another parallel build already populated a complete cache_dir.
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

    if fs::rename(&staging_dir, cache_dir).is_ok() {
        // Staging directory was atomically promoted to cache_dir; disarm cleanup.
        temp_guard.disarm_staging();
    } else if !verify_cache_integrity(cache_dir, target_os) {
        panic!(
            "actua-mujoco-sys: failed to move extracted MuJoCo cache into {}",
            cache_dir.display()
        );
    }
}

struct TempArtifactsGuard {
    archive_path: Option<PathBuf>,
    staging_dir: Option<PathBuf>,
}

impl TempArtifactsGuard {
    fn remove_archive_now(&mut self) {
        if let Some(path) = self.archive_path.take() {
            let _ = fs::remove_file(path);
        }
    }

    fn disarm_staging(&mut self) {
        self.staging_dir = None;
    }
}

impl Drop for TempArtifactsGuard {
    fn drop(&mut self) {
        if let Some(path) = self.archive_path.take() {
            let _ = fs::remove_file(path);
        }
        if let Some(dir) = self.staging_dir.take() {
            let _ = fs::remove_dir_all(dir);
        }
    }
}

fn download_file(url: &str, archive_path: &Path, target_os: &str) {
    let curl_bin = if target_os == "windows" {
        "curl.exe"
    } else {
        "curl"
    };
    let curl_res = Command::new(curl_bin)
        .args(["-fsSL", "--retry", "3", "-o"])
        .arg(archive_path)
        .arg(url)
        .status();

    match curl_res {
        Ok(status) if status.success() => {}
        Ok(status) if target_os != "windows" => {
            panic!("actua-mujoco-sys: curl download failed for {url} (exit={status})");
        }
        Err(e) if target_os != "windows" => {
            panic!("actua-mujoco-sys: failed to invoke curl for {url}: {e}");
        }
        _ => {
            // Windows fallback: PowerShell Invoke-WebRequest
            let ps_script = format!(
                "$ProgressPreference='SilentlyContinue'; Invoke-WebRequest -Uri '{}' -OutFile '{}' -UseBasicParsing",
                url.replace('\'', "''"),
                archive_path.display().to_string().replace('\'', "''"),
            );
            let ps_status = Command::new("powershell")
                .args(["-NoProfile", "-NonInteractive", "-Command", &ps_script])
                .status();
            match ps_status {
                Ok(s) if s.success() => {}
                Ok(s) => {
                    panic!(
                        "actua-mujoco-sys: both curl.exe and PowerShell Invoke-WebRequest failed for {url} (exit={s})"
                    );
                }
                Err(e) => {
                    panic!("actua-mujoco-sys: failed to invoke PowerShell download for {url}: {e}");
                }
            }
        }
    }
}

struct HdiutilMountGuard {
    mountpoint: PathBuf,
    mounted: bool,
}

impl Drop for HdiutilMountGuard {
    fn drop(&mut self) {
        if self.mounted {
            let _ = Command::new("hdiutil")
                .arg("detach")
                .arg(&self.mountpoint)
                .arg("-force")
                .status();
        }
        let _ = fs::remove_dir_all(&self.mountpoint);
    }
}

fn extract_macos_dmg(dmg_path: &Path, staging_dir: &Path, parent: &Path, pid: u32) {
    let mountpoint = parent.join(format!("mujoco-{MUJOCO_VERSION}.mnt.{pid}"));
    if mountpoint.exists() {
        let _ = fs::remove_dir_all(&mountpoint);
    }
    fs::create_dir_all(&mountpoint).expect("failed to create temporary DMG mountpoint");

    let mut guard = HdiutilMountGuard {
        mountpoint: mountpoint.clone(),
        mounted: false,
    };

    let attach_status = Command::new("hdiutil")
        .args(["attach", "-nobrowse", "-readonly", "-mountpoint"])
        .arg(&mountpoint)
        .arg(dmg_path)
        .status()
        .expect("failed to invoke hdiutil to mount MuJoCo macOS DMG");
    if !attach_status.success() {
        panic!(
            "actua-mujoco-sys: hdiutil attach failed for {} (exit={attach_status})",
            dmg_path.display()
        );
    }
    guard.mounted = true;

    let src_fw = find_mounted_framework(&mountpoint).unwrap_or_else(|| {
        panic!(
            "actua-mujoco-sys: mujoco.framework not found inside mounted DMG at {}",
            mountpoint.display()
        )
    });
    let dst_fw = staging_dir.join("mujoco.framework");

    // `ditto` preserves macOS framework symlinks (`Versions/Current`, `Headers`, `mujoco`).
    let copy_status = Command::new("ditto")
        .arg(&src_fw)
        .arg(&dst_fw)
        .status()
        .or_else(|_| {
            Command::new("cp")
                .arg("-R")
                .arg(&src_fw)
                .arg(&dst_fw)
                .status()
        })
        .expect("failed to copy mujoco.framework out of mounted DMG");
    if !copy_status.success() {
        panic!("actua-mujoco-sys: failed to copy mujoco.framework (exit={copy_status})");
    }

    // Expose `<staging_dir>/include/mujoco -> ../mujoco.framework/Headers` so `<mujoco/mujoco.h>`
    // compiles cleanly with both standard `-I<include_dir>` and framework `-F<cache_dir>`.
    let inc_root = staging_dir.join("include");
    fs::create_dir_all(&inc_root).expect("failed to create include dir in macOS staging");
    let mj_inc_link = inc_root.join("mujoco");
    let rel_headers = if dst_fw.join("Headers").join("mujoco.h").is_file() {
        PathBuf::from("../mujoco.framework/Headers")
    } else if dst_fw
        .join("Versions")
        .join("A")
        .join("Headers")
        .join("mujoco.h")
        .is_file()
    {
        PathBuf::from("../mujoco.framework/Versions/A/Headers")
    } else {
        panic!("actua-mujoco-sys: extracted mujoco.framework is missing Headers/mujoco.h");
    };

    #[cfg(unix)]
    {
        std::os::unix::fs::symlink(&rel_headers, &mj_inc_link).unwrap_or_else(|_| {
            let abs_headers = find_framework_headers_dir(staging_dir)
                .expect("mujoco.framework Headers directory must exist");
            link_or_copy_headers_dir(&abs_headers, &mj_inc_link);
        });
    }
    #[cfg(not(unix))]
    {
        let _ = rel_headers;
        let abs_headers = find_framework_headers_dir(staging_dir)
            .expect("mujoco.framework Headers directory must exist");
        link_or_copy_headers_dir(&abs_headers, &mj_inc_link);
    }

    // Guard drops here and always executes `hdiutil detach <mountpoint> -force`.
    drop(guard);
}

fn find_mounted_framework(mountpoint: &Path) -> Option<PathBuf> {
    let direct = mountpoint.join("mujoco.framework");
    if direct.is_dir() {
        return Some(direct);
    }
    if let Ok(entries) = fs::read_dir(mountpoint) {
        for entry in entries.flatten() {
            let p = entry.path();
            if p.is_dir() {
                let nested = p.join("mujoco.framework");
                if nested.is_dir() {
                    return Some(nested);
                }
            }
        }
    }
    None
}

fn extract_windows_zip(archive_path: &Path, staging_dir: &Path) {
    let tar_res = Command::new("tar.exe")
        .arg("-xf")
        .arg(archive_path)
        .arg("-C")
        .arg(staging_dir)
        .status()
        .or_else(|_| {
            Command::new("tar")
                .arg("-xf")
                .arg(archive_path)
                .arg("-C")
                .arg(staging_dir)
                .status()
        });

    if let Ok(status) = tar_res {
        if status.success() {
            return;
        }
    }

    // PowerShell fallback if tar.exe is unavailable or fails on ZIP
    let ps_script = format!(
        "$ProgressPreference='SilentlyContinue'; Expand-Archive -Path '{}' -DestinationPath '{}' -Force",
        archive_path.display().to_string().replace('\'', "''"),
        staging_dir.display().to_string().replace('\'', "''"),
    );
    let ps_status = Command::new("powershell")
        .args(["-NoProfile", "-NonInteractive", "-Command", &ps_script])
        .status()
        .expect("failed to invoke tar or PowerShell Expand-Archive to extract MuJoCo ZIP");
    if !ps_status.success() {
        let _ = fs::remove_dir_all(staging_dir);
        panic!(
            "actua-mujoco-sys: failed to extract {} (exit={ps_status})",
            archive_path.display()
        );
    }
}

fn unwrap_single_subdir_if_needed(staging_dir: &Path) {
    if staging_dir.join("include").is_dir() {
        return;
    }
    let Ok(rd) = fs::read_dir(staging_dir) else {
        return;
    };
    let entries: Vec<PathBuf> = rd.flatten().map(|e| e.path()).collect();
    if entries.len() == 1 && entries[0].is_dir() && entries[0].join("include").is_dir() {
        let nested = &entries[0];
        if let Ok(inner) = fs::read_dir(nested) {
            for item in inner.flatten() {
                let src = item.path();
                let dst = staging_dir.join(item.file_name());
                let _ = fs::rename(&src, &dst);
            }
        }
        let _ = fs::remove_dir_all(nested);
    }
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
    // Walk ancestors to locate the Cargo `build` directory regardless of whether Cargo uses
    // `<profile>/build/<pkg>-<hash>/out` or `<profile>/build/<pkg>/<hash>/out`.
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
        if is_dll_up_to_date(&src_dll, &dst_dll) {
            continue;
        }
        // Best-effort atomic-ish copy; ignore benign concurrent copy races from parallel builds.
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

fn is_dll_up_to_date(src: &Path, dst: &Path) -> bool {
    let (Ok(sm), Ok(dm)) = (fs::metadata(src), fs::metadata(dst)) else {
        return false;
    };
    if sm.len() != dm.len() {
        return false;
    }
    match (sm.modified(), dm.modified()) {
        (Ok(st), Ok(dt)) => dt >= st,
        _ => true,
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
        framework_dir: None,
        bin_dir: None,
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

fn emit_rpath(dir: &Path, target_os: &str) {
    match target_os {
        "linux" => {
            println!("cargo:rustc-link-arg=-Wl,-rpath,$ORIGIN");
            println!("cargo:rustc-link-arg=-Wl,-rpath,$ORIGIN/../lib");
            println!("cargo:rustc-link-arg=-Wl,-rpath,{}", dir.display());
        }
        "macos" => {
            println!("cargo:rustc-link-arg=-Wl,-rpath,@executable_path");
            println!("cargo:rustc-link-arg=-Wl,-rpath,@executable_path/../Frameworks");
            println!("cargo:rustc-link-arg=-Wl,-rpath,{}", dir.display());
        }
        _ => {}
    }
}
