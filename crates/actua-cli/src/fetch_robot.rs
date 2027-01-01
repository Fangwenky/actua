// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! On-demand SHA-256-verified robot asset fetcher (`actua fetch-robot <name>`).
//!
//! Fetches full unmodified upstream robot descriptions from a strictly allowlisted
//! HTTPS origin (`https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/<commit>/`)
//! into `~/.actua/robots/<name>` (or `--dir <path>`), verifying every file against its
//! pinned SHA-256 digest before promoting into place.

use crate::robot_manifests::{
    RobotFileEntry, MANIFEST_FRANKA_EMIKA_PANDA, MANIFEST_ROBOTSTUDIO_SO101,
    MANIFEST_TRS_SO_ARM100, MANIFEST_UNIVERSAL_ROBOTS_UR5E, MENAGERIE_COMMIT_SHA,
};
use sha2::{Digest, Sha256};
use std::env;
use std::ffi::OsString;
use std::fs;
use std::path::{Component, Path, PathBuf};
use std::process::{Command, ExitCode};

/// Strict HTTPS prefix allowlist for remote downloads.
const ALLOWED_RAW_PREFIX: &str =
    "https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/";

/// Catalog entry for a fetchable upstream open-source robot.
pub struct FetchableRobot {
    pub name: &'static str,
    pub license: &'static str,
    pub entry_xml: &'static str,
    pub description: &'static str,
    pub approx_size: &'static str,
    pub files: &'static [RobotFileEntry],
}

pub const FETCHABLE_ROBOTS: &[FetchableRobot] = &[
    FetchableRobot {
        name: "franka_emika_panda",
        license: "Apache-2.0",
        entry_xml: "panda.xml",
        description: "Franka Emika Panda 7-DoF arm + 2-finger parallel gripper (full unmodified 32.8 MB upstream)",
        approx_size: "32.8 MB",
        files: MANIFEST_FRANKA_EMIKA_PANDA,
    },
    FetchableRobot {
        name: "universal_robots_ur5e",
        license: "BSD-3-Clause",
        entry_xml: "ur5e.xml",
        description: "Universal Robots UR5e 6-DoF industrial collaborative arm (29.6 MB upstream)",
        approx_size: "29.6 MB",
        files: MANIFEST_UNIVERSAL_ROBOTS_UR5E,
    },
    FetchableRobot {
        name: "robotstudio_so101",
        license: "Apache-2.0",
        entry_xml: "so101.xml",
        description: "TheRobotStudio SO-101 6-DoF desktop arm + wrist camera mount (17.3 MB upstream)",
        approx_size: "17.3 MB",
        files: MANIFEST_ROBOTSTUDIO_SO101,
    },
    FetchableRobot {
        name: "trs_so_arm100",
        license: "Apache-2.0",
        entry_xml: "so_arm100.xml",
        description: "TheRobotStudio SO-ARM100 6-DoF LeRobot desktop manipulator (3.0 MB upstream)",
        approx_size: "3.0 MB",
        files: MANIFEST_TRS_SO_ARM100,
    },
];

pub fn lookup_robot(name: &str) -> Option<&'static FetchableRobot> {
    FETCHABLE_ROBOTS
        .iter()
        .find(|r| r.name.eq_ignore_ascii_case(name.trim()))
}

pub fn default_robots_root() -> Result<PathBuf, String> {
    if let Ok(home) = env::var("HOME") {
        if !home.is_empty() {
            return Ok(PathBuf::from(home).join(".actua").join("robots"));
        }
    }
    if let Ok(profile) = env::var("USERPROFILE") {
        if !profile.is_empty() {
            return Ok(PathBuf::from(profile).join(".actua").join("robots"));
        }
    }
    Err(
        "cannot determine home directory (neither HOME nor USERPROFILE set); pass --dir <path>"
            .to_string(),
    )
}

/// Strictly validate a relative asset path inside a robot manifest (blocks traversal, absolute, NUL, drive prefixes).
pub fn validate_relative_asset_path(rel: &str) -> Result<(), String> {
    if rel.is_empty() || rel.contains('\0') || rel.contains('\\') || rel.contains(':') {
        return Err(format!("unsafe relative asset path '{rel}'"));
    }
    let p = Path::new(rel);
    if p.is_absolute() || p.has_root() {
        return Err(format!("absolute asset path rejected: '{rel}'"));
    }
    for comp in p.components() {
        match comp {
            Component::Normal(_) => {}
            _ => return Err(format!("path traversal component rejected in '{rel}'")),
        }
    }
    Ok(())
}

/// Build and validate a strict allowlisted HTTPS URL for an upstream Menagerie file.
pub fn build_verified_url(robot_name: &str, rel_path: &str) -> Result<String, String> {
    validate_relative_asset_path(robot_name)?;
    validate_relative_asset_path(rel_path)?;
    let url = format!("{ALLOWED_RAW_PREFIX}{MENAGERIE_COMMIT_SHA}/{robot_name}/{rel_path}");
    if !is_allowlisted_url(&url) {
        return Err(format!("URL failed strict HTTPS allowlist: '{url}'"));
    }
    Ok(url)
}

/// Strict HTTPS allowlist check for `actua fetch-robot`.
pub fn is_allowlisted_url(url: &str) -> bool {
    url.starts_with(ALLOWED_RAW_PREFIX)
        && !url.contains("..")
        && !url.contains('\0')
        && !url.contains('\\')
        && !url.contains('@')
        && !url.contains('?')
        && !url.contains('#')
}

/// Compute lowercase hex SHA-256 of bytes.
pub fn sha256_hex(bytes: &[u8]) -> String {
    let mut h = Sha256::new();
    h.update(bytes);
    hex::encode(h.finalize())
}

/// Verify a file on disk matches `expected_sha256` (case-insensitive hex).
pub fn verify_file_sha256(path: &Path, expected_sha256: &str) -> Result<bool, String> {
    let bytes = fs::read(path)
        .map_err(|e| format!("failed to read '{}' for SHA-256 check: {e}", path.display()))?;
    Ok(sha256_hex(&bytes).eq_ignore_ascii_case(expected_sha256))
}

/// Build hardened `curl` arguments enforcing HTTPS-only, bounded redirects, timeouts,
/// max filesize (64 MiB), and `--` option terminator before the URL.
fn build_curl_args(url: &str, dest: &Path) -> Vec<OsString> {
    vec![
        OsString::from("-fsSL"),
        OsString::from("--retry"),
        OsString::from("3"),
        OsString::from("--proto"),
        OsString::from("=https"),
        OsString::from("--proto-redir"),
        OsString::from("=https"),
        OsString::from("--max-redirs"),
        OsString::from("3"),
        OsString::from("--connect-timeout"),
        OsString::from("15"),
        OsString::from("--max-time"),
        OsString::from("120"),
        OsString::from("--max-filesize"),
        OsString::from("67108864"),
        OsString::from("-o"),
        dest.as_os_str().to_os_string(),
        OsString::from("--"),
        OsString::from(url),
    ]
}

fn download_url_to_file(url: &str, dest: &Path) -> Result<(), String> {
    if !is_allowlisted_url(url) {
        return Err(format!("blocked non-allowlisted URL '{url}'"));
    }
    let curl_bin = if cfg!(target_os = "windows") {
        "curl.exe"
    } else {
        "curl"
    };
    let status = Command::new(curl_bin)
        .args(build_curl_args(url, dest))
        .status()
        .map_err(|e| format!("failed to execute {curl_bin}: {e}"))?;
    if !status.success() {
        return Err(format!(
            "{curl_bin} download failed for {url} (exit={status})"
        ));
    }
    Ok(())
}

/// Reject any existing symlink (including dangling symlinks) at `path`.
fn reject_if_symlink(path: &Path) -> Result<(), String> {
    match fs::symlink_metadata(path) {
        Ok(meta) => {
            if meta.file_type().is_symlink() {
                return Err(format!(
                    "refusing to write through symlink destination '{}'",
                    path.display()
                ));
            }
            if meta.is_dir() {
                return Err(format!(
                    "destination '{}' is a directory, expected regular file",
                    path.display()
                ));
            }
            Ok(())
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(format!(
            "failed to inspect destination '{}': {e}",
            path.display()
        )),
    }
}

/// Validate `rel_path`, create parent directories safely inside `canon_base`, verify that the
/// canonical parent stays within `canon_base`, and reject any symlink (including dangling)
/// at the intermediate directories or final destination path.
fn prepare_safe_dest_path(canon_base: &Path, rel_path: &str) -> Result<PathBuf, String> {
    validate_relative_asset_path(rel_path)?;
    let dest_path = canon_base.join(rel_path);
    if !dest_path.starts_with(canon_base) {
        return Err(format!("path traversal blocked for '{rel_path}'"));
    }

    // Check existing parent directory prefix components for symlinks before creating subdirectories
    // so an escaping symlink directory cannot cause directory creation outside `canon_base`.
    if let Some(rel_parent) = Path::new(rel_path).parent() {
        let mut walk = canon_base.to_path_buf();
        for comp in rel_parent.components() {
            if let Component::Normal(part) = comp {
                walk.push(part);
                if let Ok(meta) = fs::symlink_metadata(&walk) {
                    if meta.file_type().is_symlink() {
                        return Err(format!(
                            "destination parent symlink rejected at '{}'",
                            walk.display()
                        ));
                    }
                }
            }
        }
    }

    if let Some(parent) = dest_path.parent() {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create directory '{}': {e}", parent.display()))?;
        let canon_parent = fs::canonicalize(parent)
            .map_err(|e| format!("failed to canonicalize '{}': {e}", parent.display()))?;
        if !canon_parent.starts_with(canon_base) {
            return Err(format!(
                "destination parent '{}' escapes base directory '{}'",
                canon_parent.display(),
                canon_base.display()
            ));
        }
    }

    reject_if_symlink(&dest_path)?;
    Ok(dest_path)
}

pub fn cmd_fetch_robot(args: &[String]) -> ExitCode {
    let mut robot_name: Option<String> = None;
    let mut list_only = false;
    let mut dir_override: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                print_fetch_robot_usage();
                return ExitCode::SUCCESS;
            }
            "--list" => {
                list_only = true;
                i += 1;
            }
            "--dir" => {
                if i + 1 >= args.len() {
                    eprintln!("error: --dir requires a directory path");
                    return ExitCode::from(2);
                }
                dir_override = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            a if !a.starts_with('-') && robot_name.is_none() => {
                robot_name = Some(a.to_string());
                i += 1;
            }
            other => {
                eprintln!("error: unknown argument '{other}'");
                print_fetch_robot_usage();
                return ExitCode::from(2);
            }
        }
    }

    if list_only {
        println!(
            "Available robots (pinned google-deepmind/mujoco_menagerie @ {}):",
            &MENAGERIE_COMMIT_SHA[..8]
        );
        for r in FETCHABLE_ROBOTS {
            println!(
                "  - {:<24} [{:<12}] {:>7}  ({} files, entry: {}) — {}",
                r.name,
                r.license,
                r.approx_size,
                r.files.len(),
                r.entry_xml,
                r.description
            );
        }
        return ExitCode::SUCCESS;
    }

    let Some(name) = robot_name else {
        eprintln!("error: missing <name> (use --list to view available robots)");
        print_fetch_robot_usage();
        return ExitCode::from(2);
    };

    let Some(robot) = lookup_robot(&name) else {
        let avail: Vec<&str> = FETCHABLE_ROBOTS.iter().map(|r| r.name).collect();
        eprintln!(
            "error: unknown robot '{name}'. Available robots: {}",
            avail.join(", ")
        );
        return ExitCode::from(2);
    };

    let target_dir = match dir_override {
        Some(d) => d,
        None => match default_robots_root() {
            Ok(root) => root.join(robot.name),
            Err(e) => {
                eprintln!("error: {e}");
                return ExitCode::from(1);
            }
        },
    };

    if let Err(e) = fetch_robot_into(robot, &target_dir) {
        eprintln!("fetch-robot failed: {e}");
        return ExitCode::from(1);
    }

    let entry_path = target_dir.join(robot.entry_xml);
    println!(
        "actua fetch-robot OK: {} ({} files, license={}) -> {}",
        robot.name,
        robot.files.len(),
        robot.license,
        entry_path.display()
    );
    ExitCode::SUCCESS
}

fn fetch_robot_into(robot: &FetchableRobot, target_dir: &Path) -> Result<(), String> {
    fs::create_dir_all(target_dir).map_err(|e| {
        format!(
            "failed to create destination directory '{}': {e}",
            target_dir.display()
        )
    })?;
    let canon_base = fs::canonicalize(target_dir).map_err(|e| {
        format!(
            "failed to canonicalize destination directory '{}': {e}",
            target_dir.display()
        )
    })?;

    let mut fetched = 0usize;
    let mut cached = 0usize;
    let pid = std::process::id();

    for entry in robot.files {
        let dest_path = prepare_safe_dest_path(&canon_base, entry.rel_path)?;

        // Skip download if file already exists with exact matching SHA-256
        if dest_path.is_file() && verify_file_sha256(&dest_path, entry.sha256).unwrap_or(false) {
            cached += 1;
            continue;
        }

        let url = build_verified_url(robot.name, entry.rel_path)?;
        let tmp_name = format!(
            ".{}.{}.part",
            dest_path
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("asset"),
            pid
        );
        let tmp_path = dest_path.parent().unwrap_or(&canon_base).join(tmp_name);
        reject_if_symlink(&tmp_path)?;

        if let Err(e) = download_url_to_file(&url, &tmp_path) {
            let _ = fs::remove_file(&tmp_path);
            return Err(e);
        }

        match verify_file_sha256(&tmp_path, entry.sha256) {
            Ok(true) => {
                if let Err(e) = reject_if_symlink(&dest_path) {
                    let _ = fs::remove_file(&tmp_path);
                    return Err(e);
                }
                if let Err(e) = fs::rename(&tmp_path, &dest_path) {
                    let _ = fs::remove_file(&tmp_path);
                    return Err(format!(
                        "failed to promote verified file '{}': {e}",
                        dest_path.display()
                    ));
                }
                fetched += 1;
            }
            Ok(false) => {
                let actual = fs::read(&tmp_path)
                    .map(|b| sha256_hex(&b))
                    .unwrap_or_default();
                let _ = fs::remove_file(&tmp_path);
                return Err(format!(
                    "SHA-256 mismatch for '{}': expected {}, got {actual}",
                    entry.rel_path, entry.sha256
                ));
            }
            Err(e) => {
                let _ = fs::remove_file(&tmp_path);
                return Err(e);
            }
        }
    }

    eprintln!(
        "verified {} files ({} downloaded, {} cached)",
        fetched + cached,
        fetched,
        cached
    );
    Ok(())
}

fn print_fetch_robot_usage() {
    println!(
        "usage: actua fetch-robot <name> [--dir <path>]\n       actua fetch-robot --list\n\n\
         OPTIONS:\n  \
           --list         List all fetchable open-source robots with licenses & sizes\n  \
           --dir <path>   Override destination directory (default: ~/.actua/robots/<name>)\n  \
           -h, --help     Show this help message"
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catalog_contains_all_four_pinned_robots_with_valid_manifests() {
        for expected in [
            "franka_emika_panda",
            "universal_robots_ur5e",
            "robotstudio_so101",
            "trs_so_arm100",
        ] {
            let r = lookup_robot(expected).unwrap_or_else(|| panic!("missing robot {expected}"));
            assert!(!r.files.is_empty());
            assert!(r.files.iter().any(|f| f.rel_path == r.entry_xml));
            for f in r.files {
                assert!(validate_relative_asset_path(f.rel_path).is_ok());
                assert_eq!(f.sha256.len(), 64);
                let url = build_verified_url(r.name, f.rel_path).unwrap();
                assert!(is_allowlisted_url(&url));
            }
        }
    }

    #[test]
    fn blocks_path_traversal_and_non_allowlisted_urls() {
        for bad in [
            "",
            "../etc/passwd",
            "assets/../../secret",
            "/etc/passwd",
            "C:\\Windows\\win.ini",
            "a\\b.stl",
            "foo\0bar.xml",
        ] {
            assert!(
                validate_relative_asset_path(bad).is_err(),
                "expected '{bad}' to be rejected"
            );
        }

        assert!(is_allowlisted_url(
            "https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/75baad4273c9baa79bbafd158a96098831a96b3a/trs_so_arm100/so_arm100.xml"
        ));
        for bad_url in [
            "http://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/main/a.xml",
            "https://evil.example.com/a.xml",
            "https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/../../etc/passwd",
            "https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/main/a.xml?x=1",
            "file:///etc/passwd",
        ] {
            assert!(
                !is_allowlisted_url(bad_url),
                "expected URL '{bad_url}' to be blocked"
            );
        }
    }

    #[test]
    fn verifies_file_sha256_pass_and_mismatch() {
        let tmp = std::env::temp_dir().join(format!("actua-fetch-sha-{}.txt", std::process::id()));
        fs::write(&tmp, b"actua-sha256-test").unwrap();
        let digest = sha256_hex(b"actua-sha256-test");
        assert!(verify_file_sha256(&tmp, &digest).unwrap());
        assert!(!verify_file_sha256(&tmp, "0".repeat(64).as_str()).unwrap());
        let _ = fs::remove_file(&tmp);
    }

    #[test]
    fn builds_hardened_curl_arguments() {
        let url = "https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/abc/panda/panda.xml";
        let dest = Path::new("/tmp/panda.xml.part");
        let args: Vec<String> = build_curl_args(url, dest)
            .into_iter()
            .map(|s| s.to_string_lossy().into_owned())
            .collect();
        assert_eq!(
            args,
            vec![
                "-fsSL",
                "--retry",
                "3",
                "--proto",
                "=https",
                "--proto-redir",
                "=https",
                "--max-redirs",
                "3",
                "--connect-timeout",
                "15",
                "--max-time",
                "120",
                "--max-filesize",
                "67108864",
                "-o",
                "/tmp/panda.xml.part",
                "--",
                url,
            ]
        );
    }

    #[cfg(unix)]
    #[test]
    fn rejects_escaping_parent_symlink_and_dangling_file_symlink() {
        use std::os::unix::fs::symlink;

        let root =
            std::env::temp_dir().join(format!("actua-fetch-symlink-test-{}", std::process::id()));
        let base = root.join("base");
        let outside = root.join("outside");
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(&base).unwrap();
        fs::create_dir_all(&outside).unwrap();
        let canon_base = fs::canonicalize(&base).unwrap();

        // 1. Escaping parent directory symlink -> rejected, nothing created outside
        let link_dir = canon_base.join("assets");
        symlink(&outside, &link_dir).unwrap();
        let err_parent = prepare_safe_dest_path(&canon_base, "assets/sub/mesh.stl")
            .expect_err("escaping parent symlink must be rejected");
        assert!(
            err_parent.contains("symlink") || err_parent.contains("escapes"),
            "unexpected parent symlink error: {err_parent}"
        );
        assert!(
            !outside.join("sub").exists(),
            "subdirectory must not be created inside outside target"
        );

        // 2. Dangling file symlink at destination -> rejected
        let dangling_target = outside.join("should_not_be_created.xml");
        let dangling_link = canon_base.join("panda.xml");
        symlink(&dangling_target, &dangling_link).unwrap();
        let err_file = prepare_safe_dest_path(&canon_base, "panda.xml")
            .expect_err("dangling destination file symlink must be rejected");
        assert!(
            err_file.contains("symlink"),
            "unexpected dangling symlink error: {err_file}"
        );
        assert!(!dangling_target.exists());

        // 3. Normal safe relative path succeeds
        let ok_path = prepare_safe_dest_path(&canon_base, "clean/model.xml")
            .expect("normal safe path inside base must succeed");
        assert!(ok_path.starts_with(&canon_base));

        let _ = fs::remove_dir_all(&root);
    }
}
