// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Strict `--root` filesystem sandbox for `actua-mcp`.
//!
//! Rejects path traversal (`..` and Windows `..\`), absolute/rooted/UNC/drive-prefixed paths
//! outside configured roots, symlinks whose canonical target escapes `--root`, and dangling
//! intermediate directory symlinks pointing outside `--root`.

use std::fs;
use std::path::{Component, Path, PathBuf};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum SandboxError {
    #[error("no sandbox root directories configured")]
    NoRoots,
    #[error("sandbox path is empty")]
    EmptyPath,
    #[error("path '{0}' escapes configured --root sandbox")]
    EscapeAttempt(String),
    #[error("sandbox path error for '{path}': {source}")]
    Io {
        path: String,
        source: std::io::Error,
    },
}

/// Canonicalized multi-root filesystem confinement guard.
#[derive(Debug, Clone)]
pub struct Sandbox {
    roots: Vec<PathBuf>,
    comparable_roots: Vec<PathBuf>,
}

impl Sandbox {
    /// Construct a sandbox from one or more allowed root directories.
    pub fn new(roots: Vec<PathBuf>) -> Result<Self, SandboxError> {
        if roots.is_empty() {
            return Err(SandboxError::NoRoots);
        }
        let mut canonical_roots = Vec::with_capacity(roots.len());
        let mut comparable_roots = Vec::with_capacity(roots.len());
        for r in roots {
            let canon = fs::canonicalize(&r).map_err(|source| SandboxError::Io {
                path: r.display().to_string(),
                source,
            })?;
            comparable_roots.push(normalize_for_compare(&canon));
            canonical_roots.push(canon);
        }
        Ok(Self {
            roots: canonical_roots,
            comparable_roots,
        })
    }

    pub fn roots(&self) -> &[PathBuf] {
        &self.roots
    }

    pub fn primary_root(&self) -> &Path {
        &self.roots[0]
    }

    /// Resolve and verify an existing path for reading (expands all symlinks).
    ///
    /// For relative paths, searches ALL configured `--root` directories in order,
    /// returning the first existing canonical path that remains strictly inside a root.
    pub fn resolve_read(&self, raw: &str) -> Result<PathBuf, SandboxError> {
        validate_raw_input(raw)?;
        let p = Path::new(raw);
        if is_non_relative_path(raw, p) {
            if is_drive_relative_windows_path(raw) {
                return Err(SandboxError::EscapeAttempt(raw.to_string()));
            }
            let canon =
                fs::canonicalize(p).map_err(|_| SandboxError::EscapeAttempt(raw.to_string()))?;
            if self.is_inside_any_root(&canon) {
                return Ok(canon);
            }
            return Err(SandboxError::EscapeAttempt(raw.to_string()));
        }

        if has_backslash_traversal(raw) {
            return Err(SandboxError::EscapeAttempt(raw.to_string()));
        }

        for root in &self.roots {
            let candidate = root.join(p);
            if let Ok(canon) = fs::canonicalize(&candidate) {
                if self.is_inside_any_root(&canon) {
                    return Ok(canon);
                }
                // Found a real/symlinked file under this root that escapes outside sandbox -> reject immediately!
                return Err(SandboxError::EscapeAttempt(raw.to_string()));
            }
        }
        Err(SandboxError::EscapeAttempt(raw.to_string()))
    }

    /// Resolve and verify a target path for writing (target file need not exist yet).
    ///
    /// Walks ancestors using `fs::symlink_metadata` (NOT `Path::exists`) so dangling
    /// intermediate directory symlinks pointing outside `--root` are caught and rejected.
    pub fn resolve_write(&self, raw: &str) -> Result<PathBuf, SandboxError> {
        validate_raw_input(raw)?;
        let p = Path::new(raw);
        if is_drive_relative_windows_path(raw) {
            return Err(SandboxError::EscapeAttempt(raw.to_string()));
        }
        if !is_non_relative_path(raw, p) && has_backslash_traversal(raw) {
            return Err(SandboxError::EscapeAttempt(raw.to_string()));
        }

        let candidate = self.candidate_write_path(raw, p)?;

        // Reject lexical `..` escaping before touching filesystem.
        // Note: do NOT compare `normalized` against `self.comparable_roots` before walking up
        // and canonicalizing the deepest existing ancestor, because OS-level directory symlinks
        // (e.g. macOS `/var -> /private/var`) may differ lexically from canonicalized roots.
        let normalized = normalize_lexical(&candidate)
            .ok_or_else(|| SandboxError::EscapeAttempt(raw.to_string()))?;

        // Walk up using `symlink_metadata` (detects dangling symlinks!) until we hit
        // the deepest existing filesystem entry (file, dir, or symlink).
        let mut cur = normalized.as_path();
        let mut tail: Vec<std::ffi::OsString> = Vec::new();
        loop {
            match fs::symlink_metadata(cur) {
                Ok(meta) => {
                    // If the deepest existing entry is a symlink (including a dangling symlink!),
                    // canonicalize MUST succeed AND stay inside root; dangling symlinks fail here!
                    let canon = fs::canonicalize(cur)
                        .map_err(|_| SandboxError::EscapeAttempt(raw.to_string()))?;
                    if !self.is_inside_any_root(&canon) {
                        return Err(SandboxError::EscapeAttempt(raw.to_string()));
                    }
                    let _ = meta;
                    let mut resolved = canon;
                    for comp in tail.into_iter().rev() {
                        resolved.push(comp);
                    }
                    if !self.is_inside_any_root(&resolved) {
                        return Err(SandboxError::EscapeAttempt(raw.to_string()));
                    }
                    return Ok(resolved);
                }
                Err(_) => {
                    if let Some(name) = cur.file_name() {
                        tail.push(name.to_os_string());
                    } else {
                        return Err(SandboxError::EscapeAttempt(raw.to_string()));
                    }
                    cur = cur
                        .parent()
                        .ok_or_else(|| SandboxError::EscapeAttempt(raw.to_string()))?;
                }
            }
        }
    }

    fn candidate_write_path(&self, raw: &str, p: &Path) -> Result<PathBuf, SandboxError> {
        if is_non_relative_path(raw, p) {
            Ok(p.to_path_buf())
        } else {
            Ok(self.roots[0].join(p))
        }
    }

    fn is_inside_any_root(&self, path: &Path) -> bool {
        let comparable = normalize_for_compare(path);
        self.comparable_roots
            .iter()
            .any(|r| comparable.starts_with(r))
    }
}

fn validate_raw_input(raw: &str) -> Result<(), SandboxError> {
    if raw.trim().is_empty() {
        return Err(SandboxError::EmptyPath);
    }
    if raw.contains('\0') {
        return Err(SandboxError::EscapeAttempt(raw.to_string()));
    }
    Ok(())
}

/// Detect Windows UNC (`\\server\share`), drive prefixes (`C:\...`, `C:/...`, `C:foo`),
/// or rooted POSIX/Windows paths (`/foo`, `\foo`) across all platforms.
fn is_non_relative_path(raw: &str, p: &Path) -> bool {
    if p.is_absolute() || p.has_root() {
        return true;
    }
    if raw.starts_with('/') || raw.starts_with('\\') {
        return true;
    }
    has_windows_drive_prefix(raw)
}

fn has_windows_drive_prefix(raw: &str) -> bool {
    let b = raw.as_bytes();
    b.len() >= 2 && b[0].is_ascii_alphabetic() && b[1] == b':'
}

fn is_drive_relative_windows_path(raw: &str) -> bool {
    if !has_windows_drive_prefix(raw) {
        return false;
    }
    let b = raw.as_bytes();
    b.len() == 2 || (b[2] != b'\\' && b[2] != b'/')
}

fn has_backslash_traversal(raw: &str) -> bool {
    raw.contains('\\') && raw.split(['\\', '/']).any(|seg| seg == "..")
}

/// Strip Windows `\\?\` / `\\?\UNC\` verbatim prefixes and normalize drive letter casing so
/// lexical paths (`C:\Users\...`) and `fs::canonicalize` paths (`\\?\C:\Users\...`) compare cleanly.
fn normalize_for_compare(path: &Path) -> PathBuf {
    let raw = path.to_string_lossy();
    let stripped = if let Some(unc) = raw
        .strip_prefix(r"\\?\UNC\")
        .or_else(|| raw.strip_prefix(r"\\?\unc\"))
    {
        format!(r"\\{unc}")
    } else if let Some(rest) = raw.strip_prefix(r"\\?\") {
        rest.to_string()
    } else {
        raw.into_owned()
    };

    #[cfg(windows)]
    let normalized = {
        let mut bytes = stripped.into_bytes();
        if bytes.len() >= 2 && bytes[0].is_ascii_alphabetic() && bytes[1] == b':' {
            bytes[0] = bytes[0].to_ascii_uppercase();
        }
        String::from_utf8_lossy(&bytes).into_owned()
    };
    #[cfg(not(windows))]
    let normalized = stripped;

    PathBuf::from(normalized)
}

fn normalize_lexical(path: &Path) -> Option<PathBuf> {
    let mut stack = PathBuf::new();
    for comp in path.components() {
        match comp {
            Component::Prefix(p) => stack.push(p.as_os_str()),
            Component::RootDir => stack.push(Component::RootDir.as_os_str()),
            Component::CurDir => {}
            Component::Normal(s) => stack.push(s),
            Component::ParentDir => {
                // Never allow popping past prefix or root directory
                match stack.components().next_back() {
                    Some(Component::Normal(_)) => {
                        if !stack.pop() {
                            return None;
                        }
                    }
                    _ => return None,
                }
            }
        }
    }
    Some(stack)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sandbox_blocks_traversal_absolute_symlink_and_dangling_symlink_escapes() {
        let base = std::env::temp_dir().join(format!("actua-sandbox-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&base);
        let root1 = base.join("root1");
        let root2 = base.join("root2");
        let outside = base.join("outside");
        fs::create_dir_all(&root1).unwrap();
        fs::create_dir_all(&root2).unwrap();
        fs::create_dir_all(&outside).unwrap();
        fs::write(root1.join("ok1.txt"), b"ok1").unwrap();
        fs::write(root2.join("ok2.txt"), b"ok2").unwrap();
        fs::write(outside.join("secret.txt"), b"secret").unwrap();

        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(outside.join("secret.txt"), root1.join("link_escape.txt"))
                .unwrap();
            std::os::unix::fs::symlink(&outside, root1.join("link_dir")).unwrap();
            // Dangling intermediate directory symlink pointing to a non-existent path outside root
            std::os::unix::fs::symlink(outside.join("nonexistent_dir"), root1.join("dangling_dir"))
                .unwrap();
            std::os::unix::fs::symlink(
                outside.join("nonexistent_file.txt"),
                root1.join("dangling_file.txt"),
            )
            .unwrap();
        }

        let sb = Sandbox::new(vec![root1.clone(), root2.clone()]).unwrap();

        // Allowed read across multi-root & write inside root (both relative and non-verbatim absolute)
        assert!(sb.resolve_read("ok1.txt").is_ok());
        assert!(
            sb.resolve_read("ok2.txt").is_ok(),
            "relative read must resolve across all configured --root directories"
        );
        assert!(sb.resolve_write("exports/report.json").is_ok());
        assert!(
            sb.resolve_write(&root1.join("nested/inside_abs.json").display().to_string())
                .is_ok(),
            "non-verbatim absolute path inside --root must resolve cleanly on all OSes"
        );
        assert!(
            sb.resolve_write(&root2.join("inside_root2.json").display().to_string())
                .is_ok(),
            "non-verbatim absolute path inside secondary --root must resolve cleanly"
        );

        // Traversal escape blocked (POSIX `/` and Windows `\`)
        assert!(sb.resolve_read("../outside/secret.txt").is_err());
        assert!(sb.resolve_write("../outside/pwn.txt").is_err());
        assert!(sb.resolve_read(r"..\outside\secret.txt").is_err());
        assert!(sb.resolve_write(r"..\outside\pwn.txt").is_err());

        // Absolute, rooted, Windows drive-letter, drive-relative, and UNC escapes blocked
        assert!(sb
            .resolve_read(&outside.join("secret.txt").display().to_string())
            .is_err());
        assert!(sb
            .resolve_write(&outside.join("pwn.txt").display().to_string())
            .is_err());
        assert!(sb.resolve_read("/etc/passwd").is_err());
        assert!(sb.resolve_write("/tmp/actua_sandbox_escape.txt").is_err());
        assert!(sb
            .resolve_read(r"C:\Windows\System32\drivers\etc\hosts")
            .is_err());
        assert!(sb.resolve_write(r"C:\Windows\Temp\evil.txt").is_err());
        assert!(sb.resolve_write(r"\\server\share\evil.txt").is_err());
        assert!(sb.resolve_write("C:drive_relative_evil.txt").is_err());

        // Symlink AND dangling intermediate directory symlink escapes blocked
        #[cfg(unix)]
        {
            assert!(sb.resolve_read("link_escape.txt").is_err());
            assert!(sb.resolve_write("link_escape.txt").is_err());
            assert!(sb.resolve_write("link_dir/pwn.txt").is_err());
            assert!(sb.resolve_write("dangling_dir/sub/pwn.txt").is_err());
            assert!(sb.resolve_write("dangling_file.txt").is_err());
        }

        let _ = fs::remove_dir_all(&base);
    }
}
