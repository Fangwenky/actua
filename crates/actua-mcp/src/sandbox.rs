// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Strict `--root` filesystem sandbox for `actua-mcp`.
//!
//! Rejects path traversal (`..`), absolute paths outside configured roots,
//! and symlinks whose canonical target escapes `--root`.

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
}

impl Sandbox {
    /// Construct a sandbox from one or more allowed root directories.
    pub fn new(roots: Vec<PathBuf>) -> Result<Self, SandboxError> {
        if roots.is_empty() {
            return Err(SandboxError::NoRoots);
        }
        let mut canonical_roots = Vec::with_capacity(roots.len());
        for r in roots {
            let canon = fs::canonicalize(&r).map_err(|source| SandboxError::Io {
                path: r.display().to_string(),
                source,
            })?;
            canonical_roots.push(canon);
        }
        Ok(Self {
            roots: canonical_roots,
        })
    }

    pub fn roots(&self) -> &[PathBuf] {
        &self.roots
    }

    pub fn primary_root(&self) -> &Path {
        &self.roots[0]
    }

    /// Resolve and verify an existing path for reading (expands all symlinks).
    pub fn resolve_read(&self, raw: &str) -> Result<PathBuf, SandboxError> {
        if raw.trim().is_empty() {
            return Err(SandboxError::EmptyPath);
        }
        let candidate = self.candidate_path(raw)?;
        let canon = fs::canonicalize(&candidate)
            .map_err(|_| SandboxError::EscapeAttempt(raw.to_string()))?;
        if self.is_inside_any_root(&canon) {
            Ok(canon)
        } else {
            Err(SandboxError::EscapeAttempt(raw.to_string()))
        }
    }

    /// Resolve and verify a target path for writing (target file need not exist yet).
    ///
    /// Canonicalizes the deepest existing ancestor (catching symlinked directories)
    /// and if the target itself already exists (including as a symlink), canonicalizes
    /// the target too so symlink overwrites outside `--root` are blocked.
    pub fn resolve_write(&self, raw: &str) -> Result<PathBuf, SandboxError> {
        if raw.trim().is_empty() {
            return Err(SandboxError::EmptyPath);
        }
        let candidate = self.candidate_path(raw)?;

        // Reject lexical `..` escaping before touching filesystem
        let normalized = normalize_lexical(&candidate)
            .ok_or_else(|| SandboxError::EscapeAttempt(raw.to_string()))?;
        if !self.is_inside_any_root(&normalized) {
            return Err(SandboxError::EscapeAttempt(raw.to_string()));
        }

        // If target already exists (or is a symlink), verify its canonical target stays inside root
        if fs::symlink_metadata(&normalized).is_ok() {
            let canon = fs::canonicalize(&normalized)
                .map_err(|_| SandboxError::EscapeAttempt(raw.to_string()))?;
            if !self.is_inside_any_root(&canon) {
                return Err(SandboxError::EscapeAttempt(raw.to_string()));
            }
            return Ok(canon);
        }

        // Walk up to deepest existing ancestor and canonicalize it
        let mut cur = normalized.as_path();
        let mut tail: Vec<std::ffi::OsString> = Vec::new();
        while !cur.exists() {
            if let Some(name) = cur.file_name() {
                tail.push(name.to_os_string());
            } else {
                return Err(SandboxError::EscapeAttempt(raw.to_string()));
            }
            cur = cur
                .parent()
                .ok_or_else(|| SandboxError::EscapeAttempt(raw.to_string()))?;
        }
        let mut resolved = fs::canonicalize(cur).map_err(|source| SandboxError::Io {
            path: raw.to_string(),
            source,
        })?;
        if !self.is_inside_any_root(&resolved) {
            return Err(SandboxError::EscapeAttempt(raw.to_string()));
        }
        for comp in tail.into_iter().rev() {
            resolved.push(comp);
        }
        if !self.is_inside_any_root(&resolved) {
            return Err(SandboxError::EscapeAttempt(raw.to_string()));
        }
        Ok(resolved)
    }

    fn candidate_path(&self, raw: &str) -> Result<PathBuf, SandboxError> {
        let p = Path::new(raw);
        if p.is_absolute() {
            Ok(p.to_path_buf())
        } else {
            Ok(self.roots[0].join(p))
        }
    }

    fn is_inside_any_root(&self, path: &Path) -> bool {
        self.roots.iter().any(|r| path.starts_with(r))
    }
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
                if !stack.pop() {
                    return None;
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
    fn sandbox_blocks_traversal_absolute_and_symlink_escapes() {
        let base = std::env::temp_dir().join(format!("actua-sandbox-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&base);
        let root = base.join("root");
        let outside = base.join("outside");
        fs::create_dir_all(&root).unwrap();
        fs::create_dir_all(&outside).unwrap();
        fs::write(root.join("ok.txt"), b"ok").unwrap();
        fs::write(outside.join("secret.txt"), b"secret").unwrap();

        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(outside.join("secret.txt"), root.join("link_escape.txt"))
                .unwrap();
            std::os::unix::fs::symlink(&outside, root.join("link_dir")).unwrap();
        }

        let sb = Sandbox::new(vec![root.clone()]).unwrap();

        // Allowed read & write inside root
        assert!(sb.resolve_read("ok.txt").is_ok());
        assert!(sb.resolve_write("exports/report.json").is_ok());

        // Traversal escape blocked
        assert!(sb.resolve_read("../outside/secret.txt").is_err());
        assert!(sb.resolve_write("../outside/pwn.txt").is_err());

        // Absolute escape blocked
        assert!(sb
            .resolve_read(&outside.join("secret.txt").display().to_string())
            .is_err());
        assert!(sb
            .resolve_write(&outside.join("pwn.txt").display().to_string())
            .is_err());
        assert!(sb.resolve_read("/etc/passwd").is_err());

        // Symlink read & write escapes blocked
        #[cfg(unix)]
        {
            assert!(sb.resolve_read("link_escape.txt").is_err());
            assert!(sb.resolve_write("link_escape.txt").is_err());
            assert!(sb.resolve_write("link_dir/pwn.txt").is_err());
        }

        let _ = fs::remove_dir_all(&base);
    }
}
