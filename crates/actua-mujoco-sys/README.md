# `actua-mujoco-sys`

Pure **Apache-2.0** thin C FFI bindings to the **MuJoCo 4.2.x** core C API (~80 stable C API symbols), built with zero dependency on `mujoco-rs` or any copyleft/TDM-restricted crate.

## Architecture

- **Direct `extern "C"` bindings** (`src/lib.rs`): covers model/data lifecycle, `mjSpec`/`mj_recompile`, stepping/forward dynamics, deterministic state capture/restore (`mj_stateSize`/`mj_getState`/`mj_setState`), VFS, contacts, rays, Jacobians, and error/warning callbacks.
- **ABI-safe C accessor bridge** (`csrc/actua_mj_bridge.c`): a small C shim compiled by `cc` directly against `<mujoco/mujoco.h>` to read/write `mjModel`, `mjData`, `mjContact`, and `mjsBody`/`mjsGeom`/`mjsJoint` fields without fragile hand-maintained struct offsets or `bindgen`/`libclang` requirements.

## MuJoCo 4.2.0 Resolution & Linking Order

`build.rs` resolves MuJoCo in the following strict priority order:

1. **`MUJOCO_STATIC_DIR`** (static linking):
   - Links `libmujoco.a` (and bundled MuJoCo static sub-archives such as `lodepng`, `qhullstatic_r`, `tinyxml2`, `tinyobjloader`, `ccd` when present) from `$MUJOCO_STATIC_DIR/lib` with headers in `$MUJOCO_STATIC_DIR/include`.
   - Intended for 4-platform CI single-binary release builds.
2. **Optional Cargo feature `static-from-source`** (CMake source build hook):
   - Enabled via `--features actua-mujoco-sys/static-from-source` with `MUJOCO_SOURCE_DIR` pointing to a MuJoCo 4.2.0 source checkout.
   - Invokes CMake with `-DBUILD_SHARED_LIBS=OFF -DMUJOCO_BUILD_SIMULATE=OFF -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_TESTS=OFF -DMUJOCO_BUILD_STUDIO=OFF -DMUJOCO_USE_FILAMENT=OFF`.
3. **`MUJOCO_DIR`** (explicit local dynamic installation):
   - Links dynamically against `$MUJOCO_DIR/lib/libmujoco.so` (`.dylib` on macOS, `mujoco.lib` on Windows) and embeds `rpath` so binaries and `cargo test` run without manually setting `LD_LIBRARY_PATH`.
4. **Default cached official prebuilt archive** (SHA-256 verified):
   - Automatically downloads the official Apache-2.0 `google-deepmind/mujoco` **4.2.0** prebuilt archive, verifies its SHA-256 digest against the hardcoded release checksums, and caches it under:
     - `$ACTUA_MUJOCO_CACHE_DIR` (if set), else
     - `$XDG_CACHE_HOME/actua/mujoco-4.2.0` (if set), else
     - `~/.cache/actua/mujoco-4.2.0`.
   - Configures `rpath` automatically and exports `DEP_MUJOCO_LIB_DIR`, `DEP_MUJOCO_INCLUDE_DIR`, `DEP_MUJOCO_LINK_MODE`, and `DEP_MUJOCO_MUJOCO_VERSION` via `links = "mujoco"` for downstream crates (`actua-mj`, `actua-cli`, etc.).

## License

Licensed under the **Apache License, Version 2.0**. MuJoCo 4.2.x is also licensed under **Apache-2.0** by Google DeepMind.
