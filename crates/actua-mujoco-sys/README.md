# `actua-mujoco-sys`

Pure **Apache-2.0** thin C FFI bindings to the **MuJoCo 4.2.x** core C API (~80 stable C API symbols), built with zero dependency on `mujoco-rs` or any copyleft/TDM-restricted crate.

## Architecture

- **Direct `extern "C"` bindings** (`src/lib.rs`): covers model/data lifecycle, `mjSpec`/`mj_recompile`, stepping/forward dynamics, deterministic state capture/restore (`mj_stateSize`/`mj_getState`/`mj_setState`), VFS, contacts, rays, Jacobians, and error/warning callbacks.
- **ABI-safe C11 accessor bridge** (`csrc/actua_mj_bridge.c`): a small C11 shim compiled by `cc` (with `-std=c11` on GCC/Clang and `/std:c11` on MSVC) directly against `<mujoco/mujoco.h>` to read/write `mjModel`, `mjData`, `mjContact`, and `mjsBody`/`mjsGeom`/`mjsJoint` fields without fragile hand-maintained struct offsets or `bindgen`/`libclang` requirements.

## MuJoCo 4.2.0 Resolution & Linking Order

`build.rs` resolves MuJoCo across **Linux (`x86_64` / `aarch64`)**, **macOS (Apple Silicon `arm64`)**, and **Windows (`x86_64` MSVC)** in strict priority order:

1. **`MUJOCO_STATIC_DIR`** (static linking):
   - Links `libmujoco.a` / `mujoco.lib` (and bundled MuJoCo static sub-archives such as `lodepng`, `qhullstatic_r`, `tinyxml2`, `tinyobjloader`, `ccd` when present) from `$MUJOCO_STATIC_DIR/lib` with headers in `$MUJOCO_STATIC_DIR/include`.
2. **Optional Cargo feature `static-from-source`** (CMake source build hook):
   - Enabled via `--features actua-mujoco-sys/static-from-source` with `MUJOCO_SOURCE_DIR` pointing to a MuJoCo 4.2.0 source checkout.
   - Invokes CMake with `-DBUILD_SHARED_LIBS=OFF -DMUJOCO_BUILD_SIMULATE=OFF -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_TESTS=OFF -DMUJOCO_BUILD_STUDIO=OFF -DMUJOCO_USE_FILAMENT=OFF`.
3. **`MUJOCO_DIR`** (explicit local dynamic or framework installation):
   - **Linux**: links `$MUJOCO_DIR/lib/libmujoco.so` with embedded `rpath`.
   - **macOS**: automatically detects either `$MUJOCO_DIR/mujoco.framework` (Apple framework linking) or `$MUJOCO_DIR/lib/libmujoco.dylib` (dynamic library linking) with embedded `rpath`.
   - **Windows**: links `$MUJOCO_DIR/lib/mujoco.lib` and stages `$MUJOCO_DIR/bin/mujoco.dll` alongside Cargo target executables.
4. **Default cached official prebuilt archive** (SHA-256 verified):
   - Automatically downloads the official Apache-2.0 `google-deepmind/mujoco` **4.2.0** release archive, verifies its SHA-256 digest in pure Rust (`sha2`), and caches it under:
     - `$ACTUA_MUJOCO_CACHE_DIR` (if set), else
     - **Linux / macOS**: `$XDG_CACHE_HOME/actua/mujoco-4.2.0` -> `~/.cache/actua/mujoco-4.2.0`
     - **Windows**: `%LOCALAPPDATA%\actua\mujoco-4.2.0` -> `%USERPROFILE%\.cache\actua\mujoco-4.2.0`

## Platform Linking & Zero-Env-Var Execution

| Platform | Official MuJoCo 4.2.0 Asset | Link Strategy | Runtime Discovery |
| :--- | :--- | :--- | :--- |
| **Linux (`x86_64`, `aarch64`)** | `mujoco-4.2.0-linux-<arch>.tar.gz` | `dylib=mujoco` (`lib/libmujoco.so`) | Embedded `-Wl,-rpath,<cache>/lib`, `$ORIGIN`, and `$ORIGIN/../lib` (zero `LD_LIBRARY_PATH`) |
| **macOS (`arm64` Apple Silicon)** | `mujoco-4.2.0-macos-arm64.dmg` | `framework=mujoco` (`mujoco.framework`) | Mounted via `hdiutil attach -nobrowse -readonly`, extracted with `ditto`, always detached via RAII `hdiutil detach -force`; embedded `-Wl,-rpath,<cache>`, `@executable_path`, and `@executable_path/../Frameworks` (zero `DYLD_LIBRARY_PATH`) |
| **Windows (`x86_64` MSVC)** | `mujoco-4.2.0-windows-x86_64.zip` | `dylib=mujoco` (`lib/mujoco.lib`) | `bin/mujoco.dll` auto-staged into `target/<profile>/` and `target/<profile>/deps/` (zero manual `PATH` edits) |

Exports `DEP_MUJOCO_LIB_DIR`, `DEP_MUJOCO_INCLUDE_DIR`, `DEP_MUJOCO_LINK_MODE`, `DEP_MUJOCO_MUJOCO_VERSION`, `DEP_MUJOCO_FRAMEWORK_DIR` (macOS framework), and `DEP_MUJOCO_BIN_DIR` (Windows DLL dir) via `links = "mujoco"` for downstream crates.

> **Note on Intel macOS (`x86_64`)**: MuJoCo 4.2.0 only publishes `mujoco-4.2.0-macos-arm64.dmg`. Intel macOS builds should provide a local `MUJOCO_DIR` / `MUJOCO_STATIC_DIR` or build with `--features actua-mujoco-sys/static-from-source`.

## License

Licensed under the **Apache License, Version 2.0**. MuJoCo 4.2.x is also licensed under **Apache-2.0** by Google DeepMind.
