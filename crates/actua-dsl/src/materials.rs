// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Built-in physical material library (18 calibrated engineering materials).

use actua_kernel::MaterialSpec;

/// Lookup a built-in material by name (case-insensitive, supports aliases like `teflon` -> `ptfe`).
pub fn lookup_material(name: &str) -> Option<MaterialSpec> {
    let key = name.trim().to_ascii_lowercase();
    let canonical = match key.as_str() {
        "teflon" => "ptfe",
        "alu" | "aluminium" => "aluminum",
        "plastic" => "pla",
        other => other,
    };
    builtin_materials()
        .into_iter()
        .find(|m| m.name == canonical)
}

/// All 18 built-in physical materials with realistic density, friction, restitution, and RGBA.
pub fn builtin_materials() -> Vec<MaterialSpec> {
    vec![
        MaterialSpec {
            name: "steel".to_string(),
            density_kg_m3: 7850.0,
            mu_slide: 0.42,
            mu_spin: 0.005,
            mu_roll: 0.0001,
            restitution: 0.30,
            rgba: [0.58, 0.62, 0.66, 1.0],
        },
        MaterialSpec {
            name: "aluminum".to_string(),
            density_kg_m3: 2700.0,
            mu_slide: 0.35,
            mu_spin: 0.005,
            mu_roll: 0.0001,
            restitution: 0.35,
            rgba: [0.76, 0.79, 0.82, 1.0],
        },
        MaterialSpec {
            name: "copper".to_string(),
            density_kg_m3: 8960.0,
            mu_slide: 0.40,
            mu_spin: 0.005,
            mu_roll: 0.0001,
            restitution: 0.25,
            rgba: [0.78, 0.45, 0.28, 1.0],
        },
        MaterialSpec {
            name: "titanium".to_string(),
            density_kg_m3: 4506.0,
            mu_slide: 0.36,
            mu_spin: 0.005,
            mu_roll: 0.0001,
            restitution: 0.32,
            rgba: [0.54, 0.56, 0.59, 1.0],
        },
        MaterialSpec {
            name: "brass".to_string(),
            density_kg_m3: 8500.0,
            mu_slide: 0.35,
            mu_spin: 0.005,
            mu_roll: 0.0001,
            restitution: 0.28,
            rgba: [0.80, 0.68, 0.32, 1.0],
        },
        MaterialSpec {
            name: "wood".to_string(),
            density_kg_m3: 650.0,
            mu_slide: 0.45,
            mu_spin: 0.006,
            mu_roll: 0.0002,
            restitution: 0.25,
            rgba: [0.68, 0.52, 0.35, 1.0],
        },
        MaterialSpec {
            name: "oak".to_string(),
            density_kg_m3: 750.0,
            mu_slide: 0.48,
            mu_spin: 0.006,
            mu_roll: 0.0002,
            restitution: 0.22,
            rgba: [0.55, 0.39, 0.24, 1.0],
        },
        MaterialSpec {
            name: "rubber".to_string(),
            density_kg_m3: 1150.0,
            mu_slide: 0.85,
            mu_spin: 0.015,
            mu_roll: 0.0005,
            restitution: 0.72,
            rgba: [0.18, 0.20, 0.22, 1.0],
        },
        MaterialSpec {
            name: "silicone".to_string(),
            density_kg_m3: 1200.0,
            mu_slide: 0.90,
            mu_spin: 0.018,
            mu_roll: 0.0005,
            restitution: 0.55,
            rgba: [0.35, 0.65, 0.72, 1.0],
        },
        MaterialSpec {
            name: "pla".to_string(),
            density_kg_m3: 1240.0,
            mu_slide: 0.35,
            mu_spin: 0.005,
            mu_roll: 0.0001,
            restitution: 0.18,
            rgba: [0.12, 0.62, 0.82, 1.0],
        },
        MaterialSpec {
            name: "abs".to_string(),
            density_kg_m3: 1050.0,
            mu_slide: 0.38,
            mu_spin: 0.005,
            mu_roll: 0.0001,
            restitution: 0.22,
            rgba: [0.85, 0.85, 0.82, 1.0],
        },
        MaterialSpec {
            name: "nylon".to_string(),
            density_kg_m3: 1140.0,
            mu_slide: 0.25,
            mu_spin: 0.004,
            mu_roll: 0.0001,
            restitution: 0.30,
            rgba: [0.90, 0.88, 0.80, 1.0],
        },
        MaterialSpec {
            name: "ptfe".to_string(),
            density_kg_m3: 2200.0,
            mu_slide: 0.04,
            mu_spin: 0.001,
            mu_roll: 0.00005,
            restitution: 0.15,
            rgba: [0.95, 0.96, 0.97, 1.0],
        },
        MaterialSpec {
            name: "ceramic".to_string(),
            density_kg_m3: 2400.0,
            mu_slide: 0.55,
            mu_spin: 0.006,
            mu_roll: 0.0001,
            restitution: 0.20,
            rgba: [0.92, 0.90, 0.86, 1.0],
        },
        MaterialSpec {
            name: "glass".to_string(),
            density_kg_m3: 2500.0,
            mu_slide: 0.40,
            mu_spin: 0.004,
            mu_roll: 0.0001,
            restitution: 0.45,
            rgba: [0.75, 0.88, 0.92, 0.55],
        },
        MaterialSpec {
            name: "concrete".to_string(),
            density_kg_m3: 2400.0,
            mu_slide: 0.65,
            mu_spin: 0.008,
            mu_roll: 0.0003,
            restitution: 0.12,
            rgba: [0.48, 0.50, 0.52, 1.0],
        },
        MaterialSpec {
            name: "ice".to_string(),
            density_kg_m3: 917.0,
            mu_slide: 0.03,
            mu_spin: 0.001,
            mu_roll: 0.00005,
            restitution: 0.10,
            rgba: [0.78, 0.92, 0.98, 0.80],
        },
        MaterialSpec {
            name: "foam".to_string(),
            density_kg_m3: 45.0,
            mu_slide: 0.70,
            mu_spin: 0.012,
            mu_roll: 0.001,
            restitution: 0.10,
            rgba: [0.85, 0.78, 0.45, 1.0],
        },
    ]
}
