// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Check elastic sag and the load taken by a finite one-way support.
use gz_sim_scene::{PhysicsEngine, deformable, load_world_with_sdf_step};
use serde::Serialize;
use std::error::Error;

const WORLD: &str = include_str!("../../../examples/worlds/cable_support_reference.sdf");
const HALF_SPAN: f64 = 0.110;
const WEIGHT: f64 = 0.022 * 9.81;
const COMPLIANCE: f64 = 0.001;
const DT: f64 = 0.001;
const SAMPLES: usize = 500;

fn elastic_load(sag: f64) -> f64 {
    let length = HALF_SPAN.hypot(sag);
    2. * (length - HALF_SPAN) / COMPLIANCE * sag / length
}

fn suspended_sag() -> f64 {
    let (mut lo, mut hi) = (0., HALF_SPAN);
    for _ in 0..60 {
        let middle = (lo + hi) / 2.;
        if elastic_load(middle) < WEIGHT {
            lo = middle;
        } else {
            hi = middle;
        }
    }
    (lo + hi) / 2.
}

#[derive(Serialize)]
struct Trial {
    soft_substeps: u32,
    supported: bool,
    expected_sag_m: f64,
    expected_extension_per_segment_m: f64,
    expected_platform_load_n: f64,
    mean_sag_m: f64,
    mean_extension_per_segment_m: f64,
    mean_platform_load_n: f64,
    peak_sag_error_m: f64,
    peak_extension_error_m: f64,
    peak_platform_load_error_n: f64,
    peak_speed_m_s: f64,
}

fn trial(world: &str, substeps: u32, supported: bool) -> Result<Trial, Box<dyn Error>> {
    let xml = world.replace("substeps=\"1\"", &format!("substeps=\"{substeps}\""));
    // Move the same deck well below the cable for the suspended control.
    let xml = if supported {
        xml
    } else {
        xml.replace("0.183", "-0.300")
    };
    let mut sim = load_world_with_sdf_step(
        &xml,
        "cable_support_reference.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    // Fixed anchor 0.200 m, platform top 0.188 m, material radius 0.002 m.
    let sag = if supported { 0.010 } else { suspended_sag() };
    let extension = HALF_SPAN.hypot(sag) - HALF_SPAN;
    let load = if supported {
        WEIGHT - elastic_load(sag)
    } else {
        0.
    };
    let mut out = Trial {
        soft_substeps: substeps,
        supported,
        expected_sag_m: sag,
        expected_extension_per_segment_m: extension,
        expected_platform_load_n: load,
        mean_sag_m: 0.,
        mean_extension_per_segment_m: 0.,
        mean_platform_load_n: 0.,
        peak_sag_error_m: 0.,
        peak_extension_error_m: 0.,
        peak_platform_load_error_n: 0.,
        peak_speed_m_s: 0.,
    };
    sim.step_exact(30_000)?;
    for _ in 0..SAMPLES {
        sim.step_exact(1)?;
        let (_, cable) = deformable::bodies(&sim)
            .find(|(name, _)| *name == "span")
            .ok_or("missing span")?;
        let [left, center, right] = cable.particles() else {
            return Err("expected three material particles".into());
        };
        if left.position != [-HALF_SPAN, 0., 0.2] || right.position != [HALF_SPAN, 0., 0.2] {
            return Err("fixed endpoint moved".into());
        }
        let measured_sag = 0.2 - center.position[2];
        let extension_at = |anchor: &gz_physics_xpbd::Particle| {
            (glam::DVec3::from(anchor.position) - glam::DVec3::from(center.position)).length()
                - HALF_SPAN
        };
        let lengths = [extension_at(left), extension_at(right)];
        let platform_load = -cable
            .last_boundary_impulses()
            .iter()
            .map(|j| j.linear[2])
            .sum::<f64>()
            / DT;
        out.mean_sag_m += measured_sag / SAMPLES as f64;
        out.mean_extension_per_segment_m += (lengths[0] + lengths[1]) / (2. * SAMPLES as f64);
        out.mean_platform_load_n += platform_load / SAMPLES as f64;
        out.peak_sag_error_m = out.peak_sag_error_m.max((measured_sag - sag).abs());
        for l in lengths {
            out.peak_extension_error_m = out.peak_extension_error_m.max((l - extension).abs());
        }
        out.peak_platform_load_error_n = out
            .peak_platform_load_error_n
            .max((platform_load - load).abs());
        out.peak_speed_m_s = out
            .peak_speed_m_s
            .max(glam::DVec3::from(center.velocity).length());
    }
    if out.peak_sag_error_m >= 0.00005
        || out.peak_extension_error_m >= 0.00001
        || out.peak_platform_load_error_n >= 0.01 * WEIGHT
        || out.peak_speed_m_s >= 0.001
    {
        return Err(format!(
            "cable equilibrium outside tolerance at {substeps} substeps, supported={supported}"
        )
        .into());
    }
    Ok(out)
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut rows = Vec::new();
    for n in [1, 2, 4] {
        for supported in [false, true] {
            rows.push(trial(WORLD, n, supported)?);
        }
    }
    println!("{}", serde_json::to_string_pretty(&rows)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn incorrect_geometry_and_material_cannot_pass_the_reference() {
        let without_center = WORLD
            .lines()
            .filter(|line| !line.contains(r#"position="0 0 0.2""#))
            .collect::<Vec<_>>()
            .join("\n");
        for (xml, message) in [
            (
                WORLD.replace("name=\"span\"", "name=\"different\""),
                "missing span",
            ),
            (without_center, "expected three material particles"),
            (
                WORLD.replace("-0.11 0 0.2", "-0.10 0 0.2"),
                "fixed endpoint moved",
            ),
            (
                WORLD.replace("stretch=\"0.001\"", "stretch=\"0.01\""),
                "outside tolerance",
            ),
        ] {
            let error = trial(&xml, 1, true).err().expect("wrong fixture passed");
            assert!(error.to_string().contains(message), "{error}");
        }
        assert!(trial(WORLD, 0, false).is_err());
    }
    #[test]
    fn free_and_partially_supported_equilibria_match_force_balance() {
        for n in [1, 2, 4] {
            for supported in [false, true] {
                let r = trial(WORLD, n, supported).unwrap();
                assert!(r.peak_sag_error_m < 0.00005);
                assert!(r.peak_extension_error_m < 0.00001);
                assert!(r.peak_platform_load_error_n < 0.01 * WEIGHT);
                assert!(r.peak_speed_m_s < 0.001);
            }
        }
    }
}
