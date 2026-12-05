// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{Args, course};
use clap::Parser;

fn single_support() -> Sample {
    Sample {
        pelvis_height_m: 0.85,
        com_m: [0., 0.05, 0.85],
        velocity_m_s: [0., -0.15, 0.],
        foot_centers_m: [[0., 0.05, 0.05], [0., -0.05, 0.06]],
        floor_impulse_ns: [0.75, 0.],
        ..Default::default()
    }
}

#[test]
fn either_foot_can_start_a_transfer() {
    let mut sample = single_support();
    assert!(Transfer::default().refine(&sample, false));
    sample.foot_centers_m.swap(0, 1);
    sample.floor_impulse_ns = [0., 0.];
    sample.sill_impulse_ns = [0., 0.75];
    for foot in &mut sample.foot_centers_m {
        foot[1] = -foot[1];
    }
    sample.com_m[1] *= -1.;
    sample.velocity_m_s[1] *= -1.;
    assert!(Transfer::default().refine(&sample, false));
}

#[test]
fn transfer_requires_loaded_stance_clear_swing_and_capture_risk() {
    let mut s = single_support();
    s.velocity_m_s[1] = -0.001;
    assert!(!Transfer::default().refine(&s, false));
    s.velocity_m_s[1] = 0.15;
    assert!(!Transfer::default().refine(&s, false));
    s = single_support();
    s.foot_centers_m[1][2] = 0.05;
    assert!(!Transfer::default().refine(&s, false));
    s = single_support();
    s.floor_impulse_ns[1] = 0.01;
    assert!(!Transfer::default().refine(&s, false));
    s = single_support();
    s.floor_impulse_ns[0] = 0.05;
    assert!(!Transfer::default().refine(&s, false));
    s = single_support();
    s.foot_centers_m[1][1] = s.foot_centers_m[0][1];
    assert!(!Transfer::default().refine(&s, false));
}

#[test]
fn returning_to_ordinary_needs_fifty_consecutive_balanced_observations() {
    let mut s = single_support();
    let mut transfer = Transfer::default();
    assert!(transfer.refine(&s, false));
    s.floor_impulse_ns = [0.4, 0.3];
    for _ in 0..49 {
        assert!(transfer.refine(&s, false));
    }
    s.floor_impulse_ns = [0.7, 0.05];
    assert!(transfer.refine(&s, false));
    s.floor_impulse_ns = [0.4, 0.3];
    for _ in 0..49 {
        assert!(transfer.refine(&s, false));
    }
    s.velocity_m_s[1] = -1.;
    assert!(transfer.refine(&s, false));
    s.velocity_m_s[1] = -0.15;
    for _ in 0..49 {
        assert!(transfer.refine(&s, false));
    }
    assert!(!transfer.refine(&s, false));
    assert!(transfer.refine(&single_support(), false));
    s.tilt_rad = 0.7;
    assert!(!transfer.refine(&s, false));
}

#[test]
fn command_line_requires_one_policy_and_a_refined_dynamic_clock() {
    let parse = |extra: &[&str]| {
        Args::try_parse_from(
            ["walk", "out", "--auto-transfer"]
                .into_iter()
                .chain(extra.iter().copied()),
        )
    };
    assert!(parse(&["--landing-window", "1..10"]).is_err());
    assert!(parse(&["--auto-landing"]).is_err());
    assert!(course(&parse(&["--continuous"]).unwrap()).is_err());
    assert!(course(&parse(&["--reference-substeps", "4"]).unwrap()).is_err());
    assert!(course(&parse(&["--reference-substeps", "4", "--continuous"]).unwrap()).is_ok());
}

#[test]
fn moving_pressure_is_evaluated_in_each_sole_frame() {
    let mut sample = single_support();
    let q = DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2);
    sample.foot_orientations_xyzw = [q.to_array(); 2];
    let positions = |i: usize, local: [f64; 3]| {
        let mut cop = [None; 2];
        cop[i] = Some((DVec3::from(sample.foot_centers_m[i]) + q * DVec3::from(local)).to_array());
        cop
    };
    let heel = positions(1, [-0.12, 0., -0.05]);
    let side = positions(0, [0., 0.05, -0.05]);
    let center = positions(1, [0.05, 0.01, -0.05]);
    assert!(moving_edge_load(&sample, heel));
    assert!(moving_edge_load(&sample, side));
    assert!(!moving_edge_load(&sample, center));
    assert!(!moving_edge_load(&sample, [None; 2]));
    sample.velocity_m_s = [0., 0., 1.];
    assert!(!moving_edge_load(&sample, heel));
}

#[test]
fn edge_pressure_can_extend_an_armed_transfer_and_settling_releases_it() {
    let mut s = single_support();
    let mut transfer = Transfer::default();
    s.floor_impulse_ns = [0.4, 0.3];
    assert!(!transfer.refine(&s, true));
    assert!(transfer.refine(&single_support(), false));
    for _ in 0..75 {
        assert!(transfer.refine(&s, true));
    }
    for _ in 0..49 {
        assert!(transfer.refine(&s, false));
    }
    assert!(transfer.refine(&s, true));
    for _ in 0..49 {
        assert!(transfer.refine(&s, false));
    }
    assert!(!transfer.refine(&s, false));
    assert!(transfer.refine(&single_support(), false));
    s.tilt_rad = 0.7;
    assert!(!transfer.refine(&s, true));
}

#[test]
fn pressure_transfer_selects_one_contact_policy_and_requires_fine_cuts() {
    for flags in [
        vec!["--auto-transfer"],
        vec!["--auto-landing"],
        vec!["--landing-window", "0..4"],
    ] {
        assert!(
            Args::try_parse_from(
                ["walk", "out", "--pressure-transfer"]
                    .into_iter()
                    .chain(flags)
            )
            .is_err()
        );
    }
    let mut args = Args::parse_from(["walk", "out", "--pressure-transfer", "--continuous"]);
    assert!(course(&args).is_err());
    args.reference_substeps = 4;
    assert!(course(&args).is_ok());
}
