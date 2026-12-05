// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn changing_one_rate_reverses_only_the_coriolis_term() {
    let q2 = std::f64::consts::FRAC_PI_2;
    let h = M2 * L1 * C2;
    let forward = velocity_bias(q2, [2., 3.]);
    let reverse = velocity_bias(q2, [-2., 3.]);
    assert!((forward[0] - reverse[0] + 24. * h).abs() < 1e-12);
    assert!((forward[0] + reverse[0] + 18. * h).abs() < 1e-12);
    assert_eq!(forward[1], 4. * h);
    assert_eq!(reverse[1], forward[1]);
    assert_eq!(velocity_bias(0., [2., 3.]), [0.; 2]);
}

#[test]
fn incoming_link_check_detects_missing_offsets_and_absolute_rate_mixups() {
    let mut arm = Arm::new(INITIAL, GRAVITY).unwrap();
    arm.advance(WARMUP, Duration::from_millis(1)).unwrap();
    let state = Incoming::read(&arm).unwrap();
    let mut link = arm.world.state(arm.links[1]).unwrap();
    link.angular_velocity[2] = state.rates[1];
    assert!(state.verify_link(1, link).is_err());
    link.orientation = DQuat::from_rotation_z(state.angles[1] - INITIAL[1]).to_array();
    assert!(
        state
            .verify_link(1, link)
            .unwrap_err()
            .to_string()
            .contains("angle")
    );
    link.orientation = [0.; 4];
    assert!(state.verify_link(1, link).is_err());
}

#[test]
fn comparisons_reject_changed_states_omitted_bias_and_nonconvergence() {
    let state = Incoming {
        angles: INITIAL,
        rates: [-2., 3.],
    };
    let stationary = Incoming {
        rates: [0.; 2],
        ..state
    };
    let reference = state.acceleration();
    assert!(state.compare(stationary, reference, 125, None).is_err());
    assert!(
        state
            .compare(state, stationary.acceleration(), 125, None)
            .is_err()
    );
    let stalled = [reference[0], reference[1] + 0.009];
    assert!(state.compare(state, stalled, 125, Some([0.01; 2])).is_err());
}

#[test]
fn driven_elbow_reverses_the_static_prediction_at_every_resolution() {
    let result = check().unwrap();
    assert!(result["expected_rad_s2"][1].as_f64().unwrap() > 1.);
    assert!(result["without_velocity_bias_rad_s2"][1].as_f64().unwrap() < -1.);
    let trials = result["trials"].as_array().unwrap();
    assert_eq!(trials.len(), 4);
    for (trial, us) in trials.iter().zip([1000, 500, 250, 125]) {
        assert_eq!(trial["step_us"], us);
        assert!(trial["observed_rad_s2"][1].as_f64().unwrap() > 1.);
    }
}

#[test]
fn missing_motion_or_an_invalid_warmup_cannot_qualify_the_fixture() {
    let error = sweep(0, WARMUP).unwrap_err();
    assert!(error.to_string().contains("discriminating elbow"));
    assert!(sweep(1, [0., f64::NAN]).is_err());
}

#[test]
fn a_different_construction_pose_or_missing_joint_invalidates_the_input() {
    let mut arm = Arm::new([0.; 2], GRAVITY).unwrap();
    arm.advance(WARMUP, Duration::from_millis(1)).unwrap();
    assert!(
        Incoming::read(&arm)
            .err()
            .unwrap()
            .to_string()
            .contains("link angle")
    );
    assert!(arm.world.remove_joint(arm.joints[1]));
    assert!(
        Incoming::read(&arm)
            .err()
            .unwrap()
            .to_string()
            .contains("missing arm joint")
    );
}
