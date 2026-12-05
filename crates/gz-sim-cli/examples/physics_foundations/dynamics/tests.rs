// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn invalid_or_excessive_errors_fail_the_gate() {
    for e in [f64::NAN, f64::INFINITY, -0.01, 0.1001] {
        assert!(bound("metric", e, 0.1).is_err());
    }
    bound("metric", 0.1, 0.1).unwrap();
}

#[test]
fn angle_is_sign_invariant_and_rejects_invalid_rotations() {
    let q = initial_pose();
    assert!(angle_error(-q, q).unwrap() < 1e-14);
    let observed = DQuat::from_rotation_z(1e-8) * q;
    assert!((angle_error(observed, q).unwrap() - 1e-8).abs() < 1e-14);
    assert!(angle_error(DQuat::from_array([0.; 4]), q).is_err());
}

#[test]
fn both_joints_respond_and_the_inverse_inertia_is_symmetric() {
    let result = arm::check().unwrap();
    let trials = result["trials"].as_array().unwrap();
    let cross_from_base = trials[0]["observed_rad_s2"][1].as_f64().unwrap() / 2.;
    let cross_from_elbow = trials[1]["observed_rad_s2"][0].as_f64().unwrap();
    assert!(cross_from_base < -1.);
    assert!((cross_from_base - cross_from_elbow).abs() < 1e-7);
    assert!(trials[2]["observed_rad_s2"][0].as_f64().unwrap() < -10.);
}

#[test]
fn backend_converges_and_asymmetric_free_motion_is_checked() {
    let result = run().unwrap();
    let trials = result["forced_motion"]["trials"].as_array().unwrap();
    assert_eq!(trials.len(), 4);
    assert_eq!(trials[0]["step_us"], 4000);
    assert_eq!(trials[3]["step_us"], 500);
    for key in ["position_error_m", "orientation_error_rad"] {
        let coarse = trials[0][key].as_f64().unwrap();
        let fine = trials[3][key].as_f64().unwrap();
        assert!(fine <= coarse / 7. + 1e-12);
    }
    let free = &result["conservation"];
    assert!(free["peak_spin_change_rad_s"].as_f64().unwrap() > 0.5);
    assert!(free["peak_relative_kinetic_energy_error"].as_f64().unwrap() < 1e-4);
}

#[test]
fn corrupted_pose_rate_and_stalled_convergence_are_rejected_separately() {
    let exact = BodyState {
        position: ORIGIN.to_array(),
        velocity: VELOCITY.to_array(),
        orientation: initial_pose().to_array(),
        angular_velocity: [0.; 3],
    };
    let limits = [1e-3, 1e-3];
    let measure = |s, prior| endpoint_error(s, exact, limits, prior);
    let mut wrong = exact;
    wrong.velocity[1] += 1e-4;
    assert!(measure(wrong, None).is_err());
    wrong = exact;
    wrong.angular_velocity[0] += 1e-4;
    assert!(measure(wrong, None).is_err());
    wrong = exact;
    wrong.orientation = [0.; 4];
    assert!(measure(wrong, None).is_err());
    for rotate in [false, true] {
        let offset = |amount| {
            let mut state = exact;
            if rotate {
                state.orientation = (DQuat::from_rotation_z(amount) * initial_pose()).to_array();
            } else {
                state.position[2] += amount;
            }
            state
        };
        assert!(measure(offset(0.002), None).is_err());
        let previous = measure(offset(0.0008), None).unwrap();
        assert!(measure(offset(0.0007), Some(previous)).is_err());
        assert!(measure(offset(0.0004), Some(previous)).is_ok());
    }
}

#[test]
fn stationary_spin_cannot_masquerade_as_a_free_precession_test() {
    let principal = initial_pose() * DVec3::Z;
    let refusal = conservation(principal).unwrap_err();
    assert!(refusal.to_string().contains("failed to precess"));
    assert!(conservation(DVec3::NAN).is_err());
    let fast = conservation(DVec3::new(17., -6., 24.)).unwrap_err();
    assert!(fast.to_string().contains("drift"));
}

#[test]
fn malformed_gravity_poses_and_efforts_are_not_measured_as_zero_errors() {
    let bad = f64::NAN;
    for (q1, q2, g, effort) in [
        (0., 0., bad, [0.; 2]),
        (bad, 0., 0., [0.; 2]),
        (0., bad, 0., [0.; 2]),
        (0., 0., 0., [bad, 0.]),
        (0., 0., 0., [0., bad]),
    ] {
        assert!(arm::trial(q1, q2, g, effort).is_err());
    }
}

#[test]
fn link_motion_must_accumulate_the_joint_rates_in_the_hinge_plane() {
    let joints = [2., -3.];
    let links = [2. * DVec3::Z, -DVec3::Z];
    assert!(arm::response_errors(joints, joints, links).is_ok());
    assert!(arm::response_errors(joints, [2., -1.], links).is_err());
    for second in [-3. * DVec3::Z, -DVec3::Z + 0.01 * DVec3::X] {
        assert!(arm::response_errors(joints, joints, [links[0], second]).is_err());
    }
}

#[test]
fn one_step_average_cannot_stand_in_for_initial_acceleration_at_arbitrary_load() {
    // At high torque even a 10 µs advance changes the configuration enough
    // that its average acceleration fails the initial-state tolerance.
    let error = arm::trial(0.35, -0.8, 0., [2_000., 0.]).unwrap_err();
    assert!(error.to_string().contains("joint acceleration error"));
}
