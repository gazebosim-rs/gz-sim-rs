// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

// Unit response on the space of possible corner velocities.
fn response() -> Response {
    let z = Loads::new(0.5, -0.5, -0.5, 0.5);
    Response::identity() - z * z.transpose()
}

#[test]
fn singular_or_nonfinite_dynamics_cannot_determine_corner_loads() {
    let mut w = response();
    let n = Normal::new(w).unwrap();
    assert!(n.solve(Loads::repeat(f64::NAN)).is_err());
    w[(0, 2)] = f64::INFINITY;
    assert!(Normal::new(w).is_err());
    assert!(Normal::new(Response::zeros()).is_err());
    // A second nearly free direction cannot be cured by lifting the
    // diagonal redistribution mode.
    let pitch = Loads::new(-0.5, 0.5, -0.5, 0.5);
    assert!(Normal::new(response() - (1. - 1e-14) * pitch * pitch.transpose()).is_err());
}

#[test]
fn normal_solve_can_release_all_contacts_during_a_friction_iteration() {
    let n = Normal::new(response()).unwrap();
    let separating = Loads::new(-2., -1., -1., 0.);
    assert_eq!(n.solve(separating).unwrap(), Loads::zeros());
    let edge = Loads::new(0., 0., 2., 3.);
    let solved = n.solve(response() * edge).unwrap();
    assert!((solved - edge).norm() < 1e-13);
    assert_eq!((solved[0], solved[1]), (0., 0.));
}

#[test]
fn friction_refuses_invalid_disks_and_unconverged_iterations() {
    let mut f = Friction {
        blocks: [[Matrix::ZERO; 4]; 4],
        normal: Normal::new(response()).unwrap(),
        before: [Vector::new(1., 0., -1.); 4],
        rhs: Loads::repeat(1.5),
        mu: 1.,
    };
    assert!(f.solve().is_err());
    // A very large transverse response makes progress along X too
    // slow for the iteration budget. No partial impulse may escape.
    for i in 0..4 {
        for k in 0..4 {
            f.blocks[i][k] = Matrix::from_diagonal(Vector::new(1., 1e7, f.normal.w[(i, k)]));
        }
    }
    assert!(f.solve().is_err());
    f.mu = f64::MAX;
    assert!(f.solve().is_err());
}
