// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics::{
    BodySpec, Shape,
    trajectory::{PathEnd, TranslationSpline, Waypoint},
};
use gz_physics_multifidelity::MultiFidelityBackend;
use gz_physics_xpbd::{Particle, SoftBody, SolverConfig};
use std::time::Duration;

pub fn carrier() -> (MultiFidelityBackend, u64) {
    let mut backend = MultiFidelityBackend::new([0., 0., 0.]).unwrap();
    let native = backend
        .spawn_kinematic_link(
            BodySpec {
                position: [0.; 3],
                velocity: [0.; 3],
                mass: Some(1.),
                shape: Shape::Sphere { radius: 0.1 },
            },
            Default::default(),
            None,
        )
        .unwrap();
    let path = TranslationSpline::new(
        &[
            Waypoint {
                time: Duration::ZERO,
                displacement: [0.; 3],
                velocity: [0.; 3],
            },
            Waypoint {
                time: Duration::from_secs(1),
                displacement: [1., 0., 0.],
                velocity: [0.; 3],
            },
        ],
        PathEnd::Hold,
    )
    .unwrap();
    backend.set_initial_translation_path(native, path).unwrap();
    backend.prepare_trajectory_owner().unwrap();
    (backend, native.raw())
}

pub fn cable(count: usize, inverse_mass: f64, gravity: f64) -> SoftBody {
    let particles = (0..count)
        .map(|i| Particle {
            position: [i as f64 * 0.2, 1., 0.5],
            velocity: [0.; 3],
            inverse_mass,
        })
        .collect();
    SoftBody::cable(
        particles,
        0.0001,
        0.01,
        SolverConfig {
            gravity: [0., 0., gravity],
            self_contact: false,
            ..Default::default()
        },
    )
    .unwrap()
}
