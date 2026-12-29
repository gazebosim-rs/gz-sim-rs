// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Ground contacts of a heavy body made as soft as those of a light one.
use gz_physics::{BodyId, BodySpec, DynamicBackend, PhysicsError, Shape};
use gz_physics_rapier::RapierBackend;
use std::time::Duration;

#[test]
fn a_body_sinks_as_far_as_one_with_less_mass_would_under_its_weight() -> Result<(), PhysicsError> {
    for mut b in [
        RapierBackend::new([0., 0., -100.])?,
        RapierBackend::new_multifidelity([0., 0., -100.])?,
        RapierBackend::new_per_point_coulomb([0., 0., -100.])?,
    ] {
        let ground = b.spawn(BodySpec {
            shape: Shape::Box {
                half_extents: [5., 5., 0.5],
            },
            position: [0., 0., -0.5],
            velocity: [0.; 3],
            mass: None,
        })?;
        let mut sphere = |x: f64| {
            b.spawn(BodySpec {
                shape: Shape::Sphere { radius: 0.1 },
                position: [x, 0., 0.1],
                velocity: [0.; 3],
                mass: Some(2.),
            })
        };
        let [plain, soft] = [sphere(0.)?, sphere(1.)?];
        b.set_support_mass(soft, 0.5)?;
        for (id, mass, error) in [
            (soft, 0., PhysicsError::InvalidValue),
            (soft, 2.1, PhysicsError::InvalidValue),
            (soft, f64::NAN, PhysicsError::InvalidValue),
            (ground, 1., PhysicsError::InvalidValue),
            (BodyId::from_raw(99), 1., PhysicsError::MissingBody),
        ] {
            assert_eq!(b.set_support_mass(id, mass), Err(error));
        }
        for _ in 0..2 {
            for _ in 0..3000 {
                b.step(Duration::from_millis(1))?;
            }
            let [plain, soft] = [plain, soft].map(|id| 0.1 - b.state(id).unwrap().position[2]);
            let late = b.set_support_mass(BodyId::from_raw(1), 1.);
            assert_eq!(late, Err(PhysicsError::JointConstructionClosed));
            // A quarter of the mass makes the contact almost four times as soft.
            assert!((soft / plain - 3.8).abs() < 0.05, "{plain} {soft}");
            b.reset()?;
        }
    }
    Ok(())
}
