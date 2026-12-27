// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Ground contacts of a body that carries others through its joints.
use gz_physics::{BodyId, BodySpec, DynamicBackend, PhysicsError, Shape};
use gz_physics_rapier::RapierBackend;
use std::time::Duration;

#[test]
fn a_body_sinks_as_little_as_one_with_the_mass_it_carries() -> Result<(), PhysicsError> {
    for mut b in [
        RapierBackend::new([0., 0., -1000.])?,
        RapierBackend::new_multifidelity([0., 0., -1000.])?,
        RapierBackend::new_per_point_coulomb([0., 0., -1000.])?,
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
        let [plain, bearing] = [sphere(0.)?, sphere(1.)?];
        b.set_carried_mass(bearing, 6.)?;
        for (id, mass, error) in [
            (bearing, -1., PhysicsError::InvalidValue),
            (bearing, f64::NAN, PhysicsError::InvalidValue),
            (ground, 1., PhysicsError::InvalidValue),
            (BodyId::from_raw(99), 1., PhysicsError::MissingBody),
        ] {
            assert_eq!(b.set_carried_mass(id, mass), Err(error));
        }
        for _ in 0..2 {
            for _ in 0..3000 {
                b.step(Duration::from_millis(1))?;
            }
            let [plain, bearing] =
                [plain, bearing].map(|id| 0.1 - b.state(id).unwrap().position[2]);
            let late = b.set_carried_mass(BodyId::from_raw(1), 1.);
            assert_eq!(late, Err(PhysicsError::JointConstructionClosed));
            // Four times the mass makes the contact four times as stiff.
            assert!((plain / bearing - 4.).abs() < 0.05, "{plain} {bearing}");
            b.reset()?;
        }
    }
    Ok(())
}
