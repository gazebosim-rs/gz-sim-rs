// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#![cfg(feature = "partition-checkpoint")]

use gz_physics::{BodyId, BodySpec, DynamicBackend, Inertia, JointId, Shape};
use gz_physics_multifidelity::MultiFidelityBackend;
use std::time::Duration;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
const DT: Duration = Duration::from_millis(1);
const PAYLOAD_MASS: f64 = 0.4;

struct Linkage {
    backend: MultiFidelityBackend,
    links: [BodyId; 3],
    joints: [JointId; 2],
    payload: BodyId,
}

fn sphere_inertia(mass: f64, radius: f64) -> Inertia {
    let moment = 0.4 * mass * radius * radius;
    Inertia {
        center: [0.; 3],
        orientation: [0., 0., 0., 1.],
        tensor: [moment, moment, moment, 0., 0., 0.],
    }
}

impl Linkage {
    fn new(payload_mass: f64) -> Result<Self> {
        let mut backend = MultiFidelityBackend::new([0.; 3])?;
        let mut link = |x| -> Result<BodyId> {
            let id = backend.spawn_articulation_link(
                BodySpec {
                    position: [x, 0., 0.],
                    velocity: [0.; 3],
                    mass: Some(1.),
                    shape: Shape::Sphere { radius: 0.1 },
                },
                Default::default(),
                Some(sphere_inertia(1., 0.1)),
            )?;
            backend.set_self_collision_group(id, Some(1))?;
            Ok(id)
        };
        let links = [link(0.)?, link(0.3)?, link(0.6)?];
        let mut hinge = |i: usize, x| {
            backend.add_reduced_revolute(Some(links[i]), links[i + 1], [x, 0., 0.], [0., 0., 1.])
        };
        let joints = [hinge(0, 0.15)?, hinge(1, 0.45)?];
        let payload = backend.spawn_link(
            BodySpec {
                position: [0.64, -0.25, 0.],
                velocity: [0., 1., 0.],
                mass: Some(payload_mass),
                shape: Shape::Sphere { radius: 0.06 },
            },
            Default::default(),
            Some(sphere_inertia(payload_mass, 0.06)),
        )?;
        Ok(Self {
            backend,
            links,
            joints,
            payload,
        })
    }

    fn advance(&mut self, force: f64) -> Result<()> {
        self.backend
            .add_world_wrench(self.payload, [0., force, 0.], [0.; 3])?;
        self.backend.step(DT)?;
        Ok(())
    }

    fn compare(&self, other: &Self) -> Result<()> {
        for (left, right) in std::iter::zip(self.links, other.links) {
            assert_eq!(self.backend.state(left), other.backend.state(right));
            assert!(
                self.backend
                    .payload_tree_reaction(left, self.payload)?
                    .same_bits(&other.backend.payload_tree_reaction(right, other.payload)?)
            );
        }
        for (left, right) in std::iter::zip(self.joints, other.joints) {
            assert_eq!(
                self.backend.joint_state(left),
                other.backend.joint_state(right)
            );
        }
        assert_eq!(
            self.backend.state(self.payload),
            other.backend.state(other.payload)
        );
        Ok(())
    }
}

#[test]
fn freely_moving_payload_resumes_with_the_same_impulses_and_separation() -> Result<()> {
    let mut reference = Linkage::new(PAYLOAD_MASS)?;
    let mut saved = None;
    for step in 1..=300 {
        reference.advance(1.)?;
        let contact = reference
            .backend
            .payload_tree_reaction(reference.links[2], reference.payload)?;
        if contact.active && contact.normal_impulse > 1e-5 && contact.warmstart_normal_impulse > 0.
        {
            assert!(
                contact.tangent_impulse[0].abs() > 1e-5,
                "the impact must be oblique"
            );
            println!(
                "Saved after {} ms with normal impulse {} N·s",
                step, contact.normal_impulse
            );
            saved = Some(reference.backend.checkpoint_payload_revolute_tree()?);
            break;
        }
    }
    let image = saved.expect("the independent payload must load the free end of the linkage");
    let mut resumed = Linkage::new(PAYLOAD_MASS)?;
    resumed.backend.restore_payload_revolute_tree(&image)?;
    reference.compare(&resumed)?;

    let mut restored_release = false;
    for tick in 0..180 {
        let force = if tick < 14 { 1. } else { -8. };
        let before = reference.backend.state(reference.payload).unwrap().velocity;
        reference.advance(force)?;
        resumed.advance(force)?;
        reference.compare(&resumed)?;
        let reaction = reference
            .backend
            .payload_tree_reaction(reference.links[2], reference.payload)?;
        if tick == 0 {
            assert!(
                reaction.active
                    && reaction.normal_impulse > 0.
                    && reaction.tangent_impulse[0].abs() > 1e-5
            );
            println!(
                "First resumed normal impulse {} N·s",
                reaction.normal_impulse
            );
            // The free sphere experiences the opposite of the link's contact impulse.
            let external = [0., force * DT.as_secs_f64(), 0.];
            let after = reference.backend.state(reference.payload).unwrap().velocity;
            for axis in 0..3 {
                let observed = PAYLOAD_MASS * (after[axis] - before[axis]);
                let expected = external[axis]
                    - reaction.normal[axis] * reaction.normal_impulse
                    - reaction.tangent_impulse[axis];
                assert!(
                    (observed - expected).abs() < 1e-10,
                    "axis {axis}: {observed} versus {expected}"
                );
            }
        }
        if tick > 14 && !reaction.active && !restored_release {
            let release = reference.backend.checkpoint_payload_revolute_tree()?;
            // The native contact graph is loaded into fresh construction. Resume a second time
            // after separation and check that the earlier loaded contact has gone.
            resumed = Linkage::new(PAYLOAD_MASS)?;
            resumed.backend.restore_payload_revolute_tree(&release)?;
            reference.compare(&resumed)?;
            restored_release = true;
        }
    }
    assert!(restored_release, "the withdrawn payload should separate");
    Ok(())
}

#[test]
fn incompatible_payload_mass_leaves_the_destination_usable_for_the_right_image() -> Result<()> {
    let mut light = Linkage::new(PAYLOAD_MASS)?;
    let mut heavy = Linkage::new(2. * PAYLOAD_MASS)?;
    for _ in 0..20 {
        light.advance(1.)?;
        heavy.advance(1.)?;
    }
    let light_image = light.backend.checkpoint_payload_revolute_tree()?;
    let heavy_image = heavy.backend.checkpoint_payload_revolute_tree()?;
    let mut restored = Linkage::new(2. * PAYLOAD_MASS)?;
    let initial = restored.backend.state(restored.payload).unwrap();
    assert!(
        restored
            .backend
            .restore_payload_revolute_tree(&light_image)
            .is_err()
    );
    assert_eq!(restored.backend.state(restored.payload).unwrap(), initial);
    restored
        .backend
        .restore_payload_revolute_tree(&heavy_image)?;
    heavy.advance(-2.)?;
    restored.advance(-2.)?;
    heavy.compare(&restored)?;
    Ok(())
}
