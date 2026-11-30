// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#![cfg(feature = "partition-checkpoint")]

use gz_physics::{
    BodyId, BodySpec, DynamicBackend, Inertia, JointId, PhysicsError, RotationSpec, Shape,
};
use gz_physics_multifidelity::{MovingReaction, MultiFidelityBackend};
use std::time::Duration;

type Result<T> = std::result::Result<T, PhysicsError>;
const DT: Duration = Duration::from_millis(1);
struct Hinge {
    world: MultiFidelityBackend,
    links: [BodyId; 2],
    joint: JointId,
}
impl Hinge {
    fn new() -> Result<Self> {
        let mut world = MultiFidelityBackend::new([0.; 3])?;
        // The original native hinge fixture has offset centers of mass and a
        // 0.139 m side offset on the incoming sphere.
        let mut link = |x, radius, mass, center, inertia| {
            let id = world.spawn_articulation_link(
                BodySpec {
                    position: [x, 0., 0.5],
                    mass: Some(mass),
                    velocity: [0.; 3],
                    shape: Shape::Sphere { radius },
                },
                RotationSpec::default(),
                Some(Inertia {
                    center,
                    orientation: [0., 0., 0., 1.],
                    tensor: [inertia, inertia, inertia, 0., 0., 0.],
                }),
            )?;
            world.configure_moving_body(id)?;
            Ok(id)
        };
        let links = [
            link(0., 0.16, 2., [0.07, -0.03, 0.], 0.12)?,
            link(0.65, 0.12, 0.8, [-0.04, 0.02, 0.], 0.036)?,
        ];
        let joint =
            world.add_reduced_revolute(Some(links[0]), links[1], [0.33, 0., 0.5], [0., 0., 1.])?;
        Ok(Self {
            world,
            links,
            joint,
        })
    }
    fn add_ball(&mut self) -> Result<BodyId> {
        let sphere = self.world.spawn_link(
            BodySpec {
                position: [1.25, 0.139, 0.5],
                mass: Some(1.),
                velocity: [-1.8, 0., 0.],
                shape: Shape::Sphere { radius: 0.15 },
            },
            RotationSpec::default(),
            Some(Inertia {
                center: [0.; 3],
                orientation: [0., 0., 0., 1.],
                tensor: [0.009, 0.009, 0.009, 0., 0., 0.],
            }),
        )?;
        self.world.configure_moving_body(sphere)?;
        Ok(sphere)
    }
    fn reactions(&self, ball: BodyId) -> Result<[MovingReaction; 2]> {
        Ok([
            self.world.moving_reaction(self.links[0], ball)?,
            self.world.moving_reaction(self.links[1], ball)?,
        ])
    }
    fn compare(&self, ball: BodyId, direct: &Self, other: BodyId) -> Result<()> {
        for (a, b) in self
            .links
            .into_iter()
            .zip(direct.links)
            .chain([(ball, other)])
        {
            assert_eq!(self.world.state(a).unwrap(), direct.world.state(b).unwrap());
        }
        assert_eq!(
            self.world.joint_state(self.joint).unwrap(),
            direct.world.joint_state(direct.joint).unwrap()
        );
        assert_eq!(
            self.world.pending_joint_effort(self.joint),
            direct.world.pending_joint_effort(direct.joint)
        );
        for (a, b) in self
            .reactions(ball)?
            .into_iter()
            .zip(direct.reactions(other)?)
        {
            assert!(a.same_bits(&b), "{a:?} != {b:?}");
        }
        Ok(())
    }
}

#[test]
fn a_moving_hinge_recovers_oblique_impulses_and_rejoins_a_released_sphere() -> Result<()> {
    let mut direct = Hinge::new()?;
    let ball = direct.add_ball()?;
    let mut loaded_tick = None;
    for tick in 1..=750 {
        direct.world.step(DT)?;
        let contact = direct.reactions(ball)?[1];
        if contact.normal_impulse > 0.
            && contact.warmstart_normal_impulse > 0.
            && contact.tangent_impulse.iter().any(|v| v.abs() > 0.)
        {
            loaded_tick = Some(tick);
            break;
        }
    }
    let loaded_tick = loaded_tick.expect("oblique hinge contact");
    assert!(direct.world.detached_hinge_image(ball).is_err());
    let mut no_torque = Hinge::new()?;
    no_torque.add_ball()?;
    no_torque
        .world
        .restore_moving_revolute(&direct.world.checkpoint_moving_revolute()?)?;
    direct.world.add_joint_effort(direct.joint, 0.375)?;
    let image = direct.world.checkpoint_moving_revolute()?;
    assert_eq!(
        MultiFidelityBackend::moving_checkpoint_effort(&image)?,
        Some(0.375)
    );
    let mut retained = Hinge::new()?;
    let restored_ball = retained.add_ball()?;
    retained.world.restore_moving_revolute(&image)?;
    retained.compare(restored_ball, &direct, ball)?;
    direct.world.step(DT)?;
    retained.world.step(DT)?;
    retained.compare(restored_ball, &direct, ball)?;
    no_torque.world.step(DT)?;
    assert_ne!(
        no_torque.world.joint_state(no_torque.joint).unwrap(),
        direct.world.joint_state(direct.joint).unwrap()
    );
    let first = retained.reactions(restored_ball)?[1];
    assert!(first.active && first.normal_impulse > 0.);
    assert!(
        retained
            .world
            .pending_joint_effort(retained.joint)
            .is_none()
    );
    println!(
        "loaded at {loaded_tick} ms, resumed impulse {} N s, tangent {:?}",
        first.normal_impulse, first.tangent_impulse
    );

    let mut clear = None;
    for _ in 0..650 {
        direct.world.step(DT)?;
        retained.world.step(DT)?;
        retained.compare(restored_ball, &direct, ball)?;
        if direct.world.detached_hinge_image(ball).is_ok() {
            clear = Some(direct.world.state(ball).unwrap());
            break;
        }
    }
    let free = clear.expect("sphere cleared both moving links");
    direct.world.add_joint_effort(direct.joint, -0.24)?;
    let hinge = direct.world.detached_hinge_image(ball)?;
    assert_eq!(
        MultiFidelityBackend::moving_checkpoint_effort(&hinge)?,
        Some(-0.24)
    );
    let mut rebuilt = Hinge::new()?;
    rebuilt.world.restore_floating_revolute(&hinge)?;
    let new_ball = rebuilt.add_ball()?;
    rebuilt.world.place_detached_sphere(new_ball, free)?;
    rebuilt.compare(new_ball, &direct, ball)?;
    direct.world.step(DT)?;
    rebuilt.world.step(DT)?;
    rebuilt.compare(new_ball, &direct, ball)?;
    assert!(
        rebuilt
            .reactions(new_ball)?
            .iter()
            .all(|r| !r.active && r.normal_impulse == 0.)
    );

    // Throw the released sphere back at the moving distal link from its genuine
    // resumed pose; only its velocity changes.
    let state = direct.world.state(ball).unwrap();
    let target = direct.world.state(direct.links[1]).unwrap();
    let flight = 0.08;
    let impulse = std::array::from_fn(|i| {
        (target.position[i] - state.position[i]) / flight + target.velocity[i] - state.velocity[i]
    });
    direct.world.apply_impulse(ball, impulse, [0.; 3])?;
    rebuilt.world.apply_impulse(new_ball, impulse, [0.; 3])?;
    for tick in 1..=150 {
        direct.world.step(DT)?;
        rebuilt.world.step(DT)?;
        rebuilt.compare(new_ball, &direct, ball)?;
        let impact = rebuilt.reactions(new_ball)?[1];
        if impact.normal_impulse > 0. {
            println!(
                "first return impact after {tick} ms: {} N s",
                impact.normal_impulse
            );
            return Ok(());
        }
    }
    panic!("the returning sphere did not hit the moving hinge")
}
