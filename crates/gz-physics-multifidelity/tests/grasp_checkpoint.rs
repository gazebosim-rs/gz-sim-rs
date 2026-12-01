// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#![cfg(feature = "partition-checkpoint")]

use gz_physics::{
    BodyId, BodySpec, DynamicBackend, Inertia, JointId, JointVelocityMotor, PhysicsError,
    RotationSpec, Shape,
};
use gz_physics_multifidelity::{ArticulationTier, MultiFidelityBackend};
use std::time::Duration;

const DT: Duration = Duration::from_millis(1);
type Result<T> = std::result::Result<T, PhysicsError>;

#[derive(Clone, Copy)]
struct Gripper {
    palm: BodyId,
    fingers: [BodyId; 2],
    jaws: [JointId; 2],
    payload: BodyId,
}

fn sphere(
    world: &mut MultiFidelityBackend,
    group: Option<u64>,
    position: [f64; 3],
    mass: f64,
    radius: f64,
    [xx, yy, zz]: [f64; 3],
) -> Result<BodyId> {
    let spec = BodySpec {
        position,
        velocity: [0.; 3],
        mass: Some(mass),
        shape: Shape::Sphere { radius },
    };
    let inertia = Some(Inertia {
        center: [0.; 3],
        orientation: [0., 0., 0., 1.],
        tensor: [xx, yy, zz, 0., 0., 0.],
    });
    if group.is_some() {
        let id = world.spawn_articulation_link(spec, RotationSpec::default(), inertia)?;
        world.set_self_collision_group(id, group)?;
        Ok(id)
    } else {
        let id = world.spawn_link(spec, RotationSpec::default(), inertia)?;
        world.keep_body_awake(id)?;
        Ok(id)
    }
}

// The existing floating-gripper fixture has two revolute fingers and a 0.72 kg
// workpiece. The nominal rows have enough space to grasp independently.
fn articulated_links(
    world: &mut MultiFidelityBackend,
    row: usize,
) -> Result<(BodyId, [BodyId; 2], [JointId; 2])> {
    let y = [-0.95, 0.95][row];
    let group = Some(row as u64 + 1);
    let palm = sphere(
        world,
        group,
        [-0.32, y, 0.58],
        2.4,
        0.14,
        [0.10, 0.09, 0.13],
    )?;
    let mut finger = |side: f64| {
        sphere(
            world,
            group,
            [0.32, y + side * 0.29, 0.58],
            0.83,
            0.10,
            [0.026, 0.031, 0.039],
        )
    };
    let fingers = [finger(-1.)?, finger(1.)?];
    let mut hinge = |child, side: f64| {
        world.add_limited_revolute(
            Some(palm),
            child,
            [-0.28, y + side * 0.29, 0.58],
            [0., 0., 1.],
            [-0.42, 0.42],
        )
    };
    let jaws = [hinge(fingers[0], -1.)?, hinge(fingers[1], 1.)?];
    world.switch_articulation(palm, ArticulationTier::Dynamic, DT)?;
    Ok((palm, fingers, jaws))
}

impl Gripper {
    fn install(world: &mut MultiFidelityBackend, row: usize) -> Result<Self> {
        let (palm, fingers, jaws) = articulated_links(world, row)?;
        let payload = sphere(
            world,
            None,
            [0.317, [-0.95, 0.95][row] + 0.004, 0.58],
            0.72,
            0.16,
            [0.010; 3],
        )?;
        Ok(Self {
            palm,
            fingers,
            jaws,
            payload,
        })
    }

    fn drive(self, world: &mut MultiFidelityBackend, opening_speed: f64) -> Result<()> {
        for (joint, sign) in self.jaws.into_iter().zip([-1., 1.]) {
            world.set_joint_velocity_motor(
                joint,
                Some(JointVelocityMotor {
                    target_velocity: sign * opening_speed,
                    max_force: 4.,
                }),
            )?;
        }
        Ok(())
    }

    fn assert_same(
        self,
        world: &MultiFidelityBackend,
        other: Self,
        reference: &MultiFidelityBackend,
    ) -> Result<()> {
        for (a, b) in [self.palm, self.fingers[0], self.fingers[1], self.payload]
            .into_iter()
            .zip([
                other.palm,
                other.fingers[0],
                other.fingers[1],
                other.payload,
            ])
        {
            assert_eq!(world.state(a).unwrap(), reference.state(b).unwrap());
        }
        for (a, b) in self.jaws.into_iter().zip(other.jaws) {
            assert_eq!(
                world.joint_state(a).unwrap(),
                reference.joint_state(b).unwrap()
            );
            assert_eq!(
                world.motor_revolute_velocity(a)?,
                reference.motor_revolute_velocity(b)?
            );
            assert_eq!(
                world.pending_joint_effort(a),
                reference.pending_joint_effort(b)
            );
        }
        for (a, b) in self.fingers.into_iter().zip(other.fingers) {
            let got = world.sphere_pair_reaction(a, self.payload)?;
            let expected = reference.sphere_pair_reaction(b, other.payload)?;
            assert!(got.same_bits(&expected), "{got:?} != {expected:?}");
        }
        Ok(())
    }
}

fn unobserved_fleet() -> Result<(MultiFidelityBackend, [Gripper; 2])> {
    let mut world = MultiFidelityBackend::new([0.; 3])?;
    let hands = [
        Gripper::install(&mut world, 0)?,
        Gripper::install(&mut world, 1)?,
    ];
    Ok((world, hands))
}

fn fleet() -> Result<(MultiFidelityBackend, [Gripper; 2])> {
    let (mut world, hands) = unobserved_fleet()?;
    world.configure_grasp_payload_pair(hands.map(|hand| hand.payload))?;
    Ok((world, hands))
}

#[test]
fn two_loaded_local_grippers_resume_their_motor_and_contact_interval_then_release() -> Result<()> {
    let mut separate = [
        MultiFidelityBackend::new([0.; 3])?,
        MultiFidelityBackend::new([0.; 3])?,
    ];
    let hands = [
        Gripper::install(&mut separate[0], 0)?,
        Gripper::install(&mut separate[1], 1)?,
    ];
    for i in 0..2 {
        hands[i].drive(&mut separate[i], -6.)?;
    }
    for _ in 0..300 {
        for world in &mut separate {
            world.step(DT)?;
        }
    }
    let mut warm = Vec::new();
    for i in 0..2 {
        let h = hands[i];
        let world = &separate[i];
        for finger in h.fingers {
            let reaction = world.sphere_pair_reaction(finger, h.payload)?;
            assert!(
                reaction.active
                    && reaction.normal_impulse > 0.
                    && reaction.warmstart_normal_impulse > 0.,
                "{reaction:?}"
            );
        }
        assert!(
            world
                .checkpoint_clear_grasp_member(h.palm, h.payload)?
                .is_none()
        );
        warm.push(
            world
                .checkpoint_warm_grasp_member(h.palm, h.payload)?
                .expect("loaded contact packet"),
        );
    }
    let (mut joined, merged) = fleet()?;
    let groups = merged.map(|h| (h.palm, h.payload));
    joined.prepare_warm_grasp_fleet(&groups, [&warm[0], &warm[1]])?;
    for i in 0..2 {
        merged[i].assert_same(&joined, hands[i], &separate[i])?;
    }
    // A queued effort must survive the combined-graph save and be consumed on the first solve.
    let (mut unforced, unforced_pair) = fleet()?;
    let unforced_groups = unforced_pair.map(|h| (h.palm, h.payload));
    unforced.restore_grasp_fleet(&unforced_groups, &joined.checkpoint_grasp_fleet(&groups)?)?;
    joined.add_joint_effort(merged[0].jaws[0], 0.19)?;
    let image = joined.checkpoint_grasp_fleet(&groups)?;
    let (mut resumed, fresh) = fleet()?;
    let new_groups = fresh.map(|h| (h.palm, h.payload));
    resumed.restore_grasp_fleet(&new_groups, &image)?;
    for i in 0..2 {
        fresh[i].assert_same(&resumed, merged[i], &joined)?;
    }
    assert_eq!(resumed.pending_joint_effort(fresh[0].jaws[0]), Some(0.19));
    joined.step(DT)?;
    resumed.step(DT)?;
    for i in 0..2 {
        fresh[i].assert_same(&resumed, merged[i], &joined)?;
        assert!(
            resumed
                .sphere_pair_reaction(fresh[i].fingers[0], fresh[i].payload)?
                .normal_impulse
                > 0.
        );
    }
    assert_eq!(resumed.pending_joint_effort(fresh[0].jaws[0]), None);
    unforced.step(DT)?;
    assert_ne!(
        resumed.joint_state(fresh[0].jaws[0]),
        unforced.joint_state(unforced_pair[0].jaws[0])
    );
    let load = |i: usize, j: usize| {
        resumed
            .sphere_pair_reaction(fresh[i].fingers[j], fresh[i].payload)
            .map(|r| r.normal_impulse)
    };
    println!(
        "first resumed finger impulses (N s): {:?}",
        [load(0, 0)?, load(0, 1)?, load(1, 0)?, load(1, 1)?]
    );
    // The same native island index must remain valid as the fingers open and break contact.
    for i in 0..2 {
        fresh[i].drive(&mut resumed, 6.)?;
        merged[i].drive(&mut joined, 6.)?;
    }
    for _ in 0..200 {
        joined.step(DT)?;
        resumed.step(DT)?;
        for i in 0..2 {
            fresh[i].assert_same(&resumed, merged[i], &joined)?;
        }
    }
    for h in fresh {
        for finger in h.fingers {
            let reaction = resumed.sphere_pair_reaction(finger, h.payload)?;
            assert!(!reaction.active && reaction.normal_impulse == 0.);
        }
    }
    let mut clear = Vec::new();
    for i in 0..2 {
        hands[i].drive(&mut separate[i], 6.)?;
        for _ in 0..200 {
            separate[i].step(DT)?;
        }
        let h = hands[i];
        let world = &separate[i];
        assert!(
            world
                .checkpoint_warm_grasp_member(h.palm, h.payload)?
                .is_none()
        );
        clear.push(
            world
                .checkpoint_clear_grasp_member(h.palm, h.payload)?
                .expect("released member packet"),
        );
    }
    let (mut released, release_pair) = fleet()?;
    released.restore_clear_grasp_fleet(
        &release_pair.map(|h| (h.palm, h.payload)),
        [&clear[0], &clear[1]],
    )?;
    for i in 0..2 {
        release_pair[i].assert_same(&released, hands[i], &separate[i])?;
    }
    released.step(DT)?;
    for i in 0..2 {
        separate[i].step(DT)?;
        release_pair[i].assert_same(&released, hands[i], &separate[i])?;
    }
    Ok(())
}

#[path = "grasp_checkpoint/mixed.rs"]
mod mixed;
