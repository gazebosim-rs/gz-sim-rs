// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

struct Fixture {
    world: MultiFidelityBackend,
    links: [BodyId; 2],
    joint: JointId,
    balls: [BodyId; 2],
}

fn fixture() -> Result<Fixture> {
    let (mut world, links, joint) = build()?;
    for link in links {
        world.configure_moving_body(link)?;
    }
    let mut spawn = |position, velocity| {
        world.spawn_link(
            BodySpec {
                position,
                velocity,
                mass: Some(1.),
                shape: Shape::Sphere { radius: 0.15 },
            },
            RotationSpec::default(),
            Some(Inertia {
                center: [0.; 3],
                orientation: [0., 0., 0., 1.],
                tensor: [0.009, 0.009, 0.009, 0., 0., 0.],
            }),
        )
    };
    let balls = [
        spawn([2., 3., 0.5], [1., 0.2, 0.])?,
        spawn([2.6, 3.08, 0.5], [-1., 0., 0.])?,
    ];
    world.configure_pair_revolute()?;
    Ok(Fixture {
        world,
        links,
        joint,
        balls,
    })
}

#[test]
fn moving_arm_preserves_ball_impact_when_local_contact_islands_rejoin() -> Result<()> {
    let Fixture {
        world: mut reference,
        links,
        joint,
        balls: [a, b],
    } = fixture()?;
    let mut arm = fixture()?.world;
    let mut pair = fixture()?.world;
    arm.extract_sphere_island(false)?;
    pair.extract_sphere_island(true)?;
    let mut impact = None;
    for tick in 1..=400 {
        for world in [&mut arm, &mut reference] {
            world.add_joint_effort(joint, if tick < 180 { 0.01 } else { -0.007 })?;
            world.step(DT)?;
        }
        if impact.is_none() {
            pair.step(DT)?;
        }
        let ball_owner = if impact.is_some() { &arm } else { &pair };
        for id in [a, b] {
            assert_eq!(
                ball_owner.state(id),
                reference.state(id),
                "sphere at {tick}"
            );
        }
        assert_eq!(state(&arm, links, joint), state(&reference, links, joint));
        let reaction = reference.pair_reaction(a, b)?;
        assert_eq!(ball_owner.pair_reaction(a, b)?, reaction);
        if impact.is_none()
            && reaction.normal_impulse > 0.
            && reaction.warmstart_normal_impulse > 0.
        {
            assert!(!pair.sphere_island_drained()?);
            let packet = pair.checkpoint_sphere_island()?;
            let mut fresh = fixture()?.world;
            fresh.restore_sphere_island(&packet)?;
            assert_eq!(fresh.pair_reaction(a, b)?, reaction);
            arm.merge_sphere_island(&fresh.checkpoint_sphere_island()?)?;
            let mut resumed = fixture()?.world;
            resumed.restore_pair_revolute(&arm.checkpoint_pair_revolute()?)?;
            assert!(resumed.pair_sphere_active(a)? && resumed.pair_sphere_active(b)?);
            assert_eq!(resumed.pair_reaction(a, b)?, reaction);
            arm = resumed;
            impact = Some(tick);
        }
    }
    assert!(impact.is_some_and(|tick| tick < 300));
    Ok(())
}
