// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[derive(Clone, Copy, Debug)]
enum Edit {
    Velocity,
    Impulse,
    Pose,
    Birth,
    Retirement,
}

fn separated() -> [Vec<Body>; 2] {
    let [a, mut b]: [Body; 2] = fixture().try_into().unwrap();
    let mut a = a.promoted();
    a.position = [-3., 0., 0.];
    b.position = [3., 0., 0.];
    [vec![a], vec![b]]
}

fn apply(c: &mut Coordinator<LocalPeer>, edit: Edit) -> Result<(), Error> {
    let mut body = c.frame().body(1).unwrap().1.clone();
    match edit {
        Edit::Velocity => c.set_velocity(body.id, [0.1, -0.2, 0.], [0., 0.1, 0.])?,
        Edit::Impulse => c.impulse_now(body.id, [0.12, 0., -0.02], [0., 0.02, 0.])?,
        Edit::Pose => {
            body.position[1] += 1.;
            c.replace_state(
                body.id,
                gz_physics::BodyState {
                    position: body.position,
                    orientation: body.orientation,
                    velocity: body.linear,
                    angular_velocity: body.angular,
                },
            )?
        }
        Edit::Birth => {
            body.id = 3;
            body.position[1] += 5.;
            c.insert_body(body)?
        }
        Edit::Retirement => c.retire(body.id)?,
    };
    Ok(())
}

#[test]
fn an_inconsistent_spatial_receipt_cannot_publish_or_survive_disk_recovery() {
    use super::recovery_file::{fresh, resume};
    use gz_physics_distributed::coordinator::RecoveryPlan;
    for edit in [
        Edit::Velocity,
        Edit::Impulse,
        Edit::Pose,
        Edit::Birth,
        Edit::Retirement,
    ] {
        let (workers, links) = peers(separated());
        let mut c = Coordinator::new_recorded(RUN, workers, 64).unwrap();
        let dir = tempfile::tempdir().unwrap();
        let original = dir.path().join("committed");
        let interrupted = dir.path().join("partial");
        let accepted = dir.path().join("accepted");
        c.advance().unwrap();
        c.save_recovery(&original).unwrap();
        let mut reference = resume(&original);
        for link in &links {
            let next = link.requests.borrow().last().unwrap().sequence + 1;
            link.next_fault.set(Some((
                next,
                Fault::Corrupt(|out| state(out).snapshot.tick += 1),
            )));
        }
        assert!(
            matches!(apply(&mut c, edit), Err(Error::Invalid(_))),
            "{edit:?}"
        );
        assert_eq!(c.frame(), reference.frame());
        c.save_recovery(&interrupted).unwrap();
        assert_eq!(
            std::fs::read(&interrupted).unwrap(),
            std::fs::read(&original).unwrap()
        );
        for link in &links {
            link.next_fault.set(None);
        }
        c.abort_pending().unwrap();
        apply(&mut c, edit).unwrap();
        apply(&mut reference, edit).unwrap();
        c.save_recovery(&accepted).unwrap();
        let mut recovered = RecoveryPlan::open(&accepted)
            .unwrap()
            .resume(fresh)
            .unwrap();
        for _ in 0..4 {
            let expected = reference.advance().unwrap();
            assert_eq!(c.advance().unwrap(), expected);
            assert_eq!(recovered.advance().unwrap(), expected);
        }
    }
}

#[test]
fn a_spatial_impulse_receipt_must_preserve_the_uncommanded_motion() {
    for (linear, angular, alter_rotation) in [
        ([0.12, 0., 0.], [0.; 3], true),
        ([0.; 3], [0., 0.02, 0.], false),
    ] {
        let (workers, links) = peers(separated());
        let mut c = Coordinator::new(RUN, workers, 64).unwrap();
        let (workers, _) = peers(separated());
        let mut reference = Coordinator::new(RUN, workers, 64).unwrap();
        let previous = c.frame().clone();
        let wrong: fn(&mut Outcome) = if alter_rotation {
            |reply| state(reply).snapshot.bodies[0].angular[2] += 0.25
        } else {
            |reply| state(reply).snapshot.bodies[0].linear[2] += 0.25
        };
        links[0].next_fault.set(Some((2, Fault::Corrupt(wrong))));
        assert!(matches!(
            c.impulse_now(1, linear, angular),
            Err(Error::Invalid(_))
        ));
        assert_eq!(c.frame(), &previous);
        c.abort_pending().unwrap();
        assert_eq!(
            c.impulse_now(1, linear, angular).unwrap(),
            reference.impulse_now(1, linear, angular).unwrap()
        );
        assert_eq!(c.advance().unwrap(), reference.advance().unwrap());
    }
}

#[test]
fn a_translation_impulse_changes_momentum_by_the_commanded_amount() {
    use gz_physics_distributed::physics::Primitive;
    let push = [0.031, -0.0125, 0.0];
    for (primitive, mass) in [
        (Primitive::Box, 0.003),
        (Primitive::Sphere, 0.2),
        (Primitive::Capsule, 7.1),
        (Primitive::Cylinder, 12_345.67),
    ] {
        let mut seeds = separated();
        let body = &mut seeds[0][0];
        body.primitive = primitive;
        body.mass = mass;
        body.linear = [-0.002, 0.008, -0.0];
        let before_velocity = body.linear;
        let (workers, links) = peers(seeds);
        let mut subject = Coordinator::new(RUN, workers, 64).unwrap();
        let prior = subject.frame().clone();
        links[0].next_fault.set(Some((
            2,
            Fault::Corrupt(|reply| {
                state(reply).snapshot.bodies[0].linear[0] += 0.125;
            }),
        )));
        assert!(
            matches!(
                subject.impulse_now(1, push, [0.; 3]),
                Err(Error::Invalid(_))
            ),
            "{primitive:?}"
        );
        assert_eq!(subject.frame(), &prior);
        subject.abort_pending().unwrap();
        let actual = subject
            .impulse_now(1, push, [0.; 3])
            .unwrap()
            .body(1)
            .unwrap()
            .1
            .linear;
        let expected =
            std::array::from_fn(|axis| before_velocity[axis] + push[axis] * mass.recip());
        assert_eq!(
            actual.map(f64::to_bits),
            expected.map(f64::to_bits),
            "{primitive:?}"
        );
    }
}
