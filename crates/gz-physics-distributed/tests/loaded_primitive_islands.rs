// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics_distributed::{
    physics::{
        Body, GroundPlane, Island, NativeFrictionModel, NativeSolverProfile, Primitive,
        SimulationStep, Snapshot, fixture,
    },
    pool::{PoolFrame, PoolNativeRecovery, WorkerPool},
};
use std::{error::Error, path::Path};

const G: [f64; 3] = [0., 0., -9.81];
const WORKER: &str = env!("CARGO_BIN_EXE_physics_worker");
type Test = Result<(), Box<dyn Error>>;

fn bodies() -> Vec<Body> {
    [
        (3, Primitive::Sphere, [0.24; 3], -6.0, 0.4, 0.25),
        (19, Primitive::Cylinder, [0.30, 0.30, 0.12], 6.0, 2.5, 0.75),
    ]
    .into_iter()
    .map(|(id, primitive, size, x, mass, friction)| Body {
        id,
        primitive,
        size,
        mass,
        friction,
        position: [x, 0., size[2] * 0.5 + 0.0001],
        linear: [0.; 3],
        ..fixture()[1].clone()
    })
    .collect()
}

fn groups(frame: &PoolFrame) -> usize {
    frame.workers.iter().map(|o| o.components.len()).sum()
}

fn assert_matches(frame: &PoolFrame, reference: &Snapshot) {
    assert_eq!(frame.tick, reference.tick);
    assert_eq!(
        frame
            .workers
            .iter()
            .map(|w| w.snapshot.bodies.len())
            .sum::<usize>(),
        reference.bodies.len()
    );
    for body in &reference.bodies {
        assert_eq!(
            frame.body(body.id).unwrap().1,
            body,
            "body at tick {}",
            frame.tick
        );
    }
    let mut supports: Vec<_> = frame
        .workers
        .iter()
        .flat_map(|w| &w.snapshot.supports)
        .collect();
    supports.sort_unstable_by_key(|p| p.body);
    assert_eq!(
        supports,
        reference.supports.iter().collect::<Vec<_>>(),
        "support at tick {}",
        frame.tick
    );
    let mut impacts: Vec<_> = frame
        .workers
        .iter()
        .flat_map(|w| &w.snapshot.impulses)
        .collect();
    impacts.sort_unstable_by_key(|p| (p.a, p.b));
    assert_eq!(
        impacts,
        reference.impulses.iter().collect::<Vec<_>>(),
        "collision at tick {}",
        frame.tick
    );
}

#[test]
fn loaded_sphere_and_cylinder_keep_the_first_support_and_collision_reactions_after_rejoining()
-> Test {
    let temp = tempfile::tempdir()?;
    let seed = Snapshot {
        bodies: bodies(),
        ground: Some(GroundPlane::with_friction(0., 0.6)?),
        ..Snapshot::default()
    };
    for friction in [NativeFrictionModel::Grouped, NativeFrictionModel::PerPoint] {
        let profile = NativeSolverProfile::Extended64.with_friction(friction);
        let mut direct = Island::restore_with_profile(&seed, profile)?;
        let mut world = WorkerPool::spawn_canonical_scene_with_friction(
            Path::new(WORKER),
            372109,
            seed.bodies.clone(),
            3,
            SimulationStep::Ms10,
            seed.ground,
            64,
            friction,
        )?;
        assert_eq!(groups(world.frame()), 1);
        for _ in 0..12 {
            assert_eq!(world.refined_island_bodies(G, &[])?, [3, 19]);
            world.advance_islands_in_field(G, &[])?;
            direct.step_refined_in_field(G, &[], 10)?;
            assert_matches(world.frame(), &direct.snapshot());
        }
        assert_eq!(groups(world.frame()), 2);
        assert_eq!(direct.snapshot().supports.len(), 2);
        assert!(
            direct
                .snapshot()
                .supports
                .iter()
                .all(|p| p.normal_impulse > 0.)
        );
        for (id, kick) in [(3, [0.4 * 40., 0., 0.]), (19, [-2.5 * 4., 0., 0.])] {
            world.queue_impulse(id, kick)?;
            direct.queue_impulse(id, kick)?;
        }
        let path = temp.path().join(format!("{friction:?}.gzpool"));
        world.save_native_recovery(&path)?;
        let mut resumed = PoolNativeRecovery::open(&path)?.resume(WORKER)?;
        let mut changes = Vec::new();
        let mut first_impact = None;
        for tick in 13..=80 {
            let fine = world.refined_island_bodies(G, &[])?;
            let substeps = match fine.as_slice() {
                [] => 1,
                [3, 19] => 10,
                _ => panic!("unmatched native step schedule at {tick}: {fine:?}"),
            };
            let before = groups(world.frame());
            for p in [&mut world, &mut resumed] {
                p.advance_islands_in_field(G, &[])?;
            }
            direct.step_refined_in_field(G, &[], substeps)?;
            let frame = world.frame();
            let reference = direct.snapshot();
            assert_eq!(frame, resumed.frame(), "restored tick {tick}");
            assert_matches(frame, &reference);
            if before != groups(frame) {
                changes.push((tick, groups(frame)));
            }
            if reference.impulses.iter().any(|p| p.normal_impulse > 0.) {
                first_impact.get_or_insert(tick);
            }
        }
        let impact = first_impact.expect("expected a finite-body impact");
        assert_eq!(
            changes.iter().map(|&(_, n)| n).collect::<Vec<_>>(),
            [1, 2, 1]
        );
        assert!(changes[0].0 <= impact && impact < changes[1].0);
    }
    Ok(())
}

#[test]
fn last_representable_tick_checks_inputs_without_publishing_a_partial_contact() -> Test {
    use gz_physics_distributed::physics::{Partition, WorldError};
    let seed = Snapshot {
        tick: u64::MAX - 1,
        bodies: bodies(),
        ground: Some(GroundPlane::with_friction(0., 0.6)?),
        ..Snapshot::default()
    };
    let mut p = Partition::restore(&seed)?;
    let mut direct = Island::restore(&seed)?;
    assert!(p.checkpoint_pair([2, 19]).is_err());
    assert!(p.checkpoint_pair([3, 20]).is_err());
    assert!(p.export(24).is_err());
    assert!(p.remove(24).is_err());
    p.queue_impulse(3, [0., 0., -0.1])?;
    direct.queue_impulse(3, [0., 0., -0.1])?;
    p.check_step()?;
    p.step_refined_in_field(G, &[], 10)?;
    direct.step_refined_in_field(G, &[], 10)?;
    let last = direct.snapshot();
    assert_eq!(p.snapshot(), last);
    assert!(last.supports.iter().any(|s| s.normal_impulse > 0.));
    assert!(matches!(p.check_step(), Err(WorldError::TimeOverflow)));
    assert!(matches!(
        p.step_refined_in_field(G, &[], 10),
        Err(WorldError::TimeOverflow)
    ));
    assert_eq!(p.snapshot(), last);
    Ok(())
}

#[test]
fn a_thirty_third_swept_member_is_refused_before_changing_the_native_islands() -> Test {
    use gz_physics_distributed::physics::{BodyWrench, Partition, WorldError};
    let row: Vec<_> = (0..32)
        .map(|id| Body {
            id,
            position: [id as f64 * 0.70, 0., 1.],
            linear: [0.; 3],
            ..fixture()[1].clone()
        })
        .collect();
    let mut p = Partition::restore(&Snapshot {
        bodies: row,
        ..Snapshot::default()
    })?;
    let before = p.snapshot();
    let extension = Body {
        id: 32,
        position: [32. * 0.7, 0., 1.],
        linear: [0.; 3],
        ..fixture()[1].clone()
    };
    assert!(matches!(
        p.validate_import(&extension),
        Err(WorldError::CrossIsland)
    ));
    assert_eq!(p.snapshot(), before);
    let last = p.snapshot().bodies.last().unwrap().position[0];
    let remote = Body {
        position: [last + 6.2, 0., 1.],
        ..extension
    };
    p.import(remote.clone())?;
    let before = p.snapshot();
    let membership = p.topology();
    let unknown = BodyWrench {
        id: 33,
        force: [-1., 0., 0.],
        torque: [0.; 3],
    };
    assert!(p.step_refined_in_field(G, &[unknown], 10).is_err());
    p.queue_impulse(32, [-400., 0., 0.])?;
    assert!(matches!(p.check_step(), Err(WorldError::CrossIsland)));
    assert!(matches!(
        p.step_refined_in_field(G, &[], 10),
        Err(WorldError::CrossIsland)
    ));
    assert_eq!(p.snapshot(), before);
    assert_eq!(p.topology(), membership);
    Ok(())
}

#[test]
fn direct_contact_forecasts_admit_the_speed_cap_and_refuse_invalid_ordered_commands() -> Test {
    use gz_physics_distributed::{
        adaptive_substeps_with_ground,
        physics::{BodyWrench, PendingImpulse, Tier},
    };
    let mut pair = bodies();
    pair[0].position = [0., 0., 1.];
    pair[1].position = [0.6, 0., 1.];
    let cap = gz_physics_multifidelity::partition_linear_speed_limit();
    pair[0].linear = [cap - 0.1, 0., 0.];
    let load = BodyWrench {
        id: 3,
        force: [100., 0., 0.],
        torque: [0.; 3],
    };
    let forecast = |b: &[Body], p: &[PendingImpulse], f: &[BodyWrench]| {
        adaptive_substeps_with_ground(b, SimulationStep::Ms10, None, p, [0.; 3], f)
    };
    assert_eq!(forecast(&pair, &[], std::slice::from_ref(&load))?, 10);
    let mut reference = Island::restore(&Snapshot {
        bodies: pair.clone(),
        ..Snapshot::default()
    })?;
    reference.step_refined_in_field([0.; 3], std::slice::from_ref(&load), 10)?;
    assert!(
        reference
            .snapshot()
            .impulses
            .iter()
            .any(|p| p.normal_impulse > 0.)
    );
    let state = pair.clone();
    assert!(forecast(&pair, &[], &[BodyWrench { id: 23, ..load }]).is_err());
    for command in [
        PendingImpulse {
            id: 42,
            impulse: [0.; 3],
        },
        PendingImpulse {
            id: 3,
            impulse: [2., 0., 0.],
        },
    ] {
        assert!(forecast(&pair, &[command], &[]).is_err());
    }
    assert_eq!(state, pair);
    pair[1].tier = Tier::Prescribed;
    assert!(
        forecast(
            &pair,
            &[PendingImpulse {
                id: 19,
                impulse: [0.01, 0., 0.]
            }],
            &[]
        )
        .is_err()
    );
    Ok(())
}

#[test]
fn terminal_worker_does_not_expose_contact_points_from_an_unpublished_tick() -> Test {
    use gz_physics_distributed::{
        physics::{BodyWrench, StepField},
        protocol::{Command, ProtocolError, Request, Worker},
    };
    let box_at = |id, x, z| Body {
        id,
        position: [x, 0., z],
        linear: [0.; 3],
        friction: 0.5,
        ..fixture()[1].clone()
    };
    let mut worker = Worker::new(
        391,
        0,
        Snapshot {
            bodies: vec![
                box_at(1, 0., 0.31),
                box_at(2, 0., 0.95),
                box_at(3, 60., 0.31),
            ],
            ground: Some(GroundPlane::with_friction(0., 0.6)?),
            ..Snapshot::default()
        },
    )?;
    let request = |tick, wrenches| Request {
        run_id: 391,
        worker_id: 0,
        sequence: tick + 1,
        command: Command::StepRefined {
            tick,
            field: StepField {
                gravity: G,
                wrenches,
            },
        },
    };
    for tick in 0..30 {
        worker.handle(request(tick, vec![]))?;
    }
    let before_ground = worker.ground_contact_patches();
    let before_finite = worker.finite_contact_patches();
    assert!(before_ground.iter().any(|p| p.body == 1));
    assert!(before_finite.iter().any(|p| (p.a, p.b) == (1, 2)));
    let invalid = BodyWrench {
        id: 99,
        force: [1., 0., 0.],
        torque: [0.; 3],
    };
    assert!(matches!(
        worker.handle(request(30, vec![invalid])),
        Err(ProtocolError::Physics(_))
    ));
    assert_eq!(worker.ground_contact_patches(), before_ground);
    assert_eq!(worker.finite_contact_patches(), before_finite);
    let saved = worker.recovery_image(30, 30)?;
    let load = BodyWrench {
        id: 2,
        force: [0., 0., -200.],
        torque: [0.; 3],
    };
    let fail = BodyWrench {
        id: 3,
        force: [0.; 3],
        torque: [0., f64::MAX, 0.],
    };
    assert!(matches!(
        worker.handle(request(30, vec![load.clone(), fail])),
        Err(ProtocolError::Terminal(_))
    ));
    let ground = worker.ground_contact_patches();
    let finite = worker.finite_contact_patches();
    assert!(ground.is_empty() && finite.is_empty());
    let mut restored = Worker::from_trusted_image(391, 0, &saved)?;
    assert_eq!(restored.ground_contact_patches(), before_ground);
    assert_eq!(restored.finite_contact_patches(), before_finite);
    restored.handle(request(30, vec![load]))?;
    assert_ne!(restored.ground_contact_patches(), before_ground);
    assert_ne!(restored.finite_contact_patches(), before_finite);
    Ok(())
}
