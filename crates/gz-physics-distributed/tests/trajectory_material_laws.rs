// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics::{
    BodySpec, Shape,
    trajectory::{PathEnd, TranslationSpline, Waypoint},
};
use gz_physics_distributed::trajectory::{
    TrajectoryWorkers, WorkerTransport,
    material::{MaterialRecipe, Surface},
    partitions::MaterialPartitions,
};
use gz_physics_multifidelity::MultiFidelityBackend;
use gz_physics_xpbd::{Particle, SoftBody, SolverConfig};
use std::{path::Path, time::Duration};

fn cable(count: usize, inverse_mass: f64, gravity: f64) -> SoftBody {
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

fn carrier() -> (MultiFidelityBackend, u64) {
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

fn two_cable_recipe(native: u64, first: &SoftBody, second: &SoftBody) -> MaterialRecipe {
    MaterialRecipe::new(
        vec![Surface::Sphere {
            body: native,
            radius: 0.1,
        }],
        [
            ("first".to_owned(), first.one_way_construction().unwrap()),
            ("second".to_owned(), second.one_way_construction().unwrap()),
        ],
    )
    .unwrap()
}

#[test]
fn incorrect_public_material_laws_are_rejected_before_a_solver_or_caller_advances() {
    let (mut backend, native) = carrier();
    let mut first = cable(4, 10., -1.);
    let mut second = cable(4, 20., -1.);
    let recipe = two_cable_recipe(native, &first, &second);
    let mut workers = TrajectoryWorkers::with_material(
        Path::new(env!("CARGO_BIN_EXE_physics_worker")),
        2,
        &backend,
        recipe,
    )
    .unwrap();
    let dt = Duration::from_millis(1);
    let origin = backend.checkpoint_trajectory().unwrap();
    let a = first.one_way_state().unwrap();
    let b = second.one_way_state().unwrap();
    assert!(
        workers
            .advance_with_material(&mut backend, &mut [&mut second, &mut first], 1, dt)
            .is_err()
    );
    let mut wrong_gravity = cable(4, 20., -2.);
    assert!(
        workers
            .advance_with_material(&mut backend, &mut [&mut first, &mut wrong_gravity], 1, dt)
            .is_err()
    );
    assert!(workers.last().is_none());
    assert_eq!(backend.checkpoint_trajectory().unwrap(), origin);
    assert_eq!(first.one_way_state().unwrap(), a);
    assert_eq!(second.one_way_state().unwrap(), b);
    for tick in 1..=4 {
        workers
            .advance_with_material(&mut backend, &mut [&mut first, &mut second], tick, dt)
            .unwrap();
    }
    assert_ne!(first.one_way_state().unwrap(), a);
}

#[test]
fn partitioned_material_preserves_the_public_cut_through_rejected_commands_and_rerouting() {
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let (mut distributed, surface) = carrier();
    let (mut reference, _) = carrier();
    let make_cables = || [cable(1025, 10., -1.), cable(1025, 20., -2.)];
    let [mut first, mut second] = make_cables();
    let [mut expected_first, mut expected_second] = make_cables();
    let recipe = || two_cable_recipe(surface, &expected_first, &expected_second);
    for (slots, groups, threads) in [
        (0, 2, 1),
        (9, 2, 1),
        (2, 1, 1),
        (2, 3, 1),
        (2, 2, 0),
        (2, 2, 5),
    ] {
        assert!(
            MaterialPartitions::new(worker, slots, &distributed, recipe(), groups, threads)
                .is_err()
        );
    }
    let mut shards = MaterialPartitions::new(worker, 2, &distributed, recipe(), 2, 1).unwrap();
    let mut serial = TrajectoryWorkers::with_material(worker, 1, &reference, recipe()).unwrap();
    assert_eq!(shards.workers(), 2);
    assert_eq!(serial.workers(), 1);
    assert!(shards.select(2).is_err());
    assert!(shards.select_group(2, 0).is_err());
    assert!(serial.select(1).is_err());
    assert!(shards.set_transport(2, WorkerTransport::Pipe).is_err());
    assert_eq!(shards.owners(), [0, 0]);

    let dt = Duration::from_millis(1);
    let initial = distributed.checkpoint_trajectory().unwrap();
    let source = [
        first.one_way_state().unwrap(),
        second.one_way_state().unwrap(),
    ];
    for bad_dt in [Duration::ZERO, Duration::MAX] {
        assert!(
            shards
                .advance(&mut distributed, &mut [&mut first, &mut second], 1, bad_dt)
                .is_err()
        );
        assert!(
            serial
                .advance_with_material(
                    &mut reference,
                    &mut [&mut expected_first, &mut expected_second],
                    1,
                    bad_dt
                )
                .is_err()
        );
    }
    assert!(
        shards
            .advance(&mut distributed, &mut [&mut first], 1, dt)
            .is_err()
    );
    assert!(
        shards
            .advance(&mut distributed, &mut [&mut second, &mut first], 1, dt)
            .is_err()
    );
    assert!(serial.advance(&mut reference, 1, dt).is_err());
    assert_eq!(distributed.checkpoint_trajectory().unwrap(), initial);
    assert_eq!(reference.checkpoint_trajectory().unwrap(), initial);
    assert_eq!(
        [
            first.one_way_state().unwrap(),
            second.one_way_state().unwrap()
        ],
        source
    );
    assert!(shards.last().is_none());
    assert!(shards.last_shards().is_empty());

    shards.set_profiling(true);
    serial.set_profiling(true);
    for tick in 1..=4 {
        if tick == 2 {
            shards.select(1).unwrap();
            shards
                .set_transport(1, WorkerTransport::LoopbackZenoh)
                .unwrap();
        }
        if tick == 3 {
            shards.set_packed_replies(true);
            serial.set_packed_replies(true);
        }
        shards
            .advance(&mut distributed, &mut [&mut first, &mut second], tick, dt)
            .unwrap();
        let one = serial
            .advance_with_material(
                &mut reference,
                &mut [&mut expected_first, &mut expected_second],
                tick,
                dt,
            )
            .unwrap();
        assert_eq!(
            distributed.checkpoint_trajectory().unwrap(),
            reference.checkpoint_trajectory().unwrap()
        );
        assert_eq!(
            first.one_way_state().unwrap(),
            expected_first.one_way_state().unwrap()
        );
        assert_eq!(
            second.one_way_state().unwrap(),
            expected_second.one_way_state().unwrap()
        );
        assert_eq!(shards.last().unwrap().profile.unwrap().material_threads, 2);
        assert_eq!(one.profile.unwrap().material_threads, 1);
        assert!(one.successor_bytes > 64 * 1024);
        if tick == 1 {
            assert_eq!(one.successor_payload_bytes, one.successor_bytes);
        }
        if tick >= 3 {
            assert!(one.successor_payload_bytes < one.successor_bytes);
        }
    }
    assert_ne!(
        first.one_way_state().unwrap().particles,
        source[0].particles
    );
    shards.reset();
    assert_eq!(shards.owners(), [0, 0]);
    assert!(shards.last().is_none());
    assert!(shards.last_shards().is_empty());
}
