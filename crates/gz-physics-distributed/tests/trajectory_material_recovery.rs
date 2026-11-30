// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#[path = "support/trajectory_carrier.rs"]
mod trajectory_carrier;

use gz_physics_distributed::trajectory::{
    TrajectoryWorkers,
    material::{MaterialRecipe, Surface, pack_scene_state, unpack_scene_state},
    partitions::MaterialPartitions,
};
use gz_physics_xpbd::SoftBody;
use std::{error::Error, path::Path, time::Duration};
use trajectory_carrier::{cable, carrier};
type Test = Result<(), Box<dyn Error>>;

fn recipe(native: u64, body: &SoftBody) -> MaterialRecipe {
    MaterialRecipe::new(
        vec![Surface::Sphere {
            body: native,
            radius: 0.4,
        }],
        [("cable".into(), body.one_way_construction().unwrap())],
    )
    .unwrap()
}

#[cfg(target_os = "linux")]
#[test]
fn suspended_resident_restarts_from_the_same_rigid_and_cable_cut() -> Test {
    use gz_physics_distributed::trajectory::WorkerTransport;
    use rustix::process::{Pid, PidfdFlags, Signal, pidfd_open, pidfd_send_signal};
    use std::time::Instant;
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let dt = Duration::from_millis(2);
    for transport in [WorkerTransport::Pipe, WorkerTransport::LoopbackZenoh] {
        let (mut native, id) = carrier();
        let (mut control, control_id) = carrier();
        let mut body = cable(6, 2., -9.81);
        let mut control_body = cable(6, 2., -9.81);
        let mut expected = TrajectoryWorkers::with_material(
            worker,
            1,
            &control,
            recipe(control_id, &control_body),
        )?;
        let mut pool = TrajectoryWorkers::with_material_transport(
            worker,
            1,
            &native,
            recipe(id, &body),
            1,
            transport,
        )?;
        pool.set_warm_budget(Some(Duration::from_millis(40)))?;
        let prior_pid = pool.pid(0).unwrap();
        let mut observed_budget = false;
        for tick in 1..=12 {
            let stop = observed_budget;
            if stop {
                let pid = Pid::from_raw(prior_pid.try_into()?).unwrap();
                let process = pidfd_open(pid, PidfdFlags::empty())?;
                pidfd_send_signal(&process, Signal::STOP)?;
                let deadline = Instant::now() + Duration::from_secs(3);
                while !std::fs::read_to_string(format!("/proc/{prior_pid}/status"))?
                    .lines()
                    .any(|line| line.starts_with("State:\tT"))
                {
                    assert!(Instant::now() < deadline, "worker did not stop");
                    std::thread::yield_now();
                }
            }
            let receipt = pool.advance_with_material(&mut native, &mut [&mut body], tick, dt)?;
            expected.advance_with_material(&mut control, &mut [&mut control_body], tick, dt)?;
            assert_eq!(
                native.checkpoint_trajectory()?,
                control.checkpoint_trajectory()?
            );
            assert_eq!(body.one_way_state()?, control_body.one_way_state()?);
            if stop {
                assert!(receipt.restarted && receipt.warm_timeout);
                assert!(receipt.transferred_source);
                assert_ne!(receipt.pid, prior_pid);
                break;
            }
            assert!(!receipt.restarted);
            observed_budget = receipt.warm_deadline.is_some();
        }
        assert!(observed_budget && pool.last().unwrap().warm_timeout);
    }
    Ok(())
}

#[cfg(unix)]
#[test]
fn failed_partition_start_leaves_both_cables_and_the_carrier_at_the_last_cut() -> Test {
    use std::{fs, os::unix::fs::symlink};
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let dir = tempfile::tempdir()?;
    let executable = dir.path().join("worker");
    symlink(worker, &executable)?;
    let (mut native, id) = carrier();
    let (mut reference, _) = carrier();
    let mut a = cable(5, 1., -5.);
    let mut b = cable(7, 2., -4.);
    let mut ra = cable(5, 1., -5.);
    let mut rb = cable(7, 2., -4.);
    let make = || {
        MaterialRecipe::new(
            vec![Surface::Sphere {
                body: id,
                radius: 0.5,
            }],
            [
                ("a".into(), a.one_way_construction().unwrap()),
                ("b".into(), b.one_way_construction().unwrap()),
            ],
        )
    };
    let mut p = MaterialPartitions::new(&executable, 2, &native, make()?, 2, 1)?;
    let mut serial = TrajectoryWorkers::with_material(worker, 1, &reference, make()?)?;
    let dt = Duration::from_millis(2);
    p.advance(&mut native, &mut [&mut a, &mut b], 1, dt)?;
    serial.advance_with_material(&mut reference, &mut [&mut ra, &mut rb], 1, dt)?;
    let previous = p.last_shards().to_vec();
    assert!(p.pid(99, 0).is_none());
    assert!(p.set_warm_budget(Some(Duration::from_nanos(1))).is_err());
    assert!(p.select(99).is_err());
    p.select_group(1, 1)?;
    fs::remove_file(&executable)?;
    assert!(
        p.advance(&mut native, &mut [&mut a, &mut b], 2, dt)
            .is_err()
    );
    assert_eq!(p.last_shards().len(), previous.len());
    for (after, before) in p.last_shards().iter().zip(previous) {
        assert_eq!(
            (after.pid, after.slot, after.successor_bytes),
            (before.pid, before.slot, before.successor_bytes)
        );
    }
    assert_eq!(
        native.checkpoint_trajectory()?,
        reference.checkpoint_trajectory()?
    );
    assert_eq!(
        (a.one_way_state()?, b.one_way_state()?),
        (ra.one_way_state()?, rb.one_way_state()?)
    );
    symlink(worker, &executable)?;
    for tick in 2..=4 {
        p.advance(&mut native, &mut [&mut a, &mut b], tick, dt)?;
        serial.advance_with_material(&mut reference, &mut [&mut ra, &mut rb], tick, dt)?;
        assert_eq!(
            native.checkpoint_trajectory()?,
            reference.checkpoint_trajectory()?
        );
        assert_eq!(
            (a.one_way_state()?, b.one_way_state()?),
            (ra.one_way_state()?, rb.one_way_state()?)
        );
    }
    Ok(())
}

#[test]
fn material_cut_rejects_empty_reordered_and_oversized_populations() -> Test {
    use bincode::Options;
    let (native, id) = carrier();
    let body = cable(4, 2., -9.);
    let state = body.one_way_state()?;
    let native = native.checkpoint_trajectory()?;
    let surface = Surface::Sphere {
        body: id,
        radius: 0.3,
    };
    for names in [vec![], vec!["b", "a"], vec!["a", "a"]] {
        let members = names
            .into_iter()
            .map(|name| (name.to_owned(), body.one_way_construction().unwrap()));
        assert!(MaterialRecipe::new(vec![surface], members).is_err());
    }
    let image = pack_scene_state(native.clone(), vec![state.clone()])?;
    assert_eq!(
        unpack_scene_state(&image)?,
        (native.clone(), vec![state.clone()])
    );
    assert!(unpack_scene_state(&image[..image.len() - 1]).is_err());
    for invalid in [vec![], vec![state.clone(); 33]] {
        assert!(pack_scene_state(native.clone(), invalid.clone()).is_err());
        let bytes = bincode::DefaultOptions::new()
            .with_fixint_encoding()
            .serialize(&(&native, &invalid))?;
        assert!(unpack_scene_state(&bytes).is_err());
    }
    assert_eq!(unpack_scene_state(&image)?, (native, vec![state]));
    Ok(())
}

#[test]
fn rejected_material_substep_cannot_publish_the_carriers_private_advance() -> Test {
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let dt = Duration::from_millis(1);
    for threads in [1, 2] {
        let (mut native, _) = carrier();
        let (mut reference, _) = carrier();
        let mut left = cable(72, 1., -9.81);
        let mut right = cable(72, 1., -1.);
        let mut a = cable(72, 1., -9.81);
        let mut b = cable(72, 1., -1.);
        let make = || {
            MaterialRecipe::new(
                vec![Surface::Plane {
                    point: [0.; 3],
                    normal: [0., 0., 1.],
                }],
                [
                    ("a".into(), a.one_way_construction().unwrap()),
                    ("b".into(), b.one_way_construction().unwrap()),
                ],
            )
        };
        let mut workers =
            TrajectoryWorkers::with_material_threads(worker, 1, &native, make()?, threads)?;
        let mut serial = TrajectoryWorkers::with_material(worker, 1, &reference, make()?)?;
        workers.set_profiling(true);
        workers.advance_with_material(&mut native, &mut [&mut left, &mut right], 1, dt)?;
        serial.advance_with_material(&mut reference, &mut [&mut a, &mut b], 1, dt)?;
        let before = workers.last().unwrap();
        let error = workers
            .advance_with_material(
                &mut native,
                &mut [&mut left, &mut right],
                2,
                Duration::from_nanos(1),
            )
            .unwrap_err();
        assert!(
            error.to_string().contains("one nanosecond per substep"),
            "{error}"
        );
        assert_eq!(
            workers.last().unwrap().successor_bytes,
            before.successor_bytes
        );
        assert_eq!(
            native.checkpoint_trajectory()?,
            reference.checkpoint_trajectory()?
        );
        assert_eq!(
            (left.one_way_state()?, right.one_way_state()?),
            (a.one_way_state()?, b.one_way_state()?)
        );
        workers.advance_with_material(&mut native, &mut [&mut left, &mut right], 2, dt)?;
        serial.advance_with_material(&mut reference, &mut [&mut a, &mut b], 2, dt)?;
        assert_eq!(
            native.checkpoint_trajectory()?,
            reference.checkpoint_trajectory()?
        );
        assert_eq!(
            (left.one_way_state()?, right.one_way_state()?),
            (a.one_way_state()?, b.one_way_state()?)
        );
    }
    Ok(())
}

#[test]
fn damaged_material_construction_and_unavailable_surface_leave_the_source_usable() -> Test {
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let (mut native, id) = carrier();
    let body = cable(4, 2., -9.81);
    let seed = body.one_way_construction()?;
    let mut encoded = serde_json::to_value(&seed)?;
    encoded["particles"][0]["inverse_mass"] = (-1.).into();
    let invalid_seed: gz_physics_xpbd::OneWayConstruction = serde_json::from_value(encoded)?;
    let invalid_recipe = || {
        MaterialRecipe::new(
            vec![Surface::Sphere {
                body: id,
                radius: 0.4,
            }],
            [
                ("a".into(), seed.clone()),
                ("b".into(), invalid_seed.clone()),
            ],
        )
    };
    let prior = native.checkpoint_trajectory()?;
    assert!(TrajectoryWorkers::with_material(worker, 1, &native, invalid_recipe()?).is_err());
    assert!(MaterialPartitions::new(worker, 1, &native, invalid_recipe()?, 2, 1).is_err());
    assert!(TrajectoryWorkers::with_material(worker, 1, &native, recipe(id + 123, &body)).is_err());
    assert_eq!(native.checkpoint_trajectory()?, prior);
    let mut valid = cable(4, 2., -9.81);
    let mut p = TrajectoryWorkers::with_material(worker, 1, &native, recipe(id, &valid))?;
    p.advance_with_material(&mut native, &mut [&mut valid], 1, Duration::from_millis(1))?;
    assert_ne!(native.checkpoint_trajectory()?, prior);
    assert_ne!(valid.one_way_state()?, body.one_way_state()?);
    Ok(())
}

#[test]
fn unsupported_live_graphs_leave_the_previous_checkpoint_available_for_the_next_step() -> Test {
    use gz_physics_multifidelity::MultiFidelityBackend;
    use gz_physics_xpbd::{Particle, SolverConfig};
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let (mut native, id) = carrier();
    let (mut control, _) = carrier();
    let mut empty = MultiFidelityBackend::new([0.; 3])?;
    assert!(TrajectoryWorkers::new(worker, 1, &empty).is_err());
    let mut cable_body = cable(6, 2., -9.81);
    let mut cable_ref = cable(6, 2., -9.81);
    let mut pool = TrajectoryWorkers::with_material(worker, 1, &native, recipe(id, &cable_body))?;
    let mut reference =
        TrajectoryWorkers::with_material(worker, 1, &control, recipe(id, &cable_ref))?;
    let dt = Duration::from_millis(1);
    let mut outside = SoftBody::cable(
        (0..6)
            .map(|i| Particle {
                position: [0.2 * i as f64, 1., 0.5],
                velocity: [0.; 3],
                inverse_mass: 2.,
            })
            .collect(),
        0.0001,
        0.01,
        SolverConfig {
            self_contact: true,
            ..Default::default()
        },
    )?;
    assert!(outside.one_way_identity().is_err());
    assert!(
        pool.advance_with_material(&mut native, &mut [&mut outside], 1, dt)
            .is_err()
    );
    assert!(
        pool.advance_with_material(&mut empty, &mut [&mut cable_body], 1, dt)
            .is_err()
    );
    let mut rigid = TrajectoryWorkers::new(worker, 1, &native)?;
    assert!(rigid.advance(&mut empty, 1, dt).is_err());
    assert!(pool.last().is_none() && rigid.last().is_none());
    pool.advance_with_material(&mut native, &mut [&mut cable_body], 1, dt)?;
    reference.advance_with_material(&mut control, &mut [&mut cable_ref], 1, dt)?;
    assert_eq!(
        native.checkpoint_trajectory()?,
        control.checkpoint_trajectory()?
    );
    assert_eq!(cable_body.one_way_state()?, cable_ref.one_way_state()?);
    Ok(())
}

#[test]
fn cross_axis_spin_is_rejected_before_the_corrected_capsule_step() -> Test {
    use gz_physics::{BodyId, DynamicBackend};
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let (mut native, raw) = carrier();
    let (mut control, _) = carrier();
    let body_id = BodyId::from_raw(raw);
    let mut body = cable(5, 2., -5.);
    let mut ref_body = cable(5, 2., -5.);
    let make = || {
        MaterialRecipe::new(
            vec![Surface::Capsule {
                body: raw,
                radius: 0.3,
                half_length: 0.5,
            }],
            [("cable".into(), ref_body.one_way_construction().unwrap())],
        )
    };
    let mut pool = TrajectoryWorkers::with_material(worker, 1, &native, make()?)?;
    let mut reference = TrajectoryWorkers::with_material(worker, 1, &control, make()?)?;
    let mut edited = native.state(body_id).unwrap();
    let initial = edited;
    edited.angular_velocity = [1., 0., 0.];
    native.set_body_state(body_id, edited)?;
    let attempted = native.checkpoint_trajectory()?;
    let dt = Duration::from_millis(1);
    let error = pool
        .advance_with_material(&mut native, &mut [&mut body], 1, dt)
        .unwrap_err();
    assert!(
        error
            .to_string()
            .contains("capsule requires fixed-axis spin"),
        "{error}"
    );
    assert_eq!(native.checkpoint_trajectory()?, attempted);
    assert_eq!(body.one_way_state()?, ref_body.one_way_state()?);
    native.set_body_state(body_id, initial)?;
    control.set_body_state(body_id, initial)?;
    pool.advance_with_material(&mut native, &mut [&mut body], 1, dt)?;
    reference.advance_with_material(&mut control, &mut [&mut ref_body], 1, dt)?;
    assert_eq!(
        native.checkpoint_trajectory()?,
        control.checkpoint_trajectory()?
    );
    assert_eq!(body.one_way_state()?, ref_body.one_way_state()?);
    Ok(())
}

#[test]
fn a_shard_that_finishes_early_replays_only_after_both_material_clocks_accept_the_interval() -> Test
{
    use gz_physics::DynamicBackend;
    use gz_physics_multifidelity::MultiFidelityBackend;
    use gz_physics_xpbd::{Boundary, DEFAULT_PATH_TOLERANCE};
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let (mut native, _) = carrier();
    let (mut reference, _) = carrier();
    let mut heavy = cable(23, 4., -9.81);
    heavy.set_resolution(1, 8)?;
    let mut light = cable(37, 20., -2.);
    let mut direct = [heavy.clone(), light.clone()];
    let point = [0., 0., 0.49];
    let normal = [0., 0., 1.];
    let plane = [Boundary::Plane {
        point,
        normal,
        velocity: [0.; 3],
    }];
    let recipe = MaterialRecipe::new(
        vec![Surface::Plane { point, normal }],
        [
            ("heavy".to_owned(), heavy.one_way_construction()?),
            ("light".to_owned(), light.one_way_construction()?),
        ],
    )?;
    let mut partition = MaterialPartitions::new(worker, 2, &native, recipe, 2, 1)?;
    let dt = Duration::from_millis(1);
    for tick in 1..=3 {
        partition.advance(&mut native, &mut [&mut heavy, &mut light], tick, dt)?;
        reference.step(dt)?;
        for (b, expected) in [&heavy, &light].into_iter().zip(&mut direct) {
            expected.step_with_boundary_paths(dt, &plane, &[], DEFAULT_PATH_TOLERANCE)?;
            assert_eq!(b.one_way_state()?, expected.one_way_state()?);
            assert!(b.last_boundary_impulses()[0].linear[2] < 0.);
        }
        assert_eq!(
            native.checkpoint_trajectory()?,
            reference.checkpoint_trajectory()?
        );
        if tick == 1 {
            let before = partition.last_shards().to_vec();
            let short = Duration::from_nanos(2);
            assert!(heavy.clone().step(short, &plane).is_ok());
            assert!(light.clone().step(short, &plane).is_err());
            let mut unsupported = MultiFidelityBackend::new([0.; 3])?;
            assert!(
                partition
                    .advance(&mut unsupported, &mut [&mut heavy, &mut light], 2, dt)
                    .is_err()
            );
            let error = partition
                .advance(&mut native, &mut [&mut heavy, &mut light], 2, short)
                .unwrap_err();
            assert!(
                error.to_string().contains("one nanosecond per substep"),
                "{error}"
            );
            for (old, new) in before.iter().zip(partition.last_shards()) {
                assert_eq!(
                    (old.pid, old.wall, old.successor_bytes),
                    (new.pid, new.wall, new.successor_bytes)
                );
            }
            assert_eq!(
                native.checkpoint_trajectory()?,
                reference.checkpoint_trajectory()?
            );
            assert_eq!(heavy.one_way_state()?, direct[0].one_way_state()?);
            assert_eq!(light.one_way_state()?, direct[1].one_way_state()?);
        } else if tick == 2 {
            // The successful short solve in one child was private. The retry
            // must upload its last public state before that child may continue.
            assert!(partition.last_shards().iter().any(|r| r.transferred_source));
            partition.select_group(1, 1)?;
        }
    }
    Ok(())
}
