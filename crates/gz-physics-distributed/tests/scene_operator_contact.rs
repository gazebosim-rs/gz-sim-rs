// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics::{BodyId, BodySpec, DynamicBackend, PlaneSpec, RotationSpec};
use gz_physics_distributed::{
    SceneBackend,
    physics::{Body, GroundPlane, Island, SimulationStep, Snapshot, Tier, fixture},
    pool::{NativeSolverProfile, PeriodicPlacement, PoolBalancePolicy},
};
use std::{error::Error, num::NonZeroU16, path::Path, time::Duration};

type Test = Result<(), Box<dyn Error>>;
const STEP: SimulationStep = SimulationStep::Ms2;
const DT: Duration = STEP.duration();
const G: [f64; 3] = [0., 0., -9.81];
const DOWN: [f64; 3] = [0., 0., -1.];

fn scene(width: u8) -> Result<SceneBackend, gz_physics::PhysicsError> {
    SceneBackend::new(Path::new(env!("CARGO_BIN_EXE_physics_worker")), G, DT)?
        .with_worker_count(width)
}

fn foot() -> Body {
    Body {
        id: 0,
        position: [0., 0., 0.08],
        linear: [0.; 3],
        size: [0.20, 0.16, 0.10],
        mass: 1.0,
        friction: 0.6,
        ..fixture()[1].clone()
    }
}

fn spawn(scene: &mut SceneBackend, body: &Body) -> Result<BodyId, gz_physics::PhysicsError> {
    scene.spawn_primitive_link(
        BodySpec {
            shape: body.shape()?,
            mass: if body.tier == Tier::Fixed {
                None
            } else {
                Some(body.mass)
            },
            position: body.position,
            velocity: body.linear,
        },
        RotationSpec::default(),
        None,
        if body.tier == Tier::Fixed {
            Tier::Dynamic
        } else {
            body.tier
        },
        body.friction,
    )
}

#[test]
fn paused_edits_and_sensor_queries_preserve_the_first_ground_impulse() -> Test {
    for width in [2, 3] {
        let mut scene = scene(width)?;
        let ground = scene.spawn_ground_surface(
            PlaneSpec {
                position: [0.; 3],
                orientation: [0., 0., 0., 1.],
                size: [2.; 2],
            },
            0.6,
        )?;
        let mut body = foot();
        let id = spawn(&mut scene, &body)?;
        let absent = BodyId::from_raw(13);
        let fixed = spawn(
            &mut scene,
            &Body {
                id: 1,
                position: [3., 0., 0.5],
                tier: Tier::Fixed,
                ..body.clone()
            },
        )?;
        for initialized in [false, true] {
            if initialized {
                scene.initialize()?;
            }
            let state = scene.state(id).unwrap();
            assert!(scene.validate_body_state(absent, state).is_err());
            assert!(
                scene
                    .validate_kinematic_velocity([f64::NAN; 3], [0.; 3], DT)
                    .is_err()
            );
            assert!(scene.predicts_box_contact(absent, id).is_err());
            assert!(
                scene
                    .validate_world_wrench(absent, [0.; 3], [0.; 3])
                    .is_err()
            );
            assert!(
                scene
                    .validate_world_wrench(id, [f64::NAN; 3], [0.; 3])
                    .is_err()
            );
            assert!(scene.queue_linear_impulse(id, [f64::NAN; 3]).is_err());
            assert!(scene.apply_impulse(id, [0.; 3], [f64::NAN; 3]).is_err());
            assert!(scene.set_world_velocity(absent, [0.; 3], [0.; 3]).is_err());
            assert!(
                scene
                    .set_world_velocity(id, [0.; 3], [f64::INFINITY; 3])
                    .is_err()
            );
            assert!(scene.set_world_velocity(fixed, DOWN, [0.; 3]).is_err());
            assert!(
                scene
                    .cast_ray([0., 0., 1.], DOWN, 2., Some(absent))
                    .is_err()
            );
            assert!(scene.cast_ray([0., 0., 1.], [0.; 3], 2., None).is_err());
            assert_eq!(scene.cast_ray([0., 0., 1.], DOWN, 2., Some(id))?, Some(1.0));
            assert_eq!(
                scene.cast_ray([0., 0., 1.], DOWN, 2., Some(ground))?,
                Some(1.0 - (body.position[2] + body.size[2] * 0.5))
            );
            if width > 2 && initialized {
                assert!(scene.validate_deferred_velocity_target(absent).is_err());
            }
            assert_eq!(scene.state(id), Some(state));
            assert!(scene.held_scene_wrenches().is_empty());
        }
        // Both solvers start the first advancing tick from the same accepted paused edit.
        body.position[2] = 0.061;
        body.linear = [0., 0., -0.5];
        let state = gz_physics::BodyState {
            position: body.position,
            velocity: body.linear,
            ..scene.state(id).unwrap()
        };
        scene.validate_body_state(id, state)?;
        scene.set_body_state(id, state)?;
        scene.step(Duration::ZERO)?;
        let mut direct = Island::restore(&Snapshot {
            bodies: vec![body],
            step: STEP,
            ground: Some(GroundPlane::with_friction(0., 0.6)?),
            ..Snapshot::default()
        })?;
        let mut struck = false;
        for tick in 1..=24 {
            scene.step(DT)?;
            direct.step_refined_in_field(G, &[], 1)?;
            let reference = direct.snapshot();
            let workers = scene
                .frame()
                .map(|f| f.workers.as_slice())
                .or_else(|| scene.pool_frame().map(|f| f.workers.as_slice()))
                .unwrap();
            let published = &workers
                .iter()
                .find(|o| o.generations.contains_key(&id.raw()))
                .unwrap()
                .snapshot;
            assert_eq!(published.tick, tick);
            assert_eq!(
                published.bodies.iter().find(|b| b.id == id.raw()).unwrap(),
                &reference.bodies[0]
            );
            assert_eq!(
                published.supports, reference.supports,
                "support at tick {tick}"
            );
            struck |= reference
                .supports
                .iter()
                .any(|s| s.body == id.raw() && s.normal_impulse > 0.);
        }
        assert!(struck);
    }
    Ok(())
}

#[test]
fn stale_load_windows_and_incompatible_placement_settings_preserve_the_barrier() -> Test {
    let good: PeriodicPlacement = "1,2,4,10".parse()?;
    for bad in ["1,broken,4,10", "1,2,4,10,1,2"] {
        assert!(bad.parse::<PeriodicPlacement>().is_err());
    }
    let invalid = PeriodicPlacement {
        sample_ticks: good.horizon_ticks,
        ..good
    };
    let policy = PoolBalancePolicy {
        horizon: good.horizon_ticks,
        handoff_cost: Duration::from_secs(5),
    };
    let canonical = || {
        scene(3)?
            .with_native_solver_profile(NativeSolverProfile::Extended64)?
            .with_canonical_reference()
    };
    assert!(canonical()?.with_contact_placement().is_err());
    assert!(
        canonical()?
            .with_native_solver_profile(NativeSolverProfile::Standard32)
            .is_err()
    );
    assert!(canonical()?.set_periodic_placement(Some(good)).is_err());
    assert!(scene(2)?.set_periodic_placement(Some(good)).is_err());
    let mut cold = scene(3)?;
    assert!(cold.set_periodic_placement(Some(invalid)).is_err());
    assert!(cold.start_pool_load_sample(NonZeroU16::MIN).is_err());
    let actuator = spawn(
        &mut cold,
        &Body {
            tier: Tier::Prescribed,
            ..foot()
        },
    )?;
    let next = cold.next_body_handle();
    assert!(
        cold.stage_recovered_clone(
            actuator,
            BodyId::from_raw(next),
            [3., 0., 1.],
            [0., 0., 0., 1.]
        )
        .is_err()
    );
    assert_eq!(cold.next_body_handle(), next);
    let mut live = scene(3)?;
    let body = spawn(&mut live, &foot())?;
    live.initialize()?;
    live.set_local_helper_limit(Some(0));
    let token = live.start_pool_load_sample(NonZeroU16::MIN)?;
    assert!(
        cold.rebalance_sampled_island(token.clone(), policy)
            .is_err()
    );
    assert!(
        live.rebalance_sampled_island(token.clone(), policy)
            .is_err()
    );
    assert!(live.set_periodic_placement(Some(good)).is_err());
    live.set_world_velocity(body, [0.2, 0., 0.], [0.; 3])?;
    live.step(DT)?;
    let before = live.pool_frame().unwrap().clone();
    assert!(live.rebalance_sampled_island(token, policy).is_err());
    assert_eq!(live.pool_frame().unwrap(), &before);
    assert_eq!(live.last_local_helper_mask(), Some(0));
    Ok(())
}
