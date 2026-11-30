// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_scene::distributed_hinge::{
    DistributedGraspFleetBackend, GraspFleetLayout, load_distributed_articulation_world_with_step,
    load_distributed_grasp_fleet_world,
};
use gz_sim_scene::trajectory_workers::{self as placement, TrajectoryProcessPool, WorkerTransport};
use gz_sim_scene::{WorldLoadOptions, load_world_with_runtime, reset_loaded_world};
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
    time::Duration,
};

fn worker() -> Result<PathBuf> {
    Ok(std::env::var_os("GZ_MULTI_TEST_WORKER")
        .ok_or("missing physics worker")?
        .into())
}

#[allow(deprecated)]
fn poses(sim: &Simulation) -> BTreeMap<u64, gz_physics::BodyState> {
    let backend = sim.world().resource::<PhysicsBackend>();
    sim.world()
        .iter_entities()
        .filter_map(|e| {
            Some((
                e.get::<gz_sim_core::EntityId>()?.get(),
                backend.state(e.get::<BodyHandle>()?.id())?,
            ))
        })
        .collect()
}

#[test]
#[ignore = "requires a stock local physics worker"]
fn rejected_gripper_commands_preserve_the_next_loaded_solve() -> Result<()> {
    let exe = worker()?;
    let specs = distributed_grasp_fleet_specs(XML, "grips.sdf", "default")?;
    for layout in [
        GraspFleetLayout::Packed,
        GraspFleetLayout::Coupled,
        GraspFleetLayout::Warm,
    ] {
        let a = tempfile::tempdir()?;
        let b = tempfile::tempdir()?;
        let open = |dir: &Path| {
            load_distributed_grasp_fleet_world(
                XML,
                "grips.sdf",
                "default",
                &exe,
                dir,
                Some(2),
                layout,
            )
        };
        let mut tested = open(a.path())?;
        let mut reference = open(b.path())?;
        let groups = specs.iter().map(|s| bind(&tested, s)).collect::<Vec<_>>();
        let joint = groups[0].joints[0].0;
        let public = specs[0]
            .payload
            .tree
            .joints
            .iter()
            .map(|j| j.joint_id)
            .min()
            .unwrap();
        let unknown = JointId::from_raw(u64::MAX);
        let motor = JointVelocityMotor {
            target_velocity: 0.5,
            max_force: 0.7,
        };
        let load = [0.04, 0., -0.03];
        let initial = poses(&tested);
        for (sim, inject) in [(&mut tested, true), (&mut reference, false)] {
            let mut physics = sim.world_mut().resource_mut::<PhysicsBackend>();
            let be = physics
                .downcast_mut::<DistributedGraspFleetBackend>()
                .unwrap();
            assert_eq!(be.pool().layout(), layout);
            assert_eq!(be.is_dynamic(groups[0].root), Some(true));
            assert_eq!(be.is_jointed(groups[0].root), Some(true));
            assert_eq!(be.is_jointed(groups[0].part), Some(false));
            assert!(be.joint_child(joint).is_some());
            if inject {
                assert!(be.state(BodyId::from_raw(u64::MAX)).is_none());
                assert!(be.joint_state(unknown).is_none());
                assert!(be.add_joint_effort(unknown, 1.).is_err());
                assert!(be.set_joint_velocity_motor(unknown, Some(motor)).is_err());
                assert!(
                    be.set_joint_velocity_motor(
                        joint,
                        Some(JointVelocityMotor {
                            max_force: -1.,
                            ..motor
                        })
                    )
                    .is_err()
                );
                assert!(be.add_world_wrench(groups[0].root, load, [0.; 3]).is_err());
                assert!(be.add_world_wrench(groups[0].part, load, [1.; 3]).is_err());
                assert!(
                    be.add_world_wrench(BodyId::from_raw(u64::MAX), load, [0.; 3])
                        .is_err()
                );
                assert!(
                    be.add_world_wrench(groups[0].part, [f64::NAN; 3], [0.; 3])
                        .is_err()
                );
                for efforts in [
                    vec![(unknown, 1.)],
                    vec![(joint, 0.2), (joint, -0.1)],
                    vec![(joint, f64::INFINITY)],
                    vec![(joint, 1.); 128],
                ] {
                    assert!(be.stage_step_efforts_at(0, 0, &efforts).is_err());
                }
                assert!(be.stage_step_efforts_at(1, 0, &[(joint, 0.1)]).is_err());
                assert!(be.step(Duration::from_micros(500)).is_err());
            }
            be.set_joint_velocity_motor(joint, Some(motor))?;
            be.add_joint_effort(joint, 0.03)?;
            assert_eq!(be.pool().pending_joint_effort(public), Some(0.03));
            be.stage_step_efforts_at(0, 0, &[(joint, -0.007)])?;
            if inject {
                assert!(be.stage_step_efforts_at(0, 0, &[]).is_err());
                assert!(be.add_joint_effort(joint, f64::NAN).is_err());
                be.step(Duration::ZERO)?;
                assert_eq!(be.pool().tick(), 0);
                let id = specs[0].payload.tree.model_id;
                if layout == GraspFleetLayout::Coupled {
                    assert!(be.transfer(id, 1).is_err());
                    be.transfer_coupled(1)?;
                } else {
                    assert!(be.transfer_coupled(1).is_err());
                    be.transfer(id, 1)?;
                }
                be.replace_worker(1)?;
            }
            be.add_world_wrench(groups[0].part, load, [0.; 3])?;
        }
        tested.step_exact(1)?;
        reference.step_exact(1)?;
        assert_ne!(poses(&tested), initial);
        assert_eq!(poses(&tested), poses(&reference));
        let be = tested
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<DistributedGraspFleetBackend>()
            .unwrap();
        assert_eq!(be.pool().tick(), 1);
        assert!(be.pool().pending_joint_effort(public).is_none());
        assert_eq!(be.pool().coupled_image().is_some(), be.pool().is_coupled());
        drop(tested);
        let mut reopened = open(a.path())?;
        assert_eq!(poses(&reopened), poses(&reference));
        reopened.step_exact(1)?;
        reference.step_exact(1)?;
        assert_eq!(poses(&reopened), poses(&reference));
        reset_loaded_world(&mut reopened, |_| ())?;
        assert_eq!(poses(&reopened), initial);
    }
    Ok(())
}

fn cable(xml: &str, exe: Option<&Path>) -> Result<Simulation> {
    Ok(load_world_with_runtime(
        xml,
        "guide.sdf",
        "default",
        &sdformat::NoResources,
        WorldLoadOptions {
            engine: PhysicsEngine::MultiFidelity,
            step: None,
            noise_seed: [0; 32],
            distributed_worker: exe,
        },
        Default::default(),
    )?)
}

fn particles(sim: &Simulation) -> Vec<gz_physics_xpbd::Particle> {
    gz_sim_scene::deformable::bodies(sim)
        .flat_map(|(_, body)| body.particles().iter().copied())
        .collect()
}

#[test]
#[ignore = "requires a stock local physics worker"]
fn material_placement_changes_preserve_the_loaded_local_scene() -> Result<()> {
    let exe = worker()?;
    let xml = include_str!("../../../../examples/multifidelity_curved_cable_guide.sdf")
        .replace("<gravity>0 0 0", "<gravity>0 0 -9.81")
        .replace("<max_step_size>0.1", "<max_step_size>0.002");
    let mut local = cable(&xml, None)?;
    let mut managed = cable(&xml, Some(&exe))?;
    assert!(placement::select(&mut local, 0, 0, 0).is_err());
    assert!(placement::select_material_group(&mut local, 0, 0, 0, 0).is_err());
    assert!(placement::select_transport(&mut local, 0, 0, 0, WorkerTransport::Pipe).is_err());
    let before = particles(&managed);
    assert!(!before.is_empty());
    managed
        .world_mut()
        .resource_mut::<TrajectoryProcessPool>()
        .set_profiling(true);
    for tick in 0..20 {
        if tick == 5 || tick == 13 {
            let target = usize::from(tick == 5);
            assert!(placement::select(&mut managed, 0, tick + 1, target).is_err());
            assert!(placement::select_material_group(&mut managed, 1, tick, 0, target).is_err());
            assert!(
                placement::select_transport(&mut managed, 0, tick + 1, 0, WorkerTransport::Pipe)
                    .is_err()
            );
            assert!(placement::select_material_group(&mut managed, 0, tick, 1, target).is_err());
            assert!(
                placement::select_transport(&mut managed, 0, tick, 1, WorkerTransport::Pipe)
                    .is_err()
            );
            assert!(placement::select(&mut managed, 0, tick, 2).is_err());
            placement::select_material_group(&mut managed, 0, tick, 0, target)?;
            let pool = managed.world().resource::<TrajectoryProcessPool>();
            assert_eq!(pool.material_owners(), vec![target]);
            assert_eq!(pool.workers(), 2);
            assert!(pool.group_pid(1, target).is_none());
            assert!(pool.pid(2).is_none());
        }
        managed.step_exact(1)?;
        local.step_exact(1)?;
        let pool = managed.world().resource::<TrajectoryProcessPool>();
        let receipt = pool.last().unwrap();
        assert_eq!(pool.last_material_steps().len(), 1);
        assert_eq!(pool.pid(receipt.slot), Some(receipt.pid));
        assert_eq!(particles(&managed), particles(&local));
        assert_eq!(poses(&managed), poses(&local));
    }
    assert_ne!(particles(&managed), before);
    let d = tempfile::tempdir()?;
    let path = d.path().join("loaded.cut");
    placement::checkpoint::save(&managed, &path)?;
    let options = |worker| WorldLoadOptions {
        engine: PhysicsEngine::MultiFidelity,
        step: None,
        noise_seed: [0; 32],
        distributed_worker: worker,
    };
    assert!(
        placement::checkpoint::resume(&xml, "default", options(None), Default::default(), &path)
            .is_err()
    );
    for (input, world, clock, seed) in [
        ("<sdf/>", "default", None, [0; 32]),
        (&xml, "elsewhere", None, [0; 32]),
        (&xml, "default", Some(Duration::from_millis(1)), [0; 32]),
        (&xml, "default", None, [1; 32]),
    ] {
        assert!(
            placement::checkpoint::resume(
                input,
                world,
                WorldLoadOptions {
                    step: clock,
                    noise_seed: seed,
                    ..options(Some(&exe))
                },
                Default::default(),
                &path
            )
            .is_err()
        );
    }
    let mut restored = placement::checkpoint::open(&path, &exe)?;
    assert_eq!(particles(&restored), particles(&managed));
    restored.step_exact(1)?;
    managed.step_exact(1)?;
    assert_eq!(particles(&restored), particles(&managed));
    assert_eq!(poses(&restored), poses(&managed));
    verify_split_cables(&xml, &exe)?;
    Ok(())
}

// Worker-owned graphs admit forces on their authored joints and reject edits that
// would invalidate the persistent body and joint identities.
fn check_immutable_graph(sim: &mut Simulation, control: &Simulation, joint: JointId) -> Result<()> {
    let other = control.world().resource::<PhysicsBackend>();
    let foreign = other.initial_state();
    let prepared = other.prepare_initial(&foreign)?;
    let mut be = sim.world_mut().resource_mut::<PhysicsBackend>();
    let child = be.joint_child(joint).ok_or("missing joint child")?;
    let bad = BodyId::from_raw(u64::MAX);
    let missing = JointId::from_raw(u64::MAX);
    assert!(be.owns_initial_state(&be.initial_state()));
    assert!(!be.owns_initial_state(&foreign));
    assert!(be.prepare_initial(&foreign).is_err());
    assert!(be.apply_initial(prepared).is_err());
    assert!(be.is_dynamic(bad).is_none());
    assert!(be.is_jointed(bad).is_none());
    assert_eq!(be.is_jointed(child), Some(true));
    assert!(be.state(bad).is_none());
    assert!(be.joint_state(missing).is_none());
    assert!(be.joint_child(missing).is_none());
    assert!(be.add_joint_effort(missing, 1.).is_err());
    assert!(be.add_joint_effort(joint, f64::NAN).is_err());
    assert!(be.add_world_wrench(bad, [0.; 3], [0.; 3]).is_err());
    assert!(be.add_world_wrench(child, [0.; 3], [1.; 3]).is_err());
    assert!(be.set_joint_velocity_motor(missing, None).is_err());
    let body = gz_physics::BodySpec {
        shape: gz_physics::Shape::Sphere { radius: 0.02 },
        mass: Some(1.),
        position: [0.; 3],
        velocity: [0.; 3],
    };
    assert!(be.spawn_link(body, Default::default(), None).is_err());
    assert!(!be.remove(child));
    assert!(!be.remove_joint(joint));
    let axis = [0., 0., 1.];
    assert!(be.add_world_revolute(child, [0.; 3], axis).is_err());
    assert!(be.add_revolute(child, bad, [0.; 3], axis).is_err());
    assert!(be.add_reduced_revolute(None, child, [0.; 3], axis).is_err());
    assert!(be.set_self_collision_group(child, Some(1)).is_err());
    assert!(be.apply_impulse(child, axis, [0.; 3]).is_err());
    assert!(be.set_world_velocity(child, axis, [0.; 3]).is_err());
    assert!(be.step(Duration::from_micros(500)).is_err());
    be.step(Duration::ZERO)?;
    Ok(())
}

fn stage_hinge<P: gz_sim_scene::distributed_hinge::SessionBackend>(
    be: &mut gz_sim_scene::distributed_hinge::DistributedHingeBackend<P>,
    joint: JointId,
) -> Result<()> {
    assert!(be.stage_step_effort_at(1, 0, joint, 0.02).is_err());
    assert!(be.stage_step_effort(joint, f64::INFINITY).is_err());
    be.stage_step_effort_at(0, 0, joint, 0.02)?;
    assert!(be.stage_step_effort(joint, -0.01).is_err());
    assert!(be.transfer(u8::MAX).is_err());
    be.replace_worker(0)?;
    Ok(())
}
fn stage_tree<P: gz_sim_scene::distributed_hinge::TreeSceneSession>(
    be: &mut gz_sim_scene::distributed_hinge::WorkerTreeBackend<P>,
    joint: JointId,
) -> Result<()> {
    assert!(be.stage_step_effort_at(0, 1, joint, 0.02).is_err());
    for entries in [
        vec![(joint, f64::NAN)],
        vec![(JointId::from_raw(u64::MAX), 1.)],
        vec![(joint, 0.3), (joint, 0.4)],
        vec![(joint, 1.); 32],
    ] {
        assert!(be.stage_step_efforts_at(0, 0, &entries).is_err());
    }
    be.stage_step_effort_at(0, 0, joint, 0.02)?;
    assert!(be.stage_step_efforts_at(0, 0, &[]).is_err());
    be.transfer(2)?;
    be.replace_worker(2)?;
    Ok(())
}

#[test]
#[ignore = "requires a stock local physics worker"]
fn articulation_autodetection_restores_the_saved_loaded_robot() -> Result<()> {
    let exe = worker()?;
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    for name in [
        "distributed_grounded_hinge.sdf",
        "distributed_hinge_impact.sdf",
        "distributed_hinge_two_spheres.sdf",
        "distributed_branched_tree.sdf",
        "distributed_stopped_tree.sdf",
        "distributed_grounded_leg.sdf",
        "distributed_gripper_payload.sdf",
        "humanoid_stand.sdf",
    ] {
        let xml = std::fs::read_to_string(examples.join(name))?;
        let d = tempfile::tempdir()?;
        let control = tempfile::tempdir()?;
        let open = |dir: &Path, step| {
            load_distributed_articulation_world_with_step(
                &xml,
                name,
                "default",
                &exe,
                dir,
                Some(3),
                step,
            )
        };
        assert!(open(d.path(), Some(Duration::from_micros(800))).is_err());
        let mut sim = open(d.path(), Some(Duration::from_millis(1)))?;
        let mut reference = open(control.path(), None)?;
        let mut held = None;
        #[allow(deprecated)]
        for e in sim.world().iter_entities() {
            if let Some(j) = e.get::<JointHandle>() {
                held = Some(j.id());
                break;
            }
        }
        let joint = held.ok_or("no joint in stock robot")?;
        check_immutable_graph(&mut sim, &reference, joint)?;
        {
            use gz_sim_scene::distributed_hinge::*;
            let mut be = sim.world_mut().resource_mut::<PhysicsBackend>();
            if let Some(b) = be.downcast_mut::<DistributedHingeBackend>() {
                stage_hinge(b, joint)?;
            } else if let Some(b) = be.downcast_mut::<DistributedMovingHingeBackend>() {
                stage_hinge(b, joint)?;
            } else if let Some(b) = be.downcast_mut::<DistributedMultiSphereBackend>() {
                stage_hinge(b, joint)?;
            } else if let Some(b) = be.downcast_mut::<DistributedFloatingTreeBackend>() {
                stage_tree(b, joint)?;
            } else if let Some(b) = be.downcast_mut::<DistributedStoppedTreeBackend>() {
                stage_tree(b, joint)?;
            } else if let Some(b) = be.downcast_mut::<DistributedPayloadTreeBackend>() {
                stage_tree(b, joint)?;
            } else if let Some(b) = be.downcast_mut::<DistributedGroundedTreeBackend>() {
                stage_tree(b, joint)?;
            } else {
                be.add_joint_effort(joint, 0.02)?;
            }
        }
        reference
            .world_mut()
            .resource_mut::<PhysicsBackend>()
            .add_joint_effort(joint, 0.02)?;
        for s in [&mut sim, &mut reference] {
            s.world_mut()
                .resource_mut::<PhysicsBackend>()
                .add_joint_effort(joint, 0.04)?;
            s.step_exact(2)?;
        }
        assert_eq!(poses(&sim), poses(&reference), "{name}");
        drop(sim);
        let mut resumed = open(d.path(), None)?;
        assert_eq!(resumed.committed_update_info()?.iteration, 2);
        assert_eq!(poses(&resumed), poses(&reference), "{name} reopen");
        resumed.step_exact(1)?;
        reference.step_exact(1)?;
        assert_eq!(poses(&resumed), poses(&reference), "{name} resumed solve");
    }
    Ok(())
}

fn verify_split_cables(xml: &str, worker: &Path) -> Result<()> {
    let start = xml.find("<cable ").ok_or("missing first cable")?;
    let end = xml.find("</cable>").ok_or("missing cable end")? + "</cable>".len();
    let second = xml[start..end]
        .replace("name=\"line\"", "name=\"second\"")
        .replace("position=\"0 ", "position=\"0.01 ");
    let two = xml.replacen("</cable>", &format!("</cable>{second}"), 1);
    let parallel = two.replace(
        "filename=\"gz-sim-deformables-system\"",
        "filename=\"gz-sim-deformables-system\" worker_processes=\"2\"",
    );
    let mut local = cable(&two, None)?;
    let mut managed = cable(&parallel, Some(worker))?;
    managed
        .world_mut()
        .resource_mut::<TrajectoryProcessPool>()
        .set_profiling(true);
    for tick in 0..12 {
        if tick == 2 {
            placement::select(&mut managed, 0, tick, 1)?;
            assert_eq!(
                managed
                    .world()
                    .resource::<TrajectoryProcessPool>()
                    .material_owners(),
                [1, 1]
            );
        } else if tick == 5 {
            placement::select_material_group(&mut managed, 0, tick, 1, 0)?;
            assert_eq!(
                managed
                    .world()
                    .resource::<TrajectoryProcessPool>()
                    .material_owners(),
                [1, 0]
            );
            placement::select_transport(&mut managed, 0, tick, 1, WorkerTransport::Pipe)?;
        }
        managed.step_exact(1)?;
        local.step_exact(1)?;
        let pool = managed.world().resource::<TrajectoryProcessPool>();
        assert_eq!(pool.workers(), 2);
        assert_eq!(pool.owner(), pool.material_owners()[0]);
        assert_eq!(pool.transports(), [WorkerTransport::Pipe; 2]);
        let steps = pool.last_material_steps();
        assert_eq!(steps.len(), 2);
        assert_ne!(steps[0].pid, steps[1].pid);
        for (group, step) in steps.iter().enumerate() {
            assert_eq!(pool.group_pid(group, step.slot), Some(step.pid));
        }
        assert!(pool.last().is_some());
        assert_eq!(particles(&managed), particles(&local));
    }
    reset_loaded_world(&mut managed, |_| ())?;
    reset_loaded_world(&mut local, |_| ())?;
    managed.step_exact(1)?;
    local.step_exact(1)?;
    assert_eq!(particles(&managed), particles(&local));
    Ok(())
}

#[test]
#[ignore = "requires a stock local physics worker"]
fn loaded_material_impacts_survive_handoff_and_reopen() -> Result<()> {
    use gz_sim_scene::deformable::{
        bodies,
        managed_impact::{ManagedAutomaticMaterial, load_persistent, transfer},
    };
    let exe = worker()?;
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    for name in [
        "distributed_first_impact_cloth.sdf",
        "distributed_rotating_pad_cable.sdf",
        "distributed_rotating_pad_cloth.sdf",
    ] {
        let xml = std::fs::read_to_string(examples.join(name))?;
        let journal = tempfile::tempdir()?;
        let mut control = cable(&xml, None)?;
        assert!(transfer(&mut control, 0, 0, 1).is_err());
        let open = |width| load_persistent(&xml, name, "default", &exe, journal.path(), width);
        let mut sim = open(2)?;
        let mut impact = None;
        for tick in 0..64 {
            if tick == 1 {
                assert!(transfer(&mut sim, 0, 0, 1).is_err());
                assert!(transfer(&mut sim, 0, tick, 3).is_err());
                let before = sim.world().resource::<ManagedAutomaticMaterial>();
                let new_owner = 1 - before.owner();
                let generation = before.generation();
                transfer(&mut sim, 0, tick, new_owner)?;
                let after = sim.world().resource::<ManagedAutomaticMaterial>();
                assert_eq!(after.owner(), new_owner);
                assert!(after.worker_pid(new_owner).is_some());
                assert!(after.generation() > generation);
            }
            sim.step_exact(1)?;
            control.step_exact(1)?;
            assert_eq!(poses(&sim), poses(&control), "{name} at {tick}");
            assert_eq!(particles(&sim), particles(&control), "{name} at {tick}");
            let sample = bodies(&sim).next().unwrap().1;
            assert_eq!(
                sample.articulated_impact_count(),
                bodies(&control)
                    .next()
                    .unwrap()
                    .1
                    .articulated_impact_count()
            );
            if let Some(receipt) = sample.latest_articulated_impact() {
                impact = Some(receipt.clone());
                if tick >= 1 {
                    break;
                }
            }
        }
        let impact = impact.ok_or("loaded material never touched its receiver")?;
        let clock = sim.committed_update_info()?;
        let last = particles(&sim);
        drop(sim);
        assert!(open(3).is_err());
        let mut reopened = open(2)?;
        assert_eq!(
            reopened
                .world()
                .resource::<ManagedAutomaticMaterial>()
                .interval(),
            (clock.epoch, clock.iteration)
        );
        assert_eq!(particles(&reopened), last);
        assert_eq!(
            bodies(&reopened)
                .next()
                .unwrap()
                .1
                .latest_articulated_impact(),
            Some(&impact)
        );
        reopened.step_exact(1)?;
        control.step_exact(1)?;
        assert_eq!(particles(&reopened), particles(&control));
        assert_eq!(poses(&reopened), poses(&control));
    }
    Ok(())
}

#[test]
fn authored_deformable_errors_identify_the_invalid_setting_or_binding() -> Result<()> {
    let xml = include_str!("../../../../examples/multifidelity_curved_cable_guide.sdf");
    let reject = |candidate: String, reason: &str| {
        let error = cable(&candidate, None)
            .err()
            .expect("invalid scene accepted")
            .to_string();
        assert!(error.contains(reason), "{reason}: {error}");
    };
    for (setting, reason) in [
        (
            "worker_packed_replies='yes'",
            "worker_packed_replies must be true or false",
        ),
        ("worker_warm_budget_ms='slow'", "invalid warm worker budget"),
        (
            "worker_warm_budget_ms='9'",
            "worker_warm_budget_ms must be between",
        ),
        (
            "worker_warm_budget_ms='6001'",
            "worker_warm_budget_ms must be between",
        ),
        (
            "worker_transport='tcp'",
            "worker_transport must be pipe or loopback_zenoh",
        ),
        (
            "worker_processes='all'",
            "invalid material worker process count",
        ),
        ("worker_processes='0'", "worker_processes must be between"),
        ("worker_processes='5'", "worker_processes must be between"),
        (
            "worker_processes='2'",
            "worker_processes exceeds the number",
        ),
        (
            "worker_threads='many'",
            "invalid material worker thread budget",
        ),
        ("worker_threads='0'", "worker_threads must be between"),
        ("worker_threads='5'", "worker_threads must be between"),
    ] {
        reject(
            xml.replace(
                "filename=\"gz-sim-deformables-system\"",
                &format!("filename='gz-sim-deformables-system' {setting}"),
            ),
            reason,
        );
    }
    for (old, new, reason) in [
        (
            "<cable name=\"line\"",
            "<cable name=' '",
            "empty or duplicate soft body name",
        ),
        ("<cable name=\"line\"", "<cable", "missing name on <cable>"),
        (
            "<capsule link=",
            "<capsule surprise='x' link=",
            "unexpected content in <capsule>",
        ),
        (
            "<capsule link=\"default::guide::roller\"",
            "<capsule",
            "missing link on <capsule>",
        ),
        (
            "<capsule link=\"default::guide::roller\"",
            "<capsule link='unknown'",
            "unknown deformable boundary link",
        ),
        (
            "</cable>",
            "</cable><spring/>",
            "unknown deformable element",
        ),
        (
            "</cable>",
            "</cable><capsule link='default::guide::roller' coupling='one_way'/>",
            "duplicate rigid boundary link",
        ),
        (
            "</cable>",
            "</cable><plane normal='0 0 1'/>",
            "missing point on <plane>",
        ),
        (
            "</cable>",
            "</cable><plane point='0 0 0'/>",
            "missing normal on <plane>",
        ),
        (
            "<particle_visual material=\"line\"",
            "<particle_visual",
            "missing material on <particle_visual>",
        ),
        (
            "particle=\"0\" visual=",
            "particle='first' visual=",
            "invalid particle on <particle_visual>",
        ),
        (
            "visual=\"default::guide::roller::node_0\"",
            "",
            "missing visual on <particle_visual>",
        ),
        (
            "visual=\"default::guide::roller::node_0\"",
            "visual='unknown'",
            "missing particle visual",
        ),
        (
            "material=\"line\" particle=\"0\"",
            "material='foreign' particle='0'",
            "outside material",
        ),
        (
            "material=\"line\" particle=\"0\"",
            "material='line' particle='16'",
            "outside material",
        ),
    ] {
        reject(xml.replacen(old, new, 1), reason);
    }
    let mut valid = cable(xml, None)?;
    valid.step_exact(1)?;
    assert_eq!(particles(&valid).len(), 16);
    Ok(())
}
