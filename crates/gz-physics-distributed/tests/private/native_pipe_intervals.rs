// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Lose an already computed native reply, at each frame of a real operator command.
use super::{WorkerTransport, read_frame, write_frame};
use crate::{
    articulation::ArticulationError,
    floating_tree::*,
    grounded_robot::{GroundedRobotPool, RobotGraphEncoding},
    moving::MovingPool,
    multi_sphere::MultiSpherePool,
};
use gz_physics::JointVelocityMotor;
use std::{
    cell::RefCell,
    collections::BTreeMap,
    error::Error,
    fs, io,
    os::fd::OwnedFd,
    path::{Path, PathBuf},
    process::Child,
    sync::{Arc, Mutex},
};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
type Native<T> = std::result::Result<T, ArticulationError>;

#[derive(Default)]
struct Trace {
    active: bool,
    targets: Vec<(u8, usize)>,
    replies: BTreeMap<u8, usize>,
    fired: usize,
    block_publication: Option<PathBuf>,
}
impl Trace {
    fn reply(&mut self, slot: u8, admitted_after: usize) -> bool {
        // A sibling may finish its original in-flight operation after the chosen
        // loss. Only freshly opened peers belong to the recovery campaign.
        if !self.active || admitted_after < self.fired {
            return false;
        }
        if let Some(path) = self.block_publication.take() {
            fs::create_dir(path).unwrap();
        }
        let count = self.replies.entry(slot).or_default();
        *count += 1;
        let close = self.targets.get(self.fired) == Some(&(slot, *count));
        if close {
            self.fired += 1;
            self.replies.clear();
        }
        close
    }
}
struct Observer {
    trace: Arc<Mutex<Trace>>,
    relays: Vec<std::thread::JoinHandle<io::Result<()>>>,
}
thread_local! {
    static OBSERVER: RefCell<Option<Observer>> = const { RefCell::new(None) };
}
struct Observe;
impl Observe {
    fn start(trace: &Arc<Mutex<Trace>>) -> Self {
        OBSERVER.with_borrow_mut(|value| {
            assert!(
                value
                    .replace(Observer {
                        trace: Arc::clone(trace),
                        relays: Vec::new(),
                    })
                    .is_none()
            )
        });
        Self
    }
}
impl Drop for Observe {
    fn drop(&mut self) {
        let observer = OBSERVER.with_borrow_mut(Option::take).unwrap();
        for relay in observer.relays {
            if let Err(err) = relay.join().expect("native relay panicked") {
                assert!(
                    matches!(
                        err.kind(),
                        io::ErrorKind::BrokenPipe
                            | io::ErrorKind::UnexpectedEof
                            | io::ErrorKind::ConnectionReset
                    ),
                    "native relay: {err}"
                );
            }
        }
    }
}

/// Only this test's owner thread installs an observer. The stock solver still holds
/// the real lease, receives each original request and computes the full response.
pub(super) fn attach(child: &mut Child, slot: u8, transport: WorkerTransport) {
    let Some(trace) = OBSERVER.with_borrow(|o| o.as_ref().map(|o| Arc::clone(&o.trace))) else {
        return;
    };
    assert_eq!(transport, WorkerTransport::Pipe);
    let (mut downstream, tx) = io::pipe().unwrap();
    let (rx, mut upstream) = io::pipe().unwrap();
    let mut to_native = child.stdin.replace(OwnedFd::from(tx).into()).unwrap();
    let mut from_native = child.stdout.replace(OwnedFd::from(rx).into()).unwrap();
    let admitted_after = trace.lock().unwrap().fired;
    let relay = std::thread::spawn(move || -> io::Result<()> {
        loop {
            let request = read_frame(&mut downstream)?;
            write_frame(&mut to_native, &request)?;
            let receipt = read_frame(&mut from_native)?;
            if trace.lock().unwrap().reply(slot, admitted_after) {
                break;
            }
            write_frame(&mut upstream, &receipt)?;
        }
        Ok(())
    });
    OBSERVER.with_borrow_mut(|o| o.as_mut().unwrap().relays.push(relay));
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Action {
    Open,
    Queue,
    Motor,
    Step,
    Move,
    Reset,
    Replace,
}
const BASIC: &[Action] = &[
    Action::Open,
    Action::Queue,
    Action::Step,
    Action::Move,
    Action::Reset,
    Action::Replace,
];
const GRASP: &[Action] = &[
    Action::Open,
    Action::Queue,
    Action::Motor,
    Action::Step,
    Action::Move,
    Action::Reset,
    Action::Replace,
];

fn lost_pipe(error: &ArticulationError) -> bool {
    match error {
        ArticulationError::Io(err) => matches!(
            err.kind(),
            io::ErrorKind::BrokenPipe
                | io::ErrorKind::UnexpectedEof
                | io::ErrorKind::ConnectionReset
        ),
        ArticulationError::MultiSphereRecovery {
            operation,
            recovery,
        } => lost_pipe(operation) && lost_pipe(recovery),
        _ => false,
    }
}

/// Lose each preparation reply before the first durable cut, then retry creation
/// in the very same directory, proving the failed owner released its lease.
fn fresh<P>(
    archive: &str,
    create: impl Fn(&Path) -> Native<P>,
    step: impl Fn(&mut P) -> Native<()>,
) -> Result<()> {
    let control = tempfile::tempdir()?;
    let mut real = create(control.path())?;
    let cold = fs::read(control.path().join(archive))?;
    step(&mut real)?;
    let next = fs::read(control.path().join(archive))?;
    let trial = |targets: &[(u8, usize)], block_write: bool| -> Result<BTreeMap<u8, usize>> {
        let dir = tempfile::tempdir()?;
        let file = dir.path().join(archive);
        let pending = dir.path().join("barrier.pending.gzhinge");
        let trace = Arc::new(Mutex::new(Trace {
            active: true,
            targets: targets.to_vec(),
            block_publication: block_write.then(|| pending.clone()),
            ..Trace::default()
        }));
        let observing = Observe::start(&trace);
        let result = create(dir.path()).map(drop);
        drop(observing);
        let trace = trace.lock().unwrap();
        assert_eq!(trace.fired, targets.len());
        if block_write || !targets.is_empty() {
            let error = result.expect_err("failed preparation published an initial cut");
            if block_write {
                assert!(
                    matches!(&error, ArticulationError::Io(e) | ArticulationError::Publication(e) if e.kind() == io::ErrorKind::AlreadyExists),
                    "{archive} fresh: {error}"
                );
                fs::remove_dir(pending)?;
            } else {
                assert!(lost_pipe(&error), "{archive} fresh {targets:?}: {error}");
            }
            assert!(
                !file.try_exists()?,
                "{archive} published a partial initial cut"
            );
            let mut retry = create(dir.path())?;
            assert_eq!(fs::read(&file)?, cold);
            step(&mut retry)?;
            assert_eq!(fs::read(file)?, next);
        } else {
            result?;
            assert_eq!(fs::read(file)?, cold);
        }
        Ok(trace.replies.clone())
    };
    let replies = trial(&[], false)?;
    assert!(!replies.is_empty());
    for (slot, count) in replies {
        for index in 1..=count {
            trial(&[(slot, index)], false)?;
        }
    }
    trial(&[], true)?;
    Ok(())
}

fn exercise<P>(
    archive: &str,
    dir: &Path,
    actions: &[Action],
    open: impl Fn(&Path) -> Native<P>,
    apply: impl Fn(&mut P, Action) -> Native<()>,
) -> Result<()> {
    let seed = fs::read(dir.join(archive))?;
    let mut trials = 0;
    let mut recovery_trials = 0;
    for &action in actions {
        let control = tempfile::tempdir()?;
        let control_cut = control.path().join(archive);
        fs::write(&control_cut, &seed)?;
        let mut reference = open(control.path())?;
        apply(&mut reference, action)?;
        let after = fs::read(&control_cut)?;
        apply(&mut reference, Action::Step)?;
        let next = fs::read(&control_cut)?;
        drop(reference);

        // All of these controllers use an exclusive pending pathname. Occupy it
        // after admission so a real native command completes but its file cannot commit.
        if after != seed {
            let disk = tempfile::tempdir()?;
            let cut = disk.path().join(archive);
            fs::write(&cut, &seed)?;
            let mut p = open(disk.path())?;
            let pending = disk.path().join("barrier.pending.gzhinge");
            fs::create_dir(&pending)?;
            let err = apply(&mut p, action).expect_err("published over occupied pending path");
            assert!(
                matches!(&err, ArticulationError::Publication(e) if e.kind() == io::ErrorKind::AlreadyExists),
                "{archive} {action:?}: {err}"
            );
            assert_eq!(fs::read(&cut)?, seed);
            drop(p);
            fs::remove_dir(&pending)?;
            let mut resumed = open(disk.path())?;
            apply(&mut resumed, action)?;
            assert_eq!(fs::read(&cut)?, after);
            apply(&mut resumed, Action::Step)?;
            assert_eq!(fs::read(cut)?, next);
        }

        let trial = |targets: &[(u8, usize)]| -> Result<BTreeMap<u8, usize>> {
            let d = tempfile::tempdir()?;
            let cut = d.path().join(archive);
            fs::write(&cut, &seed)?;
            let trace = Arc::new(Mutex::new(Trace {
                active: action == Action::Open,
                targets: targets.to_vec(),
                ..Trace::default()
            }));
            let observing = Observe::start(&trace);
            let result = open(d.path()).and_then(|mut pool| {
                trace.lock().unwrap().active = true;
                apply(&mut pool, action)
            });
            drop(observing);
            let trace = trace.lock().unwrap();
            assert_eq!(
                trace.fired,
                targets.len(),
                "{archive} {action:?} {targets:?}"
            );
            if let Err(error) = result {
                assert!(
                    !targets.is_empty() && lost_pipe(&error),
                    "{archive} {action:?} {targets:?} {error}"
                );
                assert_eq!(
                    fs::read(&cut)?,
                    seed,
                    "{archive} altered the rejected {action:?}"
                );
                let mut retry = open(d.path())?;
                apply(&mut retry, action)?;
            }
            assert_eq!(fs::read(&cut)?, after, "{archive} {action:?} {targets:?}");
            let mut recovered = open(d.path())?;
            apply(&mut recovered, Action::Step)?;
            assert_eq!(
                fs::read(cut)?,
                next,
                "{archive} next native step after {action:?} {targets:?}"
            );
            Ok(trace.replies.clone())
        };
        let baseline = trial(&[])?;
        let first_slot = baseline.keys().next().copied();
        for (slot, count) in baseline {
            for index in 1..=count {
                let first = (slot, index);
                let during_recovery = trial(&[first])?;
                trials += 1;
                // Use the first lost receipt to enter recovery, then cut the replacement
                // worker at each distinct reply it produced. Also cover retry after commit.
                if Some(slot) == first_slot && index == 1 {
                    for (replacement, replies) in during_recovery {
                        for ordinal in 1..=replies {
                            trial(&[first, (replacement, ordinal)])?;
                            recovery_trials += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(trials >= actions.len(), "{archive}: {trials}");
    eprintln!(
        "{archive}: {trials} interrupted replies and {recovery_trials} interrupted recoveries; all next cuts matched"
    );
    Ok(())
}

#[test]
#[ignore = "requires the matching native physics worker"]
fn each_lost_native_reply_keeps_one_accepted_physical_interval() -> Result<()> {
    use gz_sim_scene::distributed_hinge::distributed_grasp_fleet_specs;
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let convert = |value| serde_json::from_value(value);
    let fleet = GraspFleetSpec {
        assemblies: convert(serde_json::to_value(distributed_grasp_fleet_specs(
            include_str!("../../../../examples/distributed_grasp_fleet.sdf"),
            "fleet.sdf",
            "default",
        )?)?)?,
    };
    let grasp = &fleet.assemblies[0];
    let joint = grasp.payload.tree.joints[0].joint_id;
    let model = grasp.payload.tree.model_id;
    let motor = Some(JointVelocityMotor {
        target_velocity: -0.65,
        max_force: 1.25,
    });
    macro_rules! grasp_case {
        ($ty:ty, $archive:literal, $create:expr, $transfer:expr) => {{
            let source = tempfile::tempdir()?;
            fresh($archive, $create, |p: &mut $ty| p.advance())?;
            let mut p = ($create)(source.path())?;
            p.advance()?;
            p.queue_effort(joint, 0.01875)?;
            drop(p);
            exercise(
                $archive,
                source.path(),
                GRASP,
                |d| <$ty>::resume(&exe, d),
                |p, a| match a {
                    Action::Open => Ok(()),
                    Action::Queue => p.queue_effort(joint, -0.03125),
                    Action::Step => p.advance(),
                    Action::Motor => p.set_velocity_motor(joint, motor),
                    Action::Move => ($transfer)(p),
                    Action::Reset => p.reset(),
                    Action::Replace => p.replace_worker(0),
                },
            )?;
        }};
    }
    grasp_case!(
        GraspTreePool,
        "barrier.gzgrasptree",
        |d| GraspTreePool::create(&exe, d, 3, grasp.clone()),
        |p: &mut GraspTreePool| p.transfer(2)
    );
    grasp_case!(
        SplitGraspPool,
        "barrier.gzsplitgrasp",
        |d| SplitGraspPool::create(&exe, d, 3, grasp.clone(), GraspPlacement::KeepTogether),
        |p: &mut SplitGraspPool| p.transfer(2)
    );
    grasp_case!(
        GraspFleetPool,
        "barrier.gzgraspfleet",
        |d| GraspFleetPool::create(&exe, d, 3, fleet.clone(), GraspFleetPlacement::RoundRobin),
        |p: &mut GraspFleetPool| p.transfer(model, 2)
    );
    grasp_case!(
        CoupledGraspFleetPool,
        "barrier.gzgraspcluster",
        |d| CoupledGraspFleetPool::create(&exe, d, 3, fleet.clone()),
        |p: &mut CoupledGraspFleetPool| p.transfer(2)
    );
    grasp_case!(
        AdaptiveGraspFleetPool,
        "barrier.gzadaptivegraspfleet",
        |d| AdaptiveGraspFleetPool::create(&exe, d, 3, fleet.clone()),
        |p: &mut AdaptiveGraspFleetPool| p.transfer(model, 2)
    );
    let moving_cut = tempfile::tempdir()?;
    fs::write(
        moving_cut.path().join("barrier.gzmoving"),
        include_bytes!("../fixtures/moving-hinge-v1/loaded-205.gzmoving"),
    )?;
    let moving = MovingPool::resume(&exe, moving_cut.path())?;
    assert!(
        moving
            .observation()
            .reactions
            .iter()
            .any(|reaction| reaction.normal_impulse > 0.)
    );
    let spec = *moving.spec();
    let width = moving.width();
    fresh(
        "barrier.gzmoving",
        |dir| MovingPool::create(&exe, dir, width, spec),
        MovingPool::advance,
    )?;
    let hinge = moving.observation().hinge.joint_id;
    drop(moving);
    exercise(
        "barrier.gzmoving",
        moving_cut.path(),
        BASIC,
        |d| MovingPool::resume(&exe, d),
        |p, a| match a {
            Action::Open => Ok(()),
            Action::Queue => p.queue_effort(hinge, -0.03125),
            Action::Step => p.advance(),
            Action::Move => p.transfer((p.owners()[0] + 1) % p.width()),
            Action::Reset => p.reset(),
            Action::Replace => p.replace_worker(p.owners()[0]),
            Action::Motor => unreachable!(),
        },
    )?;
    let pair_cut = tempfile::tempdir()?;
    fs::write(
        pair_cut.path().join("barrier.gzmultisphere"),
        include_bytes!("../fixtures/pair-warm-v1-tick-1292.gzmultisphere"),
    )?;
    let pair = MultiSpherePool::resume(&exe, pair_cut.path())?;
    let spec = *pair.spec();
    let width = pair.width();
    fresh(
        "barrier.gzmultisphere",
        |dir| MultiSpherePool::create(&exe, dir, width, spec),
        MultiSpherePool::advance,
    )?;
    let hinge = pair.observation().hinge.joint_id;
    assert!(pair.observation().sphere_reaction.normal_impulse > 0.);
    drop(pair);
    exercise(
        "barrier.gzmultisphere",
        pair_cut.path(),
        BASIC,
        |d| MultiSpherePool::resume(&exe, d),
        |p, a| match a {
            Action::Open => Ok(()),
            Action::Queue => p.queue_effort(hinge, -0.03125),
            Action::Step => p.advance(),
            Action::Move => p.transfer((p.owners()[0] + 1) % p.width()),
            Action::Reset => p.reset(),
            Action::Replace => p.replace_worker(p.owners()[1]),
            Action::Motor => unreachable!(),
        },
    )?;
    for encoding in [RobotGraphEncoding::FullPages, RobotGraphEncoding::Packed] {
        let source = tempfile::tempdir()?;
        let cut = lz4_flex::decompress_size_prepended(include_bytes!(
            "../fixtures/grounded-feedback/standing-passive.gzgroundedrobot.lz4"
        ))?;
        fs::write(source.path().join("barrier.gzgroundedrobot"), cut)?;
        let mut pool = GroundedRobotPool::resume_with_encoding(&exe, source.path(), encoding)?;
        assert!(
            pool.ground_reactions()
                .iter()
                .any(|reaction| reaction.normal_impulse > 0.)
        );
        let spec = pool.spec().clone();
        fresh(
            "barrier.gzgroundedrobot",
            |dir| GroundedRobotPool::create_with_encoding(&exe, dir, 2, spec.clone(), encoding),
            GroundedRobotPool::advance,
        )?;
        let joint = pool.spec().joints[0].joint_id;
        pool.queue_effort(joint, 0.01875)?;
        drop(pool);
        exercise(
            "barrier.gzgroundedrobot",
            source.path(),
            &[
                Action::Open,
                Action::Queue,
                Action::Step,
                Action::Move,
                Action::Reset,
            ],
            |d| GroundedRobotPool::resume_with_encoding(&exe, d, encoding),
            |pool, a| match a {
                Action::Open => Ok(()),
                Action::Queue => pool.queue_effort(joint, -0.03125),
                Action::Step => pool.advance(),
                Action::Move => pool.transfer((pool.owner() + 1) % pool.width()),
                Action::Reset => pool.reset(),
                _ => unreachable!(),
            },
        )?;
    }
    Ok(())
}

/// Return the real checkpoint immediately before the first load-bearing interval.
fn preceding_impact(
    dir: &Path,
    archive: &str,
    mut advance_to_load: impl FnMut() -> Native<bool>,
) -> Result<Vec<u8>> {
    for _ in 0..256 {
        let before = fs::read(dir.join(archive))?;
        if advance_to_load()? {
            return Ok(before);
        }
    }
    Err("the authored material never received an impulse".into())
}

const MATERIAL: &[Action] = &[Action::Open, Action::Step, Action::Move, Action::Reset];

fn automatic_impact<S: AutomaticConstruction>(
    exe: &Path,
    spec: S,
    cold: gz_physics_xpbd::SoftBody,
) -> Result<()> {
    let source = tempfile::tempdir()?;
    fresh(
        S::FILE,
        |dir| AutomaticPool::create(exe, dir, 2, spec.clone(), cold.clone()),
        AutomaticPool::advance,
    )?;
    let mut seed = AutomaticPool::create(exe, source.path(), 2, spec, cold.clone())?;
    let before = preceding_impact(source.path(), S::FILE, || {
        seed.advance()?;
        Ok(seed.last_impact().is_some_and(|impact| {
            impact
                .contact
                .loads
                .iter()
                .any(|load| load.on_link != [0.; 3])
        }))
    })?;
    drop(seed);
    fs::write(source.path().join(S::FILE), before)?;
    exercise(
        S::FILE,
        source.path(),
        MATERIAL,
        |dir| AutomaticPool::<S>::resume(exe, dir, cold.clone()),
        |p, a| match a {
            Action::Open => Ok(()),
            Action::Step => p.advance(),
            Action::Move => p.transfer(1 - p.owner()),
            Action::Reset => p.reset(),
            _ => unreachable!(),
        },
    )
}

#[test]
#[ignore = "requires the matching native physics worker"]
fn each_lost_native_reply_at_a_material_impact_keeps_one_accepted_impulse() -> Result<()> {
    use gz_sim_scene::deformable::articulated_impact::{
        distributed_automatic_material_contact_tree_spec, distributed_material_contact_tree_spec,
        distributed_rotor_material_contact_spec,
    };
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let authored = distributed_material_contact_tree_spec(
        include_str!("../../../../examples/articulated_material_cable_impact.sdf"),
        "impact.sdf",
        "default",
    )?;
    let step_ns = authored.step.as_nanos();
    let spec = ArticulatedMaterialSpec {
        tree: ContactTreeSpec {
            tree: serde_json::from_value(serde_json::to_value(authored.tree)?)?,
            limits: serde_json::from_value(serde_json::to_value(authored.limits)?)?,
        },
        material_name: authored.material_name,
        barriers: authored
            .barriers
            .into_iter()
            .map(|b| MaterialImpactBarrier {
                tick: (b.time.as_nanos() / step_ns) as u64,
                links: b.links,
                restitution: b.restitution,
            })
            .collect(),
    };
    let cold = authored.material;
    let archive = "barrier.gzmaterialtree";
    let source = tempfile::tempdir()?;
    fresh(
        archive,
        |dir| ArticulatedMaterialPool::create(&exe, dir, 2, spec.clone(), cold.clone()),
        ArticulatedMaterialPool::advance,
    )?;
    let mut seed = ArticulatedMaterialPool::create(&exe, source.path(), 2, spec, cold.clone())?;
    let before = preceding_impact(source.path(), archive, || {
        seed.advance()?;
        Ok(seed
            .last_impact()
            .is_some_and(|impact| impact.loads.iter().any(|load| load.on_link != [0.; 3])))
    })?;
    drop(seed);
    fs::write(source.path().join(archive), before)?;
    exercise(
        archive,
        source.path(),
        MATERIAL,
        |dir| ArticulatedMaterialPool::resume(&exe, dir, cold.clone()),
        |p, a| match a {
            Action::Open => Ok(()),
            Action::Step => p.advance(),
            Action::Move => p.transfer(1 - p.owner()),
            Action::Reset => p.reset(),
            _ => unreachable!(),
        },
    )?;
    let tree = distributed_automatic_material_contact_tree_spec(
        include_str!("../../../../examples/articulated_transient_cable.sdf"),
        "cable.sdf",
        "default",
    )?;
    automatic_impact(
        &exe,
        AutomaticMaterialSpec {
            tree: ContactTreeSpec {
                tree: serde_json::from_value(serde_json::to_value(tree.tree)?)?,
                limits: serde_json::from_value(serde_json::to_value(tree.limits)?)?,
            },
            material_name: tree.material_name,
            step_ns: tree.step.as_nanos() as u64,
            links: tree.links,
            restitution: tree.restitution,
        },
        tree.material,
    )?;
    let rotor = distributed_rotor_material_contact_spec(
        include_str!("../../../../examples/rotating_pad_cable.sdf"),
        "rotor.sdf",
        "default",
    )?;
    automatic_impact(
        &exe,
        AutomaticRotorMaterialSpec {
            pad: serde_json::from_value(serde_json::to_value(rotor.pad)?)?,
            material_name: rotor.material_name,
            step_ns: rotor.step.as_nanos() as u64,
            restitution: rotor.restitution,
        },
        rotor.material,
    )
}
