// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Kill the real process after each acknowledged data-plane reply, including
//! unsequenced image reads, impulse previews, replacement and replay.
use super::WorkerProcess;
use crate::{
    coordinator::{Coordinator, NativeRecoveryPlan},
    physics::{Body, BodyWrench, GroundPlane, SimulationStep, fixture},
    pool::{PoolNativeRecovery, WorkerPool},
    protocol::Observation,
};
use std::{
    cell::RefCell,
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

#[derive(Default)]
struct Trace {
    counts: BTreeMap<u8, usize>,
    targets: Vec<(u8, usize)>,
    fired: usize,
}
thread_local! {
    static ACTIVE: RefCell<Option<Trace>> = const { RefCell::new(None) };
}
pub(super) fn lose_reply(slot: u8) -> bool {
    ACTIVE.with_borrow_mut(|trace| {
        let Some(t) = trace else { return false };
        let count = t.counts.entry(slot).or_default();
        *count += 1;
        let selected = t.targets.get(t.fired) == Some(&(slot, *count));
        if selected {
            t.fired += 1;
            t.counts.clear();
        }
        selected
    })
}
fn trace<T>(targets: &[(u8, usize)], run: impl FnOnce() -> T) -> (T, Trace) {
    ACTIVE.with_borrow_mut(|t| {
        assert!(
            t.replace(Trace {
                targets: targets.to_vec(),
                ..Trace::default()
            })
            .is_none()
        )
    });
    let result = run();
    let trace = ACTIVE.with_borrow_mut(Option::take).unwrap();
    assert_eq!(
        trace.fired,
        targets.len(),
        "missing process replies {targets:?}"
    );
    (result, trace)
}

const GRAVITY: [f64; 3] = [0., 0., -9.81];
const PUSH: [f64; 3] = [0.001, -0.003, 0.];
#[derive(Clone, Copy, Debug, PartialEq)]
enum Action {
    Queue,
    Twist,
    Impulse,
    Transfer,
    Insert,
    Retire,
    Step,
    Save,
    Recover,
    Compact,
    SupervisedTransfer,
    SupervisedStep,
    ColdTransfer,
    ExplicitPlacement,
}

fn loaded_bodies(mass_scale: f64) -> [Vec<Body>; 2] {
    let mut lower = fixture()[1].clone();
    lower.id = 1;
    lower.mass *= mass_scale;
    lower.friction = 0.65;
    lower.linear = [0.; 3];
    lower.position = [0., 0., 0.3];
    let mut upper = lower.clone();
    upper.id = 2;
    upper.position[2] = 1.12;
    upper.mass = 1.25 * mass_scale;
    let mut free = lower.clone();
    free.id = 3;
    free.position = [14., 0., 8.];
    [vec![lower, upper], vec![free]]
}

enum Controller {
    Two(Box<Coordinator<WorkerProcess>>),
    Three(Box<WorkerPool>),
}
impl Controller {
    fn reopen(two: bool, exe: &Path, path: &Path) -> Result<Self> {
        Ok(if two {
            Self::Two(Box::new(NativeRecoveryPlan::open(path)?.resume(exe)?))
        } else {
            Self::Three(Box::new(PoolNativeRecovery::open(path)?.resume(exe)?))
        })
    }
    fn create(two: bool, exe: &Path, mass_scale: f64) -> Result<Self> {
        let ground = Some(GroundPlane::with_friction(0., 0.6)?);
        let [left, right] = loaded_bodies(mass_scale);
        let run = 0xAC230;
        let step = SimulationStep::Ms10;
        Ok(if two {
            Self::Two(Box::new(Coordinator::new(
                run,
                [
                    WorkerProcess::spawn_with_ground(exe, run, 0, &left, step, ground)?,
                    WorkerProcess::spawn_with_ground(exe, run, 1, &right, step, ground)?,
                ],
                128,
            )?))
        } else {
            Self::Three(Box::new(WorkerPool::spawn(
                exe,
                run,
                vec![left, right, vec![]],
                step,
                ground,
                128,
            )?))
        })
    }
    fn view(&self) -> &[Observation] {
        match self {
            Self::Two(c) => &c.frame().workers,
            Self::Three(p) => &p.frame().workers,
        }
    }
    fn save(&mut self, path: &Path) -> Result<()> {
        match self {
            Self::Two(c) => c.save_native_recovery(path)?,
            Self::Three(p) => p.save_native_recovery(path)?,
        }
        Ok(())
    }
    fn repair(&mut self, w: u8) -> Result<()> {
        match self {
            Self::Two(c) => c.recover(w)?,
            Self::Three(p) => p.recover(w)?,
        }
        Ok(())
    }
    fn apply(&mut self, action: Action, file: &Path) -> Result<()> {
        let load = [BodyWrench {
            id: 2,
            force: [0.05, 0., -0.4],
            torque: [0., 0.001, 0.],
        }];
        let birth = || {
            let mut body: Body = fixture()[1].clone();
            body.id = 4;
            body.position = [32., 0., 6.];
            body
        };
        match (self, action) {
            (c, Action::Save) => c.save(file)?,
            (c, Action::Recover) => c.repair(0)?,
            (Self::Two(c), Action::Queue) => {
                c.queue_impulse(2, PUSH)?;
            }
            (Self::Three(p), Action::Queue) => {
                p.queue_impulse_in_field(2, PUSH, GRAVITY, &load)?;
            }
            (Self::Two(c), Action::Twist) => {
                c.set_velocity(3, [0.1, -0.3, 0.2], [0., 0.4, 0.])?;
            }
            (Self::Three(p), Action::Twist) => {
                p.set_velocity_in_field(3, [0.1, -0.3, 0.2], [0., 0.4, 0.], GRAVITY, &load)?;
            }
            (Self::Two(c), Action::Impulse) => {
                c.impulse_now(3, PUSH, [0., 0.03, 0.])?;
            }
            (Self::Three(p), Action::Impulse) => {
                p.apply_impulse_in_field(3, PUSH, [0., 0.03, 0.], GRAVITY, &load)?;
            }
            (Self::Two(c), Action::Insert) => {
                c.insert_body(birth())?;
            }
            (Self::Three(p), Action::Insert) => {
                p.insert_body_in_field(birth(), GRAVITY, &load)?;
            }
            (Self::Two(c), Action::Retire) => {
                c.retire(3)?;
            }
            (Self::Three(p), Action::Retire) => {
                p.retire(3)?;
            }
            (Self::Two(c), Action::Transfer) => {
                c.transfer_component(2)?;
            }
            (Self::Three(p), Action::Transfer) => {
                p.transfer_component(2, 2)?;
            }
            (Self::Two(c), Action::Compact) => {
                c.compact()?;
            }
            (Self::Three(p), Action::Compact) => {
                p.compact()?;
            }
            (Self::Two(c), Action::ColdTransfer) => {
                c.transfer(3, false)?;
            }
            (Self::Three(p), Action::ColdTransfer) => {
                p.transfer_components(&[(2, 1), (3, 2)])?;
            }
            (Self::Two(c), Action::SupervisedTransfer) => {
                c.supervised(|p| p.transfer_group(2).map(|_| ()))?;
            }
            (Self::Three(p), Action::SupervisedTransfer) => {
                p.enable_scene_supervision();
                p.transfer_component(2, 2)?;
            }
            (Self::Two(c), Action::SupervisedStep) => {
                c.supervised(|p| p.advance_islands_in_field(GRAVITY, &load).map(|_| ()))?;
            }
            (Self::Three(p), Action::SupervisedStep) => {
                p.enable_scene_supervision();
                p.advance_islands_in_field(GRAVITY, &load)?;
            }
            (Self::Two(c), Action::ExplicitPlacement) => {
                c.transfer_island(0)?;
            }
            (Self::Three(p), Action::ExplicitPlacement) => {
                use crate::pool::{PlacementMember, PlacementMove, PlacementRecord};
                p.enable_scene_supervision();
                let move_pair = PlacementMove {
                    source: 0,
                    destination: 2,
                    members: vec![
                        PlacementMember {
                            id: 1,
                            generation: 0,
                        },
                        PlacementMember {
                            id: 2,
                            generation: 0,
                        },
                    ],
                };
                let placement = PlacementRecord {
                    target_tick: p.frame().tick + 1,
                    optional_move: Some(move_pair),
                };
                p.advance_islands_with_placement(GRAVITY, &load, &placement)?;
            }
            (Self::Two(c), Action::Step) => {
                c.advance_in_field(GRAVITY, &load)?;
            }
            (Self::Three(p), Action::Step) => {
                p.advance_in_field(GRAVITY, &load)?;
            }
        }
        Ok(())
    }
}

const ACTIONS: &[Action] = &[
    Action::Queue,
    Action::Twist,
    Action::Impulse,
    Action::Insert,
    Action::Retire,
    Action::Transfer,
    Action::Step,
    Action::Save,
    Action::Recover,
    Action::Compact,
    Action::ColdTransfer,
    Action::SupervisedTransfer,
    Action::SupervisedStep,
    Action::ExplicitPlacement,
];
fn loaded_seed(two: bool, exe: &Path, seed: &Path) -> Result<()> {
    loaded_seed_with_mass(two, exe, seed, 1.0)
}
fn loaded_seed_with_mass(two: bool, exe: &Path, seed: &Path, mass_scale: f64) -> Result<()> {
    let mut live = Controller::create(two, exe, mass_scale)?;
    for _ in 0..55 {
        live.apply(Action::Step, seed)?;
    }
    assert!(
        live.view()
            .iter()
            .flat_map(|o| &o.snapshot.impulses)
            .any(|r| r.normal_impulse > 0.)
    );
    assert!(
        live.view()
            .iter()
            .flat_map(|o| &o.snapshot.supports)
            .any(|r| r.normal_impulse > 0.)
    );
    live.save(seed)?;
    Ok(())
}
fn worker_loss(error: &(dyn std::error::Error + 'static)) -> bool {
    use crate::coordinator::{Error, RecoveryError};
    match error.downcast_ref::<Error>() {
        Some(
            Error::Transport(super::TransportError::Unavailable(_))
            | Error::Offline(_)
            | Error::Restart(_),
        ) => true,
        _ => match error.downcast_ref::<RecoveryError>() {
            Some(RecoveryError::Coordinator(inner)) => worker_loss(inner),
            Some(RecoveryError::Io(inner)) => inner.kind() == std::io::ErrorKind::NotFound,
            _ => false,
        },
    }
}

#[test]
#[ignore = "requires the matching native physics worker"]
fn every_rigid_operator_reply_preserves_two_loaded_bodies_and_the_next_accepted_step() -> Result<()>
{
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    for two in [true, false] {
        let dir = tempfile::tempdir()?;
        let seed = dir.path().join("seed");
        loaded_seed(two, &exe, &seed)?;
        let pristine = fs::read(&seed)?;
        for &action in ACTIONS {
            let prepare = || -> Result<_> {
                let mut p = Controller::reopen(two, &exe, &seed)?;
                // Retain one pending physical input and one real command to replay, even after restoring a compact native seed.
                p.apply(Action::Queue, &seed)?;
                Ok(p)
            };
            let mut reference = prepare()?;
            let state = reference.view().to_vec();
            let normal = dir.path().join("captured");
            let (ok, baseline) = trace(&[], || reference.apply(action, &normal));
            ok.map_err(|e| format!("control two={two} {action:?}: {e}"))?;
            let accepted = reference.view().to_vec();
            reference.apply(Action::Step, &seed)?;
            let next = reference.view().to_vec();
            assert!(
                next.iter()
                    .flat_map(|o| &o.snapshot.impulses)
                    .any(|p| p.normal_impulse > 0.)
            );
            drop(reference);
            assert!(!baseline.counts.is_empty(), "{action:?}");
            eprintln!("two={two} {action:?}: {:?}", baseline.counts);
            let trial = |targets: &[(u8, usize)]| -> Result<BTreeMap<u8, usize>> {
                let mut p = prepare()?;
                let sub = tempfile::tempdir_in(dir.path())?;
                let output = sub.path().join("captured");
                let (result, seen) = trace(targets, || p.apply(action, &output));
                if let Err(error) = result {
                    assert!(
                        worker_loss(error.as_ref()),
                        "two={two} {action:?} {targets:?} unexpected error {error}"
                    );
                    assert_eq!(
                        p.view(),
                        &state,
                        "two={two} {action:?} {targets:?}: {error}"
                    );
                    assert!(!output.try_exists()?);
                    // A rejected command can have completed on more than one peer.
                    // Fence the interrupted endpoints, then retry from the accepted frame.
                    for &slot in &targets
                        .iter()
                        .map(|t| t.0)
                        .collect::<std::collections::BTreeSet<_>>()
                    {
                        p.repair(slot)?;
                    }
                    p.apply(action, &output)?;
                }
                assert_eq!(p.view(), &accepted, "two={two} {action:?} {targets:?}");
                if action == Action::Save {
                    assert_eq!(fs::read(&output)?, fs::read(&normal)?);
                    p = Controller::reopen(two, &exe, &output)?;
                }
                p.apply(Action::Step, &seed)?;
                assert_eq!(
                    p.view(),
                    &next,
                    "next frame two={two} {action:?} {targets:?}"
                );
                assert_eq!(fs::read(&seed)?, pristine);
                Ok(seen.counts)
            };
            let start = baseline.counts.keys().next().copied().unwrap();
            let mut doubled = 0;
            for (slot, count) in baseline.counts {
                for index in 1..=count {
                    let first = (slot, index);
                    let after = trial(&[first])?;
                    if slot == start
                        && index == 1
                        && matches!(
                            action,
                            Action::SupervisedTransfer
                                | Action::SupervisedStep
                                | Action::ExplicitPlacement
                        )
                    {
                        for (peer, n) in after {
                            for k in 1..=n {
                                trial(&[first, (peer, k)])?;
                                doubled += 1;
                            }
                        }
                    }
                }
            }
            if doubled > 0 {
                eprintln!("two={two} {action:?}: {doubled} recovery interruptions");
            }
        }
    }
    Ok(())
}

#[test]
#[ignore = "requires the matching native physics worker"]
fn losing_the_worker_deployment_keeps_loaded_edits_and_checkpoints_retryable() -> Result<()> {
    use std::os::unix::fs::symlink;
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    for two in [true, false] {
        let dir = tempfile::tempdir()?;
        let seed = dir.path().join("loaded");
        loaded_seed(two, &exe, &seed)?;
        let pristine = fs::read(&seed)?;
        for &action in ACTIONS {
            let run = tempfile::tempdir_in(dir.path())?;
            let deployed = run.path().join("physics_worker");
            symlink(&exe, &deployed)?;
            let mut p = Controller::reopen(two, &deployed, &seed)?;
            let mut control = Controller::reopen(two, &exe, &seed)?;
            let output = run.path().join("cut");
            let expected = run.path().join("expected");
            p.apply(Action::Queue, &output)?;
            control.apply(Action::Queue, &expected)?;
            let before = p.view().to_vec();

            // The old peer is alive until recovery fences it. The subsequent exec
            // must fail even when the test is run as root.
            fs::remove_file(&deployed)?;
            let unavailable = p.repair(0).unwrap_err();
            assert!(
                matches!(unavailable.downcast_ref::<crate::coordinator::Error>(),Some(crate::coordinator::Error::Restart(e)) if e.kind()==std::io::ErrorKind::NotFound)
            );
            let error = p
                .apply(action, &output)
                .expect_err("mutated with an unfenced deployment");
            assert!(worker_loss(error.as_ref()), "two={two} {action:?}: {error}");
            assert_eq!(p.view(), before);
            assert_eq!(fs::read(&seed)?, pristine);
            assert!(!output.try_exists()?);
            symlink(&exe, &deployed)?;
            p.repair(0)?;
            p.apply(action, &output)?;
            control.apply(action, &expected)?;
            assert_eq!(p.view(), control.view(), "retry two={two} {action:?}");
            if action == Action::Save {
                assert_eq!(fs::read(&output)?, fs::read(&expected)?);
                p = Controller::reopen(two, &deployed, &output)?;
            }
            p.apply(Action::Step, &output)?;
            control.apply(Action::Step, &expected)?;
            assert_eq!(
                p.view(),
                control.view(),
                "next loaded interval two={two} {action:?}"
            );
        }
    }
    Ok(())
}

#[path = "rigid_receipts.rs"]
pub(super) mod receipts;

#[test]
#[ignore = "requires the matching native physics worker"]
fn interrupted_portable_replay_preserves_the_loaded_stack_and_queued_input() -> Result<()> {
    use crate::coordinator::RecoveryPlan;

    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let dir = tempfile::tempdir()?;
    let file = dir.path().join("portable-stack.gzrec");
    let seeds = loaded_bodies(1.);
    let ground = Some(GroundPlane::with_friction(0., 0.6)?);
    let run = 0xAD234;
    let peers = [
        WorkerProcess::spawn_with_ground(&exe, run, 0, &seeds[0], SimulationStep::Ms10, ground)?,
        WorkerProcess::spawn_with_ground(&exe, run, 1, &seeds[1], SimulationStep::Ms10, ground)?,
    ];
    let mut live = Coordinator::new_recorded(run, peers, 512)?;
    for _ in 0..55 {
        live.advance_in_field(GRAVITY, &[])?;
    }
    assert!(
        live.frame()
            .workers
            .iter()
            .flat_map(|w| &w.snapshot.impulses)
            .any(|j| j.normal_impulse > 0.)
    );
    let loaded = dir.path().join("before-edits.gzrec");
    live.save_recovery(&loaded)?;
    let reopen = |path: &Path| {
        RecoveryPlan::open(path)?.resume_with_ground(|run, owner, bodies, step, ground| {
            WorkerProcess::spawn_with_ground(&exe, run, owner, bodies, step, ground)
        })
    };
    let (restored, prefix) = trace(&[], || reopen(&loaded));
    assert_eq!(restored?.frame(), live.frame());

    let mut live = Controller::Two(Box::new(live));
    for action in [
        Action::Twist,
        Action::Impulse,
        Action::Insert,
        Action::ColdTransfer,
        Action::Transfer,
        Action::Retire,
        Action::Step,
        Action::Compact,
        Action::Queue,
    ] {
        live.apply(action, &file)?;
    }
    let Controller::Two(mut live) = live else {
        unreachable!()
    };
    live.save_recovery(&file)?;
    let sealed = fs::read(&file)?;
    let accepted = live.frame().clone();
    let next = live.advance_in_field(GRAVITY, &[])?.clone();
    let (restored, full) = trace(&[], || reopen(&file));
    assert_eq!(restored?.frame(), &accepted);
    let mut refused = 0;
    // Each lost acknowledgement belongs to the edited suffix, after replay has
    // already reproduced the warmed contacts on the original two processes.
    for (slot, count) in full.counts {
        for index in prefix.counts[&slot] + 1..=count {
            let (result, _) = trace(&[(slot, index)], || reopen(&file));
            match result {
                Ok(mut completed) => {
                    assert_eq!(completed.frame(), &accepted);
                    assert_eq!(completed.advance_in_field(GRAVITY, &[])?, &next);
                }
                Err(error) => {
                    assert!(
                        worker_loss(&error),
                        "unexpected portable replay error at {slot}/{index}: {error}"
                    );
                    refused += 1;
                }
            }
        }
    }
    assert!(refused > 0, "no interrupted rebuild was refused");
    eprintln!("portable replay refused {refused} interrupted reconstructions");
    assert_eq!(fs::read(&file)?, sealed);
    let mut rebuilt = reopen(&file)?;
    assert_eq!(rebuilt.frame(), &accepted);
    assert_eq!(rebuilt.advance_in_field(GRAVITY, &[])?, &next);
    Ok(())
}
