// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! The same request envelope can be answered by a worker holding a different
//! native recipe. Both candidate receipts below were produced by a stock process.
use super::*;
use crate::protocol::{Reply, Request};
use crate::transport::Response;

enum Tape {
    Record(Vec<(Request, Reply)>),
    Replay(Box<(Request, Reply)>),
    Delivered,
}
thread_local! {
    static TAPE: RefCell<Option<Tape>> = const { RefCell::new(None) };
}

pub(in crate::transport) fn observe(request: &Request, response: Response) -> Response {
    let Response::Answer(Ok(actual)) = response else {
        return response;
    };
    TAPE.with_borrow_mut(|mode| {
        match mode {
            Some(Tape::Record(rows)) => rows.push((request.clone(), actual.clone())),
            Some(Tape::Replay(candidate)) => {
                let (prior, reply) = candidate.as_ref();
                let matches = reply.run_id == request.run_id
                    && reply.worker_id == request.worker_id
                    && reply.sequence == request.sequence
                    && std::mem::discriminant(&prior.command)
                        == std::mem::discriminant(&request.command);
                if matches {
                    assert_ne!(reply, &actual);
                    let replacement = reply.clone();
                    *mode = Some(Tape::Delivered);
                    return Response::Answer(Ok(replacement));
                }
            }
            _ => {}
        }
        Response::Answer(Ok(actual))
    })
}

fn recording(p: &mut Controller, action: Action, path: &Path) -> Result<Vec<(Request, Reply)>> {
    TAPE.with_borrow_mut(|t| *t = Some(Tape::Record(vec![])));
    let result = p.apply(action, path);
    let Some(Tape::Record(rows)) = TAPE.with_borrow_mut(Option::take) else {
        unreachable!()
    };
    result?;
    Ok(rows)
}

#[test]
#[ignore = "requires the matching native physics worker"]
fn genuine_receipts_from_a_different_loaded_mass_cannot_change_the_accepted_robot() -> Result<()> {
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    for two in [true, false] {
        let dir = tempfile::tempdir()?;
        let seed = dir.path().join("current");
        let other = dir.path().join("other");
        loaded_seed_with_mass(two, &exe, &seed, 1.)?;
        loaded_seed_with_mass(two, &exe, &other, 1.5)?;
        let session = |path: &Path| -> Result<_> {
            let mut p = Controller::reopen(two, &exe, path)?;
            p.apply(Action::Queue, path)?;
            Ok(p)
        };
        for action in [
            Action::Step,
            Action::Queue,
            Action::Twist,
            Action::Impulse,
            Action::Transfer,
            Action::ColdTransfer,
            Action::Retire,
            Action::Insert,
            Action::SupervisedStep,
            Action::ExplicitPlacement,
        ] {
            let mut actual = session(&seed)?;
            let mut rival = session(&other)?;
            let before = actual.view().to_vec();
            let original = recording(&mut actual, action, &seed)?;
            let stale = recording(&mut rival, action, &other)?;
            let accepted = actual.view().to_vec();
            actual.apply(Action::Step, &seed)?;
            let next = actual.view().to_vec();
            let mut alternatives = 0;
            let mut rejected = 0;
            for (req, reply) in stale {
                let Some((_, correct)) = original.iter().find(|(a, _)| {
                    a.worker_id == req.worker_id
                        && a.sequence == req.sequence
                        && std::mem::discriminant(&a.command)
                            == std::mem::discriminant(&req.command)
                }) else {
                    continue;
                };
                if correct == &reply {
                    continue;
                }
                alternatives += 1;
                let (slot, sequence) = (req.worker_id, req.sequence);
                let mut p = session(&seed)?;
                TAPE.with_borrow_mut(|t| *t = Some(Tape::Replay(Box::new((req, reply)))));
                let result = p.apply(action, &seed);
                assert!(matches!(
                    TAPE.with_borrow_mut(Option::take),
                    Some(Tape::Delivered)
                ));
                if action == Action::Step {
                    assert!(
                        matches!(
                            result
                                .as_ref()
                                .err()
                                .and_then(|e| e.downcast_ref::<crate::coordinator::Error>()),
                            Some(crate::coordinator::Error::Invalid(_))
                        ),
                        "accepted stale solver recipe at {slot}/{sequence}"
                    );
                }
                if result.is_err() {
                    rejected += 1;
                    assert!(
                        p.view() == before,
                        "two={two} {action:?}: rejected stale reply changed frame {slot}/{sequence}"
                    );
                    match &mut p {
                        Controller::Two(c) => c.abort_pending()?,
                        Controller::Three(p) => {
                            p.rollback_interrupted_placement()?;
                        }
                    }
                    p.apply(action, &seed)?;
                }
                assert!(
                    p.view() == accepted,
                    "two={two} {action:?}: acquired another robot's state from {slot}/{sequence}"
                );
                p.apply(Action::Step, &seed)?;
                assert!(
                    p.view() == next,
                    "two={two} {action:?}: stale reply changed following physical solve {slot}/{sequence}"
                );
            }
            if action == Action::Step {
                assert_eq!(rejected, 2, "both nonempty worker frames carry mass");
            }
            eprintln!(
                "two={two} {action:?}: {rejected}/{alternatives} differing native receipts rejected"
            );
        }
    }
    Ok(())
}
