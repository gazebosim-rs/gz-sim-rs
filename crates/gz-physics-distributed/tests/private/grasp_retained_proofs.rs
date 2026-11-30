// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::moving::worker::stdio_relay::{self, Delivery};
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fault {
    WrongPrior,
    WrongTrial,
    MissingPacket,
    SpeculativePacket,
    ChangedTrial,
    LostProof,
}
impl GraspFleetPool {
    pub(in crate::floating_tree) fn check_interrupted_prior_proofs(
        exe: &Path,
        bytes: &[u8],
        separate: impl Fn(&mut AdaptiveGraspFleetPool) -> Result<&mut Self>,
        step: impl Fn(&mut AdaptiveGraspFleetPool, u64) -> Result<()>,
    ) -> std::result::Result<(), Box<dyn Error>> {
        let dir = tempfile::tempdir()?;
        let file = dir
            .path()
            .join(crate::articulation::ledger::ADAPTIVE_GRASP_FLEET_FILE);
        fs::write(&file, bytes)?;
        let mut direct = AdaptiveGraspFleetPool::resume(exe, dir.path())?;
        let start = direct.tick();
        let model = direct.spec().assemblies[1].payload.tree.model_id;
        assert!(
            direct
                .payload_reactions(model)
                .unwrap()
                .iter()
                .any(|r| r.normal_impulse > 0.)
        );
        let mut accepted = Vec::new();
        for tick in start..start + 256 {
            step(&mut direct, tick)?;
            let contacts = direct.cross_reactions().to_vec();
            let loaded = contacts.iter().any(|r| {
                r.reaction.normal_impulse > 0. && r.reaction.warmstart_normal_impulse > 0.
            });
            accepted.push((Sha256::digest(fs::read(&file)?), contacts));
            if loaded {
                break;
            }
        }
        assert_eq!(direct.joined_at(), Some(start));
        assert!(
            accepted
                .last()
                .unwrap()
                .1
                .iter()
                .any(|r| r.reaction.warmstart_normal_impulse > 0.)
        );
        for fault in [
            Fault::WrongPrior,
            Fault::WrongTrial,
            Fault::MissingPacket,
            Fault::SpeculativePacket,
            Fault::ChangedTrial,
            Fault::LostProof,
        ] {
            let trial = tempfile::tempdir()?;
            let saved = trial.path().join(file.file_name().unwrap());
            fs::write(&saved, bytes)?;
            let mut pool = AdaptiveGraspFleetPool::resume(exe, trial.path())?;
            let member = separate(&mut pool)?;
            let spec = member.spec.assemblies[1].clone();
            let slot = member.cut.owners[1];
            let fired = Arc::new(AtomicBool::new(false));
            let observed = Arc::clone(&fired);
            let mut speculative = None;
            member.peers[usize::from(slot)].take();
            let (peer, relay) = stdio_relay::launch(
                exe,
                member.lane.flag(),
                member.lane.wire(),
                slot,
                &member.ledger.slot(slot),
                &member.spec,
                move |_, job: &Job, mut answer: Answer| {
                    if let (Job::Batch(requests), Answer::Inline(replies)) = (job, &mut answer) {
                        for ((id, req), (returned, reply)) in requests.iter().zip(replies) {
                            assert_eq!(id, returned);
                            if *id != 1 {
                                continue;
                            }
                            if let (Op::Step { .. }, Reply::Advanced(_, Piece::Coupled(snap), _)) =
                                (&req.op, &mut *reply)
                            {
                                if fault == Fault::SpeculativePacket {
                                    // Export a real portable image from the discarded next tick.
                                    speculative = TreeWorld::restore(&spec, snap)
                                        .unwrap()
                                        .member_packet(&spec, true)
                                        .unwrap();
                                    assert!(
                                        speculative.as_deref().unwrap().starts_with(b"GZFWAM01")
                                    );
                                } else if fault == Fault::ChangedTrial {
                                    snap.state.joints[0].qdot += 0.125;
                                }
                            }
                            if let (
                                Op::PriorWarm { .. },
                                Reply::PriorWarm {
                                    prior_digest,
                                    trial_digest,
                                    packet,
                                },
                            ) = (&req.op, reply)
                            {
                                assert!(!observed.swap(true, Ordering::SeqCst));
                                assert_ne!(*prior_digest, *trial_digest);
                                match fault {
                                    Fault::WrongPrior => *prior_digest = *trial_digest,
                                    Fault::WrongTrial => *trial_digest = *prior_digest,
                                    Fault::MissingPacket => *packet = None,
                                    Fault::SpeculativePacket => {
                                        assert_ne!(packet, &speculative);
                                        *packet = speculative.take();
                                    }
                                    Fault::ChangedTrial => {}
                                    Fault::LostProof => return Delivery::Close,
                                }
                            }
                        }
                    }
                    Delivery::Reply(answer)
                },
            )?;
            member.peers[usize::from(slot)] = Some(peer);
            // Packed placement can put both assemblies on the relayed owner.
            for i in 0..member.cut.owners.len() {
                if member.cut.owners[i] == slot {
                    member.restore_member(i)?;
                }
            }
            let result = step(&mut pool, start);
            relay.join().expect("grasp proof relay panicked")?;
            assert!(fired.load(Ordering::SeqCst));
            match fault {
                Fault::LostProof => {
                    result?;
                    assert!(!pool.member_timing().unwrap().reused_source_workers);
                }
                _ => {
                    let error = result.unwrap_err();
                    let message = error.to_string();
                    match fault {
                        Fault::WrongPrior | Fault::WrongTrial => assert!(
                            message.contains("did not prove both native member receipts"),
                            "{message}"
                        ),
                        Fault::MissingPacket => assert!(
                            matches!(error, ArticulationError::GraspWarmMemberUnavailable { model: m, tick, .. } if m == model && tick == start)
                        ),
                        Fault::SpeculativePacket => assert!(
                            message.contains("does not reproduce all accepted"),
                            "{message}"
                        ),
                        Fault::ChangedTrial => assert!(
                            matches!(error, ArticulationError::GraspWarmContinuationChanged { model: m, tick, .. } if m == model && tick == start)
                        ),
                        Fault::LostProof => unreachable!(),
                    }
                    assert_eq!(pool.tick(), start);
                    assert!(!pool.is_coupled());
                    assert_eq!(fs::read(&saved)?, bytes);
                    step(&mut pool, start)?;
                    assert!(pool.member_timing().unwrap().reused_source_workers);
                }
            }
            for (i, (digest, contacts)) in accepted.iter().enumerate() {
                if i != 0 {
                    step(&mut pool, start + i as u64)?;
                }
                assert_eq!(
                    pool.cross_reactions(),
                    contacts,
                    "{fault:?} tick {}",
                    pool.tick()
                );
                assert_eq!(
                    &Sha256::digest(fs::read(&saved)?),
                    digest,
                    "{fault:?} tick {}",
                    pool.tick()
                );
            }
        }
        Ok(())
    }
}
