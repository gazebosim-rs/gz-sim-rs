// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{
    physics::{StepField, fixture},
    protocol::{Outcome, WarmTicket},
};

fn request(sequence: u64, command: WorkerCommand) -> Request {
    Request {
        run_id: 71,
        worker_id: 0,
        sequence,
        command,
    }
}

fn field_step(sequence: u64, tick: u64) -> Request {
    request(
        sequence,
        WorkerCommand::StepInField {
            tick,
            field: StepField {
                gravity: [0., 0., -9.81],
                wrenches: vec![],
            },
        },
    )
}

fn loaded() -> Worker {
    let mut body = fixture()[1].clone();
    body.position = [0., 0., body.size[2] / 2.];
    body.linear = [0.; 3];
    body.friction = 0.7;
    let mut w = Worker::new(
        71,
        0,
        Snapshot {
            bodies: vec![body],
            ground: Some(GroundPlane::with_friction(0., 0.7).unwrap()),
            ..Default::default()
        },
    )
    .unwrap();
    for tick in 0..5 {
        w.handle(field_step(tick + 1, tick)).unwrap();
    }
    assert!(
        w.ground_contact_patches()
            .iter()
            .flat_map(|p| &p.points)
            .any(|p| p.normal_impulse > 0.)
    );
    w
}

#[test]
fn same_sequence_requires_the_requested_barrier_and_negotiated_receipt() {
    let mut live = loaded();
    let queued = request(
        6,
        WorkerCommand::QueueImpulse {
            tick: 5,
            id: 2,
            impulse: [0.02, 0., 0.],
        },
    );
    let mut stale = live.handle(queued).unwrap();
    let image = live.recovery_image(6, 5).unwrap();
    let advance = field_step(7, 5);
    let expected = live.handle(advance.clone()).unwrap();
    let mut restored = Worker::from_trusted_image(71, 0, &image).unwrap();
    assert_eq!(restored.handle(advance.clone()).unwrap(), expected);
    assert_eq!(
        restored.ground_contact_patches(),
        live.ground_contact_patches()
    );

    stale.sequence = advance.sequence;
    let stale_json = encode(&Response::Answer(Ok(stale))).unwrap();
    let Outcome::State(committed) = &expected.outcome else {
        panic!("missing native step receipt")
    };
    let wrong_phase = Reply {
        outcome: Outcome::WarmActivated(committed.clone()),
        ..expected.clone()
    };
    let packed = observation::encode(&expected).unwrap().unwrap();
    let valid_json = encode(&Response::Answer(Ok(expected.clone()))).unwrap();
    let (mut peer, task) = scripted_peer(|_| {
        vec![
            (ReplyAction::Answer(stale_json), false),
            (
                ReplyAction::Answer(observation::encode(&wrong_phase).unwrap().unwrap()),
                false,
            ),
            (ReplyAction::Answer(packed), false),
            (ReplyAction::Answer(valid_json), true),
        ]
    });
    assert!(
        matches!(peer.request(&advance), Err(TransportError::Wire(_))),
        "accepted previous barrier"
    );
    assert!(
        matches!(peer.request(&advance), Err(TransportError::Wire(_))),
        "accepted activation instead of step"
    );
    peer.set_packed_observations(false);
    assert!(
        matches!(peer.request(&advance), Err(TransportError::Wire(_))),
        "accepted unnegotiated encoding"
    );
    assert_eq!(peer.request(&advance).unwrap(), expected);
    task.join().unwrap();
}

#[test]
fn packed_warm_export_is_bound_to_the_requested_native_solver_and_ticket() {
    let mut live = loaded();
    let ticket = WarmTicket {
        run_id: 71,
        serial: 1,
        source: 0,
        destination: 1,
        tick: 5,
        ids: vec![2],
        generations: vec![1],
    };
    let export = request(
        6,
        WorkerCommand::ExportSolver {
            ticket: ticket.clone(),
        },
    );
    let image = live.recovery_image(5, 5).unwrap();
    let mut other = Worker::from_trusted_image(71, 0, &image).unwrap();
    let mut wrong = other
        .handle(request(
            6,
            WorkerCommand::ExportSolver {
                ticket: WarmTicket {
                    serial: 2,
                    ..ticket
                },
            },
        ))
        .unwrap();
    let expected = live.handle(export.clone()).unwrap();
    let mut copy = expected.clone();
    let good = handoff::encode_reply(&mut copy).unwrap().unwrap();
    let different_ticket = handoff::encode_reply(&mut wrong).unwrap().unwrap();
    let Outcome::WarmExported(transfer) = &mut copy.outcome else {
        panic!("missing transfer")
    };
    transfer.receipt = transfer.receipt.prepared();
    let different_phase = handoff::encode_reply(&mut copy).unwrap().unwrap();
    let (mut peer, task) = scripted_peer(|_| {
        vec![
            (ReplyAction::Answer(good.clone()), false),
            (ReplyAction::Answer(different_ticket), false),
            (ReplyAction::Answer(different_phase), false),
            (ReplyAction::Answer(good), true),
        ]
    });
    assert!(matches!(
        peer.request(&export),
        Err(TransportError::Wire(_))
    ));
    peer.supports_packed_handoffs = true;
    assert!(peer.set_packed_handoffs(true));
    assert!(
        matches!(peer.request(&export), Err(TransportError::Wire(_))),
        "accepted another valid export"
    );
    assert!(
        matches!(peer.request(&export), Err(TransportError::Wire(_))),
        "accepted a prepared receipt as an export"
    );
    assert_eq!(peer.request(&export).unwrap(), expected);
    task.join().unwrap();
}

#[test]
fn interrupted_native_capture_refuses_truncated_metadata_and_another_committed_epoch() {
    let mut live = loaded();
    let previous = live.recovery_image(5, 5).unwrap();
    let command = request(
        6,
        WorkerCommand::QueueImpulse {
            tick: 5,
            id: 2,
            impulse: [0.1, 0., 0.],
        },
    );
    live.handle(command).unwrap();
    let intended = live.recovery_image(6, 5).unwrap();
    let bytes = checkpoint::encode(Ok(intended.clone()), true).unwrap();
    let mut incomplete = bytes.clone();
    let count = u16::from_le_bytes(bytes[9..11].try_into().unwrap()) as usize;
    let metadata = 11 + 4 * count;
    incomplete.truncate(metadata + 1);
    let mut invalid = bytes.clone();
    invalid[metadata] = 0;
    let stale = checkpoint::encode(Ok(previous), true).unwrap();
    let (peer, task) = scripted_peer(|_| {
        vec![
            (ReplyAction::Answer(incomplete), false),
            (ReplyAction::Answer(invalid), false),
            (ReplyAction::Answer(stale), false),
            (ReplyAction::Answer(bytes), true),
        ]
    });
    let mut peers = [peer];
    let fetch =
        |p: &mut [WorkerProcess]| WorkerProcess::fetch_pool_images(p, &[6], 5).pop().unwrap();
    for _ in 0..3 {
        assert!(matches!(fetch(&mut peers), Err(TransportError::Wire(_))));
    }
    let mut recovered = Worker::from_trusted_image(71, 0, &fetch(&mut peers).unwrap()).unwrap();
    for tick in 5..9 {
        let step = field_step(tick + 2, tick);
        assert_eq!(
            live.handle(step.clone()).unwrap(),
            recovered.handle(step).unwrap()
        );
        assert_eq!(
            live.ground_contact_patches(),
            recovered.ground_contact_patches()
        );
    }
    task.join().unwrap();
}

#[test]
fn malformed_compact_native_observations_never_replace_the_contact_receipt() {
    let mut live = loaded();
    let step = field_step(6, 5);
    let expected = live.handle(step.clone()).unwrap();
    let bytes = observation::encode(&expected).unwrap().unwrap();
    // v1 prefix, receipt, run, worker, sequence, tick, step and horizontal plane.
    let clock = 5 + 1 + 8 + 1 + 8 + 8;
    assert_eq!(bytes[clock + 1], 1);
    let history = clock + 2 + 16;
    let body = history + 1 + 2;
    let tag = body + 8 + 8;
    let mask = u32::from_le_bytes(bytes[tag + 1..tag + 5].try_into().unwrap());
    let groups = tag + 5 + 8 * mask.count_ones() as usize;
    assert_eq!(&bytes[groups..groups + 2], &[1, 0]);
    let mut script = Vec::new();
    for (offset, val) in [
        (5, 255),
        (clock, 255),
        (history, 2),
        (tag, 0x80),
        (tag, 3),
        (tag + 4, 255),
        (groups, 0),
        (groups + 3, 0),
    ] {
        let mut damaged = bytes.clone();
        damaged[offset] = val;
        script.push((ReplyAction::Answer(damaged), false));
    }
    let cases = script.len();
    script.push((ReplyAction::Answer(bytes), true));
    let (mut peer, task) = scripted_peer(|_| script);
    for case in 0..cases {
        assert!(
            matches!(peer.request(&step), Err(TransportError::Wire(_))),
            "damaged frame {case}"
        );
    }
    assert_eq!(peer.request(&step).unwrap(), expected);
    task.join().unwrap();
}

#[test]
fn interrupted_packed_prepares_leave_the_receiver_available_for_the_same_native_transfer()
-> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let run = 5312;
    let ground = Some(GroundPlane::with_friction(0., 0.6)?);
    let mut body = fixture()[1].clone();
    body.position = [0., 0., body.size[2] / 2.];
    body.linear = [0.; 3];
    let request = |worker_id, sequence, command| Request {
        run_id: run,
        worker_id,
        sequence,
        command,
    };
    let mut source = Worker::new(
        run,
        1,
        Snapshot {
            bodies: vec![body],
            ground,
            ..Default::default()
        },
    )?;
    let mut receiver = native_profile_streams::launch(
        "cold",
        encode(&(SimulationStep::Ms10, ground, Vec::<Body>::new()))?,
    )?;
    assert!(receiver.set_packed_handoffs(true));
    for tick in 0..5 {
        let command = field_step(0, tick).command;
        source.handle(request(1, tick + 1, command.clone()))?;
        receiver.request(&request(0, tick + 1, command))?;
    }
    source.handle(request(
        1,
        6,
        WorkerCommand::QueueImpulse {
            tick: 5,
            id: 2,
            impulse: [0.05, 0., 0.],
        },
    ))?;
    let mut reference = Worker::from_trusted_image(run, 1, &source.recovery_image(6, 5)?)?;
    let ticket = WarmTicket {
        run_id: run,
        serial: 1,
        source: 1,
        destination: 0,
        tick: 5,
        ids: vec![2],
        generations: vec![1],
    };
    let Outcome::WarmExported(handoff) = source
        .handle(request(1, 7, WorkerCommand::ExportSolver { ticket }))?
        .outcome
    else {
        panic!("missing export")
    };
    let prepare = request(0, 6, WorkerCommand::PrepareSolver { handoff });
    let original = handoff::encode_request(&Operation::Request(&prepare))?.unwrap();
    let send =
        |payload: Vec<u8>, packed: bool| -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
            let selector = zenoh::query::Selector::owned(
                zenoh::key_expr::KeyExpr::try_from(receiver.key.as_str())?,
                if packed { handoff::SELECTOR } else { "" },
            );
            let reply = receiver
                .session
                .get(selector)
                .attachment(receiver.ready.capability.to_vec())
                .payload(payload)
                .timeout(Duration::from_secs(2))
                .wait()?
                .recv_timeout(Duration::from_secs(3))?
                .ok_or("no receipt")?;
            assert!(
                reply.result().is_err(),
                "accepted a malformed packed prepare"
            );
            Ok(())
        };
    let rebuild = |metadata: &[u8]| {
        let n = u32::from_le_bytes(original[6..10].try_into().unwrap()) as usize;
        let mut bytes = original[..14].to_vec();
        bytes[6..10].copy_from_slice(&(metadata.len() as u32).to_le_bytes());
        bytes.extend_from_slice(metadata);
        bytes.extend_from_slice(&original[14 + n..]);
        bytes
    };
    send(original.clone(), false)?;
    send(rebuild(b"!"), true)?;
    send(
        rebuild(&encode(&Operation::Request(&request(
            0,
            6,
            WorkerCommand::Observe,
        )))?),
        true,
    )?;
    // A valid prepare must carry exactly one native archive even when its header
    // independently decodes as a complete, authenticated command.
    send(
        rebuild(&encode_limited(
            &Operation::Request(&prepare),
            MAX_CHECKPOINT_PAYLOAD,
        )?),
        true,
    )?;
    let Outcome::WarmPrepared(receipt) = receiver.request(&prepare)?.outcome else {
        panic!("missing prepare")
    };
    assert_eq!(
        receiver.request(&prepare)?.outcome,
        Outcome::WarmPrepared(receipt.clone())
    );
    let Outcome::WarmReleased(receipt) = source
        .handle(request(1, 8, WorkerCommand::ReleaseWarm { receipt }))?
        .outcome
    else {
        panic!("missing release")
    };
    receiver.request(&request(0, 7, WorkerCommand::ActivateWarm { receipt }))?;
    for tick in 5..9 {
        let command = field_step(0, tick).command;
        let Outcome::State(control) = reference
            .handle(request(1, tick + 2, command.clone()))?
            .outcome
        else {
            panic!("missing control")
        };
        let Outcome::State(actual) = receiver.request(&request(0, tick + 3, command))?.outcome
        else {
            panic!("missing resumed state")
        };
        assert_eq!(actual.snapshot, control.snapshot);
        assert!(actual.snapshot.supports[0].normal_impulse > 0.);
    }
    receiver.shutdown()?;
    Ok(())
}
