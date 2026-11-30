// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{
    physics::{Island, StepField, fixture},
    protocol::{Outcome, WarmTicket},
};

fn send_on(
    session: &zenoh::Session,
    scope: &str,
    capability: &[u8; 16],
    parameters: &str,
    bytes: Vec<u8>,
) -> Result<Vec<u8>, String> {
    let key = zenoh::key_expr::KeyExpr::try_from(scope).unwrap();
    let replies = session
        .get(zenoh::query::Selector::owned(key, parameters))
        .attachment(capability.to_vec())
        .payload(bytes)
        .timeout(REQUEST_TIMEOUT)
        .wait()
        .unwrap();
    let reply = replies
        .recv_timeout(REQUEST_TIMEOUT)
        .unwrap()
        .expect("worker reply");
    reply
        .result()
        .map(|sample| sample.payload().to_bytes().to_vec())
        .map_err(|err| err.payload().try_to_string().unwrap().into_owned())
}

#[derive(Clone, Copy, Debug)]
enum Damage {
    Truncated,
    UnknownReceipt,
    ReversedGroundReaction,
    ReversedBodyContact,
    Intact,
}
use Damage::*;

/// Change only the selected field of the genuine native observation.
fn damage_reply(mut bytes: Vec<u8>, packed: bool, damage: Damage, loaded: &Snapshot) -> Vec<u8> {
    let mut reply = if packed {
        observation::decode(&bytes).unwrap()
    } else {
        let Response::Answer(Ok(reply)) = serde_json::from_slice(&bytes).unwrap() else {
            panic!("expected JSON activation")
        };
        reply
    };
    let Outcome::WarmActivated(state) = &mut reply.outcome else {
        panic!("expected native activation")
    };
    assert_eq!(&state.snapshot, loaded);
    match damage {
        Truncated => {
            bytes.pop();
            return bytes;
        }
        UnknownReceipt => {
            bytes[5] = 255;
            return bytes;
        }
        ReversedGroundReaction => state.snapshot.supports[0].normal_impulse *= -1.,
        ReversedBodyContact => state.snapshot.impulses[0].normal_impulse *= -1.,
        Intact => return bytes,
    }
    if packed {
        observation::encode(&reply).unwrap().unwrap()
    } else {
        encode(&Response::Answer(Ok(reply))).unwrap()
    }
}

// Retry the same real activation through a private loopback relay. Only the reply
// leg is damaged: the child executes every request and must return its cached result.
fn retry_damaged_activation(
    worker: &mut WorkerProcess,
    request: &Request,
    loaded: &Snapshot,
) -> Reply {
    let relay = zenoh::open(config(None).unwrap()).wait().unwrap();
    let queries = relay.declare_queryable(worker.key.as_str()).wait().unwrap();
    let endpoint = relay.info().locators().wait()[0].to_string();
    let relay_client = zenoh::open(config(Some(&endpoint)).unwrap())
        .wait()
        .unwrap();
    let original = std::mem::replace(&mut worker.session, relay_client);
    let key = worker.key.clone();
    let capability = worker.ready.capability;
    let cases = [
        (true, Truncated),
        (true, UnknownReceipt),
        (true, ReversedGroundReaction),
        (true, ReversedBodyContact),
        (false, ReversedGroundReaction),
        (false, ReversedBodyContact),
        (true, Intact),
    ];
    let accepted = thread::scope(|threads| {
        let forwarder = threads.spawn(|| {
            for (packed, damage) in cases {
                let query = queries
                    .recv_timeout(REQUEST_TIMEOUT)
                    .unwrap()
                    .expect("retry reached relay");
                let reply = send_on(
                    &original,
                    &key,
                    &capability,
                    query.parameters().as_str(),
                    query.payload().unwrap().to_bytes().into_owned(),
                )
                .unwrap();
                query
                    .reply(key.as_str(), damage_reply(reply, packed, damage, loaded))
                    .wait()
                    .unwrap();
            }
        });
        let mut accepted = None;
        for (packed, damage) in cases {
            worker.set_packed_observations(packed);
            let reply = worker.request(request);
            if matches!(damage, Intact) {
                accepted = Some(reply.unwrap());
            } else {
                assert!(
                    matches!(reply, Err(TransportError::Wire(_))),
                    "accepted {damage:?} (packed={packed})"
                );
            }
        }
        forwarder.join().unwrap();
        accepted.unwrap()
    });
    worker.session = original;
    accepted
}

#[test]
#[ignore = "requires GZ_MOVING_TEST_WORKER pointing to the native physics worker"]
fn retries_of_a_damaged_activation_reply_preserve_the_next_ground_reaction() {
    let path = std::env::var_os("GZ_MOVING_TEST_WORKER").expect("qualified native worker");
    let ground = GroundPlane::with_friction(0., 0.6).unwrap();
    let gravity = [0., 0., -9.81];
    let mut body = fixture()[1].clone();
    body.position = [0., 0., body.size[2] / 2.];
    body.linear = [0.04, 0., -0.08];
    body.friction = 0.5;
    let mut top = body.clone();
    top.id += 1;
    top.position[2] += body.size[2] + 0.025;
    top.linear[2] = -1.1;
    let seed = Snapshot {
        ground: Some(ground),
        bodies: vec![body.clone(), top.clone()],
        ..Snapshot::default()
    };
    let mut control = Island::restore(&seed).unwrap();
    let spawn = |id, bodies: &[Body]| {
        WorkerProcess::spawn_with_ground(Path::new(&path), 39, id, bodies, seed.step, seed.ground)
            .unwrap()
    };
    let mut source = spawn(0, &seed.bodies);
    let mut destination = spawn(1, &[]);
    assert!(source.set_packed_handoffs(true));
    assert!(destination.set_packed_handoffs(true));
    let request = |worker_id, sequence, command| Request {
        run_id: 39,
        worker_id,
        sequence,
        command,
    };
    let solve = |tick| WorkerCommand::StepInField {
        tick,
        field: StepField {
            gravity,
            wrenches: vec![],
        },
    };
    for tick in 0..4 {
        control.step_refined_in_field(gravity, &[], 1).unwrap();
        let solved = source.request(&request(0, tick + 1, solve(tick))).unwrap();
        let Outcome::State(state) = solved.outcome else {
            panic!("expected step observation")
        };
        assert_eq!(state.snapshot, control.snapshot());
        destination
            .request(&request(1, tick + 1, solve(tick)))
            .unwrap();
    }
    let loaded = control.snapshot();
    assert!(
        loaded
            .supports
            .iter()
            .any(|s| s.body == body.id && s.normal_impulse > 0.)
    );
    assert!(
        loaded
            .impulses
            .iter()
            .any(|p| p.a == body.id && p.b == top.id && p.normal_impulse > 0.)
    );
    let ticket = WarmTicket {
        run_id: 39,
        serial: 1,
        source: 0,
        destination: 1,
        tick: 4,
        ids: vec![body.id, top.id],
        generations: vec![1, 1],
    };
    let export = request(0, 5, WorkerCommand::ExportSolver { ticket });
    let Outcome::WarmExported(handoff) = source.request(&export).unwrap().outcome else {
        panic!("expected native export")
    };
    handoff.validate_digest().unwrap();
    let prepare = request(1, 5, WorkerCommand::PrepareSolver { handoff });
    let Outcome::WarmPrepared(receipt) = destination.request(&prepare).unwrap().outcome else {
        panic!("expected prepare")
    };
    let Outcome::WarmReleased(receipt) = source
        .request(&request(0, 6, WorkerCommand::ReleaseWarm { receipt }))
        .unwrap()
        .outcome
    else {
        panic!("expected release")
    };
    let activate = request(1, 6, WorkerCommand::ActivateWarm { receipt });
    let Outcome::WarmActivated(activated) =
        retry_damaged_activation(&mut destination, &activate, &loaded).outcome
    else {
        panic!("expected warm activation")
    };
    assert_eq!(activated.snapshot, loaded);
    assert_eq!(activated.generations[&body.id], 1);
    assert_eq!(activated.generations[&top.id], 1);
    for tick in 4..12 {
        control.step_refined_in_field(gravity, &[], 1).unwrap();
        let Outcome::State(after) = destination
            .request(&request(1, tick + 3, solve(tick)))
            .unwrap()
            .outcome
        else {
            panic!("expected resumed solve")
        };
        assert_eq!(after.snapshot, control.snapshot());
        assert!(
            after
                .snapshot
                .supports
                .iter()
                .any(|s| s.body == body.id && s.normal_impulse > 0.)
        );
    }
    source.shutdown().unwrap();
    destination.shutdown().unwrap();
}
