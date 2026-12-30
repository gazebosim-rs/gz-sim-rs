// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::ServerOptions;
use crate::tests::{isolated_server, public_id};
use gz_sim_core::EntityId;
use gz_sim_proto::{
    msgs::{Boolean, Entity, Pose, Twist, Vector3d},
    prost::{Message, Name as _},
};
use gz_sim_scene::{PhysicsEngine, Velocity, WorldPose};
use std::num::NonZeroUsize;
use zenoh::Wait;

/// A robot on two wheels, and two crates on the floor.
fn server(partition: &str) -> Server {
    let crates: String = [("a", 2), ("b", -2)]
        .map(|(name, y)| {
            format!(
                "<model name='{name}'><pose>0 {y} 0.15 0 0 0</pose><link name='body'>\
                 <inertial><mass>1</mass><inertia><ixx>0.02</ixx><iyy>0.02</iyy><izz>0.02</izz>\
                 </inertia></inertial><collision name='c'><geometry><box><size>0.3 0.3 0.3</size>\
                 </box></geometry></collision><visual name='v'><geometry><box><size>0.3 0.3 0.3</size>\
                 </box></geometry></visual></link></model>"
            )
        })
        .concat();
    let xml = include_str!("../../../../examples/m8_diff_drive.sdf").replacen(
        "</world>",
        &format!(
            "{crates}<plugin name='gz::sim::systems::ApplyLinkWrench' \
             filename='gz-sim-apply-link-wrench-system'/></world>"
        ),
        1,
    );
    let engine = PhysicsEngine::Rapier;
    let resolver = &sdformat::NoResources;
    let sim =
        gz_sim_scene::load_world_with_sdf_step(&xml, "inputs.sdf", "default", resolver, engine)
            .unwrap();
    let options = ServerOptions {
        partition: partition.into(),
        ..Default::default()
    };
    let mut server =
        isolated_server(sim, "default", options, NonZeroUsize::new(4).unwrap()).unwrap();
    server.simulation.set_paused(false);
    server
}

/// A body's id, pose and velocity.
type Body = (u64, [f64; 3], [f64; 4], [[f64; 3]; 2]);

/// Every body, in order of id.
fn state(server: &Server) -> Vec<Body> {
    let entities = server.simulation().world().iter_entities();
    let mut bodies: Vec<_> = entities
        .filter_map(|e| {
            let velocity = e.get::<Velocity>()?;
            let (id, pose) = (e.get::<EntityId>()?.get(), e.get::<WorldPose>()?);
            let velocity = [velocity.linear, velocity.angular];
            Some((id, pose.translation, pose.rotation, velocity))
        })
        .collect();
    bodies.sort_by_key(|body| body.0);
    bodies
}

fn at(epoch: u64, millis: u64, input: Input) -> TimedInput {
    let time = Duration::from_millis(millis);
    TimedInput { epoch, time, input }
}

#[test]
fn a_run_given_another_runs_inputs_repeats_it() {
    let mut first = server("inputs-first");
    first.record_inputs();
    let [robot, a, b, link] =
        ["robot", "a", "b", "a::body"].map(|name| public_id(&first, &format!("default::{name}")));
    let wrench = |persistent| Input::LinkWrench {
        entity: link,
        force: [3.0, 0.0, 1.0 / 3.0],
        torque: [0.0, 0.0, 0.1],
        persistent,
    };
    for input in [
        at(0, 40, wrench(true)),
        at(0, 140, Input::ClearLinkWrench { entity: link }),
        at(0, 150, wrench(false)),
        at(0, 200, Input::RemoveModel { model: b }),
        at(0, 260, Input::Reset),
        at(1, 30, Input::RemoveModel { model: a }),
        // Not in this world any more.
        at(1, 31, Input::RemoveModel { model: a }),
    ] {
        first.schedule_input(input);
    }
    let twist = first.options().topic_key("/model/robot/cmd_vel").unwrap();
    let [set_pose, remove] = ["set_pose", "remove"].map(|service| {
        let topic = format!("/world/default/{service}");
        first.options().topic_key(&topic).unwrap()
    });
    let session = first.zenoh_session();
    let mut states = Vec::new();
    let mut replies = Vec::new();
    for step in 0..400 {
        if step == 20 || step == 300 {
            let command = Twist {
                linear: Some(Vector3d {
                    x: 0.7,
                    ..Default::default()
                }),
                ..Default::default()
            };
            let publication = session.put(twist.clone(), command.encode_to_vec());
            publication.attachment(Twist::full_name()).wait().unwrap();
        }
        // On the way out of a step that no test decides, as a client would.
        if step == 100 || step == 320 {
            let pose = Pose {
                name: "b".into(),
                position: Some(Vector3d {
                    x: 1.0,
                    y: -1.0,
                    z: 1.0,
                    ..Default::default()
                }),
                ..Default::default()
            };
            let query = session.get(set_pose.clone());
            replies.push(query.payload(pose.encode_to_vec()).wait().unwrap());
        }
        if step == 350 {
            let entity = Entity {
                id: b,
                ..Default::default()
            };
            let query = session.get(remove.clone());
            replies.push(query.payload(entity.encode_to_vec()).wait().unwrap());
        }
        first.update().unwrap();
        states.push(state(&first));
        // Time for what was sent to arrive.
        std::thread::sleep(Duration::from_micros(200));
    }
    for reply in replies {
        let reply = reply.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
        let sample = reply.into_result().unwrap();
        let bytes = sample.payload().to_bytes();
        assert!(Boolean::decode(bytes.as_ref()).unwrap().data);
    }
    let log = first.take_recorded_inputs();
    assert!(first.take_recorded_inputs().is_empty());
    assert_eq!(first.counters().scheduled_inputs_applied, 6);
    assert_eq!(first.counters().scheduled_inputs_rejected, 1);
    let drives = log.iter().filter(|timed| {
        let Input::DiffDrive { model, linear, .. } = timed.input else {
            return false;
        };
        (model, linear) == (robot, 0.7)
    });
    assert_eq!(drives.count(), 2);
    let poses = log
        .iter()
        .filter(|t| matches!(t.input, Input::SetPose { model, .. } if model == b));
    assert_eq!(poses.count(), 2);
    // The first removal was scheduled, and a reset undid it.
    let removals = log
        .iter()
        .filter(|t| matches!(t.input, Input::RemoveModel { model } if model == b));
    let times: Vec<_> = removals.map(|t| (t.epoch, t.time)).collect();
    assert_eq!(times.len(), 2);
    assert_eq!(times[0], (0, Duration::from_millis(200)));
    // Steps 351 on, after 261 steps of the first epoch and its reset.
    assert!(
        times[1].0 == 1 && times[1].1 >= Duration::from_millis(89),
        "{times:?}"
    );
    assert_eq!(log.len(), 11, "{log:?}");

    let mut second = server("inputs-second");
    second.record_inputs();
    for timed in &log {
        second.schedule_input(timed.to_string().parse().unwrap());
    }
    for (step, expected) in states.iter().enumerate() {
        // Pauses do not move an input.
        if step % 7 == 0 {
            second.simulation.set_paused(true);
            second.update().unwrap();
            second.simulation.set_paused(false);
        }
        second.update().unwrap();
        assert_eq!(&state(&second), expected, "step {step}");
    }
    assert_eq!(second.take_recorded_inputs(), log);
}

/// The crates' states after 300 steps with `inputs`, and what was recorded.
fn run(partition: &str, inputs: &[TimedInput]) -> (Vec<Body>, Vec<TimedInput>) {
    let mut server = server(partition);
    server.record_inputs();
    for &input in inputs {
        server.schedule_input(input);
    }
    for _ in 0..300 {
        server.update().unwrap();
    }
    (state(&server), server.take_recorded_inputs())
}

#[test]
fn a_reset_that_does_not_happen_is_not_recorded() {
    let mut first = server("inputs-cancelled");
    first.record_inputs();
    first.update().unwrap();
    // The second arrives before the reset has been carried out, and cancels it.
    let reset = WorldControl {
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    };
    assert!(first.apply_control(reset));
    assert!(first.apply_control(WorldControl::default()));
    first.update().unwrap();
    assert_eq!(first.simulation().epoch(), 0);
    assert_eq!(first.take_recorded_inputs(), []);
}

#[test]
fn a_clear_that_a_reset_cancels_is_not_recorded() {
    let mut first = server("inputs-cancelled-clear");
    first.record_inputs();
    first.update().unwrap();
    let link = public_id(&first, "default::a::body");
    gz_sim_scene::clear_apply_link_wrench(&mut first.simulation, link).unwrap();
    assert!(first.apply_control(WorldControl {
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    for _ in 0..3 {
        first.update().unwrap();
    }
    assert_eq!(first.simulation().epoch(), 1);
    let kinds: Vec<_> = first
        .take_recorded_inputs()
        .iter()
        .map(|t| t.input)
        .collect();
    assert_eq!(kinds, [Input::Reset]);
}

#[test]
fn a_clear_for_a_removed_link_is_not_recorded() {
    let mut first = server("inputs-removed-clear");
    first.record_inputs();
    first.update().unwrap();
    let [a, link] = ["a", "a::body"].map(|name| public_id(&first, &format!("default::{name}")));
    gz_sim_scene::clear_apply_link_wrench(&mut first.simulation, link).unwrap();
    gz_sim_scene::remove_model(&mut first.simulation, a).unwrap();
    first.update().unwrap();
    assert_eq!(first.take_recorded_inputs(), []);
}

#[test]
fn a_wrench_set_after_a_clear_while_paused_is_kept() {
    let mut first = server("inputs-paused");
    first.record_inputs();
    let link = public_id(&first, "default::a::body");
    let push = |server: &mut Server, force: f64| {
        let force = [force, 0.0, 0.0];
        let input = Input::LinkWrench {
            entity: link,
            force,
            torque: [0.0; 3],
            persistent: true,
        };
        let mode = ApplyLinkWrenchMode::Persistent;
        let sim = &mut server.simulation;
        gz_sim_scene::queue_apply_link_wrench(sim, link, force, [0.0; 3], mode).unwrap();
        record(sim, input);
    };
    // As the wire does it: the clear waits for the next tick.
    let clear = |server: &mut Server| {
        gz_sim_scene::clear_apply_link_wrench(&mut server.simulation, link).unwrap();
    };
    push(&mut first, 3.0);
    for _ in 0..100 {
        first.update().unwrap();
    }
    first.simulation.set_paused(true);
    clear(&mut first);
    first.update().unwrap();
    push(&mut first, -9.0);
    first.update().unwrap();
    first.simulation.set_paused(false);
    for _ in 0..100 {
        first.update().unwrap();
    }
    // A wrench set in the same tick as a clear goes with it, whichever came first.
    clear(&mut first);
    push(&mut first, 5.0);
    for _ in 0..100 {
        first.update().unwrap();
    }
    let log = first.take_recorded_inputs();
    assert_eq!(log.len(), 5, "{log:?}");
    let (replayed, recorded) = run("inputs-paused-again", &log);
    assert_eq!(replayed, state(&first));
    assert_eq!(recorded, log);
}

#[test]
fn inputs_read_back_from_text() {
    let inputs = [
        Input::Reset,
        Input::RemoveModel { model: 4 },
        Input::SetPose {
            model: 4,
            position: [0.1, -2.0, 1e-300],
            orientation: [0.0, 0.0, 0.6, 0.8],
        },
        Input::ImuRate {
            sensor: 5,
            rate: 100.0,
        },
        // An IMU without a rate of its own takes this one.
        Input::ImuRate {
            sensor: 5,
            rate: f64::INFINITY,
        },
        Input::JointForce {
            joint: 6,
            force: 1.0 / 3.0,
        },
        Input::JointController {
            controller: 7,
            command: -0.75,
        },
        Input::DiffDrive {
            model: 8,
            linear: 0.5,
            angular: -0.25,
        },
        Input::LinkWrench {
            entity: 9,
            force: [1.0, 2.0, 3.0],
            torque: [4.0, 5.0, 6.0],
            persistent: true,
        },
        Input::LinkWrench {
            entity: 9,
            force: [1.0, 2.0, 3.0],
            torque: [4.0, 5.0, 6.0],
            persistent: false,
        },
        Input::ClearLinkWrench { entity: 9 },
    ];
    for input in inputs {
        let timed = at(3, 1021, input);
        assert_eq!(timed.to_string().parse(), Ok(timed));
    }
    let drive = at(3, 1021, inputs[7]);
    assert_eq!(drive.to_string(), "3 1021000000 diff_drive 8 0.5 -0.25");
    for line in [
        "",
        "0 1",
        "0 1 jump 2",
        "0 -1 reset",
        "0 1 reset 2",
        "0 1 diff_drive 8 0.5",
        "0 1 diff_drive 8 0.5 x",
        "0 1 diff_drive 8 0.5 1 2",
    ] {
        assert_eq!(line.parse::<TimedInput>(), Err(InvalidInput), "{line:?}");
    }
}

#[test]
fn an_input_after_a_reset_of_the_same_time_waits_for_it() {
    let mut server = server("inputs-after-reset");
    server.record_inputs();
    let a = public_id(&server, "default::a");
    server.schedule_input(at(0, 5, Input::Reset));
    server.schedule_input(at(0, 5, Input::RemoveModel { model: a }));
    for _ in 0..8 {
        server.update().unwrap();
    }
    assert_eq!(server.simulation().epoch(), 1);
    let expected = [
        at(0, 5, Input::Reset),
        at(1, 0, Input::RemoveModel { model: a }),
    ];
    assert_eq!(server.take_recorded_inputs(), expected);
    assert!(gz_sim_core::entity_by_id(server.simulation().world(), a).is_none());
}
