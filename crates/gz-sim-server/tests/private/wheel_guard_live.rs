// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Exercise the example's real TCP session and canonical commands without a second simulator.
use super::*;
use gz_sim_proto::msgs::{Header, Time};
use std::sync::{
    Arc,
    atomic::{AtomicBool, AtomicU8, AtomicUsize, Ordering},
};

const CLEAR: u8 = 0;
const OBSTACLE: u8 = 1;
const WRONG_TYPE: u8 = 2;
const RESET: u8 = 3;
const OVERSIZED: u8 = 4;
const SILENT: u8 = 5;

fn velocity(sample: zenoh::sample::Sample) -> [f64; 2] {
    assert_eq!(
        sample.attachment().unwrap().to_bytes().as_ref(),
        Twist::full_name().as_bytes()
    );
    let command = Twist::decode(sample.payload().to_bytes().as_ref()).unwrap();
    let linear = command.linear.unwrap();
    let angular = command.angular.unwrap();
    assert_eq!([linear.y, linear.z, angular.x, angular.y], [0.0; 4]);
    [linear.x, angular.z]
}

fn exercise(fault: Option<u8>) {
    let config = zenoh::Config::from_json5(
        r#"{mode:"peer",listen:{endpoints:["tcp/127.0.0.1:0"]},
        scouting:{multicast:{enabled:false},gossip:{enabled:false}},
        transport:{shared_memory:{enabled:false}}}"#,
    )
    .unwrap();
    let peer = zenoh::open(config).wait().unwrap();
    let endpoints: Vec<_> = peer.info().locators().wait().into_iter().collect();
    assert_eq!(endpoints.len(), 1);
    let endpoint = endpoints[0].to_string();
    assert!(endpoint.starts_with("tcp/127.0.0.1:") && !endpoint.ends_with(":0"));
    let options = ServerOptions {
        partition: format!("wheel-guard-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    };
    let command_key = options.topic_key("/model/robot/cmd_vel").unwrap();
    let scans = peer
        .declare_publisher(options.topic_key("/wheel_course/scan").unwrap())
        .wait()
        .unwrap();
    let (completed, result) = crossbeam_channel::bounded(1);
    let client = std::thread::spawn(move || {
        let outcome = run(&endpoint, Duration::from_secs(1), &options);
        completed.send(outcome).unwrap();
    });
    let matching = Instant::now() + Duration::from_secs(5);
    while !scans.matching_status().wait().unwrap().matching() {
        assert!(Instant::now() < matching, "actual scan subscriber missing");
        std::thread::yield_now();
    }
    let mode = Arc::new(AtomicU8::new(CLEAR));
    let stop = Arc::new(AtomicBool::new(false));
    let sent = Arc::new(AtomicUsize::new(0));
    let feeding_mode = mode.clone();
    let feeding_stop = stop.clone();
    let feeding_sent = sent.clone();
    let feeder = std::thread::spawn(move || {
        let deadline = Instant::now() + Duration::from_secs(3);
        let mut tick = 0_u64;
        while !feeding_stop.load(Ordering::SeqCst) && Instant::now() < deadline {
            // This is the fixture's regular 50 Hz input, not a retry of failed validation.
            std::thread::sleep(Duration::from_millis(20));
            tick += 1;
            let mode = feeding_mode.load(Ordering::SeqCst);
            if mode == SILENT {
                break;
            }
            let millis = if mode == RESET { 0 } else { tick * 50 };
            let scan = LaserScan {
                header: Some(Header {
                    stamp: Some(Time {
                        sec: (millis / 1000).try_into().unwrap(),
                        nsec: ((millis % 1000) * 1_000_000).try_into().unwrap(),
                    }),
                    ..Default::default()
                }),
                count: 3,
                vertical_count: 1,
                angle_min: -0.2,
                angle_max: 0.2,
                angle_step: 0.2,
                range_min: 0.05,
                range_max: 10.0,
                ranges: vec![4.0, if mode == OBSTACLE { 0.5 } else { 5.0 }, f64::INFINITY],
                ..Default::default()
            };
            let payload = if mode == OVERSIZED {
                vec![0; 16_385]
            } else {
                scan.encode_to_vec()
            };
            let tag = if mode == WRONG_TYPE {
                "gz.msgs.Imu".to_owned()
            } else {
                LaserScan::full_name()
            };
            scans
                .put(payload)
                .attachment(tag.into_bytes())
                .wait()
                .unwrap();
            feeding_sent.fetch_add(1, Ordering::SeqCst);
            if matches!(mode, WRONG_TYPE | RESET | OVERSIZED) {
                break;
            }
        }
    });
    // Lidar is already streaming while the client's command publisher still
    // lacks a peer. That startup backlog must not fail or authorize motion.
    let startup = Instant::now() + Duration::from_secs(1);
    while sent.load(Ordering::SeqCst) < 3 {
        assert!(Instant::now() < startup, "startup scan stream missing");
        std::thread::yield_now();
    }
    let (sender, commands) = crossbeam_channel::bounded(128);
    let subscriber = peer
        .declare_subscriber(command_key)
        .callback(move |sample| {
            // The one-second client emits about fifty commands; callbacks never block.
            let _ = sender.try_send(sample);
        })
        .wait()
        .unwrap();
    let mut observed = vec![velocity(
        commands.recv_timeout(Duration::from_secs(5)).unwrap(),
    )];
    assert_eq!(observed[0], [0.0; 2], "readiness must first brake");
    let forward = Instant::now() + Duration::from_secs(5);
    loop {
        assert!(
            Instant::now() < forward,
            "two advancing scans never authorized motion"
        );
        let next = velocity(commands.recv_timeout(Duration::from_secs(1)).unwrap());
        observed.push(next);
        if next == [0.4, 0.0] {
            break;
        }
    }
    assert!(
        observed.len() >= 3,
        "motion requires two fresh advancing scans"
    );
    assert_eq!(observed[1], [0.0; 2]);
    mode.store(fault.unwrap_or(OBSTACLE), Ordering::SeqCst);
    let braking = Instant::now() + Duration::from_secs(5);
    loop {
        assert!(
            Instant::now() < braking,
            "wire fault or obstacle did not brake"
        );
        let next = velocity(commands.recv_timeout(Duration::from_secs(1)).unwrap());
        observed.push(next);
        if next == [0.0; 2] {
            break;
        }
    }
    let braking_index = observed.len() - 1;
    if fault.is_none() {
        mode.store(CLEAR, Ordering::SeqCst);
    }
    let outcome = result.recv_timeout(Duration::from_secs(5)).unwrap();
    stop.store(true, Ordering::SeqCst);
    feeder.join().unwrap();
    client.join().unwrap();
    while let Ok(sample) = commands.try_recv() {
        observed.push(velocity(sample));
    }
    assert_eq!(observed.last(), Some(&[0.0; 2]));
    assert!(observed[braking_index..].iter().all(|v| *v == [0.0; 2]));
    if let Some(fault) = fault {
        let error = outcome.unwrap_err().to_string();
        let expected = match fault {
            WRONG_TYPE => "wrong scan wire type",
            RESET => "scan time did not advance",
            OVERSIZED => "wire size bound",
            SILENT => "no fresh scan within 150ms",
            _ => unreachable!(),
        };
        assert!(error.contains(expected), "{error}");
    } else {
        let observations = outcome.unwrap();
        let obstacle = observations
            .iter()
            .position(|row| row["reason"] == "Some(Obstacle)")
            .unwrap();
        assert!(
            observations[obstacle..]
                .iter()
                .all(|row| row["velocity"] == serde_json::json!([0.0, 0.0]))
        );
        assert!(
            observations[obstacle + 1..]
                .iter()
                .any(|row| row["nearest_m"] == 4.0)
        );
        assert_eq!(
            observed.len(),
            observations.len() + 2,
            "initial and final brakes must reach the real peer"
        );
    }
    drop(subscriber);
    peer.close().wait().unwrap();
}

#[test]
fn actual_tcp_scans_drive_then_latch_an_obstacle_and_brake_on_finite_expiry() {
    exercise(None);
}

#[test]
fn actual_tcp_type_reset_size_and_silence_faults_end_with_canonical_braking() {
    for fault in [WRONG_TYPE, RESET, OVERSIZED, SILENT] {
        exercise(Some(fault));
    }
}
