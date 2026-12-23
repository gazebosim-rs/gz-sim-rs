// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Finite lidar-driven controller for the R26 course over upstream Rust Zenoh.
use gz_sim_proto::{
    msgs::{LaserScan, Twist, Vector3d},
    prost::{Message, Name},
};
use gz_sim_scene::wheel_guard::{Scan, WheelGuard};
use gz_sim_server::ServerOptions;
use std::{
    error::Error,
    time::{Duration, Instant},
};
use zenoh::Wait;

type Result<T> = std::result::Result<T, Box<dyn Error + Send + Sync>>;
const SILENCE: Duration = Duration::from_millis(150);

fn config(endpoint: &str) -> Result<zenoh::Config> {
    let mut config = zenoh::Config::default();
    config
        .listen
        .endpoints
        .set(vec![])
        .map_err(|_| "invalid listeners")?;
    config
        .connect
        .endpoints
        .set(vec![endpoint.parse()?])
        .map_err(|_| "invalid endpoint")?;
    config.insert_json5("scouting/multicast/enabled", "false")?;
    config.insert_json5("scouting/gossip/enabled", "false")?;
    Ok(config)
}

fn packet(velocity: [f64; 2]) -> Vec<u8> {
    Twist {
        linear: Some(Vector3d {
            x: velocity[0],
            ..Default::default()
        }),
        angular: Some(Vector3d {
            z: velocity[1],
            ..Default::default()
        }),
        ..Default::default()
    }
    .encode_to_vec()
}

// Reject a different sensor layout rather than treating rear-facing rays as
// forward clearance. Canonical timestamps carry no reset epoch: terminate on
// time reversal and require an explicit fresh invocation after world reset.
fn scan_time(scan: &LaserScan, previous: Option<Duration>) -> Result<Duration> {
    let stamp = scan
        .header
        .as_ref()
        .and_then(|header| header.stamp.as_ref())
        .ok_or("scan has no simulation timestamp")?;
    if stamp.sec < 0 || !(0..1_000_000_000).contains(&stamp.nsec) {
        return Err("invalid scan timestamp".into());
    }
    let time = Duration::new(stamp.sec as u64, stamp.nsec as u32);
    if previous.is_some_and(|last| time <= last) {
        return Err("scan time did not advance; stop and restart controller after reset".into());
    }
    if scan.count < 3
        || scan.count as usize != scan.ranges.len()
        || scan.vertical_count != 1
        || !scan.angle_min.is_finite()
        || !scan.angle_max.is_finite()
        || scan.angle_min >= 0.0
        || scan.angle_max <= 0.0
        || scan.angle_min < -0.35
        || scan.angle_max > 0.35
        || !scan.angle_step.is_finite()
        || scan.angle_step <= 0.0
        || (scan.angle_step * f64::from(scan.count - 1) - (scan.angle_max - scan.angle_min)).abs()
            > 1e-9
        || !scan.range_min.is_finite()
        || scan.range_min < 0.0
        || scan.range_min > 0.1
        || !scan.range_max.is_finite()
        || scan.range_max < 1.0
        || scan
            .ranges
            .iter()
            .any(|range| range.is_finite() && (*range < scan.range_min || *range > scan.range_max))
    {
        return Err("scan is not a forward planar course scan".into());
    }
    Ok(time)
}

fn duration(value: &str) -> Result<Duration> {
    let seconds: f64 = value.parse()?;
    if !seconds.is_finite() || !(0.1..=60.0).contains(&seconds) {
        return Err("duration must be between 0.1 and 60 seconds".into());
    }
    Ok(Duration::from_secs_f64(seconds))
}

fn run(
    endpoint: &str,
    duration: Duration,
    options: &ServerOptions,
) -> Result<Vec<serde_json::Value>> {
    if duration.is_zero() || duration > Duration::from_secs(60) {
        return Err("duration must be in 0..=60 seconds".into());
    }
    let session = zenoh::open(config(endpoint)?).wait()?;
    // Timestamp ingress, not consumption. Keep only the newest observation;
    // a slow consumer cannot turn a queued old scan into a fresh one.
    let (sender, receiver) = crossbeam_channel::bounded(1);
    let discard = receiver.clone();
    let scans = session
        .declare_subscriber(options.topic_key("/wheel_course/scan")?)
        .callback(move |sample| {
            let received = Instant::now();
            let _ = discard.try_recv();
            let _ = sender.try_send((received, sample));
        })
        .wait()?;
    let commands = session
        .declare_publisher(options.topic_key("/model/robot/cmd_vel")?)
        .wait()?;
    let send = |velocity| -> Result<()> {
        commands
            .put(packet(velocity))
            .attachment(Twist::full_name().into_bytes())
            .wait()?;
        Ok(())
    };
    let result = (|| -> Result<Vec<serde_json::Value>> {
        let matching_deadline = Instant::now() + Duration::from_secs(5);
        while !commands.matching_status().wait()?.matching() {
            if Instant::now() >= matching_deadline {
                return Err("no drive subscriber within five seconds".into());
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        let ready = Instant::now();
        let end = ready + duration;
        send([0.0, 0.0])?;
        let mut previous = None;
        let mut last_received = ready;
        let mut guard = WheelGuard::default();
        let mut observations = Vec::new();
        while Instant::now() < end {
            let (received, sample) = match receiver.recv_timeout(
                (last_received + SILENCE)
                    .min(end)
                    .saturating_duration_since(Instant::now()),
            ) {
                Ok(value) => value,
                Err(_) if Instant::now() >= end => break,
                Err(_) => return Err("no fresh scan within 150ms; braking".into()),
            };
            if received < ready {
                // Ignore startup backlog without renewing the first fresh-scan deadline.
                continue;
            }
            if received.elapsed() > SILENCE {
                return Err("scan exceeds ingress age; braking".into());
            }
            last_received = received;
            if sample.payload().len() > 16_384 {
                return Err("scan exceeds course wire size bound; braking".into());
            }
            if sample
                .attachment()
                .is_none_or(|tag| tag.to_bytes().as_ref() != LaserScan::full_name().as_bytes())
            {
                return Err("wrong scan wire type; braking".into());
            }
            let scan = LaserScan::decode(sample.payload().to_bytes().as_ref())?;
            let time = scan_time(&scan, previous)?;
            // Require two advancing post-readiness observations before motion.
            // This is a local simulation demo; wire stamps alone cannot establish
            // end-to-end transport freshness or identify every world reset.
            let decision = guard.command(
                time,
                0,
                Some(Scan {
                    time,
                    epoch: 0,
                    ranges: &scan.ranges,
                }),
                if previous.is_some() {
                    [0.4, 0.0]
                } else {
                    [0.0, 0.0]
                },
            );
            previous = Some(time);
            if observations.len() >= 4000 {
                return Err("course observation limit exceeded; braking".into());
            }
            send(decision.velocity)?;
            observations.push(
                serde_json::json!({"sim_seconds":time.as_secs_f64(), "nearest_m":decision.nearest_m,
                "velocity":decision.velocity, "reason":format!("{:?}", decision.reason)}),
            );
        }
        Ok(observations)
    })();
    // No stdout writes occur while motion is authorized. Attempt braking on
    // every result before closing; a disconnected peer may prevent delivery.
    let braking = send([0.0, 0.0]);
    drop(commands);
    drop(scans);
    let closing = session.close().wait();
    let observations = result?;
    braking?;
    closing?;
    Ok(observations)
}

fn main() -> Result<()> {
    use std::io::Write;
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() != 2 {
        return Err("usage: wheel_guard tcp/127.0.0.1:PORT duration_seconds; match GZ_PARTITION; start the course before this client".into());
    }
    let observations = run(&args[0], duration(&args[1])?, &ServerOptions::from_env()?)?;
    let mut output = std::io::stdout().lock();
    for observation in observations {
        writeln!(output, "{observation}")?;
    }
    Ok(())
}

#[cfg(test)]
#[path = "../tests/private/wheel_guard_live.rs"]
mod live_tests;

#[cfg(test)]
mod tests {
    use super::*;
    use gz_sim_proto::msgs::{Header, Time};
    fn scan() -> LaserScan {
        LaserScan {
            header: Some(Header {
                stamp: Some(Time { sec: 1, nsec: 0 }),
                ..Default::default()
            }),
            count: 3,
            vertical_count: 1,
            angle_min: -0.2,
            angle_max: 0.2,
            angle_step: 0.2,
            range_min: 0.05,
            range_max: 10.0,
            ranges: vec![2.0, 1.0, f64::INFINITY],
            ..Default::default()
        }
    }
    #[test]
    fn malformed_or_reset_scans_cannot_authorize_motion() {
        let good = scan();
        assert_eq!(scan_time(&good, None).unwrap(), Duration::from_secs(1));
        assert!(scan_time(&good, Some(Duration::from_secs(1))).is_err());
        assert!(scan_time(&good, Some(Duration::from_secs(2))).is_err());
        for change in 0..9 {
            let mut bad = good.clone();
            match change {
                0 => bad.header = None,
                1 => bad.header.as_mut().unwrap().stamp.as_mut().unwrap().nsec = -1,
                2 => bad.count = 4,
                3 => bad.angle_min = -3.0,
                4 => bad.vertical_count = 2,
                5 => bad.angle_step = f64::NAN,
                6 => bad.range_max = 0.5,
                7 => bad.ranges[0] = 11.0,
                _ => bad.range_min = 0.8,
            }
            assert!(scan_time(&bad, None).is_err(), "case {change}");
        }
    }
    #[test]
    fn finite_operation_and_canonical_braking() {
        for invalid in ["NaN", "inf", "0", "-1", "61"] {
            assert!(duration(invalid).is_err());
        }
        assert_eq!(duration("12").unwrap(), Duration::from_secs(12));
        let stop = Twist::decode(packet([0.0, 0.0]).as_slice()).unwrap();
        assert_eq!(stop.linear.unwrap().x, 0.0);
        assert_eq!(stop.angular.unwrap().z, 0.0);
    }
}
