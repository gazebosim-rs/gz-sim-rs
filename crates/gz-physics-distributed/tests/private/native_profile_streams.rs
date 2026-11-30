// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const RUN: u64 = 5312;
const LANE_ENV: &str = "GZ_NATIVE_SERVE_ENTRYPOINT";
const MARKER: &[u8] = b"GZ_TEST_NATIVE_BOOTSTRAP\n";

#[test]
#[ignore = "private child process for the public native serve entry points"]
fn embedded_worker() {
    io::stdout().write_all(b"\n").unwrap();
    io::stdout().write_all(MARKER).unwrap();
    io::stdout().flush().unwrap();
    let result = match std::env::var(LANE_ENV).unwrap().as_str() {
        "cold" => serve_managed(RUN, 0),
        "image" => serve_managed_image(RUN, 0),
        "extended-cold" => serve_managed_extended(RUN, 0, false),
        "extended-image" => serve_managed_extended(RUN, 0, true),
        _ => unreachable!(),
    };
    if let Err(error) = result {
        eprintln!("{error}");
        std::process::exit(2);
    }
    std::process::exit(0);
}

// The child enters through the library API used by an embedding launcher. After its
// test harness has yielded stdout, every byte belongs to the normal native protocol.
pub(super) fn launch(lane: &'static str, seed: Vec<u8>) -> io::Result<WorkerProcess> {
    let executable = std::env::current_exe()?;
    let mut child = ChildGuard(
        Command::new(&executable)
            .args([
                "--ignored",
                "--exact",
                "transport::native_profile_streams::embedded_worker",
                "--nocapture",
                "--test-threads=1",
            ])
            .env(LANE_ENV, lane)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()?,
    );
    let mut input = child.0.stdin.take().unwrap();
    let mut output = BufReader::new(child.0.stdout.take().unwrap());
    let (tx, rx) = mpsc::sync_channel(1);
    let join = thread::spawn(move || {
        let bootstrap = (|| {
            let mut line = Vec::new();
            loop {
                line.clear();
                if output.read_until(b'\n', &mut line)? == 0 {
                    return Err(io_error("native entry point did not start"));
                }
                if line == MARKER {
                    break;
                }
            }
            if lane.starts_with("extended-") {
                line.clear();
                output.read_until(b'\n', &mut line)?;
                if Some(line.as_slice()) != wire_profile(NativeSolverProfile::Extended64).offer {
                    return Err(io_error("wrong extended startup offer"));
                }
            }
            input.write_all(&seed)?;
            input.write_all(b"\n")?;
            input.flush()?;
            let ready = Ready::read(output, RUN, 0)?;
            Ok((ready, input, seed))
        })();
        let _ = tx.send(bootstrap);
    });
    let result = rx.recv_timeout(START_TIMEOUT).map_err(io_error);
    if result.is_err() {
        child.kill()?;
    }
    join.join().expect("native bootstrap reader panicked");
    let (ready, owner, seed) = result??;
    child.0.stdin = Some(owner);
    let session = zenoh::open(config(Some(&ready.endpoint))?)
        .wait()
        .map_err(io_error)?;
    let mut peer = WorkerProcess {
        child,
        session,
        ready,
        key: key(RUN, 0),
        executable,
        seed,
        traffic: Traffic::default(),
        unavailable: false,
        packed_observations: true,
        native_work_timeout: REQUEST_TIMEOUT,
        packed_handoffs: false,
        supports_packed_handoffs: false,
        fault_after: None,
    };
    peer.confirm_ready()?;
    Ok(peer)
}

#[test]
fn public_cold_and_image_workers_resume_the_same_interval_on_each_native_profile()
-> Result<(), Box<dyn std::error::Error>> {
    let bodies = crate::physics::fixture();
    let step = SimulationStep::default();
    let terrain = None::<GroundPlane>;
    let request = |sequence, command| Request {
        run_id: RUN,
        worker_id: 0,
        sequence,
        command,
    };
    for extended in [false, true] {
        let (cold, restored, recipe) = if extended {
            (
                "extended-cold",
                "extended-image",
                serde_json::to_vec(&(
                    NativeSeedLayout::Extended64,
                    3u8,
                    step,
                    terrain,
                    &bodies[..1],
                ))?,
            )
        } else {
            ("cold", "image", serde_json::to_vec(&bodies[..1])?)
        };
        let mut worker = launch(cold, recipe)?;
        let first = request(1, WorkerCommand::Step { tick: 0 });
        let observed = worker.request(&first)?;
        assert_eq!(worker.request(&first)?, observed);
        let image = worker.fetch_image(1, 1)?;
        let bytes = if extended {
            WorkerProcess::encode_pool_image(3, &image)?
        } else {
            WorkerProcess::encode_restart_image(&image)?
        };
        let mut short = bytes.clone();
        short.pop();
        let mut changed = serde_json::to_value(&image)?;
        changed["digest"][0] = serde_json::json!(image.digest()[0] ^ 1);
        let changed: WorkerImage = serde_json::from_value(changed)?;
        let changed = if extended {
            WorkerProcess::encode_pool_image(3, &changed)?
        } else {
            WorkerProcess::encode_restart_image(&changed)?
        };
        for damaged in [short, changed] {
            let Err(error) = launch(restored, damaged) else {
                panic!("incomplete or checksum-failed checkpoint was accepted")
            };
            assert!(
                error.to_string().contains("worker rejected initial state"),
                "{error}"
            );
        }
        let second = request(2, WorkerCommand::Step { tick: 1 });
        let expected = worker.request(&second)?;
        worker.shutdown()?;
        let mut successor = launch(restored, bytes)?;
        let recovered = successor.fetch_image(1, 1)?;
        assert_eq!(
            WorkerProcess::encode_restart_image(&recovered)?,
            WorkerProcess::encode_restart_image(&image)?
        );
        assert_eq!(expected, successor.request(&second)?);
        successor.shutdown()?;

        // Width and profile are part of the construction recipe that produced the image.
        for (other_lane, seed) in [
            ("image", WorkerProcess::encode_pool_image(2, &image)?),
            (
                "extended-image",
                WorkerProcess::encode_restart_image(&image)?,
            ),
        ] {
            let Err(error) = launch(other_lane, seed) else {
                panic!("incompatible image accepted")
            };
            assert!(
                error.to_string().contains("worker rejected initial state"),
                "{error}"
            );
        }
    }
    for (lane, seed) in [
        (
            "cold",
            serde_json::to_vec(&(1u8, step, terrain, &bodies[..1]))?,
        ),
        (
            "extended-cold",
            serde_json::to_vec(&(
                NativeSeedLayout::Extended64,
                2u8,
                step,
                terrain,
                &bodies[..1],
            ))?,
        ),
    ] {
        let Err(error) = launch(lane, seed) else {
            panic!("invalid cold pool width accepted")
        };
        assert!(
            error.to_string().contains("worker rejected initial state"),
            "{error}"
        );
    }
    Ok(())
}
