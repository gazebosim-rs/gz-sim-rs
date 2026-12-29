// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! The program against a publisher on another Zenoh session.
use gz_sim_proto::{
    msgs::{Clock, Time},
    prost::{Message, Name},
};
use std::{
    path::Path,
    process::{Child, Command, Output, Stdio},
    thread::sleep,
    time::{Duration, Instant},
};
use zenoh::{Session, Wait};

const SOON: Duration = Duration::from_secs(10);

struct Program(Option<Child>);

impl Program {
    fn stop(mut self, signal: &str) -> Output {
        let child = self.0.take().unwrap();
        let status = Command::new("kill")
            .args([signal, &child.id().to_string()])
            .status();
        assert!(status.unwrap().success());
        child.wait_with_output().unwrap()
    }
}

impl Drop for Program {
    fn drop(&mut self) {
        if let Some(mut child) = self.0.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

/// A session that listens, and the configuration of one that connects to it.
fn network(directory: &Path) -> Session {
    let config = |mode: &str, listen: &[&str], connect: &[String]| {
        serde_json::json!({
            "mode": mode, "listen": {"endpoints": listen}, "connect": {"endpoints": connect},
            "scouting": {"multicast": {"enabled": false}, "gossip": {"enabled": false}}
        })
        .to_string()
    };
    let listener = zenoh::Config::from_json5(&config("peer", &["tcp/127.0.0.1:0"], &[])).unwrap();
    let session = zenoh::open(listener).wait().unwrap();
    let endpoint = session.info().locators().wait()[0].to_string();
    std::fs::write(
        directory.join("client.json"),
        config("client", &[], &[endpoint]),
    )
    .unwrap();
    session
}

fn program(directory: &Path, args: &[&str]) -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_gz-mcap"));
    command
        .arg(directory.join("run.mcap"))
        .args(args)
        .env("GZ_PARTITION", "recorded")
        .env("ZENOH_CONFIG", directory.join("client.json"))
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    command
}

fn clock(nsec: i32) -> Vec<u8> {
    let sim = Some(Time {
        nsec,
        ..Default::default()
    });
    Clock {
        sim,
        ..Default::default()
    }
    .encode_to_vec()
}

fn await_reader(session: &Session, key: &str) {
    let probe = session.declare_publisher(key.to_owned()).wait().unwrap();
    let end = Instant::now() + SOON;
    while !probe.matching_status().wait().unwrap().matching() {
        assert!(Instant::now() < end, "nothing reads {key}");
        sleep(Duration::from_millis(5));
    }
}

/// Publish `messages` clocks to a recording, and return what it says and holds.
fn recorded(signal: &str, args: &[&str], messages: i32) -> (String, Vec<(String, u64)>) {
    let directory = tempfile::tempdir().unwrap();
    let session = network(directory.path());
    let child = program(directory.path(), args).spawn().unwrap();
    let child = Program(Some(child));
    await_reader(&session, "@/recorded@/clock");
    for nsec in 1..=messages {
        // Another partition, another topic, a stranger and a clock.
        for (key, kind) in [
            ("@/other@/clock", Clock::full_name()),
            ("@/recorded@/world/w/clock", Clock::full_name()),
            ("@/recorded@/clock", "stranger".into()),
            ("@/recorded@/clock", Clock::full_name()),
        ] {
            let put = session.put(key, clock(nsec)).attachment(kind);
            put.congestion_control(zenoh::qos::CongestionControl::Block)
                .wait()
                .unwrap();
        }
    }
    // It is not a message.
    session.delete("@/recorded@/clock").wait().unwrap();
    // For the last to cross the loopback connection.
    sleep(Duration::from_secs(1));
    let output = child.stop(signal);
    assert!(output.status.success(), "{output:?}");
    let file = std::fs::read(directory.path().join("run.mcap")).unwrap();
    // Only a finished file has a summary.
    assert!(mcap::Summary::read(&file).unwrap().is_some());
    let rows = mcap::MessageStream::new(&file).unwrap().map(|message| {
        let message = message.unwrap();
        (message.channel.topic.clone(), message.log_time)
    });
    (String::from_utf8(output.stdout).unwrap(), rows.collect())
}

#[test]
fn every_topic_of_the_partition_is_recorded_until_a_signal() {
    let (said, rows) = recorded("-INT", &[], 50);
    assert_eq!(said, "100 messages written, 0 dropped, 50 refused\n");
    let expected = (1..=50).flat_map(|at| [("/world/w/clock", at), ("/clock", at)]);
    assert!(
        rows.iter()
            .map(|(topic, at)| (topic.as_str(), *at))
            .eq(expected)
    );
}

#[test]
fn only_the_chosen_topics_are_recorded() {
    let (said, rows) = recorded("-TERM", &["--topic", "/clock", "--topic", "/a/*"], 3);
    assert_eq!(said, "3 messages written, 0 dropped, 3 refused\n");
    let expected = (1..=3).map(|at| ("/clock".to_owned(), at));
    assert_eq!(rows, expected.collect::<Vec<_>>());
}

#[test]
fn messages_beyond_the_queue_are_counted_not_kept() {
    let (said, rows) = recorded(
        "-TERM",
        &["--max-queued-bytes", "1", "--topic", "/clock"],
        3,
    );
    assert_eq!(said, "0 messages written, 6 dropped, 0 refused\n");
    assert_eq!(rows, []);
}

#[test]
fn mistakes_are_refused_and_an_older_file_is_kept() {
    let directory = tempfile::tempdir().unwrap();
    let _session = network(directory.path());
    let file = directory.path().join("run.mcap");
    for (topics, reason) in [
        (&["clock"][..], "topic \"clock\" does not begin with /"),
        (&["/clock", "/*"], "topic \"/*\" is chosen twice"),
        (&["/a//b"], "Invalid Key Expr"),
    ] {
        let topics: Vec<_> = topics.iter().flat_map(|topic| ["--topic", topic]).collect();
        let output = program(directory.path(), &topics).output().unwrap();
        assert!(!output.status.success());
        let said = String::from_utf8(output.stderr).unwrap();
        assert!(said.starts_with(reason), "{said}");
        assert!(!file.exists());
    }
    for (variable, value) in [("GZ_PARTITION", "a@b"), ("ZENOH_CONFIG", "missing.json")] {
        let mut command = program(directory.path(), &[]);
        let output = command.env(variable, value).output().unwrap();
        assert!(!output.status.success() && !output.stderr.is_empty());
        assert!(!file.exists());
    }
    std::fs::write(&file, "older").unwrap();
    let output = program(directory.path(), &[]).output().unwrap();
    assert!(!output.status.success());
    assert_eq!(std::fs::read(&file).unwrap(), b"older");
}

#[test]
fn a_configuration_that_cannot_be_read_is_an_error() {
    let directory = tempfile::tempdir().unwrap();
    let output = program(directory.path(), &[]).output().unwrap();
    assert!(!output.status.success());
    let said = String::from_utf8(output.stderr).unwrap();
    let file = directory.path().join("client.json");
    let named = format!("ZENOH_CONFIG {}: ", file.display());
    assert!(said.starts_with(&named), "{said}");
    assert!(!directory.path().join("run.mcap").exists());
}

#[test]
fn a_killed_recording_keeps_all_but_its_last_moments() {
    let directory = tempfile::tempdir().unwrap();
    let session = network(directory.path());
    let mut child = Program(Some(program(directory.path(), &[]).spawn().unwrap()));
    await_reader(&session, "@/recorded@/clock");
    let file = directory.path().join("run.mcap");
    let end = Instant::now() + SOON;
    // What a reader finds in a file without an end.
    let found = || {
        let file = std::fs::read(&file).unwrap();
        let options = mcap::read::Options::IgnoreEndMagic;
        let messages = mcap::MessageStream::new_with_options(&file, options.into()).unwrap();
        messages.take_while(|message| message.is_ok()).count()
    };
    // Without a pause that it could wait for.
    while found() == 0 {
        assert!(Instant::now() < end, "nothing was written");
        let put = session.put("@/recorded@/clock", clock(1));
        put.attachment(Clock::full_name()).wait().unwrap();
        sleep(Duration::from_millis(5));
    }
    child.0.as_mut().unwrap().kill().unwrap();
    child.0.take().unwrap().wait().unwrap();
    assert!(found() > 0);
}
