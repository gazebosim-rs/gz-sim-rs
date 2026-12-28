// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! What a file holds, read back with the `mcap` crate.
use gz_mcap::{Error, Options, Recorder, Summary, record};
use gz_sim_proto::{
    msgs::{Boolean, Clock, Header, LaserScan, PoseV, Time},
    prost::{Message, Name},
};
use gz_sim_server::ServerOptions;
use prost_types::FileDescriptorSet;
use std::{
    collections::BTreeSet,
    io::{self, Cursor, Seek, SeekFrom, Write},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
    },
    time::{Duration, Instant},
};
use zenoh::{Session, Wait};

fn time(sec: i64, nsec: i32) -> Option<Time> {
    Some(Time { sec, nsec })
}

fn header(stamp: Option<Time>) -> Option<Header> {
    Some(Header {
        stamp,
        ..Default::default()
    })
}

fn recorder() -> Recorder<Cursor<Vec<u8>>> {
    Recorder::new(Cursor::new(Vec::new())).unwrap()
}

fn write<M: Message + Name>(recorder: &mut Recorder<Cursor<Vec<u8>>>, topic: &str, message: &M) {
    recorder
        .write(topic, &M::full_name(), &message.encode_to_vec())
        .unwrap();
}

fn read(recorder: Recorder<Cursor<Vec<u8>>>) -> Vec<mcap::Message<'static>> {
    let file = recorder.finish().unwrap().into_inner();
    let messages = mcap::MessageStream::new(&file).unwrap();
    let owned = messages.map(|message| {
        let message = message.unwrap();
        mcap::Message {
            data: message.data.into_owned().into(),
            ..message
        }
    });
    owned.collect()
}

#[test]
fn messages_keep_their_bytes_topic_type_and_order() {
    let mut recorder = recorder();
    let scan = LaserScan {
        header: header(time(1, 5)),
        ranges: vec![1.5, 2.5],
        ..Default::default()
    };
    write(&mut recorder, "/scan", &scan);
    write(&mut recorder, "/scan", &scan);
    write(&mut recorder, "/other", &scan);
    let read = read(recorder);
    let rows: Vec<_> = read
        .iter()
        .map(|message| (message.channel.topic.as_str(), message.sequence))
        .collect();
    assert_eq!(rows, [("/scan", 0), ("/scan", 1), ("/other", 0)]);
    for message in &read {
        assert_eq!(message.data[..], scan.encode_to_vec());
        assert_eq!(message.channel.message_encoding, "protobuf");
        let schema = message.channel.schema.as_ref().unwrap();
        assert_eq!(schema.name, "gz.msgs.LaserScan");
        assert_eq!(schema.encoding, "protobuf");
    }
}

#[test]
fn a_schema_defines_its_message_and_what_it_uses_and_nothing_else() {
    let mut recorder = recorder();
    write(&mut recorder, "/poses", &PoseV::default());
    let read = read(recorder);
    let schema = read[0].channel.schema.as_ref().unwrap();
    let set = FileDescriptorSet::decode(&schema.data[..]).unwrap();
    let mut defined = BTreeSet::new();
    for file in &set.file {
        // Readers build files in order, so a file follows its imports.
        for import in &file.dependency {
            assert!(
                defined.contains(import.as_str()),
                "{} needs {import}",
                file.name()
            );
        }
        defined.insert(file.name());
    }
    let expected = ["header", "pose", "pose_v", "quaternion", "time", "vector3d"];
    let expected = expected.map(|name| format!("gz/msgs/{name}.proto"));
    assert_eq!(defined, expected.iter().map(String::as_str).collect());
}

#[test]
fn messages_are_at_the_simulation_time_of_their_stamp_or_the_last_clock() {
    let mut recorder = recorder();
    write(&mut recorder, "/flag", &Boolean::default());
    let clock = Clock {
        // Not the time of the message.
        header: header(time(99, 0)),
        sim: time(2, 7),
        ..Default::default()
    };
    write(&mut recorder, "/clock", &clock);
    write(&mut recorder, "/flag", &Boolean::default());
    for stamp in [time(3, 1), time(-1, 0), None] {
        let poses = PoseV {
            header: header(stamp),
            ..Default::default()
        };
        write(&mut recorder, "/poses", &poses);
    }
    // It has no header.
    write(&mut recorder, "/time", &time(50, 0).unwrap());
    let read = read(recorder);
    let times: Vec<_> = read.iter().map(|message| message.log_time).collect();
    let clock = 2_000_000_007;
    assert_eq!(times, [0, clock, clock, 3_000_000_001, clock, clock, clock]);
    assert!(
        read.iter()
            .all(|message| message.publish_time == message.log_time)
    );
}

#[test]
fn what_is_not_a_gazebo_message_is_refused_and_not_written() {
    let mut recorder = recorder();
    for name in ["", "gz.msgs.Nothing", "Clock", "google.protobuf.Nothing"] {
        let error = recorder.write("/topic", name, &[]).unwrap_err();
        assert!(matches!(error, Error::UnknownType(kind) if kind == name));
    }
    for name in ["gz.msgs.Clock", "gz.msgs.LaserScan", "gz.msgs.Time"] {
        let error = recorder.write("/topic", name, &[0xff]).unwrap_err();
        assert_eq!(
            error.to_string(),
            format!("the {name} on /topic is malformed")
        );
    }
    assert!(read(recorder).is_empty());
}

/// A file on a disk with `room` bytes left.
struct Disk {
    file: Cursor<Vec<u8>>,
    room: u64,
}

impl Write for Disk {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if self.file.position() + bytes.len() as u64 > self.room {
            return Err(io::ErrorKind::StorageFull.into());
        }
        self.file.write(bytes)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Seek for Disk {
    fn seek(&mut self, to: SeekFrom) -> io::Result<u64> {
        self.file.seek(to)
    }
}

#[test]
fn a_full_disk_is_an_error_at_every_stage() {
    let disk = |room| Disk {
        file: Cursor::new(Vec::new()),
        room,
    };
    let full = |error: Error| {
        let expected = io::Error::from(io::ErrorKind::StorageFull).to_string();
        assert!(matches!(error, Error::Mcap(_)));
        assert!(error.to_string().contains(&expected), "{error}");
    };
    full(Recorder::new(disk(1)).err().unwrap());
    let write = |recorder: &mut Recorder<Disk>| {
        recorder.write("/clock", "gz.msgs.Clock", &Clock::default().encode_to_vec())
    };
    let mut stages = [false; 2];
    for room in (100..4000).step_by(100) {
        let Ok(mut recorder) = Recorder::new(disk(room)) else {
            continue;
        };
        match write(&mut recorder) {
            Err(error) => {
                stages[0] = true;
                full(error);
            }
            Ok(()) => {
                if let Err(error) = recorder.finish() {
                    stages[1] = true;
                    full(error);
                }
            }
        }
    }
    assert_eq!(stages, [true; 2]);
}

fn isolated_session() -> Session {
    let mut config = zenoh::Config::default();
    for (key, value) in [
        ("scouting/multicast/enabled", "false"),
        ("scouting/gossip/enabled", "false"),
        ("listen/endpoints", "[]"),
    ] {
        config.insert_json5(key, value).unwrap();
    }
    zenoh::open(config).wait().unwrap()
}

/// Every scan of a partition that clocks and more topics are renamed in.
fn scans(partition: &str, max_queued_bytes: usize) -> zenoh::Result<Options> {
    let mut server = ServerOptions {
        partition: partition.into(),
        ..Default::default()
    };
    server.add_topic_remap("/clock", "/sim_time").unwrap();
    Options::new(&server, &["/scan".into()], max_queued_bytes)
}

fn publish_scan(session: &Session, ranges: usize) {
    let scan = LaserScan {
        ranges: vec![1.; ranges],
        ..Default::default()
    };
    let put = session.put("@/test@/scan", scan.encode_to_vec());
    put.attachment(LaserScan::full_name()).wait().unwrap();
}

#[test]
fn a_recording_ends_when_its_disk_is_full() {
    let session = isolated_session();
    let options = scans("test", usize::MAX).unwrap();
    let recorder = Recorder::new(Disk {
        file: Cursor::new(Vec::new()),
        room: 100_000,
    })
    .unwrap();
    let recording = std::thread::spawn({
        let session = session.clone();
        move || record(&session, &options, recorder, &AtomicBool::new(false)).map(|_| ())
    });
    // Nothing reads the topic at first.
    while !recording.is_finished() {
        publish_scan(&session, 50_000);
    }
    let error = recording.join().unwrap().unwrap_err();
    assert!(
        error.to_string().starts_with("cannot write the file"),
        "{error}"
    );
}

/// A file that writes only while it is not held.
struct Gated {
    file: Cursor<Vec<u8>>,
    gate: Arc<Mutex<()>>,
    written: Arc<AtomicUsize>,
}

impl Write for Gated {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        let _open = self.gate.lock().unwrap();
        self.written.fetch_add(bytes.len(), Ordering::Relaxed);
        self.file.write(bytes)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Seek for Gated {
    fn seek(&mut self, to: SeekFrom) -> io::Result<u64> {
        self.file.seek(to)
    }
}

#[test]
fn what_waits_when_a_recording_stops_is_written_and_room_is_reused() {
    const SCAN: usize = 80_000;
    let session = isolated_session();
    // Room for ten scans of 10,000 ranges.
    let options = scans("test", 11 * SCAN).unwrap();
    let (gate, stop) = (Arc::new(Mutex::new(())), Arc::new(AtomicBool::new(false)));
    let written = Arc::new(AtomicUsize::new(0));
    let recorder = Recorder::new(Gated {
        file: Cursor::new(Vec::new()),
        gate: Arc::clone(&gate),
        written: Arc::clone(&written),
    })
    .unwrap();
    let recording = std::thread::spawn({
        let (session, stop) = (session.clone(), Arc::clone(&stop));
        move || record(&session, &options, recorder, &stop).unwrap().1
    });
    let probe = session.declare_publisher("@/test@/scan").wait().unwrap();
    let end = Instant::now() + Duration::from_secs(10);
    while !probe.matching_status().wait().unwrap().matching() {
        assert!(Instant::now() < end, "nothing reads the topic");
        std::thread::yield_now();
    }
    // Far more than fits at once, each after the last was written.
    for scan in 1..=40 {
        publish_scan(&session, 10_000);
        while written.load(Ordering::Relaxed) < scan * SCAN {
            assert!(Instant::now() < end, "scan {scan} was not written");
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    let held = gate.lock().unwrap();
    for _ in 0..8 {
        publish_scan(&session, 10_000);
    }
    stop.store(true, Ordering::Relaxed);
    std::thread::sleep(Duration::from_millis(100));
    drop(held);
    let expected = Summary {
        written: 48,
        ..Default::default()
    };
    assert_eq!(recording.join().unwrap(), expected);
}

#[test]
fn a_partition_with_a_wildcard_is_refused() {
    for partition in ["a/**/b", "*", "a$*"] {
        let error = scans(partition, 1).unwrap_err().to_string();
        assert_eq!(error, format!("partition {partition:?} has a wildcard"));
    }
}
