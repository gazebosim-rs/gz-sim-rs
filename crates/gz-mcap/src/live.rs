// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Recording the topics of a running simulator over Zenoh.
use crate::{Error, Recorder};
use gz_sim_server::ServerOptions;
use std::{
    io::{Seek, Write},
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
        mpsc::{RecvTimeoutError, channel},
    },
    time::{Duration, Instant},
};
use zenoh::{
    Session, Wait,
    key_expr::OwnedKeyExpr,
    sample::{Sample, SampleKind},
};

/// How soon a recording notices that it should stop.
const POLL: Duration = Duration::from_millis(50);

/// What a recording that is killed may lose, besides what waits to be written.
const FLUSH: Duration = Duration::from_secs(1);

/// What to record.
#[derive(Clone, Debug)]
pub struct Options {
    /// What the key of every topic begins with, `@/partition@`.
    prefix: String,
    keys: Vec<OwnedKeyExpr>,
    max_queued_bytes: usize,
}

impl Options {
    /// `topics`, in the partition of `server`, are names such as `/clock` or
    /// Zenoh key expressions such as `/world/**`. None may match a topic of
    /// another. Messages that would wait to be written beyond
    /// `max_queued_bytes` are lost.
    pub fn new(
        server: &ServerOptions,
        topics: &[String],
        max_queued_bytes: usize,
    ) -> zenoh::Result<Self> {
        let server = ServerOptions {
            partition: server.partition.clone(),
            ..Default::default()
        };
        let clock = server.topic_key("/clock")?;
        let prefix = clock.trim_end_matches("/clock");
        if prefix.contains(['*', '$']) {
            return Err(format!("partition {:?} has a wildcard", server.partition).into());
        }
        let mut keys: Vec<OwnedKeyExpr> = Vec::new();
        for topic in topics {
            if !topic.starts_with('/') {
                return Err(format!("topic {topic:?} does not begin with /").into());
            }
            let key = OwnedKeyExpr::new(format!("{prefix}{topic}"))?;
            if keys.iter().any(|other| other.intersects(&key)) {
                return Err(format!("topic {topic:?} is chosen twice").into());
            }
            keys.push(key);
        }
        Ok(Self {
            prefix: prefix.into(),
            keys,
            max_queued_bytes,
        })
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Summary {
    pub written: u64,
    /// Lost because the file could not keep up.
    pub dropped: u64,
    /// Not Gazebo messages, so not written.
    pub refused: u64,
}

/// A copy, since a sample keeps the whole network buffer it arrived in.
struct Queued {
    topic: String,
    kind: String,
    payload: Vec<u8>,
}

impl Queued {
    fn new(sample: &Sample, prefix: usize) -> Self {
        let kind = sample.attachment().map(|kind| kind.to_bytes());
        Self {
            topic: sample.key_expr().as_str()[prefix..].into(),
            kind: String::from_utf8_lossy(kind.as_deref().unwrap_or_default()).into_owned(),
            payload: sample.payload().to_bytes().into_owned(),
        }
    }

    fn size(&self) -> usize {
        size_of::<Self>() + self.topic.len() + self.kind.len() + self.payload.len()
    }
}

/// Record until `stop` is set, then write what has arrived and finish the file.
/// A sensor that runs only while it is read runs while it is recorded.
pub fn record<W: Write + Seek>(
    session: &Session,
    options: &Options,
    mut recorder: Recorder<W>,
    stop: &AtomicBool,
) -> zenoh::Result<(W, Summary)> {
    let (sender, messages) = channel::<Queued>();
    let (queued, dropped) = (Arc::new(AtomicUsize::new(0)), Arc::new(AtomicU64::new(0)));
    let mut subscribers = Vec::new();
    for key in &options.keys {
        let (sender, limit) = (sender.clone(), options.max_queued_bytes);
        let (queued, dropped) = (Arc::clone(&queued), Arc::clone(&dropped));
        let prefix = options.prefix.len();
        let subscriber = session.declare_subscriber(key).callback(move |sample| {
            if sample.kind() != SampleKind::Put {
                return;
            }
            let message = Queued::new(&sample, prefix);
            let size = message.size();
            if queued.fetch_add(size, Ordering::Relaxed) + size > limit {
                queued.fetch_sub(size, Ordering::Relaxed);
                dropped.fetch_add(1, Ordering::Relaxed);
            } else {
                // It fails only once the recording has ended.
                drop(sender.send(message));
            }
        });
        subscribers.push(subscriber.wait()?);
    }
    drop(sender);
    let mut summary = Summary::default();
    let mut flushed = Instant::now();
    loop {
        match messages.recv_timeout(POLL) {
            Ok(message) => {
                queued.fetch_sub(message.size(), Ordering::Relaxed);
                match recorder.write(&message.topic, &message.kind, &message.payload) {
                    Ok(()) => summary.written += 1,
                    Err(error @ Error::Mcap(_)) => return Err(error.into()),
                    Err(_) => summary.refused += 1,
                }
            }
            Err(RecvTimeoutError::Timeout) => {}
            // What had arrived is written.
            Err(RecvTimeoutError::Disconnected) => break,
        }
        if flushed.elapsed() > FLUSH {
            recorder.flush()?;
            flushed = Instant::now();
        }
        if stop.load(Ordering::Relaxed) {
            subscribers.clear();
        }
    }
    summary.dropped = dropped.load(Ordering::Relaxed);
    Ok((recorder.finish()?, summary))
}
