// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Records Gazebo topics to MCAP files that carry the definition of every
//! message in them, for Foxglove, Rerun and the `mcap` tools.
mod live;
mod schema;

pub use live::{Options, Summary, record};

use gz_sim_proto::{
    msgs::{Clock, Header, Time},
    prost::{self, Message, Name},
};
use schema::Schemas;
use std::{
    collections::{BTreeMap, HashMap, hash_map::Entry},
    io::{Seek, Write},
};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("not a Gazebo message type: {0:?}")]
    UnknownType(String),
    #[error("the {0} is malformed")]
    Malformed(String),
    #[error("cannot write the file: {}", reason(.0))]
    Mcap(#[from] mcap::McapError),
}

/// An I/O error says why only in its source.
fn reason(error: &mcap::McapError) -> String {
    let error: &(dyn std::error::Error + 'static) = error;
    error.source().unwrap_or(error).to_string()
}

/// Writes messages to one MCAP file at the simulation time of each: its header
/// stamp or, without one, the last clock message recorded before it.
pub struct Recorder<W: Write + Seek> {
    writer: mcap::Writer<W>,
    schemas: Schemas,
    /// By topic and message type.
    channels: HashMap<(String, String), Channel>,
    /// ns
    clock: u64,
}

struct Channel {
    id: u16,
    sequence: u32,
}

/// What every stamped Gazebo message begins with.
#[derive(Clone, PartialEq, prost::Message)]
#[prost(prost_path = "::gz_sim_proto::prost")]
struct Stamped {
    #[prost(message, optional, tag = "1")]
    header: Option<Header>,
}

impl<W: Write + Seek> Recorder<W> {
    pub fn new(writer: W) -> Result<Self, Error> {
        Ok(Self {
            writer: mcap::WriteOptions::new().create(writer)?,
            schemas: Schemas::new(),
            channels: HashMap::new(),
            clock: 0,
        })
    }

    /// `message_type` is a full name, such as `gz.msgs.Clock`. A message that is
    /// refused leaves the file as it was.
    pub fn write(&mut self, topic: &str, message_type: &str, message: &[u8]) -> Result<(), Error> {
        let malformed = |_| Error::Malformed(format!("{message_type} on {topic}"));
        let stamped = self
            .schemas
            .stamped(message_type)
            .ok_or_else(|| Error::UnknownType(message_type.into()))?;
        let is_clock = message_type == Clock::full_name();
        let stamp = if is_clock {
            Clock::decode(message).map_err(malformed)?.sim
        } else if stamped {
            let header = Stamped::decode(message).map_err(malformed)?.header;
            header.and_then(|header| header.stamp)
        } else {
            // Any message decodes as an empty one if its fields are well formed.
            <()>::decode(message).map_err(malformed)?;
            None
        };
        let time = stamp.as_ref().and_then(nanoseconds).unwrap_or(self.clock);
        if is_clock {
            self.clock = time;
        }
        let channel = match self.channels.entry((topic.into(), message_type.into())) {
            Entry::Occupied(entry) => entry.into_mut(),
            Entry::Vacant(entry) => {
                let definition = self.schemas.definition(message_type);
                let schema = self
                    .writer
                    .add_schema(message_type, "protobuf", &definition)?;
                let id = self
                    .writer
                    .add_channel(schema, topic, "protobuf", &BTreeMap::new())?;
                entry.insert(Channel { id, sequence: 0 })
            }
        };
        self.writer.write_to_known_channel(
            &mcap::records::MessageHeader {
                channel_id: channel.id,
                sequence: channel.sequence,
                log_time: time,
                publish_time: time,
            },
            message,
        )?;
        channel.sequence = channel.sequence.wrapping_add(1);
        Ok(())
    }

    /// Close the part of the file being written. Messages before this can be
    /// recovered if the program is killed; later ones cannot.
    pub fn flush(&mut self) -> Result<(), Error> {
        Ok(self.writer.flush()?)
    }

    /// Complete the file with its index.
    pub fn finish(mut self) -> Result<W, Error> {
        self.writer.finish()?;
        Ok(self.writer.into_inner())
    }
}

fn nanoseconds(time: &Time) -> Option<u64> {
    let seconds = u64::try_from(time.sec).ok()?.checked_mul(1_000_000_000)?;
    seconds.checked_add(u64::try_from(time.nsec).ok()?)
}
