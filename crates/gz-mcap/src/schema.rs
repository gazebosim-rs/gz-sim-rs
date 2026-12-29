// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! The definitions of Gazebo messages, as MCAP holds them: a serialized
//! `FileDescriptorSet` with everything the message needs.
use gz_sim_proto::prost::Message;
use prost_types::{FileDescriptorProto, FileDescriptorSet};
use std::collections::{BTreeSet, HashMap};

/// What gz-sim-proto is generated from.
const DESCRIPTORS: &[u8] = include_bytes!("../../gz-sim-proto/schema-descriptor.pb");

pub struct Schemas {
    files: HashMap<String, FileDescriptorProto>,
    /// The file each message is in, and whether it begins with a `gz.msgs.Header`.
    messages: HashMap<String, (String, bool)>,
}

impl Schemas {
    pub fn new() -> Self {
        let set = FileDescriptorSet::decode(DESCRIPTORS).expect("gz-sim-proto checks its hash");
        let mut messages = HashMap::new();
        for file in &set.file {
            for message in &file.message_type {
                let stamped = message
                    .field
                    .iter()
                    .any(|field| field.number() == 1 && field.type_name() == ".gz.msgs.Header");
                messages.insert(
                    format!("{}.{}", file.package(), message.name()),
                    (file.name().to_owned(), stamped),
                );
            }
        }
        let files = set.file.into_iter();
        Self {
            files: files.map(|file| (file.name().to_owned(), file)).collect(),
            messages,
        }
    }

    /// Whether a message of this type begins with a header; nothing if there is
    /// no such type.
    pub fn stamped(&self, message_type: &str) -> Option<bool> {
        self.messages.get(message_type).map(|(_, stamped)| *stamped)
    }

    /// The definition of a type that exists.
    pub fn definition(&self, message_type: &str) -> Vec<u8> {
        let mut set = FileDescriptorSet::default();
        let (file, _) = &self.messages[message_type];
        self.collect(file, &mut BTreeSet::new(), &mut set.file);
        set.encode_to_vec()
    }

    /// `file` behind the files it imports, as readers expect them.
    fn collect(
        &self,
        file: &str,
        seen: &mut BTreeSet<String>,
        files: &mut Vec<FileDescriptorProto>,
    ) {
        if !seen.insert(file.to_owned()) {
            return;
        }
        let file = &self.files[file];
        for import in &file.dependency {
            self.collect(import, seen, files);
        }
        files.push(file.clone());
    }
}
