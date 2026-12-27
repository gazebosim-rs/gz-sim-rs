// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! CPU pose-publisher leases and declarations owned exclusively by the publication IO thread.
use gz_sim_proto::{
    msgs::{Pose, PoseV},
    prost::Name,
};
use std::{
    collections::BTreeMap,
    sync::{
        Arc, Weak,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
};
use zenoh::{Wait, liveliness::LivelinessToken, pubsub::Publisher, qos::CongestionControl};

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub(super) struct PosePublisherId(uuid::Uuid);

/// Contains no Session, publisher, listener or liveliness declaration.
pub(super) struct PosePublisherOutput {
    id: PosePublisherId,
    endpoint: String,
    retired: mpsc::SyncSender<PosePublisherId>,
    dirty: Arc<AtomicBool>,
}
impl PosePublisherOutput {
    /// Validate the immutable setup binding without touching publication IO.
    pub(super) fn matches_endpoint(&self, endpoint: &str) -> bool {
        self.endpoint == endpoint
    }
}
impl Drop for PosePublisherOutput {
    fn drop(&mut self) {
        // A full wake channel already has work queued. IO also reconciles Weak
        // leases while declarations exist; notification loss cannot retain them.
        self.dirty.store(true, Ordering::Release);
        let _ = self.retired.try_send(self.id);
    }
}

/// Queueing a frame cannot extend the CPU lease's lifetime.
pub(super) struct PosePublisherJob {
    id: PosePublisherId,
    lease: Weak<PosePublisherOutput>,
    bytes: Vec<u8>,
}
impl PosePublisherJob {
    pub(super) fn new(output: &Arc<PosePublisherOutput>, bytes: Vec<u8>) -> Self {
        Self {
            id: output.id,
            lease: Arc::downgrade(output),
            bytes,
        }
    }
}

struct Declaration {
    key: String,
    message: String,
    lease: Weak<PosePublisherOutput>,
    publisher: Publisher<'static>,
    _presence: LivelinessToken,
}
/// Construct, reconcile, publish and drop only on the world's publication IO owner.
pub(super) struct PosePublisherDeclarations {
    entries: BTreeMap<PosePublisherId, Declaration>,
    dirty: Option<Arc<AtomicBool>>,
}
impl PosePublisherDeclarations {
    pub(super) fn new() -> Self {
        Self {
            entries: BTreeMap::new(),
            dirty: None,
        }
    }

    pub(super) fn get_or_create(
        &mut self,
        session: &zenoh::Session,
        key: String,
        vector: bool,
        process: &str,
        node: &str,
        retired: mpsc::SyncSender<PosePublisherId>,
    ) -> zenoh::Result<Arc<PosePublisherOutput>> {
        self.reconcile(session.is_closed());
        if session.is_closed() {
            return Err("world session is closed".into());
        }
        let message = if vector {
            PoseV::full_name()
        } else {
            Pose::full_name()
        };
        // Topic sharing is resolved at setup, not by retaining a second CPU registry.
        if let Some((&id, entry)) = self.entries.iter().find(|(_, entry)| entry.key == key) {
            if let Some(output) = entry.lease.upgrade() {
                if entry.message != message {
                    return Err("a pose-publisher key has one message type".into());
                }
                return Ok(output);
            }
            // Arc's strong count reaches zero before the CPU destructor sets dirty.
            self.entries.remove(&id);
            if self.entries.is_empty() {
                self.dirty = None;
            }
        }
        let token = crate::world_io::presence(&key, process, node, "MP", &message)?;
        let publisher = session
            .declare_publisher(key.clone())
            .congestion_control(CongestionControl::Drop)
            .wait()?;
        let presence = session.liveliness().declare_token(token).wait()?;
        if session.is_closed() {
            return Err("world session closed during pose-publisher setup".into());
        }
        let dirty = self
            .dirty
            .get_or_insert_with(|| Arc::new(AtomicBool::new(false)));
        let output = Arc::new(PosePublisherOutput {
            id: PosePublisherId(uuid::Uuid::new_v4()),
            endpoint: key.clone(),
            retired,
            dirty: Arc::clone(dirty),
        });
        self.entries.insert(
            output.id,
            Declaration {
                key,
                message,
                lease: Arc::downgrade(&output),
                publisher,
                _presence: presence,
            },
        );
        Ok(output)
    }

    pub(super) fn reconcile(&mut self, session_closed: bool) {
        if session_closed {
            self.entries = BTreeMap::new();
            self.dirty = None;
        } else if self
            .dirty
            .as_ref()
            .is_some_and(|dirty| dirty.swap(false, Ordering::AcqRel))
        {
            self.entries
                .retain(|_, entry| entry.lease.strong_count() != 0);
            if self.entries.is_empty() {
                self.entries = BTreeMap::new();
                self.dirty = None;
            }
        }
    }

    pub(super) fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// False means an unsent retired/stale frame was cancelled. A put admitted
    /// before the final CPU drop may finish; no strong CPU lease is held by IO.
    pub(super) fn publish(&self, job: PosePublisherJob) -> zenoh::Result<bool> {
        let Some(entry) = self.entries.get(&job.id) else {
            return Ok(false);
        };
        if !Weak::ptr_eq(&entry.lease, &job.lease) || job.lease.strong_count() == 0 {
            return Ok(false);
        }
        entry
            .publisher
            .put(job.bytes)
            .attachment(entry.message.as_str())
            .wait()?;
        Ok(true)
    }
}

#[cfg(test)]
#[path = "../tests/private/pose_io.rs"]
mod tests;
