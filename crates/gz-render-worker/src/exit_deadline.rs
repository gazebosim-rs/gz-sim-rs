// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A worker-owned final backstop for an unusable reply channel.
use rustix::event::{PollFd, PollFlags, poll};
use rustix::process::{Pid, Signal, kill_process};
use std::{
    io,
    net::Shutdown,
    os::unix::net::UnixStream,
    sync::mpsc::{self, Receiver, RecvTimeoutError, SyncSender},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

const FAILURE_GRACE: Duration = Duration::from_secs(8);

pub(super) struct ExitDeadline {
    target: Pid,
    trigger: Option<(SyncSender<Instant>, UnixStream)>,
    thread: Option<JoinHandle<()>>,
}

impl ExitDeadline {
    // Production passes its own PID. Tests retain ownership of a live child
    // through signaling, watcher join and reaping; they never target strangers.
    pub(super) fn new(target: Pid) -> io::Result<Self> {
        let (trigger, incoming) = mpsc::sync_channel(1);
        let (wake, listener) = UnixStream::pair()?;
        let thread = thread::Builder::new()
            .name("render-exit-deadline".into())
            .spawn(move || watch(incoming, listener, target))?;
        Ok(Self {
            target,
            trigger: Some((trigger, wake)),
            thread: Some(thread),
        })
    }

    pub(super) fn arm(&self) {
        self.arm_at(Instant::now() + FAILURE_GRACE);
    }

    fn arm_at(&self, deadline: Instant) {
        let (trigger, wake) = self.trigger.as_ref().expect("live exit guard owns sender");
        signal_deadline(trigger, self.target, deadline);
        if wake.shutdown(Shutdown::Write).is_err() {
            let _ = kill_process(self.target, Signal::KILL);
        }
    }
}

fn signal_deadline(trigger: &SyncSender<Instant>, target: Pid, deadline: Instant) {
    if trigger.try_send(deadline).is_err() {
        // A closed or saturated handoff cannot silently leave exit unguarded.
        // Under the supported process permissions, self-SIGKILL never returns.
        let _ = kill_process(target, Signal::KILL);
    }
}

fn watch(incoming: Receiver<Instant>, listener: UnixStream, target: Pid) {
    let output = io::stdout();
    // A pipe writer reports POLLERR when its final reader closes, even if no
    // render command is in flight. Request no write readiness on this fd.
    let mut events = [
        PollFd::new(&output, PollFlags::empty()),
        PollFd::new(&listener, PollFlags::IN),
    ];
    // On an unrecoverable poll error use the same bounded shutdown path.
    let _ = rustix::io::retry_on_intr(|| poll(&mut events, None));
    let lost = Instant::now() + FAILURE_GRACE;
    match incoming.recv_timeout(FAILURE_GRACE) {
        Ok(deadline) => thread::sleep(deadline.min(lost).saturating_duration_since(Instant::now())),
        Err(RecvTimeoutError::Disconnected) => return, // orderly shutdown
        Err(RecvTimeoutError::Timeout) => {}           // no requests after peer loss
    }
    let _ = kill_process(target, Signal::KILL);
}

impl Drop for ExitDeadline {
    fn drop(&mut self) {
        // Healthy exits cancel and join the parked watcher. Fatal reply exits
        // call process::exit instead, so neither this join nor GPU Drop runs.
        self.trigger.take();
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

#[cfg(test)]
#[path = "../tests/private/exit_deadline.rs"]
mod tests;
