// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use std::{
    sync::{Mutex, MutexGuard},
    thread::{self, ThreadId},
};

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Error {
    Value(String),
    Runtime(String),
}

impl Error {
    pub(crate) fn value(message: impl Into<String>) -> Self {
        Self::Value(message.into())
    }
    pub(crate) fn runtime(message: impl Into<String>) -> Self {
        Self::Runtime(message.into())
    }
}

/// Check affinity before attempting the nonblocking lock, including on close.
/// A detached caller never owns a Python reference or an already-locked guard.
pub(crate) struct Owner<T> {
    creator: ThreadId,
    value: Mutex<T>,
}

impl<T> Owner<T> {
    pub(crate) fn new(value: T) -> Self {
        Self {
            creator: thread::current().id(),
            value: Mutex::new(value),
        }
    }

    pub(crate) fn check_thread(&self) -> Result<(), Error> {
        if self.creator != thread::current().id() {
            return Err(Error::runtime(
                "object belongs to a different creator thread",
            ));
        }
        Ok(())
    }

    pub(crate) fn get(&self) -> Result<MutexGuard<'_, T>, Error> {
        self.check_thread()?;
        self.value
            .try_lock()
            .map_err(|_| Error::runtime("object is busy or poisoned"))
    }
}
