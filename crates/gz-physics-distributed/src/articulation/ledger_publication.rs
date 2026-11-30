// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use std::{fs::File, io, path::Path};

use super::Ledger;

const STAGING: &str = "barrier.pending.gzhinge";

#[cfg(unix)]
use rustix::fs::{AtFlags, Mode, OFlags, fstat, open, openat, renameat, statat, unlinkat};

/// Keep every operation on one publication in the directory containing the
/// controller's leased marker, including cleanup if the directory is renamed.
pub(crate) struct PendingBarrier {
    #[cfg(unix)]
    directory: File,
    #[cfg(unix)]
    file: File,
    #[cfg(unix)]
    staged: bool,
    #[cfg(not(unix))]
    directory: std::path::PathBuf,
    #[cfg(not(unix))]
    file: Option<tempfile::NamedTempFile>,
}

impl Ledger {
    #[cfg(unix)]
    fn publication_directory(&self) -> io::Result<File> {
        // Opening for search on Linux preserves write+search-only sessions.
        // Each profile retains its own point for opening the directory for fsync.
        #[cfg(target_os = "linux")]
        let access = OFlags::PATH;
        #[cfg(not(target_os = "linux"))]
        let access = OFlags::RDONLY;
        let directory = open(
            &self.directory,
            access | OFlags::DIRECTORY | OFlags::CLOEXEC,
            Mode::empty(),
        )?;
        let named = statat(&directory, "controller.lock", AtFlags::empty())?;
        let held = fstat(&self.controller)?;
        if (named.st_dev, named.st_ino) != (held.st_dev, held.st_ino) {
            return Err(io::Error::other(
                "checkpoint directory no longer owns this controller lock",
            ));
        }
        Ok(directory.into())
    }

    /// A guarded reopener retains the reserved staging entry until its archive checks pass.
    pub(crate) fn reclaim_staging(&self) -> io::Result<()> {
        #[cfg(unix)]
        let result = unlinkat(self.publication_directory()?, STAGING, AtFlags::empty())
            .map_err(io::Error::from);
        #[cfg(not(unix))]
        let result = std::fs::remove_file(self.directory.join(STAGING));
        match result {
            Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(()),
            other => other,
        }
    }

    pub(crate) fn pending_barrier(&self) -> io::Result<PendingBarrier> {
        #[cfg(unix)]
        {
            let directory = self.publication_directory()?;
            let file = openat(
                &directory,
                STAGING,
                OFlags::RDWR | OFlags::CREATE | OFlags::EXCL | OFlags::CLOEXEC,
                Mode::RUSR | Mode::WUSR,
            )?;
            Ok(PendingBarrier {
                directory,
                file: file.into(),
                staged: true,
            })
        }
        #[cfg(not(unix))]
        {
            let file = tempfile::Builder::new()
                .prefix(STAGING)
                .rand_bytes(0)
                .tempfile_in(&self.directory)?;
            Ok(PendingBarrier {
                directory: self.directory.clone(),
                file: Some(file),
            })
        }
    }
}

impl PendingBarrier {
    pub(crate) fn file(&mut self) -> &mut File {
        #[cfg(unix)]
        {
            &mut self.file
        }
        #[cfg(not(unix))]
        {
            self.file
                .as_mut()
                .expect("unpublished barrier")
                .as_file_mut()
        }
    }

    pub(crate) fn directory_for_sync(&self) -> io::Result<File> {
        #[cfg(unix)]
        {
            Ok(openat(
                &self.directory,
                ".",
                OFlags::RDONLY | OFlags::DIRECTORY | OFlags::CLOEXEC,
                Mode::empty(),
            )?
            .into())
        }
        #[cfg(not(unix))]
        {
            File::open(&self.directory)
        }
    }

    pub(crate) fn persist(&mut self, destination: &Path) -> io::Result<()> {
        #[cfg(unix)]
        {
            let name = destination.file_name().expect("named checkpoint archive");
            renameat(&self.directory, STAGING, &self.directory, name)?;
            self.staged = false;
        }
        #[cfg(not(unix))]
        self.file
            .take()
            .expect("unpublished barrier")
            .persist(destination)?;
        Ok(())
    }
}

#[cfg(unix)]
impl Drop for PendingBarrier {
    fn drop(&mut self) {
        if self.staged {
            let _ = unlinkat(&self.directory, STAGING, AtFlags::empty());
        }
    }
}

#[cfg(all(test, unix))]
#[path = "../../tests/private/ledger_identity.rs"]
mod identity_tests;
