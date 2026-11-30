// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use crate::articulation::ArticulationError;
use sha2::{Digest, Sha256};
use std::{
    fs::File,
    io::{self, Read},
    path::Path,
};

/// Open the archive without waiting for a pipe writer and check the actual descriptor.
pub(crate) fn open_archive(path: &Path, require_published_entry: bool) -> io::Result<File> {
    Ok(open_with_length(path, require_published_entry)?.0)
}

fn open_with_length(path: &Path, require_published_entry: bool) -> io::Result<(File, u64)> {
    let mut options = File::options();
    options.read(true);
    #[cfg(unix)]
    {
        use rustix::fs::OFlags;
        use std::os::unix::fs::OpenOptionsExt;
        let mut flags = OFlags::NONBLOCK;
        if require_published_entry {
            flags |= OFlags::NOFOLLOW;
        }
        options.custom_flags(flags.bits() as i32);
    }
    #[cfg(not(unix))]
    if require_published_entry && path.symlink_metadata()?.is_symlink() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "expected a published archive entry",
        ));
    }
    let file = options.open(path)?;
    let metadata = file.metadata()?;
    if !metadata.is_file() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "expected a regular archive file",
        ));
    }
    Ok((file, metadata.len()))
}

/// The shared durable layout is an eight-byte format tag, SHA-256, and payload.
pub(crate) struct Envelope<'a> {
    max_bytes: usize,
    // An empty list lets the decoder resolve tags that depend on the payload.
    magics: &'a [[u8; 8]],
    invalid: &'static str,
}

impl<'a> Envelope<'a> {
    pub(crate) const fn new(
        max_bytes: usize,
        magics: &'a [[u8; 8]],
        invalid: &'static str,
    ) -> Self {
        Self {
            max_bytes,
            magics,
            invalid,
        }
    }

    pub(crate) fn read_file(
        &self,
        path: &Path,
        require_published_entry: bool,
    ) -> Result<Vec<u8>, ArticulationError> {
        let (file, length) = open_with_length(path, require_published_entry)?;
        self.read(file, length)
    }

    pub(crate) fn read_stream(&self, input: impl Read) -> Result<Vec<u8>, ArticulationError> {
        self.read(input, 0)
    }

    fn read(&self, input: impl Read, known_length: u64) -> Result<Vec<u8>, ArticulationError> {
        if known_length > self.max_bytes as u64 {
            return Err(ArticulationError::Invalid(self.invalid));
        }
        let mut bytes = Vec::new();
        // The open inode can grow after fstat. Enforce the limit on the actual
        // read as well, including when the input is a stream of unknown length.
        input
            .take(self.max_bytes as u64 + 1)
            .read_to_end(&mut bytes)?;
        if !(40..=self.max_bytes).contains(&bytes.len())
            || (!self.magics.is_empty() && !self.magics.iter().any(|magic| magic[..] == bytes[..8]))
            || bytes[8..40] != Sha256::digest(&bytes[40..])[..]
        {
            return Err(ArticulationError::Invalid(self.invalid));
        }
        Ok(bytes)
    }
}

#[cfg(test)]
#[path = "../tests/private/checkpoint_envelope.rs"]
mod tests;
