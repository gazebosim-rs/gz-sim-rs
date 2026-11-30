// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::{fs, os::unix::fs::MetadataExt};

#[test]
fn replaced_marker_is_rejected_without_releasing_the_original_lease() -> io::Result<()> {
    let session = tempfile::tempdir()?;
    let ledger = Ledger::lock(session.path(), true)?;
    let marker = session.path().join("controller.lock");
    let moved = session.path().join("saved-controller.lock");
    let contents = fs::read(&marker)?;
    fs::rename(&marker, &moved)?;

    assert_eq!(
        ledger.publication_directory().unwrap_err().kind(),
        io::ErrorKind::NotFound
    );
    File::create_new(&marker)?;
    let error = ledger.publication_directory().unwrap_err();
    assert_eq!(error.kind(), io::ErrorKind::Other);
    assert_eq!(
        error.to_string(),
        "checkpoint directory no longer owns this controller lock"
    );

    let held = ledger.controller.metadata()?;
    let saved = fs::metadata(&moved)?;
    assert_eq!((held.dev(), held.ino()), (saved.dev(), saved.ino()));
    assert!(matches!(
        File::open(&moved)?.try_lock(),
        Err(std::fs::TryLockError::WouldBlock)
    ));
    assert_eq!(fs::read(&moved)?, contents);
    assert!(fs::read(&marker)?.is_empty());
    Ok(())
}
