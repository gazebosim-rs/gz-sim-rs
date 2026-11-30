// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::io::{Seek, Write};

#[test]
fn oversized_regular_receipts_skip_the_file_body_even_if_it_is_sparse() -> io::Result<()> {
    let path = tempfile::NamedTempFile::new()?;
    path.as_file().set_len(16 * 1024 * 1024)?;
    let (mut file, length) = open_with_length(path.path(), false)?;
    let format = Envelope::new(256, &[], "oversized robot cut");
    assert!(matches!(
        format.read(&file, length),
        Err(ArticulationError::Invalid("oversized robot cut"))
    ));
    assert_eq!(file.stream_position()?, 0);
    Ok(())
}

#[test]
fn a_growing_open_receipt_and_an_unknown_length_stream_stop_at_the_first_extra_byte()
-> io::Result<()> {
    let mut path = tempfile::NamedTempFile::new()?;
    let payload = [7; 216];
    path.write_all(b"WARMTEST")?;
    path.write_all(&Sha256::digest(payload))?;
    path.write_all(&payload)?;
    let tags = [*b"WARMTEST"];
    let format = Envelope::new(256, &tags, "invalid warm cut");
    let snapshot = format.read_file(path.path(), false).unwrap();
    assert_eq!(snapshot.len(), 256);
    assert_eq!(&snapshot[40..], payload);
    let (mut file, length) = open_with_length(path.path(), false)?;
    path.write_all(&[0; 1024])?;
    assert!(matches!(
        format.read(&file, length),
        Err(ArticulationError::Invalid("invalid warm cut"))
    ));
    assert_eq!(file.stream_position()?, 257);
    file.rewind()?;
    assert!(matches!(
        format.read_stream(&file),
        Err(ArticulationError::Invalid("invalid warm cut"))
    ));
    assert_eq!(file.stream_position()?, 257);
    Ok(())
}
