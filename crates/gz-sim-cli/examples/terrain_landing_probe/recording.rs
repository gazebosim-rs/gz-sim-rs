// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{observe::Foot, *};
use std::io::{BufWriter, Write};

pub(super) fn save(path: &Path, rows: &[Foot], frames: Vec<(String, String)>) -> Result<()> {
    let file = fs::File::create(path.join("trace.jsonl"))?;
    write_trace(BufWriter::new(file), rows)?;
    gz_sim_cli::export_archive(&path.join("replay"), Default::default(), frames)?;
    Ok(())
}

fn write_trace(mut out: impl Write, rows: &[Foot]) -> Result<()> {
    for row in rows {
        serde_json::to_writer(&mut out, row)?;
        out.write_all(b"\n")?;
    }
    out.flush()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io;

    #[test]
    fn truncated_trace_or_invalid_frame_cannot_seal_a_recording() {
        let row = Foot {
            tick_ms: 1,
            position_m: [0.; 3],
            velocity_m_s: [0.; 3],
            lowest_corner_z_m: 0.,
            ground_impulse_ns: 0.1,
            support_impulse_ns: 0.3,
            tracking_correction_m: None,
        };
        // Truncation within the record and precisely at the newline must both fail.
        let encoded = serde_json::to_vec(&row).unwrap();
        for capacity in [encoded.len() / 2, encoded.len()] {
            let mut storage = vec![0; capacity];
            assert!(write_trace(storage.as_mut_slice(), std::slice::from_ref(&row)).is_err());
            assert_eq!(storage, encoded[..capacity]);
        }
        struct FailedFlush(Vec<u8>);
        impl Write for FailedFlush {
            fn write(&mut self, b: &[u8]) -> io::Result<usize> {
                self.0.write(b)
            }
            fn flush(&mut self) -> io::Result<()> {
                Err(io::Error::other("flush interrupted"))
            }
        }
        assert!(write_trace(FailedFlush(Vec::new()), &[row]).is_err());
        let path = tempfile::tempdir().unwrap();
        let trace = path.path().join("trace.jsonl");
        fs::create_dir(&trace).unwrap();
        assert!(save(path.path(), &[], Vec::new()).is_err());
        fs::remove_dir(&trace).unwrap();
        assert!(save(path.path(), &[], vec![("{}".into(), "{}".into())]).is_err());
        assert!(!path.path().join("replay/manifest.json").exists());
    }
}
