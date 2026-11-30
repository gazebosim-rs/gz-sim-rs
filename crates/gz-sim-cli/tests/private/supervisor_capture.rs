// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::error::Error;
use std::fs;

pub(in crate::live) fn verify_signal_cuts(
    sim: &mut Simulation,
    session: &Path,
    sdf: &str,
    drive: JointTorqueDrive,
) -> Result<(), Box<dyn Error>> {
    let temp = tempfile::tempdir()?;
    let dir = temp.path().join("snapshots");
    assert!(ConvoyCaptureRequest::new(&dir).is_err());
    fs::write(&dir, b"regular file")?;
    assert!(ConvoyCaptureRequest::new(&dir).is_err());
    fs::remove_file(&dir)?;
    fs::create_dir(&dir)?;
    let req = ConvoyCaptureRequest::new(&dir)?;
    req.attach(sim, session, sdf, "default");
    let capture = sim.world().resource::<LiveCapture>().clone();
    assert!(
        capture
            .save(sim)
            .unwrap_err()
            .to_string()
            .contains("no installed convoy drive")
    );
    sim.world_mut().insert_resource(drive);
    let initial = capture.save(sim)?;
    let bytes = fs::read(&initial)?;
    assert_eq!(capture.save(sim)?, initial);
    assert_eq!(fs::read_dir(&dir)?.count(), 1);
    // An occupied output name is reusable only if it holds the exact physical cut.
    fs::write(&initial, b"interrupted copy")?;
    assert!(capture.save(sim).is_err());
    assert_eq!(fs::read(&initial)?, b"interrupted copy");
    fs::write(&initial, bytes)?;
    let earlier = fs::read(&capture.archive)?;
    sim.step_exact(1)?;
    let current = fs::read(&capture.archive)?;
    fs::write(&capture.archive, &earlier)?;
    req.signal.pending.store(true, Ordering::Release);
    capture.poll(sim);
    assert!(!req.signal.pending.load(Ordering::Acquire));
    assert!(
        capture
            .save(sim)
            .unwrap_err()
            .to_string()
            .contains("clock differs")
    );
    assert_eq!(fs::read_dir(&dir)?.count(), 1);
    fs::write(&capture.archive, &current)?;
    fs::rename(&dir, temp.path().join("offline"))?;
    assert!(capture.save(sim).is_err());
    fs::rename(temp.path().join("offline"), &dir)?;
    let latest = capture.save(sim)?;
    let decoded = ConvoyCapsule::inspect(&latest)?;
    assert_eq!(decoded.cut().cut.observation.hinge.tick, 1);
    assert_eq!(decoded.archive(), current);
    assert_eq!(fs::read_dir(&dir)?.count(), 2);

    let mut unrelated = Simulation::new(std::time::Duration::from_millis(1))?;
    unrelated
        .world_mut()
        .insert_resource(JointTorqueDrive::constant(0.)?);
    assert!(
        capture
            .save(&unrelated)
            .unwrap_err()
            .to_string()
            .contains("expected installed two-sphere")
    );
    Ok(())
}
