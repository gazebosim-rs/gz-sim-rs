// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0

use super::*;

#[test]
#[ignore = "requires the four real material-impact witnesses and a managed worker"]
fn particles_and_impulses_remain_at_the_accepted_cut_after_publication_fails() -> Test {
    let worker = std::path::PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let automatic = std::path::PathBuf::from(std::env::var("GZ_AUTOMATIC_WITNESS")?);
    for label in ["cable", "cloth"] {
        check::<AutomaticMaterialSpec>(
            &worker,
            &automatic.join(label),
            cold(label)?,
            "gzautmaterial",
        )?;
    }
    for (label, input) in [
        ("rotor", "GZ_ROTOR_WITNESS"),
        ("membrane", "GZ_ROTOR_CLOTH_WITNESS"),
    ] {
        check::<AutomaticRotorMaterialSpec>(
            &worker,
            Path::new(&std::env::var(input)?),
            rotor_body(label)?,
            "gzrotmaterial",
        )?;
    }
    Ok(())
}

fn check<S: AutomaticConstruction>(
    worker: &Path,
    witness: &Path,
    body: SoftBody,
    extension: &str,
) -> Test {
    let before = fs::read(witness.join(format!("prior.{extension}")))?;
    let after = fs::read(witness.join(format!("accepted.{extension}")))?;
    for (initial, reset) in [(&before, false), (&after, true)] {
        let dir = tempfile::tempdir()?;
        let reference = tempfile::tempdir()?;
        let file = dir.path().join(S::FILE);
        fs::write(&file, initial)?;
        let other = reference.path().join(S::FILE);
        fs::write(&other, initial)?;
        let mut control = AutomaticPool::<S>::resume(worker, reference.path(), body.clone())?;
        let mut p = AutomaticPool::<S>::resume(worker, dir.path(), body.clone())?;
        let staging = dir.path().join("barrier.pending.gzhinge");
        fs::create_dir(&staging)?;
        let rejected = if reset { p.reset() } else { p.advance() };
        assert!(matches!(rejected, Err(ArticulationError::Publication(_))));
        assert!(p.check_interval(control.epoch(), control.tick()).is_err());
        assert_eq!((p.epoch(), p.tick()), (control.epoch(), control.tick()));
        assert_eq!(p.observation(), control.observation());
        assert_eq!(p.last_impact(), control.last_impact());
        assert_eq!(p.native_image(), control.native_image());
        assert_eq!(p.material_image(), control.material_image());
        assert_eq!(
            p.particles(),
            control.particles(),
            "discarded step or reset changed public particles"
        );
        assert_eq!(fs::read(&file)?, *initial);
        fs::remove_dir(staging)?;
        drop(p);
        let mut p = AutomaticPool::<S>::resume(worker, dir.path(), body.clone())?;
        if reset {
            p.reset()?;
            control.reset()?;
        } else {
            p.advance()?;
            control.advance()?;
            assert_eq!(fs::read(&file)?, after);
        }
        for _ in 0..4 {
            p.advance()?;
            control.advance()?;
            assert_eq!(fs::read(&file)?, fs::read(&other)?);
        }
    }
    Ok(())
}
