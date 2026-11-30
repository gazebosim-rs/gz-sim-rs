// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Exercise the same failed restore and publication on different native archive formats.
use gz_physics_distributed::articulation::ArticulationError;
use sha2::{Digest, Sha256};
use std::{error::Error, fs, path::Path};

type Session<T> = Result<T, ArticulationError>;
type Test = Result<(), Box<dyn Error>>;

pub fn check<P>(
    name: &str,
    create: impl Fn(&Path, &Path) -> Session<P>,
    resume: impl Fn(&Path, &Path) -> Session<P>,
    prepare: impl Fn(&mut P) -> Test,
    step: impl Fn(&mut P) -> Session<()>,
    same: impl Fn(&P, &P),
) -> Test {
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let original = tempfile::tempdir()?;
    let target = tempfile::tempdir()?;
    let dir = target.path();
    let archive = dir.join(name);
    let absent = dir.join("absent-worker");
    assert!(create(&absent, dir).is_err());
    assert!(!archive.try_exists()?);
    let mut direct = create(worker, original.path())?;
    prepare(&mut direct)?;
    let accepted = fs::read(original.path().join(name))?;
    // A missing or unreadable archive may never turn a resume into a new scene.
    assert!(resume(worker, dir).is_err());
    fs::create_dir(&archive)?;
    assert!(resume(worker, dir).is_err());
    fs::remove_dir(&archive)?;
    #[cfg(target_os = "linux")]
    {
        use rustix::fs::{CWD, Mode, OFlags, mkfifoat};
        use std::{os::unix::fs::OpenOptionsExt, sync::mpsc, thread, time::Duration};
        mkfifoat(CWD, &archive, Mode::RUSR | Mode::WUSR)?;
        // A blocked reader needs a writer to wake it on the old code. Open one
        // only after the deadline, and report that intervention as a failure.
        let (refused, needed_writer) = thread::scope(|scope| {
            let (done, wake) = mpsc::channel::<()>();
            let path = &archive;
            let rescue = scope.spawn(move || -> std::io::Result<bool> {
                let mut delay = Duration::from_secs(3);
                while matches!(
                    wake.recv_timeout(delay),
                    Err(mpsc::RecvTimeoutError::Timeout)
                ) {
                    match fs::File::options()
                        .write(true)
                        .custom_flags(OFlags::NONBLOCK.bits() as i32)
                        .open(path)
                    {
                        Ok(_) => return Ok(true),
                        Err(e)
                            if e.raw_os_error() == Some(rustix::io::Errno::NXIO.raw_os_error()) =>
                        {
                            delay = Duration::from_millis(10);
                        }
                        Err(e) => return Err(e),
                    }
                }
                Ok(false)
            });
            let result = resume(worker, dir);
            drop(done);
            (result, rescue.join().unwrap())
        });
        assert!(!needed_writer?, "{name}: recovery waited for a FIFO writer");
        assert!(
            matches!(refused, Err(ArticulationError::Io(e)) if e.kind() == std::io::ErrorKind::InvalidInput)
        );
        fs::remove_file(&archive)?;
    }
    let magic = &accepted[..8];
    for bad in [
        [b"GZBAD001", &accepted[8..]].concat(),
        [magic, &Sha256::digest([]), &[]].concat(),
    ] {
        fs::write(&archive, &bad)?;
        assert!(resume(worker, dir).is_err());
        assert_eq!(fs::read(&archive)?, bad);
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::symlink;
        fs::remove_file(&archive)?;
        symlink(name, &archive)?;
        assert!(create(worker, dir).is_err());
        fs::remove_file(&archive)?;
        let other = dir.join("barrier.gzhinge");
        symlink("barrier.gzhinge", &other)?;
        assert!(create(worker, dir).is_err());
        assert!(resume(worker, dir).is_err());
        fs::remove_file(other)?;
    }
    fs::write(&archive, &accepted)?;
    assert!(create(worker, dir).is_err());
    assert!(resume(&absent, dir).is_err());
    let staging = dir.join("barrier.pending.gzhinge");
    let mut restored = resume(worker, dir)?;
    same(&direct, &restored);
    fs::create_dir(&staging)?;
    let failed = step(&mut restored);
    assert!(failed.is_err(), "{name}: an unwritable cut was published");
    assert_eq!(fs::read(&archive)?, accepted);
    drop(restored);
    fs::remove_dir(&staging)?;
    let mut restored = resume(worker, dir)?;
    same(&direct, &restored);
    for _ in 0..3 {
        step(&mut direct)?;
        step(&mut restored)?;
        same(&direct, &restored);
        assert_eq!(fs::read(original.path().join(name))?, fs::read(&archive)?);
    }
    assert_ne!(fs::read(&archive)?, accepted);
    Ok(())
}
