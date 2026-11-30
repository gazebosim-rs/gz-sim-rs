// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Real forwarded worker lifetimes on Linux pipes and stream sockets.
#![cfg(target_os = "linux")]

use gz_sim_scene::distributed_hinge::distributed_multi_sphere_spec;
use rustix::process::{
    Pid, PidfdFlags, Signal, WaitOptions, pidfd_open, pidfd_send_signal, set_child_subreaper,
    waitpid,
};
use sha2::{Digest, Sha256};
use std::{
    error::Error,
    fs::{self, File},
    io::{self, Write},
    net::{Shutdown, TcpListener},
    os::{fd::OwnedFd, unix::fs::MetadataExt, unix::net::UnixStream},
    path::{Path, PathBuf},
    process::{Child, Command, ExitStatus, Stdio},
    thread,
    time::{Duration, Instant},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const WORKER: &str = env!("CARGO_BIN_EXE_physics_worker");
const SDF: &str = include_str!("../../../examples/distributed_sphere_pair_island.sdf");

fn until(label: &str, mut ready: impl FnMut() -> Result<bool>) -> Result<()> {
    let deadline = Instant::now() + Duration::from_secs(6);
    while !ready()? {
        if Instant::now() >= deadline {
            return Err(format!("timed out waiting for {label}").into());
        }
        thread::sleep(Duration::from_millis(5));
    }
    Ok(())
}

struct Workers {
    supervisor: Child,
    solver: Option<(Pid, OwnedFd)>,
    lease: PathBuf,
}

impl Drop for Workers {
    fn drop(&mut self) {
        // Cleanup on all failure paths, including one with a stopped child.
        if let Some((_, fd)) = &self.solver {
            let _ = pidfd_send_signal(fd, Signal::KILL);
        }
        let _ = self.supervisor.kill();
        let _ = self.supervisor.wait();
        if let Some((pid, _)) = &self.solver {
            let _ = waitpid(Some(*pid), WaitOptions::empty());
        }
    }
}

impl Workers {
    fn launch(dir: &Path, input: Stdio) -> Result<(Self, u16)> {
        // Adopt only orphaned descendants of this dedicated test binary. Each
        // fixture waits for its own PID when the supervisor dies before reaping.
        set_child_subreaper(Pid::from_raw(1))?;
        let lease = dir.join("slot.lock");
        let ready = dir.join("ready");
        let port = TcpListener::bind(("127.0.0.1", 0))?.local_addr()?.port();
        let mut hash = Sha256::new();
        io::copy(&mut File::open(WORKER)?, &mut hash)?;
        let supervisor = Command::new(WORKER)
            .args(["--managed-multisphere-ssh-v1", "0"])
            .arg(&lease)
            .args([
                port.to_string(),
                port.to_string(),
                format!("{:x}", hash.finalize()),
            ])
            .stdin(input)
            .stdout(File::create_new(&ready)?)
            .spawn()?;
        Ok((
            Self {
                supervisor,
                solver: None,
                lease,
            },
            port,
        ))
    }

    fn start(dir: &Path, input: Stdio, owner: &mut impl Write) -> Result<Self> {
        let (mut workers, port) = Self::launch(dir, input)?;
        let ready = dir.join("ready");

        let spec = distributed_multi_sphere_spec(SDF, "convoy.sdf", "default")?;
        let boot =
            bincode::serialize(&(*b"GZ2SWK02", 0_u8, [7_u8; 16], serde_json::to_vec(&spec)?))?;
        owner.write_all(&u32::try_from(8 + boot.len())?.to_le_bytes())?;
        owner.write_all(b"GZPZNH01")?;
        owner.write_all(&boot)?;
        owner.flush()?;
        until("the forwarded worker offer", || {
            if let Some(status) = workers.supervisor.try_wait()? {
                return Err(format!("supervisor exited before ready: {status}").into());
            }
            let frame = fs::read(&ready)?;
            let Some(header) = frame.first_chunk::<4>() else {
                return Ok(false);
            };
            if frame.len() - 4 != u32::from_le_bytes(*header) as usize {
                return Ok(false);
            }
            let (digest, endpoint): ([u8; 32], String) = bincode::deserialize(&frame[4..])?;
            assert_eq!(digest[..], Sha256::digest(&boot)[..]);
            assert_eq!(endpoint, format!("tcp/127.0.0.1:{port}"));
            Ok(true)
        })?;

        // The process-wide lock table can change while unrelated tests open or
        // release leases. Check the actual child's descriptor for this inode.
        let lease = fs::metadata(&workers.lease)?;
        let supervisor = workers.supervisor.id();
        let children = format!("/proc/{supervisor}/task/{supervisor}/children");
        until("the solver holding its own lease", || {
            if let Some(status) = workers.supervisor.try_wait()? {
                return Err(format!("supervisor exited before acquiring lease: {status}").into());
            }
            for child in fs::read_to_string(&children)?.split_ascii_whitespace() {
                let pid = Pid::from_raw(child.parse()?).ok_or("invalid solver PID")?;
                let fd = pidfd_open(pid, PidfdFlags::empty())?;
                for entry in fs::read_dir(format!("/proc/{child}/fd"))? {
                    let entry = entry?;
                    let state = match fs::metadata(entry.path()) {
                        Ok(state) => state,
                        Err(error) if error.kind() == io::ErrorKind::NotFound => continue,
                        Err(error) => return Err(error.into()),
                    };
                    if state.dev() != lease.dev() || state.ino() != lease.ino() {
                        continue;
                    }
                    let info = Path::new("/proc")
                        .join(child)
                        .join("fdinfo")
                        .join(entry.file_name());
                    if fs::read_to_string(info)?.lines().any(|line| {
                        let mut fields = line.split_ascii_whitespace();
                        fields.next() == Some("lock:")
                            && fields.skip(1).take(3).eq(["FLOCK", "ADVISORY", "WRITE"])
                    }) {
                        workers.solver = Some((pid, fd));
                        return Ok(true);
                    }
                }
            }
            Ok(false)
        })?;
        Ok(workers)
    }

    fn stop_solver(&self) -> Result<()> {
        let (pid, fd) = self.solver.as_ref().unwrap();
        pidfd_send_signal(fd, Signal::STOP)?;
        let status = format!("/proc/{}/status", pid.as_raw_nonzero());
        until("the remote solver to stop", || {
            Ok(fs::read_to_string(&status)?
                .lines()
                .any(|s| s.starts_with("State:\tT")))
        })?;
        Ok(())
    }

    fn stop_lease_holder(&self) -> Result<()> {
        self.stop_solver()?;
        assert!(matches!(
            File::open(&self.lease)?.try_lock(),
            Err(fs::TryLockError::WouldBlock)
        ));
        Ok(())
    }

    fn exit(&mut self) -> Result<ExitStatus> {
        until("supervisor exit", || {
            Ok(self.supervisor.try_wait()?.is_some())
        })?;
        Ok(self.supervisor.wait()?)
    }

    fn released(&self) -> Result<()> {
        let lease = File::open(&self.lease)?;
        until("remote lease release", || match lease.try_lock() {
            Ok(()) => Ok(true),
            Err(fs::TryLockError::WouldBlock) => Ok(false),
            Err(e) => Err(e.into()),
        })
    }

    fn assert_solver_reaped(&self) {
        // As a subreaper this test would own the solver (even as a zombie)
        // if the supervisor exited without collecting it.
        let (pid, _) = self.solver.as_ref().unwrap();
        assert!(matches!(
            waitpid(Some(*pid), WaitOptions::NOHANG),
            Err(rustix::io::Errno::CHILD)
        ));
    }
}

#[test]
fn stopped_solver_without_bootstrap_cannot_report_success_on_eof() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let (input, mut owner) = io::pipe()?;
    let offer = input.try_clone()?;
    // The watcher never reads the bootstrap. Consumption of this first byte
    // proves that the solver armed its parent-death signal and reached the
    // protocol reader, while the incomplete offer still prevents any lease.
    owner.write_all(b"G")?;
    let (mut workers, _) = Workers::launch(dir.path(), Stdio::from(input))?;
    let supervisor = workers.supervisor.id();
    let children = format!("/proc/{supervisor}/task/{supervisor}/children");
    until("the solver to read the incomplete bootstrap", || {
        if let Some(status) = workers.supervisor.try_wait()? {
            return Err(format!("supervisor exited before spawning solver: {status}").into());
        }
        if rustix::io::ioctl_fionread(&offer)? != 0 {
            return Ok(false);
        }
        for child in fs::read_to_string(&children)?.split_ascii_whitespace() {
            let cmd = fs::read(format!("/proc/{child}/cmdline"))?;
            if cmd.split(|b| *b == 0).nth(1) == Some(b"--managed-multisphere-ssh-solver-v1") {
                let pid = Pid::from_raw(child.parse()?).ok_or("invalid solver PID")?;
                workers.solver = Some((pid, pidfd_open(pid, PidfdFlags::empty())?));
                return Ok(true);
            }
        }
        Ok(false)
    })?;
    workers.stop_solver()?;
    drop(owner);
    assert!(!workers.exit()?.success());
    workers.assert_solver_reaped();
    assert!(fs::read(dir.path().join("ready"))?.is_empty());
    assert!(!workers.lease.try_exists()?);
    Ok(())
}

#[test]
fn stopped_solver_releases_lease_on_pipe_eof() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let (input, mut owner) = io::pipe()?;
    let mut workers = Workers::start(dir.path(), Stdio::from(input), &mut owner)?;
    workers.stop_lease_holder()?;
    drop(owner);
    assert!(workers.exit()?.success());
    workers.assert_solver_reaped();
    workers.released()
}

#[test]
fn stopped_solver_releases_lease_on_socket_half_close() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let (input, mut owner) = UnixStream::pair()?;
    let mut workers = Workers::start(dir.path(), Stdio::from(OwnedFd::from(input)), &mut owner)?;
    workers.stop_lease_holder()?;
    owner.shutdown(Shutdown::Write)?;
    assert!(workers.exit()?.success());
    workers.assert_solver_reaped();
    workers.released()
}

#[test]
fn stopped_solver_dies_with_supervisor_while_owner_stays_connected() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let (input, mut owner) = io::pipe()?;
    let mut workers = Workers::start(dir.path(), Stdio::from(input), &mut owner)?;
    workers.stop_lease_holder()?;
    workers.supervisor.kill()?;
    assert!(!workers.exit()?.success());
    workers.released()?;
    let (pid, _) = workers.solver.as_ref().unwrap();
    let (_, status) = waitpid(Some(*pid), WaitOptions::empty())?.ok_or("missing adopted solver")?;
    assert_eq!(status.terminating_signal(), Some(Signal::KILL.as_raw()));
    workers.solver.take();
    Ok(())
}

#[test]
fn solver_failure_ends_the_supervisor_while_owner_stays_connected() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let (input, mut owner) = io::pipe()?;
    let mut workers = Workers::start(dir.path(), Stdio::from(input), &mut owner)?;
    pidfd_send_signal(&workers.solver.as_ref().unwrap().1, Signal::KILL)?;
    assert_eq!(workers.exit()?.code(), Some(128 + Signal::KILL.as_raw()));
    workers.assert_solver_reaped();
    workers.released()
}

#[test]
fn launcher_validates_the_selected_slot_and_manifest_before_starting_ssh() -> Result<()> {
    use serde_json::json;
    let tmp = tempfile::tempdir()?;
    let file = tmp.path().join("deployment.json");
    let valid = ["--managed-multisphere-v2", "1", "/session/worker-1.lock"];
    let launch = |args: &[&str], config: Option<&Path>| -> Result<String> {
        let mut command = Command::new(env!("CARGO_BIN_EXE_convoy_ssh_worker"));
        // A fully valid manifest reaches the unavailable transport. Malformed
        // manifests must report their own error before any launch attempt.
        command
            .args(args)
            .env("PATH", tmp.path())
            .env_remove("GZ_CONVOY_SSH_CONFIG");
        if let Some(path) = config {
            command.env("GZ_CONVOY_SSH_CONFIG", path);
        }
        let output = command.output()?;
        assert!(!output.status.success());
        Ok(String::from_utf8(output.stderr)?)
    };
    for (args, reason) in [
        (&valid[1..], "expected --managed-multisphere-v2"),
        (
            &["--managed-multisphere-v2", "?", "/s/lock"][..],
            "invalid convoy worker slot",
        ),
        (
            &["--other", "1", "/s/lock"][..],
            "expected a managed convoy slot",
        ),
        (
            &["--managed-multisphere-v2", "1", "relative"][..],
            "expected a managed convoy slot",
        ),
        (
            &["--managed-multisphere-v2", "1", "/"][..],
            "expected a managed convoy slot",
        ),
    ] {
        assert!(launch(args, None)?.contains(reason), "{reason}");
    }
    assert!(launch(&valid, None)?.contains("missing GZ_CONVOY_SSH_CONFIG"));
    assert!(launch(&valid, Some(Path::new("relative")))?.contains("must be an absolute path"));
    assert!(launch(&valid, Some(tmp.path()))?.contains("must be a regular file"));
    assert!(launch(&valid, Some(&file))?.contains("NotFound"));
    fs::write(&file, vec![b' '; 65537])?;
    assert!(launch(&valid, Some(&file))?.contains("exceeds 64 KiB"));
    fs::write(&file, b"{")?;
    assert!(launch(&valid, Some(&file))?.contains("EOF"));

    let slots = (0..3)
        .map(|i| {
            json!({"host":"sim-host","worker":"/opt/sim/physics_worker",
        "lease":format!("/session/{i}.lock"),"remote_port":7400+i,"local_port":7500+i})
        })
        .collect::<Vec<_>>();
    let mut manifest = json!({"worker_sha256":"0".repeat(64), "slots":slots});
    manifest["ssh_config"] = json!("relative");
    fs::write(&file, serde_json::to_vec(&manifest)?)?;
    assert!(launch(&valid, Some(&file))?.contains("ssh_config must name an absolute regular file"));
    let ssh_config = tmp.path().join("ssh_config");
    fs::write(&ssh_config, b"Host sim-host\n")?;
    manifest["ssh_config"] = json!(ssh_config);
    fs::write(&file, serde_json::to_vec(&manifest)?)?;
    assert!(
        launch(&["--managed-multisphere-v2", "3", "/s/lock"], Some(&file))?
            .contains("slot missing from SSH deployment")
    );
    assert!(launch(&valid, Some(&file))?.contains("NotFound"));
    Ok(())
}
