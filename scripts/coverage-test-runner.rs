// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Cargo runner for the Linux coverage profiles. Each process owns its LLVM counters.
use std::{
    collections::BTreeSet,
    env,
    ffi::OsStr,
    fs::{self, OpenOptions},
    io::{self, Write},
    os::unix::{
        fs::{MetadataExt, OpenOptionsExt, PermissionsExt},
        process::CommandExt,
    },
    path::{Path, PathBuf},
    process::{Command, ExitCode},
    sync::atomic::{AtomicBool, AtomicUsize, Ordering},
    thread,
};

const FINE_PICKUP: &str = concat!(
    "sheet_setdown::impact_clock::tests::",
    "fine_material_on_an_underresolved_rigid_pickup_does_not_emit_a_comparison"
);

fn isolated_example(executable: &Path, target: &Path) -> bool {
    // Only Cargo's exact canonical hashed example path admits process sharding.
    // Symlinks, other target directories, helper names and user selections keep
    // their original direct-exec behavior.
    target.is_absolute()
        && target.canonicalize().ok().as_deref() == Some(target)
        && executable.is_absolute()
        && executable.canonicalize().ok().as_deref() == Some(executable)
        && executable.parent() == Some(target.join("debug/examples").as_path())
        && executable
            .file_name()
            .and_then(OsStr::to_str)
            .is_some_and(|name| {
                name.rsplit_once('-').is_some_and(|(name, hash)| {
                    matches!(
                        name,
                        "local_robot_foundations" | "terrain_walk" | "walking_robot"
                    ) && hash.len() == 16
                        && hash.bytes().all(|byte| byte.is_ascii_hexdigit())
                })
            })
}

fn cases(executable: &Path) -> io::Result<Vec<String>> {
    let list = Command::new(executable)
        .args(["--list", "--format", "terse"])
        .output()?;
    if !list.status.success() {
        return Err(io::Error::other(format!(
            "listing {} failed: {}",
            executable.display(),
            String::from_utf8_lossy(&list.stderr)
        )));
    }
    let mut names = BTreeSet::new();
    for row in std::str::from_utf8(&list.stdout)
        .map_err(io::Error::other)?
        .lines()
    {
        let name = row
            .strip_suffix(": test")
            .or_else(|| row.strip_suffix(": benchmark"))
            .filter(|name| !name.is_empty())
            .ok_or_else(|| io::Error::other(format!("unexpected libtest listing: {row}")))?;
        if !names.insert(name.to_owned()) {
            return Err(io::Error::other(format!("duplicate test: {name}")));
        }
    }
    if names.is_empty() {
        return Err(io::Error::other(
            "local robot integration suite has no tests",
        ));
    }
    let mut names: Vec<_> = names.into_iter().collect();
    // The measured microsecond material pickup is the longest single case.
    // Start it alongside independent work instead of leaving it at the tail.
    if let Some(index) = names.iter().position(|name| name == FINE_PICKUP) {
        names.swap(0, index);
    }
    Ok(names)
}

fn run_suite(
    executable: &Path,
    workers: usize,
    test_args: &[std::ffi::OsString],
) -> io::Result<ExitCode> {
    let names = cases(executable)?;
    let workers = workers.min(names.len());
    eprintln!(
        "Local robot coverage: {} exact libtest cases, up to {workers} concurrent processes",
        names.len()
    );
    let next = AtomicUsize::new(0);
    let failed = AtomicBool::new(false);
    thread::scope(|scope| {
        for _ in 0..workers {
            scope.spawn(|| {
                while let Some(name) = names.get(next.fetch_add(1, Ordering::Relaxed)) {
                    // The default libtest ignore policy, environment and working directory
                    // are inherited. The existing capture and process-group deadline still
                    // enclose every worker. Forward child output directly to that capture.
                    match Command::new(executable)
                        .args(["--exact", name, "--test-threads=1"])
                        .args(test_args)
                        .status()
                    {
                        Ok(status) if status.success() => (),
                        result => {
                            eprintln!("local robot test {name} failed: {result:?}");
                            failed.store(true, Ordering::Relaxed);
                        }
                    }
                }
            });
        }
    });
    Ok(if failed.load(Ordering::Relaxed) {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    })
}

fn json_string(value: &str) -> String {
    let mut result = String::from("\"");
    for character in value.chars() {
        match character {
            '\"' => result.push_str("\\\""),
            '\\' => result.push_str("\\\\"),
            '\n' => result.push_str("\\n"),
            '\r' => result.push_str("\\r"),
            '\t' => result.push_str("\\t"),
            c if c < ' ' => result.push_str(&format!("\\u{:04x}", c as u32)),
            c => result.push(c),
        }
    }
    result.push('\"');
    result
}

fn capture_context(
    executable: &Path,
    args: &[std::ffi::OsString],
    directory: &Path,
) -> io::Result<()> {
    if args.last().map(|arg| arg.as_os_str()) != Some(OsStr::new("--list")) {
        return Err(io::Error::other(
            "context discovery requires the explicit final --list argument",
        ));
    }
    let metadata = fs::symlink_metadata(directory)?;
    if !metadata.is_dir()
        || metadata.permissions().mode() & 0o777 != 0o700
        || directory.canonicalize()? != directory
    {
        return Err(io::Error::other(
            "context directory must be canonical and private",
        ));
    }
    let text = |value: &OsStr| {
        value
            .to_str()
            .map(str::to_owned)
            .ok_or_else(|| io::Error::other("non-Unicode Cargo context is unsupported"))
    };
    let mut argv = vec![json_string(&text(executable.as_os_str())?)];
    for arg in args {
        argv.push(json_string(&text(arg)?));
    }
    let mut environment = std::collections::BTreeMap::new();
    for (key, value) in env::vars_os() {
        environment.insert(text(&key)?, text(&value)?);
    }
    let environment: Vec<_> = environment
        .iter()
        .map(|(key, value)| format!("{}:{}", json_string(key), json_string(value)))
        .collect();
    let body = format!(
        "{{\"argv\":[{}],\"cwd\":{},\"env\":{{{}}}}}\n",
        argv.join(","),
        json_string(&text(env::current_dir()?.as_os_str())?),
        environment.join(",")
    );
    if body.len() > 1024 * 1024 {
        return Err(io::Error::other("Cargo context record exceeds 1 MiB"));
    }
    let path = directory.join(format!("context-{}.json", std::process::id()));
    let mut output = OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(0o600)
        .open(&path)?;
    let file = output.metadata()?;
    let named = fs::symlink_metadata(&path)?;
    let current = fs::symlink_metadata(directory)?;
    if file.uid() != metadata.uid()
        || file.nlink() != 1
        || !file.is_file()
        || (file.dev(), file.ino()) != (named.dev(), named.ino())
        || (
            metadata.dev(),
            metadata.ino(),
            metadata.uid(),
            metadata.mode(),
        ) != (current.dev(), current.ino(), current.uid(), current.mode())
    {
        return Err(io::Error::other("Cargo context owner/type differs"));
    }
    output.write_all(body.as_bytes())?;
    output.sync_all()?;
    fs::File::open(directory)?.sync_all()?;
    Ok(())
}

fn run() -> io::Result<ExitCode> {
    let mut args = env::args_os().skip(1);
    let executable = PathBuf::from(
        args.next()
            .ok_or_else(|| io::Error::other("missing Cargo executable"))?,
    );
    let rest: Vec<_> = args.collect();
    if let Some(directory) = env::var_os("GZ_COVERAGE_CONTEXT_DIR") {
        capture_context(&executable, &rest, Path::new(&directory))?;
        // This is genuine Cargo-supplied test-list discovery, never a test pass.
        // Keep every runtime variable, cwd and inherited descriptor for --list.
        return Err(Command::new(executable).args(rest).exec());
    }
    if (rest.is_empty() || rest.as_slice() == [OsStr::new("--nocapture")])
        && let Some(target) = env::var_os("CARGO_TARGET_DIR")
        && isolated_example(&executable, Path::new(&target))
    {
        let available = thread::available_parallelism()?.get();
        let requested =
            env::var_os("GZ_COVERAGE_CASE_WORKERS").or_else(|| env::var_os("RUST_TEST_THREADS"));
        let workers = match requested {
            Some(value) => value
                .to_str()
                .ok_or_else(|| io::Error::other("non-Unicode case worker request"))?
                .parse::<std::num::NonZeroUsize>()
                .map_err(io::Error::other)?
                .get(),
            None => available,
        };
        let capacity = (available / 2).clamp(1, 4);
        return run_suite(&executable, workers.min(capacity), &rest);
    }
    Err(Command::new(executable).args(rest).exec())
}

fn main() -> ExitCode {
    run().unwrap_or_else(|error| {
        eprintln!("coverage test runner: {error}");
        ExitCode::FAILURE
    })
}
