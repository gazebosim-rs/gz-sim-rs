// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Rank Ubuntu archive endpoints on the runner's own network before APT starts.
//! The probe bytes are discarded. Only APT authenticates or installs packages.
use std::{process::Command, thread, time::Instant};

const HOSTS: [&str; 3] = [
    "archive.ubuntu.com",
    "us.archive.ubuntu.com",
    "azure.archive.ubuntu.com",
];

fn main() {
    let mut probes: Vec<_> = HOSTS
        .into_iter()
        .map(|host| {
            thread::spawn(move || {
                let start = Instant::now();
                let url =
                    format!("https://{host}/ubuntu/dists/noble/universe/binary-amd64/Packages.xz");
                let result = Command::new("curl")
                    .args([
                        "--disable",
                        "--silent",
                        "--fail",
                        "--proto",
                        "=https",
                        "--connect-timeout",
                        "2",
                        "--max-time",
                        "5",
                        "--range",
                        "0-1048575",
                        "--max-filesize",
                        "1048576",
                        "--output",
                        "/dev/null",
                        "--write-out",
                        "%{http_code} %{size_download}",
                        &url,
                    ])
                    .output();
                let elapsed = result
                    .ok()
                    .filter(|r| r.status.success() && r.stdout == b"206 1048576")
                    .map(|_| start.elapsed());
                (host, elapsed)
            })
        })
        .collect::<Vec<_>>()
        .into_iter()
        .map(|task| task.join().expect("archive probe thread"))
        .collect();
    // Stable ordering keeps the canonical endpoint first if no range completed.
    probes.sort_by_key(|(_, time)| (time.is_none(), *time));
    for (host, time) in &probes {
        eprintln!("{host} 1 MiB probe: {time:?}");
    }
    println!("{} {}", probes[0].0, probes[1].0);
}
