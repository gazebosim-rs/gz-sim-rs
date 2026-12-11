// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use std::io::Write;
fn main() {
    let mut out = std::io::stdout().lock();
    // The reply cap is 2 MiB; fail on the header without waiting for a body.
    out.write_all(&2_097_153_u32.to_le_bytes()).unwrap();
    out.flush().unwrap();
    std::thread::sleep(std::time::Duration::from_secs(60));
}
