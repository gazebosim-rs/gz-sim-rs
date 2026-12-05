// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare the local rigid solver to independent equations in SI units.
//! Emit measurements only after every physical acceptance check passes.
#[path = "physics_foundations/contact.rs"]
mod contact;
#[path = "physics_foundations/dynamics.rs"]
mod dynamics;

fn write_report(mut out: impl std::io::Write) -> Result<(), Box<dyn std::error::Error>> {
    let report = serde_json::json!({"dynamics":dynamics::run()?,"contact":contact::run()?});
    serde_json::to_writer_pretty(&mut out, &report)?;
    writeln!(out)?;
    out.flush()?;
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    write_report(std::io::stdout().lock())
}

#[test]
fn combined_report_retains_the_error_cap_and_contact_measurements()
-> Result<(), Box<dyn std::error::Error>> {
    let mut bytes = Vec::new();
    write_report(&mut bytes)?;
    let r: serde_json::Value = serde_json::from_slice(&bytes)?;
    assert_eq!(r["dynamics"]["step_doubling"][3]["over_budget"], true);
    assert_eq!(
        r["contact"]["steps"][0]["impact"]["normal_impulse_ns"]["expected"],
        5.
    );
    assert_eq!(
        r["dynamics"]["coupled_arm"]["moving"]["trials"][3]["step_us"],
        125
    );
    assert!(write_report(&mut [0u8; 16][..]).is_err());
    Ok(())
}
