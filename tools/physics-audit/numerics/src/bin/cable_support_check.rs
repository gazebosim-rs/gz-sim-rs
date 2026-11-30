// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independently integrate the moving shelf and cable from the public trace.
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::{
    error::Error,
    fs::File,
    io::{BufRead, BufReader},
    path::Path,
};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const GRAVITY: f64 = 9.81;
const END: usize = 14_000;
const HOLD: std::ops::RangeInclusive<usize> = 4_201..=5_400;
const FINAL: std::ops::RangeInclusive<usize> = 13_501..=14_000;
const SHELF: usize = 3;

#[derive(Deserialize)]
struct Fixture {
    dt_s: f64,
    cable_mass_kg: f64,
    shelf_mass_kg: f64,
    soft_substeps: u32,
    open_jaws: bool,
}

#[derive(Deserialize)]
struct Row {
    tick: usize,
    cable_momentum_ns: [f64; 3],
    // On the two jaws, pickup station, shelf and barrier, in that order.
    boundary_impulses_ns: [[f64; 3]; 5],
    shelf_z_m: f64,
    shelf_vz_m_s: f64,
    shelf_drive_n: f64,
    release_commanded: bool,
}

#[derive(Default, Serialize)]
struct Report {
    case: String,
    peak_cable_impulse_balance_error_ns: f64,
    peak_shelf_impulse_balance_error_ns: f64,
    peak_shelf_impulse_balance_error_tick: usize,
    terminal_peak_shelf_impulse_balance_error_ns: f64,
    peak_same_tick_shelf_error_ns: f64,
    hold_mass_estimates_kg: [f64; 3],
    first_shelf_contact_tick: Option<usize>,
    first_release_tick: Option<usize>,
    suspended_mass_from_jaws_kg: f64,
    terminal_mass_from_shelf_contact_kg: f64,
    terminal_mass_from_shelf_acceleration_and_drive_kg: f64,
    terminal_mass_remaining_on_pickup_kg: f64,
    shelf_travel_under_load_m: f64,
}

fn measure(case: &str, f: &Fixture, mut rows: impl Iterator<Item = Result<Row>>) -> Result<Report> {
    if f.dt_s != 0.001 || f.shelf_mass_kg != 1. || (f.cable_mass_kg - 0.022).abs() > 1e-12 {
        return Err("unexpected clock or physical masses for the moving-support fixture".into());
    }
    if !matches!(
        (case, f.soft_substeps, f.open_jaws),
        ("soft1", 1, false) | ("soft2", 2, false) | ("soft4", 4, false) | ("open", 2, true)
    ) {
        return Err("case label differs from the receiver or resolution setting".into());
    }
    let first = rows.next().ok_or("missing initial state")??;
    if first.tick != 0 || first.boundary_impulses_ns != [[0.; 3]; 5] {
        return Err("expected initial tick zero without a contact impulse".into());
    }
    let weight = f.cable_mass_kg * GRAVITY;
    let mut prev = first;
    let mut report = Report {
        case: case.to_string(),
        ..Default::default()
    };
    let mut loaded_range: Option<(f64, f64)> = None;
    for tick in 1..=END {
        let r = rows.next().ok_or("incomplete moving-support trace")??;
        if r.tick != tick {
            return Err("moving-support trace clocks disagree".into());
        }
        let net_contact = r
            .boundary_impulses_ns
            .iter()
            .copied()
            .map(DVec3::from_array)
            .sum::<DVec3>();
        let cable_delta = DVec3::from(r.cable_momentum_ns) - DVec3::from(prev.cable_momentum_ns);
        let cable_balance = (cable_delta + DVec3::Z * weight * f.dt_s + net_contact).length();
        report.peak_cable_impulse_balance_error_ns = report
            .peak_cable_impulse_balance_error_ns
            .max(cable_balance);

        // The ordinary rigid step consumes the previous soft step's receiver
        // wrench. The slider constrains X/Y motion and leaves Z free.
        let driven_impulse = (r.shelf_drive_n - f.shelf_mass_kg * GRAVITY) * f.dt_s;
        let shelf_impulse = f.shelf_mass_kg * (r.shelf_vz_m_s - prev.shelf_vz_m_s) - driven_impulse;
        let shelf_balance = (shelf_impulse - prev.boundary_impulses_ns[SHELF][2]).abs();
        if shelf_balance > report.peak_shelf_impulse_balance_error_ns {
            report.peak_shelf_impulse_balance_error_ns = shelf_balance;
            report.peak_shelf_impulse_balance_error_tick = tick;
        }
        report.peak_same_tick_shelf_error_ns = report
            .peak_same_tick_shelf_error_ns
            .max((shelf_impulse - r.boundary_impulses_ns[SHELF][2]).abs());
        let shelf = -r.boundary_impulses_ns[SHELF][2];
        if shelf > 0.01 * weight * f.dt_s {
            report.first_shelf_contact_tick.get_or_insert(tick);
        }
        if shelf >= 0.9 * weight * f.dt_s {
            let (lo, hi) = loaded_range.get_or_insert((r.shelf_z_m, r.shelf_z_m));
            *lo = lo.min(r.shelf_z_m);
            *hi = hi.max(r.shelf_z_m);
        }
        if r.release_commanded {
            report.first_release_tick.get_or_insert(tick);
        }
        if HOLD.contains(&tick) {
            let jaws = -(r.boundary_impulses_ns[0][2] + r.boundary_impulses_ns[1][2]);
            report.hold_mass_estimates_kg[(tick - HOLD.start()) / 400] +=
                jaws / (GRAVITY * f.dt_s * 400.);
        }
        if FINAL.contains(&tick) {
            let kg_per_impulse = 1. / (GRAVITY * f.dt_s * 500.);
            report.terminal_mass_from_shelf_contact_kg += shelf * kg_per_impulse;
            report.terminal_mass_remaining_on_pickup_kg -=
                r.boundary_impulses_ns[2][2] * kg_per_impulse;
            report.terminal_mass_from_shelf_acceleration_and_drive_kg -=
                shelf_impulse * kg_per_impulse;
            report.terminal_peak_shelf_impulse_balance_error_ns = report
                .terminal_peak_shelf_impulse_balance_error_ns
                .max(shelf_balance);
        }
        prev = r;
    }
    if rows.next().is_some() {
        return Err("unexpected samples after the terminal tick".into());
    }
    let mut sorted = report.hold_mass_estimates_kg;
    sorted.sort_by(f64::total_cmp);
    report.suspended_mass_from_jaws_kg = sorted[1];
    report.shelf_travel_under_load_m = loaded_range.map_or(0., |(lo, hi)| hi - lo);
    Ok(report)
}

fn run(path: &Path) -> Result<Vec<Report>> {
    let mut reports = Vec::new();
    for case in ["soft1", "soft2", "soft4", "open"] {
        let dir = path.join(case);
        let fixture = serde_json::from_reader(File::open(dir.join("result.json"))?)?;
        let trace = BufReader::new(File::open(dir.join("trace.jsonl"))?);
        let rows = trace
            .lines()
            .map(|line| -> Result<Row> { Ok(serde_json::from_str(&line?)?) });
        let r = measure(case, &fixture, rows)?;
        verify(&r, fixture.cable_mass_kg)?;
        reports.push(r);
    }
    Ok(reports)
}

fn verify(r: &Report, mass: f64) -> Result<()> {
    if r.peak_cable_impulse_balance_error_ns > 1e-8 || r.peak_shelf_impulse_balance_error_ns > 1e-8
    {
        return Err(format!(
            "{} failed impulse balance: material {}, shelf {}",
            r.case,
            r.peak_cable_impulse_balance_error_ns,
            r.peak_shelf_impulse_balance_error_ns
        )
        .into());
    }
    let loaded = r.case != "open";
    let shelf_mass = if loaded { mass } else { 0. };
    let relative_tolerance = 0.02 * mass;
    if (r.suspended_mass_from_jaws_kg - shelf_mass).abs() > relative_tolerance
        || (r.terminal_mass_from_shelf_contact_kg - shelf_mass).abs() > relative_tolerance
        || (r.terminal_mass_from_shelf_acceleration_and_drive_kg - shelf_mass).abs()
            > relative_tolerance
        || (r.terminal_mass_remaining_on_pickup_kg - (mass - shelf_mass)).abs() > relative_tolerance
        || r.first_release_tick.is_some() != loaded
        || loaded && r.shelf_travel_under_load_m < 0.001
    {
        return Err(format!(
            "{} failed weighing or motion: {}",
            r.case,
            serde_json::to_string(r)?
        )
        .into());
    }
    Ok(())
}

fn main() -> Result<()> {
    let path = std::env::args_os()
        .nth(1)
        .ok_or("usage: cable_support_check SWEEP_DIR")?;
    println!("{}", serde_json::to_string_pretty(&run(Path::new(&path))?)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixture() -> Fixture {
        Fixture {
            dt_s: 0.001,
            shelf_mass_kg: 1.,
            cable_mass_kg: 0.022,
            soft_substeps: 2,
            open_jaws: false,
        }
    }
    // Equilibrium with a transfer of the load from grip to receiver at tick
    // 6000. The rail compensates for the received impulse on its next update.
    fn rows() -> impl Iterator<Item = Result<Row>> {
        (0..=END).map(|tick| {
            let weight = 0.022 * GRAVITY;
            let mut impulses = [[0.; 3]; 5];
            if tick > 0 {
                let surface = if tick < 6000 { 0 } else { SHELF };
                impulses[surface][2] = -weight * 0.001;
            }
            Ok(Row {
                tick,
                cable_momentum_ns: [0.; 3],
                boundary_impulses_ns: impulses,
                shelf_z_m: 0.5 + tick as f64 * 0.001 * 0.01,
                shelf_vz_m_s: 0.01,
                shelf_drive_n: GRAVITY + if tick > 6000 { weight } else { 0. },
                release_commanded: tick >= 6100,
            })
        })
    }

    #[test]
    fn detects_missing_delayed_reaction_wrong_sign_and_mislabelled_lanes() {
        let r = measure("soft2", &fixture(), rows()).unwrap();
        verify(&r, 0.022).unwrap();
        assert_eq!(r.first_shelf_contact_tick, Some(6000));
        assert!(r.peak_same_tick_shelf_error_ns > 0.00021);
        assert!(r.peak_shelf_impulse_balance_error_ns < 1e-15);

        let no_reaction = rows().map(|r| {
            let mut r = r?;
            r.shelf_drive_n = GRAVITY;
            Ok(r)
        });
        let r = measure("soft2", &fixture(), no_reaction).unwrap();
        assert!(verify(&r, 0.022).is_err());
        let mut wrong_sign = rows().map(|r| {
            let mut r = r?;
            r.boundary_impulses_ns[SHELF][2] *= -1.;
            Ok(r)
        });
        assert!(
            verify(
                &measure("soft2", &fixture(), &mut wrong_sign).unwrap(),
                0.022
            )
            .is_err()
        );
        assert!(measure("soft4", &fixture(), rows()).is_err());
    }

    #[test]
    fn refuses_unmatched_clocks_and_incomplete_or_contaminated_measurements() {
        let more = rows().chain(rows().take(1));
        assert!(measure("soft2", &fixture(), more).is_err());
        assert!(measure("soft2", &fixture(), rows().take(4)).is_err());
        assert!(measure("soft2", &fixture(), rows().skip(1)).is_err());
        assert!(measure("soft2", &fixture(), rows().step_by(2)).is_err());
        assert!(measure("soft2", &fixture(), std::iter::empty()).is_err());
        let mut wrong = fixture();
        wrong.cable_mass_kg = 0.020;
        assert!(measure("soft2", &wrong, rows()).is_err());
        let mut r = measure("soft2", &fixture(), rows()).unwrap();
        r.terminal_mass_remaining_on_pickup_kg = 0.022;
        assert!(verify(&r, 0.022).is_err());
    }
}
