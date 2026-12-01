// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Audit a loaded vertical gripper from the SDF and its native force and motion journals.
#[path = "loaded_grip/model.rs"]
mod model;

use model::Model;
use serde::{Deserialize, Serialize};
use std::{
    error::Error,
    fs::{self, File},
    io::{BufRead, BufReader},
    path::{Component, Path},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn require(ok: bool, message: &str) -> Result<()> {
    if !ok {
        return Err(message.into());
    }
    Ok(())
}

fn close(x: f64, y: f64) -> bool {
    (x - y).abs() <= 1e-9 * x.abs().max(y.abs()).max(1.)
}

#[derive(Debug, Deserialize, PartialEq)]
struct Case {
    name: String,
    outcome: String,
    mass_kg: f64,
    mu: f64,
    nominal_area_m2: f64,
    gravity_m_s2: f64,
    dt_s: f64,
    lift_tick: usize,
    preload_tick: usize,
    release_tick: Option<usize>,
    acceleration_m_s2: f64,
    command_per_finger_n: f64,
    slip_tick: Option<usize>,
    loss_tick: Option<usize>,
    landing_tick: Option<usize>,
    predicted_per_finger_n: f64,
    mean_normal_n: [f64; 2],
    mean_nominal_pressure_pa: [f64; 2],
    mean_force_window_ticks: [usize; 2],
    pad_speed_at_preload_m_s: f64,
    nominal_pressure_pa: f64,
    max_relative_drop_m: f64,
}

#[derive(Debug, Deserialize, Clone, Default, PartialEq)]
struct Row {
    tick: usize,
    pad_z_m: f64,
    pad_vz_m_s: f64,
    parcel_z_m: f64,
    parcel_vz_m_s: f64,
    normal_n: [f64; 2],
    vertical_n: [f64; 2],
    receiver_n: f64,
    other_vertical_n: f64,
    jaw_command_n: f64,
    lift_command_n: f64,
}

impl Row {
    fn height_in_jaws(&self) -> f64 {
        self.parcel_z_m - self.pad_z_m
    }
    fn support(&self) -> f64 {
        self.receiver_n + self.other_vertical_n
    }
    fn finite(&self) -> bool {
        [
            self.pad_z_m,
            self.pad_vz_m_s,
            self.parcel_z_m,
            self.parcel_vz_m_s,
            self.receiver_n,
            self.other_vertical_n,
            self.jaw_command_n,
            self.lift_command_n,
        ]
        .into_iter()
        .chain(self.vertical_n)
        .all(f64::is_finite)
            && self.normal_n.iter().all(|x| x.is_finite() && *x >= 0.)
    }
}

#[derive(Deserialize)]
struct Course {
    cases: Vec<Case>,
}

#[derive(Serialize)]
struct Forces {
    from_tick: usize,
    through_tick: usize,
    measured_normal_per_finger_n: [f64; 2],
    nominal_pressure_per_finger_pa: [f64; 2],
    friction_capacity_n: f64,
    required_vertical_force_n: f64,
    measured_vertical_pad_force_n: f64,
    vertical_momentum_residual_ns: f64,
}

#[derive(Serialize)]
struct Trial {
    name: String,
    mass_kg: f64,
    acceleration_m_s2: f64,
    outcome: String,
    command_per_finger_n: f64,
    analytical_per_finger_n: f64,
    analytical_nominal_pressure_pa: f64,
    slip_tick: Option<usize>,
    loss_tick: Option<usize>,
    airborne: Forces,
}

fn validate_trace(s: &Case, m: &Model, rows: &[Row]) -> Result<()> {
    require(
        [
            (s.mass_kg, m.mass),
            (s.nominal_area_m2, m.area),
            (s.mu, m.mu),
            (s.dt_s, m.dt),
            (s.gravity_m_s2, m.gravity),
        ]
        .into_iter()
        .all(|(x, y)| close(x, y)),
        "reported physical parameters disagree with SDF",
    )?;
    require(
        rows.len() == if s.release_tick.is_some() { 2701 } else { 2301 },
        "incomplete qualification journal",
    )?;
    require(
        s.lift_tick < s.preload_tick
            && s.preload_tick < rows.len().saturating_sub(1)
            && s.release_tick
                .is_none_or(|r| r > s.preload_tick && r < rows.len().saturating_sub(1)),
        "interval outside trace",
    )?;
    require(
        s.command_per_finger_n.is_finite() && s.command_per_finger_n > 0.,
        "invalid jaw effort",
    )?;
    for (i, r) in rows.iter().enumerate() {
        require(r.tick == i && r.finite(), "invalid clock or observation")?;
        require(
            (i <= s.lift_tick && r.lift_command_n == 0.)
                || (i > s.lift_tick && r.lift_command_n > 0.),
            "lift command starts on the wrong tick",
        )?;
        if i > s.preload_tick {
            require(
                close(
                    r.lift_command_n,
                    m.moving_mass * (m.gravity + s.acceleration_m_s2),
                ),
                "reported acceleration disagrees with lift command",
            )?;
        }
        if i > s.preload_tick && i <= s.release_tick.unwrap_or(usize::MAX) {
            require(
                close(r.jaw_command_n, s.command_per_finger_n),
                "preload command disagrees with trace",
            )?;
        }
    }
    let start = &rows[s.preload_tick];
    require(
        start.normal_n.iter().all(|&n| n > 0.005)
            && start.support().abs() < 0.01
            && start.pad_vz_m_s > 0.
            && close(start.pad_vz_m_s, s.pad_speed_at_preload_m_s),
        "preload must change during a supported grasp in upward motion",
    )?;
    if let Some(r) = s.release_tick {
        require(
            rows[r + 1..].iter().all(|row| row.jaw_command_n < 0.),
            "release did not unload the jaws",
        )?;
    }
    Ok(())
}

fn first_five(rows: &[Row], predicate: impl Fn(&Row) -> bool) -> Option<usize> {
    rows.windows(5)
        .find(|window| window.iter().all(&predicate))
        .map(|window| window[0].tick)
}

fn audit(s: &Case, model: &Model, rows: &[Row]) -> Result<Trial> {
    validate_trace(s, model, rows)?;
    let start = s.preload_tick;
    let before_release = s.release_tick.unwrap_or(rows.len() - 1);
    let carried_height = rows[start].height_in_jaws();
    let slip = first_five(&rows[start + 1..=before_release], |r| {
        carried_height - r.height_in_jaws() >= 0.0005 && r.pad_vz_m_s - r.parcel_vz_m_s >= 0.003
    });
    let loss = first_five(&rows[start + 1..], |r| {
        r.normal_n.iter().all(|&n| n < 0.005)
    });
    require(
        s.slip_tick == slip && s.loss_tick == loss,
        "contact loss or onset disagrees with trajectory",
    )?;
    let landing = first_five(&rows[start + 1..], |r| {
        r.receiver_n > 0.10 * model.mass * model.gravity
    });
    require(
        s.landing_tick == landing,
        "landing disagrees with measured receiver load",
    )?;
    let peak = rows[start + 1..=before_release]
        .iter()
        .map(|r| carried_height - r.height_in_jaws())
        .fold(0., f64::max);
    require(
        close(peak, s.max_relative_drop_m),
        "reported relative travel differs from trajectory",
    )?;
    let observed = if let Some(open) = s.release_tick {
        require(
            slip.is_none() && loss.is_some_and(|t| t > open),
            "commanded release needs a held parcel followed by contact loss",
        )?;
        "released"
    } else if loss.is_some() {
        "dropped"
    } else if slip.is_some() {
        "slipped"
    } else {
        "held"
    };
    require(
        landing.is_some() == matches!(observed, "released" | "dropped")
            && loss.zip(landing).is_none_or(|(l, r)| l < r),
        "lost payload must subsequently land on the receiver",
    )?;
    require(
        observed == s.outcome,
        "reported outcome disagrees with motion and contact",
    )?;

    // Initial response after changing squeeze. Observe only bilateral unsupported contact.
    // Integrate actual point impulses and the two independent velocities over the same endpoints.
    let from = start.saturating_add((0.020 / model.dt).round() as usize);
    let through = from
        .saturating_add((0.020 / model.dt).round() as usize)
        .min(before_release);
    require(
        from < through && loss.is_none_or(|t| t > through),
        "too little airborne bilateral data for force comparison",
    )?;
    let forces = force_window(model, rows, from, through)?;
    let acceleration = rows[through].lift_command_n / model.moving_mass - model.gravity;
    let required = model.mass * (model.gravity + acceleration) / (2. * model.mu);
    require(required.is_finite() && required > 0., "invalid moving load")?;
    require(
        close(required, s.predicted_per_finger_n)
            && close(s.command_per_finger_n / model.area, s.nominal_pressure_pa)
            && s.mean_force_window_ticks == [from + 1, through]
            && s.mean_nominal_pressure_pa
                .iter()
                .zip(forces.nominal_pressure_per_finger_pa)
                .all(|(&a, b)| close(a, b))
            && s.mean_normal_n
                .iter()
                .zip(forces.measured_normal_per_finger_n)
                .all(|(&a, b)| close(a, b)),
        "reported pressure, analytic threshold or measured normal is inconsistent",
    )?;
    let slips = matches!(observed, "slipped" | "dropped");
    require(
        (forces.friction_capacity_n < forces.required_vertical_force_n) == slips,
        "measured friction capacity does not predict observed holding or sliding",
    )?;
    let expected_pad_force = forces
        .required_vertical_force_n
        .min(forces.friction_capacity_n);
    require(
        (forces.measured_vertical_pad_force_n - expected_pad_force).abs()
            < 0.01 * expected_pad_force,
        "actual pad support differs from the Coulomb force reference",
    )?;
    Ok(Trial {
        acceleration_m_s2: s.acceleration_m_s2,
        name: s.name.clone(),
        mass_kg: model.mass,
        outcome: observed.to_owned(),
        command_per_finger_n: s.command_per_finger_n,
        analytical_per_finger_n: required,
        analytical_nominal_pressure_pa: required / model.area,
        slip_tick: slip,
        loss_tick: loss,
        airborne: forces,
    })
}

fn force_window(model: &Model, rows: &[Row], from: usize, through: usize) -> Result<Forces> {
    let start = &rows[from];
    let end = &rows[through];
    let n = (through - from) as f64;
    let elapsed = n * model.dt;
    let mut normal = [0.; 2];
    let mut pad = 0.;
    let mut support = 0.;
    for r in &rows[from + 1..=through] {
        require(
            r.normal_n.iter().all(|&v| v > 0.005) && r.support().abs() < 0.01,
            "force sample has external support or an unloaded pad",
        )?;
        for (acc, v) in normal.iter_mut().zip(r.normal_n) {
            *acc += v / n;
        }
        pad += r.vertical_n.iter().sum::<f64>() / n;
        support += r.support() / n;
    }
    let capacity = model.mu * (normal[0] + normal[1]);
    let required = model.mass * (model.gravity + (end.pad_vz_m_s - start.pad_vz_m_s) / elapsed);
    let momentum = model.mass * (end.parcel_vz_m_s - start.parcel_vz_m_s);
    let residual = (pad + support - model.mass * model.gravity) * elapsed - momentum;
    require(
        residual.abs() < 0.01 * model.mass * model.gravity * elapsed,
        "measured vertical impulse disagrees with parcel momentum",
    )?;
    require(
        pad.abs() <= 1.01 * capacity,
        "vertical jaw force exceeds measured Coulomb capacity",
    )?;
    Ok(Forces {
        from_tick: from,
        through_tick: through,
        measured_normal_per_finger_n: normal,
        nominal_pressure_per_finger_pa: normal.map(|v| v / model.area),
        friction_capacity_n: capacity,
        required_vertical_force_n: required,
        measured_vertical_pad_force_n: pad,
        vertical_momentum_residual_ns: residual,
    })
}

#[derive(Serialize)]
struct Bracket {
    mass_kg: f64,
    predicted_n: f64,
    highest_slipping_n: f64,
    lowest_holding_n: f64,
}

fn bracket(trials: &[Trial]) -> Result<Vec<Bracket>> {
    let moving: Vec<_> = trials
        .iter()
        .filter(|t| t.acceleration_m_s2 > 1e-8)
        .collect();
    let steady = trials
        .iter()
        .filter(|t| t.acceleration_m_s2.abs() <= 1e-8)
        .collect::<Vec<_>>();
    require(
        !steady.is_empty()
            && steady.iter().all(|t| {
                t.outcome == "held"
                    && moving.iter().any(|r| {
                        r.mass_kg == t.mass_kg
                            && close(r.command_per_finger_n, t.command_per_finger_n)
                            && r.outcome == "slipped"
                    })
            }),
        "missing matching steady hold and accelerating slip at the same squeeze",
    )?;
    let mut masses: Vec<_> = moving.iter().map(|t| t.mass_kg).collect();
    masses.sort_unstable_by(f64::total_cmp);
    masses.dedup();
    require(
        masses == [0.1, 0.2, 0.4]
            && moving.len() == 12
            && steady.len() == 1
            && steady[0].mass_kg == 0.2,
        "incomplete three-mass qualification course",
    )?;
    let mut brackets = Vec::new();
    for mass in masses {
        for outcome in ["held", "slipped", "dropped", "released"] {
            require(
                moving
                    .iter()
                    .filter(|t| t.mass_kg == mass && t.outcome == outcome)
                    .count()
                    == 1,
                "each mass needs one accelerated hold, slip, drop and release",
            )?;
        }
        let mut slipped = 0_f64;
        let mut held = f64::INFINITY;
        let mut prediction = None;
        for trial in moving.iter().filter(|t| t.mass_kg == mass) {
            if let Some(old) = prediction {
                require(
                    close(old, trial.analytical_per_finger_n),
                    "inconsistent lift demand within mass bracket",
                )?;
            }
            prediction = Some(trial.analytical_per_finger_n);
            if trial.outcome == "held" {
                held = held.min(trial.command_per_finger_n);
            }
            if trial.slip_tick.is_some() {
                slipped = slipped.max(trial.command_per_finger_n);
            }
        }
        let load = prediction.expect("mass came from trials");
        require(
            held.is_finite() && slipped > 0. && slipped < held && slipped <= load && load <= held,
            "observed slip/hold forces do not bracket analytical threshold",
        )?;
        brackets.push(Bracket {
            mass_kg: mass,
            predicted_n: load,
            highest_slipping_n: slipped,
            lowest_holding_n: held,
        });
    }
    Ok(brackets)
}

fn course(dir: &Path) -> Result<serde_json::Value> {
    let course: Course = serde_json::from_reader(File::open(dir.join("result.json"))?)?;
    let mut seen = std::collections::BTreeSet::new();
    let mut trials = Vec::new();
    let mut initial = std::collections::BTreeMap::new();
    for case in course.cases {
        let id = Path::new(&case.name);
        require(
            matches!(
                id.components().collect::<Vec<_>>().as_slice(),
                [Component::Normal(_)]
            ) && seen.insert(case.name.clone()),
            "invalid or duplicate case name",
        )?;
        let path = dir.join(id);
        let local: Case = serde_json::from_reader(File::open(path.join("result.json"))?)?;
        require(local == case, "course and individual result disagree")?;
        let model = model::from_sdf(&fs::read_to_string(path.join("world.sdf"))?)?;
        let rows = BufReader::new(File::open(path.join("trace.jsonl"))?)
            .lines()
            .map(|l| Ok(serde_json::from_str(&l?)?))
            .collect::<Result<Vec<Row>>>()?;
        let trial = audit(&case, &model, &rows).map_err(|e| format!("{}: {e}", case.name))?;
        let approach = &rows[..=case.preload_tick];
        let reference = initial
            .entry(model.mass.to_bits())
            .or_insert_with(|| approach.to_vec());
        require(
            approach == reference,
            "runs for the same payload must share the same incoming state and commands",
        )?;
        trials.push(trial);
    }
    let brackets = bracket(&trials)?;
    Ok(serde_json::json!({"trials":trials,"brackets":brackets}))
}

fn main() -> Result<()> {
    let mut args = std::env::args_os().skip(1);
    let dir = args
        .next()
        .ok_or("usage: loaded_grip_force COURSE_DIRECTORY")?;
    require(args.next().is_none(), "expected one course directory")?;
    println!(
        "{}",
        serde_json::to_string_pretty(&course(Path::new(&dir))?)?
    );
    Ok(())
}

#[cfg(test)]
#[path = "loaded_grip/tests.rs"]
mod tests;
