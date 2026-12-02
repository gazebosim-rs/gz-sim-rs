// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Audit resolved foot loads during the platform-edge recovery against continuous fine dynamics.
use glam::{DQuat, DVec2, DVec3};
use serde::Deserialize;
use serde_json::{Value, json};
use std::{
    error::Error,
    fs,
    io::{BufRead, BufReader},
    path::Path,
};

#[path = "humanoid_foot_pressure/report.rs"]
mod report;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const END: usize = 30_000;
const PUSH: usize = 3380;
const STRIDE_END: usize = 7000;
const LOADED: f64 = 0.001; // 1 N averaged over the public 1 ms solve.
const TOL: f64 = 1e-10;
// Solver anchors can be anticipated or penetrated. Use the native 20 mm
// prediction envelope on this 1 ms walking course to detect frame mistakes.
const CONTACT_ENVELOPE_M: f64 = 0.020;

#[derive(Deserialize)]
struct Receipt {
    foot_pressure_policy: String,
    dynamic_solves: usize,
    continuous: bool,
    reference_substeps: usize,
    push_at: usize,
    push_ticks: usize,
    push_n: f64,
    height_mm: usize,
    steps: usize,
    crossed: bool,
    recovered: bool,
    terminal_double_support_ticks: usize,
    first_fall: Option<usize>,
    placements: Vec<Placement>,
}
#[derive(Deserialize)]
struct Placement {
    landing_tick: Option<usize>,
}

#[derive(Deserialize, Default)]
struct Sample {
    tick: usize,
    com_m: [f64; 3],
    velocity_m_s: [f64; 3],
    foot_centers_m: [[f64; 3]; 2],
    rear_sole_x_m: [f64; 2],
    pelvis_height_m: f64,
    tilt_rad: f64,
    other_support_impulse_ns: f64,
    floor_impulse_ns: [f64; 2],
    sill_impulse_ns: [f64; 2],
}
#[derive(Deserialize)]
#[serde(rename_all = "lowercase")]
enum Side {
    Left,
    Right,
}
#[derive(Deserialize)]
#[serde(rename_all = "lowercase")]
enum Surface {
    Floor,
    Sill,
}
#[derive(Deserialize)]
struct Point {
    substep: usize,
    foot: Side,
    surface: Surface,
    world_m: [f64; 3],
    normal_z_on_foot: f64,
    normal_impulse_ns: f64,
}
#[derive(Deserialize)]
struct Pressure {
    tick: usize,
    substeps: usize,
    foot_orientations_xyzw: [[f64; 4]; 2],
    cop_world_m: [Option<[f64; 3]>; 2],
    points: Vec<Point>,
}
#[derive(Default, Clone, Copy)]
struct Foot {
    load: [f64; 2], // floor, sill, in N·s
    world: Option<DVec3>,
    local_xy: Option<DVec2>,
}
struct Observation {
    sample: Sample,
    feet: [Foot; 2],
}
struct Lane {
    world: Vec<u8>,
    samples: Vec<Observation>,
    points: usize,
    native_solves: usize,
    landings: Vec<usize>,
    terminal_balanced_ticks: usize,
}

fn audit_sample(sample: &Sample, raw: &Pressure, tick: usize, cuts: usize) -> Result<[Foot; 2]> {
    if sample.tick != tick || raw.tick != tick || raw.substeps != cuts {
        return Err("trace clock or native substep schedule differs".into());
    }
    let mut feet = [Foot::default(); 2];
    let mut moments = [DVec3::ZERO; 2];
    for p in &raw.points {
        if p.substep >= cuts || p.normal_z_on_foot.abs() > 1. + TOL || p.normal_impulse_ns < 0. {
            return Err("invalid solver point substep, normal or impulse".into());
        }
        let side = match p.foot {
            Side::Left => 0,
            Side::Right => 1,
        };
        let surface = match p.surface {
            Surface::Floor => 0,
            Surface::Sill => 1,
        };
        let up = (p.normal_impulse_ns * p.normal_z_on_foot).max(0.);
        let [x, y, z] = p.world_m;
        let outside_support = match p.surface {
            Surface::Floor => z.abs(),
            Surface::Sill => (0.16 - x)
                .max(x - 1.36)
                .max(y.abs() - 0.5)
                .max(-z)
                .max(z - 0.005),
        };
        if up > 0. && outside_support > CONTACT_ENVELOPE_M {
            return Err("loaded contact anchor is outside its stationary support".into());
        }
        feet[side].load[surface] += up;
        moments[side] += up * DVec3::from(p.world_m);
    }
    for (i, foot) in feet.iter_mut().enumerate() {
        let q = DQuat::from_array(raw.foot_orientations_xyzw[i]);
        if !q.is_normalized() {
            return Err("invalid sole orientation".into());
        }
        let [floor, sill] = foot.load;
        if (floor - sample.floor_impulse_ns[i]).abs() > TOL
            || (sill - sample.sill_impulse_ns[i]).abs() > TOL
        {
            return Err("point loads disagree with the public per-surface impulse".into());
        }
        if floor + sill > 0. {
            let center = moments[i] / (floor + sill);
            let recorded = raw.cop_world_m[i].ok_or("missing pressure on a loaded foot")?;
            if !center.is_finite() || center.distance(DVec3::from(recorded)) > TOL {
                return Err("reported pressure differs from the vertical-impulse centroid".into());
            }
            let local = (q.inverse() * (center - DVec3::from(sample.foot_centers_m[i]))).truncate();
            if (local.abs() - DVec2::new(0.1275, 0.058)).max_element() > CONTACT_ENVELOPE_M {
                return Err(
                    "pressure center is outside the measured foot's contact envelope".into(),
                );
            }
            foot.world = Some(center);
            foot.local_xy = Some(local);
        } else if raw.cop_world_m[i].is_some() {
            return Err("unloaded foot has a pressure center".into());
        }
    }
    Ok(feet)
}

#[derive(Deserialize)]
struct Interval {
    start: usize,
    end: usize,
}
#[derive(Deserialize)]
struct Schedule {
    refined_intervals: Vec<Interval>,
    refined_ticks: usize,
    native_solves: usize,
}
fn cuts(policy: &str, schedule: Option<Schedule>, count: usize) -> Result<Vec<usize>> {
    let mut cuts = vec![4; count + 1];
    cuts[0] = 0;
    match (policy, schedule) {
        ("continuous_fine", None) => (),
        ("auto_transfer", Some(s)) => {
            cuts[1..].fill(1);
            let mut end = 0;
            for w in s.refined_intervals {
                if w.start < end || w.start >= w.end || w.end > count {
                    return Err("invalid or overlapping refinement windows".into());
                }
                cuts[w.start + 1..=w.end].fill(4);
                end = w.end;
            }
            let refined = cuts.iter().filter(|&&n| n == 4).count();
            if refined == 0
                || refined == count
                || refined != s.refined_ticks
                || cuts.iter().sum::<usize>() != s.native_solves
            {
                return Err("adaptive solve counts disagree".into());
            }
        }
        _ => return Err("unexpected refinement policy or schedule".into()),
    }
    Ok(cuts)
}

fn verify_outcome(receipt: &Receipt, rows: &[Observation]) -> Result<(Vec<usize>, usize)> {
    let fallen = rows.iter().position(|r| {
        r.sample.pelvis_height_m < 0.62
            || r.sample.tilt_rad > 0.6
            || r.sample.other_support_impulse_ns > LOADED
    });
    let balanced = rows
        .iter()
        .rev()
        .take_while(|r| {
            r.feet.iter().all(|f| f.load.iter().sum::<f64>() > 0.010)
                && r.sample.tilt_rad < 0.15
                && DVec3::from(r.sample.velocity_m_s).length() < 0.05
        })
        .count();
    let last = rows.last().ok_or("empty walk")?;
    let crossed =
        (0..2).all(|i| last.sample.rear_sole_x_m[i] > 0.160 && last.feet[i].load[1] > LOADED);
    let landings: Vec<usize> = receipt
        .placements
        .iter()
        .filter_map(|p| p.landing_tick)
        .collect();
    if fallen.is_some()
        || fallen != receipt.first_fall
        || !crossed
        || !receipt.crossed
        || balanced < 500
        || balanced != receipt.terminal_double_support_ticks
        || !receipt.recovered
        || landings.len() != 4
        || receipt.placements.len() != 4
    {
        return Err(
            "expected four placements, a completed crossing and a sustained balanced recovery"
                .into(),
        );
    }
    // Verify each recorded landing has real swing-foot load in its own stride.
    for (i, &t) in landings.iter().enumerate() {
        if t / 7000 != i
            || !(2200..=5500).contains(&(t % 7000))
            || rows
                .get(t)
                .is_none_or(|r| r.feet[1 - i % 2].load.iter().sum::<f64>() <= LOADED)
        {
            return Err("recorded landing lacks swing-foot load in the placement window".into());
        }
    }
    Ok((landings, balanced))
}

fn read_json<T: serde::de::DeserializeOwned>(path: &Path) -> Result<T> {
    Ok(serde_json::from_reader(fs::File::open(path)?)?)
}
// Check the clock and force in the authored world as well as the run receipt.
// Both lanes could otherwise agree on a different course or mislabeled impulse units.
fn verify_world(bytes: &[u8]) -> Result<()> {
    let doc = roxmltree::Document::parse(std::str::from_utf8(bytes)?)?;
    let named = |name: &'static str| {
        doc.descendants()
            .filter(move |node| node.has_tag_name(name))
    };
    let mut clocks = named("max_step_size");
    if clocks
        .next()
        .and_then(|n| n.text())
        .and_then(|dt| dt.trim().parse::<f64>().ok())
        != Some(0.001)
        || clocks.next().is_some()
    {
        return Err("expected one 1 ms public step in the authored world".into());
    }
    let mut pushes = named("force");
    if !pushes.next().is_some_and(|f| {
        f.attribute("link") == Some("default::humanoid::chest")
            && f.attribute("begin_tick") == Some("3380")
            && f.attribute("end_tick") == Some("3460")
            && f.attribute("xyz") == Some("0 -60 0")
    }) || pushes.next().is_some()
    {
        return Err("expected the 80 ms lateral chest push in the authored world".into());
    }
    Ok(())
}
impl Lane {
    fn open(dir: &Path, policy: &str) -> Result<Self> {
        let r: Receipt = read_json(&dir.join("result.json"))?;
        if r.foot_pressure_policy != policy
            || !r.continuous
            || r.reference_substeps != 4
            || r.push_at != PUSH
            || r.push_ticks != 80
            || r.push_n != -60.
            || r.height_mm != 5
            || r.steps != 4
            || r.dynamic_solves != END
        {
            return Err(
                "expected the complete 5 mm pushed walk with the requested solver policy".into(),
            );
        }
        let schedule = dir.join("landing.json");
        let cuts = cuts(
            policy,
            if schedule.try_exists()? {
                Some(read_json(&schedule)?)
            } else {
                None
            },
            END,
        )?;
        let lines =
            |file| -> Result<_> { Ok(BufReader::new(fs::File::open(dir.join(file))?).lines()) };
        let mut trace = lines("trace.jsonl")?;
        let mut journal = lines("pressure.jsonl")?;
        let mut samples = Vec::with_capacity(cuts.len());
        let mut points = 0;
        for (tick, &count) in cuts.iter().enumerate() {
            let sample: Sample =
                serde_json::from_str(&trace.next().ok_or("truncated public trace")??)?;
            let raw: Pressure =
                serde_json::from_str(&journal.next().ok_or("truncated pressure trace")??)?;
            let feet = audit_sample(&sample, &raw, tick, count)
                .map_err(|e| format!("{policy} tick {tick}: {e}"))?;
            points += raw.points.len();
            samples.push(Observation { sample, feet });
        }
        if trace.next().is_some() || journal.next().is_some() {
            return Err("unexpected extra trace rows".into());
        }
        let (landings, terminal_balanced_ticks) = verify_outcome(&r, &samples)?;
        Ok(Self {
            world: fs::read(dir.join("world.sdf"))?,
            samples,
            points,
            native_solves: cuts.iter().sum(),
            landings,
            terminal_balanced_ticks,
        })
    }
}

fn main() -> Result<()> {
    let [adaptive, fine]: [String; 2] = std::env::args()
        .skip(1)
        .collect::<Vec<_>>()
        .try_into()
        .map_err(
            |_| "usage: humanoid_foot_pressure ADAPTIVE_TRANSFER_TRIAL CONTINUOUS_FINE_TRIAL",
        )?;
    let adaptive = Lane::open(Path::new(&adaptive), "auto_transfer")?;
    let fine = Lane::open(Path::new(&fine), "continuous_fine")?;
    println!(
        "{}",
        serde_json::to_string_pretty(&report::compare(&adaptive, &fine)?)?
    );
    Ok(())
}

#[cfg(test)]
#[path = "humanoid_foot_pressure/tests.rs"]
mod tests;
