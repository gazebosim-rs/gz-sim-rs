// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{Result, Value, json};
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use sha2::{Digest, Sha256};
use std::{
    fs::{self, File},
    io::{BufRead, BufReader},
    path::Path,
};

#[path = "evidence.rs"]
pub(super) mod evidence;
use evidence::{Contacts, check_terrain};

pub(super) const STEPS: usize = 8;
const CYCLE: usize = 3000;
pub(super) fn walk_ticks(steps: usize) -> usize {
    CYCLE * steps + 2000
}
const PERIOD: usize = 50;
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Lane {
    Sensed,
    Tracked,
    Softened,
    Planted,
    Cushioned,
}

const CUSHION: &str = r#" cushion_recontact="true""#;
const PLANTED: &str = r#" planted_transfer="true""#;
const SOFT: &str = r#" soft_touchdown="true""#;
const TRACKING: &str = r#" track_touchdown="true""#;
fn read<T: DeserializeOwned>(path: &Path) -> Result<T> {
    Ok(serde_json::from_reader(BufReader::new(File::open(path)?))?)
}
// Earlier recordings identify their supported motor channels in the trace.
#[derive(Clone, Copy, Deserialize, PartialEq)]
pub(super) enum RecontactModel {
    #[serde(rename = "partial-load-v1")]
    AllSteps,
    #[serde(rename = "terminal-partial-load-v1")]
    TerminalOnly,
    #[serde(rename = "walking-partial-load-v1")]
    Walking,
    #[serde(rename = "penultimate-partial-load-v1")]
    Penultimate,
    #[serde(rename = "two-step-footprint-v1")]
    Footprint,
    #[serde(rename = "three-step-footprint-v1")]
    ThreeStepFootprint,
    #[serde(rename = "four-step-footprint-v1")]
    FourStepFootprint,
}

#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub(super) enum PartialResponse {
    #[default]
    Disabled,
    Standing,
    Walking,
}

impl RecontactModel {
    pub fn partial_response(self, step_index: usize, planned_steps: usize) -> PartialResponse {
        if step_index + 1 == planned_steps {
            return PartialResponse::Standing;
        }
        match self {
            Self::AllSteps => PartialResponse::Standing,
            Self::TerminalOnly => PartialResponse::Disabled,
            Self::Walking => PartialResponse::Walking,
            Self::FourStepFootprint if planned_steps.checked_sub(step_index) == Some(5) => {
                PartialResponse::Walking
            }
            Self::ThreeStepFootprint | Self::FourStepFootprint => {
                match planned_steps.checked_sub(step_index) {
                    Some(2..=4) => PartialResponse::Walking,
                    _ => PartialResponse::Disabled,
                }
            }
            Self::Footprint if step_index + 3 == planned_steps => PartialResponse::Walking,
            Self::Footprint | Self::Penultimate if step_index + 2 == planned_steps => {
                PartialResponse::Walking
            }
            Self::Footprint | Self::Penultimate => PartialResponse::Disabled,
        }
    }
}

#[derive(Deserialize)]
pub(super) struct Report {
    course: Value,
    pub recontact_model: Option<RecontactModel>,
    pub mass_kg: f64,
    pub steps: Vec<Step>,
    advance_m: f64,
    final_speed_m_s: f64,
    final_lateral_m: f64,
    peak_tilt_rad: f64,
    peak_penetration_m: f64,
    peak_penetration_ms: usize,
    pub final_double_support_ms: usize,
    pub refined_ticks: usize,
    reset_verified: bool,
    pub supports: Vec<Support>,
}
#[derive(Deserialize)]
pub(super) struct Support {
    pub vertical_normal_impulse_ns: f64,
}
#[derive(Deserialize)]
pub(super) struct Step {
    pub swing_foot: String,
    pub liftoff_ms: usize,
    pub first_impact_ms: usize,
    clearance_m: f64,
    advance_m: f64,
    pub opposite_support_fraction: f64,
    pub tracking_ticks: usize,
    pub soft_approach_ticks: Option<usize>,
    pub recontact_cushion_ticks: Option<usize>,
    pub planted_transfer_ticks: Option<usize>,
    pub peak_tracking_correction_m: f64,
    pub incoming_foot_com_velocity_m_s: [f64; 3],
    pub impact_impulse_ns: f64,
    pub impulse_20ms_ns: f64,
    pub impulse_100ms_ns: Option<f64>,
    pub landing: Landing,
}
#[derive(Deserialize)]
pub(super) struct Landing {
    pub touchdown_x_m: f64,
    pub decision: Decision,
}
#[derive(Deserialize, PartialEq)]
pub(super) struct Decision {
    step_index: usize,
    swing_foot: usize,
    nominal_x_m: f64,
    pub chosen_x_m: f64,
    lift_height_m: f64,
}
#[derive(Deserialize, Serialize)]
pub(super) struct Timing {
    ticks: usize,
    p50_ns: u64,
    pub p95_ns: u64,
    p99_ns: u64,
    total_ns: u64,
    placement_ticks_ns: Vec<u64>,
}
#[derive(Deserialize)]
struct Manifest {
    complete: bool,
    frames: usize,
    version: usize,
    stream_bytes: u64,
    stream_sha256: [u8; 32],
}
#[derive(Clone, Copy, PartialEq, Deserialize)]
pub(super) struct Tracking {
    pub step_index: usize,
    pub swing_foot: usize,
    pub chosen_x_m: f64,
    pub correction_m: f64,
    pub foot_x_m: Option<f64>,
    pub foot_velocity_x_m_s: Option<f64>,
}
#[derive(Deserialize)]
struct Sample {
    tick: usize,
    time_ns: u64,
    com_m: [f64; 3],
    velocity_m_s: [f64; 3],
    tilt_rad: f64,
    loaded: [bool; 2],
    sole_clearance_m: [f64; 2],
    foot_centers_m: [[f64; 3]; 2],
    foothold: Option<Decision>,
    tracking: Option<Tracking>,
}
pub(super) struct Run {
    pub lane: Lane,
    contacts: Contacts,
    pub report: Report,
    pub timing: Option<Timing>,
    world: String,
    start: Value,
}
impl Report {
    fn validate(&self, seed: u64, lane: Lane, steps: usize) -> Result<()> {
        let tracked = lane != Lane::Sensed;
        let ticks = walk_ticks(steps);
        let expected = match lane {
            Lane::Cushioned | Lane::Planted if steps > STEPS => {
                let mut course =
                    json!({"followthrough":{"seed":seed,"cushioned":lane == Lane::Cushioned}});
                if steps > STEPS + 1 {
                    course["followthrough"]["extra_steps"] = json!(steps - STEPS);
                }
                course
            }
            Lane::Sensed => json!({"unseen":{"seed":seed,"sensed":true}}),
            Lane::Tracked => json!({"tracked":{"seed":seed}}),
            Lane::Cushioned => json!({"cushioned":{"seed":seed}}),
            Lane::Planted => json!({"planted":{"seed":seed}}),
            Lane::Softened => json!({"softened":{"seed":seed}}),
        };
        if expected != self.course {
            return Err("incorrect recorded seed or gait".into());
        }
        if self.steps.len() != steps {
            return Err(format!(
                "recorded {} of {steps} expected placements",
                self.steps.len()
            )
            .into());
        }
        for (i, s) in self.steps.iter().enumerate() {
            let foot = 1 - i % 2;
            let d = &s.landing.decision;
            if s.swing_foot != ["left", "right"][foot]
                || d.swing_foot != foot
                || d.step_index != i
                || s.liftoff_ms <= i * CYCLE
                || s.first_impact_ms >= (i + 1) * CYCLE
                || s.first_impact_ms.saturating_sub(s.liftoff_ms) < 400
                || s.impact_impulse_ns <= 0.001
                || s.impulse_20ms_ns < s.impact_impulse_ns
                || tracked != (s.tracking_ticks > 0)
                || s.tracking_ticks > s.first_impact_ms - s.liftoff_ms
                || !(0.0..=0.05).contains(&s.peak_tracking_correction_m)
                || tracked != (s.peak_tracking_correction_m > 0.)
                || s.clearance_m < 0.015
                || s.advance_m < 0.04
                || !(0.9..=1.).contains(&s.opposite_support_fraction)
                || d.lift_height_m <= 0.
                || !(s.landing.touchdown_x_m - d.chosen_x_m).is_finite()
            {
                return Err(format!("invalid placement {}", i + 1).into());
            }
        }
        if !self.reset_verified
            || (self.mass_kg - 75.).abs() > 1e-8
            || self.advance_m < 0.4
            || self.final_lateral_m.abs() > 0.05
            || !(0.0..=0.05).contains(&self.final_speed_m_s)
            || !(0.0..0.001).contains(&self.peak_penetration_m)
            || self.peak_penetration_ms > ticks
            || !(1000..=ticks + 1).contains(&self.final_double_support_ms)
            || self.refined_ticks == 0
            || self.refined_ticks > ticks
            || self.supports.len() != 4
            || self
                .supports
                .iter()
                .any(|s| s.vertical_normal_impulse_ns < 1.)
        {
            return Err("failed traversal, overlap, support, or reset qualification".into());
        }
        Ok(())
    }
    fn check_trace(
        &self,
        path: &Path,
        contacts: &Contacts,
        tracked: bool,
        full_rate_tracking: bool,
    ) -> Result<Value> {
        let ticks = walk_ticks(self.steps.len());
        let frames = ticks / PERIOD + 1;
        let mut observed_feedback = vec![0usize; self.steps.len()];
        let mut initial = None;
        let mut start_x = 0.;
        let mut count = 0;
        for line in BufReader::new(File::open(path)?).lines() {
            let line = line?;
            let f: Sample = serde_json::from_str(&line)?;
            if count >= frames || f.tick != count * PERIOD || f.time_ns != f.tick as u64 * 1_000_000
            {
                return Err(format!("invalid trace clock at sample {count}").into());
            }
            if f.tick == 0 {
                start_x = f.com_m[0];
                let mut state: Value = serde_json::from_str(&line)?;
                // No contact solve has run at reset. Older recorders omit this sensor.
                if let Some(reactions) = state
                    .as_object_mut()
                    .and_then(|row| row.remove("ground_reactions"))
                    && !reactions.as_array().is_some_and(Vec::is_empty)
                {
                    return Err("unexpected ground reactions before the first step".into());
                }
                // Earlier archives have no foot-origin velocity sensor. Both feet
                // must be at rest in this generated walking fixture.
                if let Some(velocity) = state
                    .as_object_mut()
                    .and_then(|row| row.remove("foot_origin_velocity_m_s"))
                    && serde_json::from_value::<[[f64; 3]; 2]>(velocity)? != [[0.; 3]; 2]
                {
                    return Err("nonzero foot-origin velocity at reset".into());
                }
                // At reset these generated feet face along +X and the controller has
                // issued no commands. Older schemas omit these two readbacks.
                let row = state.as_object_mut().ok_or("invalid reset sample")?;
                if row
                    .remove("leg_motor_targets_rad")
                    .is_some_and(|v| !v.is_null())
                {
                    return Err("unexpected motor command before the first step".into());
                }
                if let Some(heading) = row.remove("sole_forward_xy")
                    && serde_json::from_value::<[[f64; 2]; 2]>(heading)? != [[1., 0.]; 2]
                {
                    return Err("incorrect initial sole heading".into());
                }
                initial = Some(state);
            }
            if contacts.loaded(f.tick) != f.loaded
                || f.sole_clearance_m
                    .iter()
                    .any(|z| -z > self.peak_penetration_m + 1e-12)
                || f.tilt_rad > self.peak_tilt_rad + 1e-12
                || (f.tick >= ticks + 1 - self.final_double_support_ms && f.loaded != [true, true])
            {
                return Err(format!("trace contradicts peak or support at {}", f.tick).into());
            }
            if let Some(t) = f.tracking {
                let s = self
                    .steps
                    .get(t.step_index)
                    .ok_or("invalid tracked step index")?;
                let d = &s.landing.decision;
                // Feedback is computed before advancing from tick-1 to tick.
                if !tracked
                    || t.swing_foot != d.swing_foot
                    || t.chosen_x_m != d.chosen_x_m
                    || f.foothold.as_ref() != Some(d)
                    || f.tick == 0
                    || t.correction_m.abs() > 0.05
                {
                    return Err(format!("invalid feedback at {}", f.tick).into());
                }
                // Only the interior is comparable at both the public contact
                // interval and the controller's preceding native sample.
                if f.tick > s.liftoff_ms && f.tick < s.first_impact_ms {
                    if t.correction_m.abs() > s.peak_tracking_correction_m {
                        return Err("sampled feedback exceeds recorded peak".into());
                    }
                    observed_feedback[t.step_index] += usize::from(t.correction_m != 0.);
                }
            }
            if let Some(s) = self.steps.get(f.tick / CYCLE)
                && (s.liftoff_ms..=s.first_impact_ms).contains(&f.tick)
            {
                let d = &s.landing.decision;
                if f.foothold.as_ref() != Some(d)
                    || f.loaded[d.swing_foot] != (f.tick == s.first_impact_ms)
                    || (f.tick == s.first_impact_ms
                        && (f.foot_centers_m[d.swing_foot][0] - s.landing.touchdown_x_m).abs()
                            > 1e-12)
                {
                    return Err(format!("trace contradicts swing at {}", f.tick).into());
                }
            }
            if f.tick == ticks
                && ((f.com_m[0] - start_x - self.advance_m).abs() > 1e-12
                    || (f.com_m[1] - self.final_lateral_m).abs() > 1e-12
                    || (f.velocity_m_s[0]
                        .hypot(f.velocity_m_s[1])
                        .hypot(f.velocity_m_s[2])
                        - self.final_speed_m_s)
                        .abs()
                        > 1e-12)
            {
                return Err("terminal pose or velocity disagrees with trace".into());
            }
            count += 1;
        }
        if count != frames {
            return Err(format!("expected {frames} trace samples, found {count}").into());
        }
        if observed_feedback
            .iter()
            .zip(&self.steps)
            .any(|(&n, s)| (!full_rate_tracking && tracked != (n > 0)) || n > s.tracking_ticks)
        {
            return Err("recording lacks measured feedback for one or more swings".into());
        }
        Ok(initial.expect("the trace has all frames"))
    }
}
impl Run {
    pub fn read(dir: &Path, seed: u64, lane: Lane) -> Result<Self> {
        Self::read_comparison(dir, seed, lane, false, STEPS)
    }
    pub fn read_comparison(
        dir: &Path,
        seed: u64,
        lane: Lane,
        full_rate_tracking: bool,
        steps: usize,
    ) -> Result<Self> {
        let failure = dir.join("failure.txt");
        if failure.try_exists()? {
            return Err(format!("recorder failed: {}", fs::read_to_string(failure)?.trim()).into());
        }
        let report: Report = read(&dir.join("result.json"))?;
        report.validate(seed, lane, steps)?;
        let ticks = walk_ticks(steps);
        let frames = ticks / PERIOD + 1;
        let contacts = Contacts::read(&dir.join("touchdowns.jsonl"), &report.steps)?;
        let start = report.check_trace(
            &dir.join("trace.jsonl"),
            &contacts,
            lane != Lane::Sensed,
            full_rate_tracking,
        )?;
        let world = fs::read_to_string(dir.join("world.sdf"))?;
        check_terrain(&world, seed)?;
        if steps > STEPS {
            let doc = roxmltree::Document::parse(&world)?;
            let mut gait = doc.descendants().filter(|n| n.has_tag_name("footsteps"));
            if gait
                .next()
                .and_then(|n| n.attribute("count").and_then(|v| v.parse::<usize>().ok()))
                != Some(steps)
                || gait.next().is_some()
            {
                return Err(format!("world does not declare a single {steps}-step gait").into());
            }
        }
        let replay = dir.join("replay");
        let manifest: Manifest = read(&replay.join("manifest.json"))?;
        let mut stream = File::open(replay.join("frames.jsonl"))?;
        let mut hash = Sha256::new();
        let bytes = std::io::copy(&mut stream, &mut hash)?;
        if manifest.version != 1
            || !manifest.complete
            || manifest.frames != frames
            || bytes == 0
            || manifest.stream_bytes != bytes
            || manifest.stream_sha256 != <[u8; 32]>::from(hash.finalize())
        {
            return Err("incomplete or corrupt native replay".into());
        }
        let path = dir.join("timing.json");
        let timing = if path.try_exists()? {
            let t: Timing = read(&path)?;
            // Nearest-rank quantiles imply a lower bound on the sum even
            // when all unreported tick times are zero.
            let r50 = ticks.div_ceil(2);
            let r95 = (95 * ticks).div_ceil(100);
            let r99 = (99 * ticks).div_ceil(100);
            let bound = (r95 - r50) as u128 * u128::from(t.p50_ns)
                + (r99 - r95) as u128 * u128::from(t.p95_ns)
                + (ticks + 1 - r99) as u128 * u128::from(t.p99_ns);
            if t.ticks != ticks
                || u128::from(t.total_ns) < bound
                || t.placement_ticks_ns
                    .iter()
                    .map(|&v| u128::from(v))
                    .sum::<u128>()
                    > u128::from(t.total_ns)
                || t.p50_ns == 0
                || t.p50_ns > t.p95_ns
                || t.p95_ns > t.p99_ns
                || t.p99_ns > t.total_ns
                || t.placement_ticks_ns.len() != steps
                || t.placement_ticks_ns
                    .iter()
                    .any(|&n| n == 0 || n > t.total_ns)
            {
                return Err("invalid benchmark evidence".into());
            }
            Some(t)
        } else {
            None
        };
        Ok(Self {
            lane,
            contacts,
            report,
            timing,
            world,
            start,
        })
    }
    pub fn pair(&self, other: &Self, require_timing: bool) -> Result<()> {
        let attribute = match (self.lane, other.lane) {
            (Lane::Sensed, Lane::Tracked) => TRACKING,
            (Lane::Tracked, Lane::Softened) => SOFT,
            (Lane::Softened, Lane::Planted) => PLANTED,
            (Lane::Planted, Lane::Cushioned) => CUSHION,
            _ => return Err("unexpected lane pairing".into()),
        };
        let parsed = roxmltree::Document::parse(&other.world)?;
        if other.lane == Lane::Cushioned {
            evidence::check_clock_and_gravity(&parsed)?;
        }
        let gait = parsed.descendants().find(|n| n.has_tag_name("footsteps"));
        if self.world.contains(attribute)
            || other.world.matches(attribute).count() != 1
            || !gait.is_some_and(|n| {
                n.attribute("motion") == Some("walk")
                    && n.attribute("sense_terrain") == Some("true")
                    && n.attribute("track_touchdown") == Some("true")
                    && (attribute == TRACKING || n.attribute("soft_touchdown") == Some("true"))
                    && (attribute != CUSHION || n.attribute("cushion_recontact") == Some("true"))
                    && (!matches!(attribute, PLANTED | CUSHION)
                        || n.attribute("planted_transfer") == Some("true"))
            })
            || other.world.replacen(attribute, "", 1) != self.world
            || self.start != other.start
            || self
                .report
                .steps
                .iter()
                .zip(&other.report.steps)
                .any(|(x, y)| x.landing.decision.nominal_x_m != y.landing.decision.nominal_x_m)
        {
            return Err("initial states, terrain, or gait configuration do not match".into());
        }
        if self.timing.is_some() != other.timing.is_some()
            || (require_timing && self.timing.is_none())
        {
            return Err("paired benchmark evidence missing".into());
        }
        Ok(())
    }
    pub fn loaded(&self, tick: usize) -> [bool; 2] {
        self.contacts.loaded(tick)
    }
    pub fn ankle_roll_limits(&self) -> Result<[[f64; 2]; 2]> {
        evidence::ankle_roll_limits(&self.world)
    }

    pub fn incoming_state(&self, step: usize) -> Option<(usize, [u8; 32])> {
        let tick = self.report.steps.get(step)?.first_impact_ms;
        Some((tick - 1, self.contacts.incoming_state(1 - step % 2, tick)?))
    }
    pub fn tracking_errors(&self) -> Vec<f64> {
        self.report
            .steps
            .iter()
            .map(|s| s.landing.touchdown_x_m - s.landing.decision.chosen_x_m)
            .collect()
    }
    pub fn status(run: &Result<Self>) -> Value {
        match run {
            Ok(r) => r.status_ok(),
            Err(e) => json!({"valid":false, "failure":e.to_string()}),
        }
    }
    pub fn status_ok(&self) -> Value {
        let r = self;
        json!({
            "valid": true, "placements":r.report.steps.len(), "advance_m":r.report.advance_m,
            "peak_overlap_m":r.report.peak_penetration_m,"peak_overlap_ms":r.report.peak_penetration_ms,
            "peak_tilt_rad":r.report.peak_tilt_rad, "final_double_support_ms":r.report.final_double_support_ms,
            "final_speed_m_s":r.report.final_speed_m_s, "final_lateral_m":r.report.final_lateral_m,
            "refined_ticks":r.report.refined_ticks, "reset_verified":r.report.reset_verified,
            "timing":r.timing
        })
    }
}
