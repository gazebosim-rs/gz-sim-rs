// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Measurements use every public tick. Replay decimation happens afterwards.
use super::*;
use crate::recontact_sample::RecontactSample;
use gz_sim_scene::joint_posture::footsteps::{
    FootholdDecision, FootprintSupportAdjustment, PlantedTransfer, SettlingSupportAdjustment,
    TouchdownTracking, WalkingSupportAdjustment,
};

#[derive(Clone, Debug, PartialEq, Serialize)]
pub(super) struct Frame {
    #[serde(flatten)]
    pub robot: Sample,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) foothold: Option<FootholdDecision>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) tracking: Option<TouchdownTracking>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) surface: Option<gz_sim_scene::joint_posture::footsteps::TouchdownSurface>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) soft_touchdown: Option<gz_sim_scene::joint_posture::footsteps::SoftTouchdown>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) planted_transfer: Option<PlantedTransfer>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) recontact_cushion: Option<RecontactSample>,
    #[serde(skip_serializing_if = "Option::is_none")]
    settling_support_adjustment: Option<SettlingSupportAdjustment>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) walking_support_adjustment: Option<WalkingSupportAdjustment>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) footprint_support_adjustment: Option<FootprintSupportAdjustment>,
    #[serde(skip)]
    roll_targets_rad: [[f64; 2]; 2],
    #[serde(skip)]
    sole_up_local: [[f64; 3]; 2],
    leg_motor_targets_rad: Option<[[f64; 5]; 2]>,
    sole_forward_xy: [[f64; 2]; 2],
    foot_origin_velocity_m_s: [[f64; 3]; 2],
    #[serde(skip_serializing_if = "Option::is_none")]
    ground_reactions: Option<Vec<ground_reactions::ContactImpulse>>,
    pub(super) foot_com_velocity_m_s: [[f64; 3]; 2],
    pub(super) deck_impulse_ns: Vec<[f64; 2]>,
    pub(super) witness_slip_m_s: Vec<[f64; 2]>,
    pub(super) friction: Vec<[f64; 2]>,
}

/// The generated humanoid has five commanded axes per leg. Preserve missing
/// or duplicate readings as errors even if the expected reference is zero.
fn leg_motor_targets<'a>(
    readback: impl Iterator<Item = (Option<&'a str>, f64)>,
) -> Result<[[f64; 5]; 2]> {
    let mut targets = [[None; 5]; 2];
    for (name, value) in readback {
        let name = name.ok_or("missing commanded joint name")?;
        let Some((side, axis)) = name.rsplit("::").next().and_then(|s| s.split_once('_')) else {
            continue;
        };
        let side = match side {
            "left" => 0,
            "right" => 1,
            _ => continue,
        };
        let slot = match axis {
            "hip_roll" => 0,
            "ankle_roll" => 1,
            "hip_pitch" => 2,
            "knee_pitch" => 3,
            "ankle_pitch" => 4,
            _ => continue,
        };
        if targets[side][slot].replace(value).is_some() || !value.is_finite() {
            return Err(format!("invalid or duplicate leg motor readback for {name}").into());
        }
    }
    if targets.iter().flatten().any(Option::is_none) {
        return Err("missing leg motor readback".into());
    }
    Ok(targets.map(|side| side.map(Option::unwrap)))
}

impl Frame {
    pub fn observe(sim: &Simulation, robot: &Robot, tick: usize) -> Result<Self> {
        let mut sample = robot.sample(sim, tick)?;
        let backend = sim.world().resource::<PhysicsBackend>();
        let native = backend
            .downcast_ref::<MultiFidelityBackend>()
            .ok_or("missing local physics")?;
        sample.sole_clearance_m = [f64::INFINITY; 2];
        let posture = sim.world().resource::<JointPostures>().get(robot.id);
        let ground_reactions = native
            .foot_reactions()
            .map(|rows| ground_reactions::read(rows, robot, sample.floor_impulse_ns))
            .transpose()?;
        let mut frame = Self {
            robot: sample,
            foothold: posture.and_then(|p| p.foothold_decision()).copied(),
            tracking: posture.and_then(|p| p.touchdown_tracking()).copied(),
            surface: posture.and_then(|p| p.touchdown_surface()).copied(),
            soft_touchdown: posture.and_then(|p| p.soft_touchdown()).copied(),
            planted_transfer: posture.and_then(|p| p.planted_transfer()).copied(),
            recontact_cushion: posture.and_then(RecontactSample::observe),
            settling_support_adjustment: posture.and_then(|p| p.settling_support_adjustment()),
            walking_support_adjustment: posture.and_then(|p| p.walking_support_adjustment()),
            footprint_support_adjustment: posture.and_then(|p| p.footprint_support_adjustment()),
            roll_targets_rad: [[0.; 2]; 2],
            sole_up_local: [[0.; 3]; 2],
            leg_motor_targets_rad: None,
            sole_forward_xy: [[0.; 2]; 2],
            foot_origin_velocity_m_s: [[0.; 3]; 2],
            ground_reactions,
            foot_com_velocity_m_s: [[0.; 3]; 2],
            deck_impulse_ns: vec![[0.; 2]; robot.grounds.len()],
            witness_slip_m_s: vec![[0.; 2]; robot.grounds.len()],
            friction: vec![[0.; 2]; robot.grounds.len()],
        };
        if tick != 0 {
            let ctl = posture.ok_or("missing humanoid motor controller")?;
            let targets = leg_motor_targets(ctl.axes().iter().zip(ctl.last_commands()).map(
                |(joint, command)| {
                    let name = gz_sim_core::entity_by_id(sim.world(), joint.entity_id)
                        .and_then(|e| sim.world().get::<Name>(e))
                        .map(|name| name.0.as_str());
                    (name, command.target_rad)
                },
            ))?;
            frame.roll_targets_rad = targets.map(|side| [side[0], side[1]]);
            frame.leg_motor_targets_rad = Some(targets);
        }
        for (i, &foot) in robot.feet.iter().enumerate() {
            let state = backend.state(foot).ok_or("missing foot state")?;
            let local_com = posture
                .and_then(|p| p.link_local_center_of_mass(foot))
                .ok_or("missing foot inertial offset")?;
            let orientation = glam::DQuat::from_array(state.orientation);
            frame.sole_up_local[i] = (orientation.conjugate() * DVec3::Z).to_array();
            frame.sole_forward_xy[i] = (orientation * DVec3::X)
                .truncate()
                .normalize_or_zero()
                .to_array();
            let arm = orientation * local_com;
            frame.foot_com_velocity_m_s[i] = state.velocity;
            frame.foot_origin_velocity_m_s[i] = (DVec3::from(state.velocity)
                - DVec3::from(state.angular_velocity).cross(arm))
            .to_array();
            let mut gap = f64::INFINITY;
            for (j, &deck) in robot.grounds.iter().enumerate() {
                let reaction = native
                    .normal_reaction_on(foot, deck)?
                    .ok_or("missing support")?;
                frame.deck_impulse_ns[j][i] = reaction.impulse[2];
                if let Some(contact) = native.terrain_contact(foot, deck, 0.20)? {
                    gap = gap.min(contact.gap_m);
                    frame.witness_slip_m_s[j][i] = DVec3::from(contact.slip_m_s).length();
                    frame.friction[j][i] = contact.friction;
                }
            }
            if !gap.is_finite() {
                return Err(format!("foot left the course at {tick}").into());
            }
            frame.robot.sole_clearance_m[i] = gap;
        }
        Ok(frame)
    }

    /// Impulse-weighted tangential witness speed on each loaded foot.
    pub(super) fn loaded_slip_m_s(&self) -> [f64; 2] {
        std::array::from_fn(|foot| {
            if !self.robot.loaded[foot] {
                return 0.;
            }
            let mut weighted_speed = 0.;
            let mut weight = 0.;
            for (deck, speeds) in self.deck_impulse_ns.iter().zip(&self.witness_slip_m_s) {
                let support = deck[foot].max(0.);
                weighted_speed += support * speeds[foot];
                weight += support;
            }
            weighted_speed / weight
        })
    }

    fn validate(&self, tick: usize, decks: &[Deck]) -> Result<()> {
        let s = &self.robot;
        let tracking_ok = self.tracking.is_none_or(|t| {
            self.foothold.is_some_and(|decision| {
                t.step_index == decision.step_index
                    && t.swing_foot == decision.swing_foot
                    && t.chosen_x_m == decision.chosen_x_m
            }) && [t.foot_x_m, t.foot_velocity_x_m_s, t.correction_m]
                .into_iter()
                .all(f64::is_finite)
        });
        let finite = s
            .com_m
            .into_iter()
            .chain(s.velocity_m_s)
            .chain(s.pelvis_m)
            .chain(s.foot_centers_m.into_iter().flatten())
            .chain(self.foot_com_velocity_m_s.into_iter().flatten())
            .chain(s.foot_roll_rate_rad_s)
            .chain(s.toe_clearance_m)
            .chain(s.heel_clearance_m)
            .chain(s.sole_clearance_m)
            .chain(s.floor_impulse_ns)
            .chain([s.tilt_rad, s.peak_effort_nm, s.mass_kg])
            .all(f64::is_finite);
        if tick == 0 && (self.planted_transfer.is_some() || self.recontact_cushion.is_some()) {
            return Err("command at reset".into());
        }
        if s.tick != tick
            || s.time_ns != tick as u64 * 1_000_000
            || self.soft_touchdown.is_some_and(|soft| {
                !soft.height_adjustment_m.is_finite()
                    || self.foothold.is_none_or(|d| {
                        d.step_index != soft.step_index || d.swing_foot != soft.swing_foot
                    })
            })
            || !tracking_ok
            || !finite
            || (s.mass_kg - 75.).abs() > 1e-9
            || !(0.0..=0.65).contains(&s.tilt_rad)
            || !matches!((tick, s.landing_substeps), (0, 0) | (1.., 1 | 4))
            || [
                self.deck_impulse_ns.len(),
                self.friction.len(),
                self.witness_slip_m_s.len(),
            ] != [decks.len(); 3]
        {
            return Err(format!("invalid terrain sample at {tick}").into());
        }
        for i in 0..2 {
            let mut load = 0.;
            for (j, deck) in decks.iter().enumerate() {
                let impulse = self.deck_impulse_ns[j][i];
                let speed = self.witness_slip_m_s[j][i];
                let mu = self.friction[j][i];
                // The plain sole is limited to 0.5, combined by minimum.
                if !impulse.is_finite()
                    || !speed.is_finite()
                    || speed < 0.
                    || !mu.is_finite()
                    || (impulse > 0.05 && mu != deck.friction.min(0.5))
                {
                    return Err(format!("invalid support {j} at {tick}").into());
                }
                load += impulse;
            }
            if load != s.floor_impulse_ns[i] || (load > LOADED_NS) != s.loaded[i] {
                return Err(format!("inconsistent foot load at {tick}").into());
            }
        }
        Ok(())
    }

    pub fn verify_repeat(&self, other: &Self) -> Result<()> {
        self.robot.verify_repeat(&other.robot)?;
        if self != other {
            return Err(format!("reset changed terrain contact at {}", self.robot.tick).into());
        }
        Ok(())
    }
}

#[derive(Serialize, Debug)]
struct Step {
    swing_foot: &'static str,
    liftoff_ms: usize,
    first_impact_ms: usize,
    clearance_m: f64,
    advance_m: f64,
    opposite_support_fraction: f64,
    /// Actuator samples with touchdown feedback during the measured unloaded interval.
    tracking_ticks: usize,
    peak_tracking_correction_m: f64,
    soft_approach_ticks: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    planted_transfer_ticks: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    recontact_cushion_ticks: Option<usize>,
    /// Swing-foot velocity on the last unloaded public tick, in world axes.
    incoming_foot_com_velocity_m_s: [f64; 3],
    /// Upward normal impulse delivered to this foot in the first loaded millisecond.
    impact_impulse_ns: f64,
    /// Sum over the first twenty milliseconds including the first loaded interval.
    impulse_20ms_ns: f64,
    /// Includes early weight transfer and any secondary contacts.
    impulse_100ms_ns: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    landing: Option<MeasuredLanding>,
}
#[derive(Serialize, Debug)]
pub(super) struct MeasuredLanding {
    /// Absolute foot-center X on the first tick with upward normal impulse.
    touchdown_x_m: f64,
    /// Peak height of the lowest sole corner above its height at liftoff.
    sole_rise_m: f64,
    decision: Option<FootholdDecision>,
}

impl MeasuredLanding {
    pub(super) fn observe(
        course: Course,
        k: usize,
        foot: usize,
        flight: &[Frame],
        impact: &Frame,
    ) -> Result<Option<Self>> {
        let Some(sensed) = course.senses_terrain() else {
            return Ok(None);
        };
        let decision = &impact.foothold;
        if sensed != decision.is_some()
            || decision.as_ref().is_some_and(|p| {
                usize::from(p.step_index) != k
                    || p.swing_foot != foot
                    || [
                        p.nominal_x_m,
                        p.chosen_x_m,
                        p.takeoff_z_m,
                        p.support_z_m,
                        p.relief_m,
                        p.lift_height_m,
                    ]
                    .iter()
                    .any(|n| !n.is_finite())
            })
            || flight.iter().any(|f| f.foothold != *decision)
        {
            return Err(format!("inconsistent foothold decision on step {k}").into());
        }
        let height =
            |sample: &Sample| sample.toe_clearance_m[foot].min(sample.heel_clearance_m[foot]);
        let peak = flight
            .iter()
            .map(|f| height(&f.robot))
            .fold(f64::NEG_INFINITY, f64::max);
        Ok(Some(Self {
            touchdown_x_m: impact.robot.foot_centers_m[foot][0],
            sole_rise_m: peak - height(&flight[0].robot),
            decision: *decision,
        }))
    }
}

#[derive(Serialize, Debug, Default)]
struct Support {
    vertical_normal_impulse_ns: f64,
    effective_friction: f64,
    loaded_witness_travel_m: f64,
}
#[derive(Serialize, Debug)]
pub(super) struct Report {
    course: Course,
    #[serde(skip_serializing_if = "Option::is_none")]
    recontact_model: Option<&'static str>,
    mass_kg: f64,
    steps: Vec<Step>,
    advance_m: f64,
    mean_speed_m_s: f64,
    final_lateral_m: f64,
    final_speed_m_s: f64,
    peak_tilt_rad: f64,
    peak_penetration_m: f64,
    peak_penetration_ms: usize,
    refined_ticks: usize,
    final_double_support_ms: usize,
    supports: Vec<Support>,
    support_loss_ms: Option<usize>,
    support_return_ms: Option<usize>,
    pub reset_verified: bool,
}
#[derive(Debug, Serialize)]
pub(super) struct LandingDifference {
    step: usize,
    commanded_shift_m: f64,
    touchdown_shift_m: f64,
    sensed_tracking_error_m: f64,
    fixed_tracking_error_m: f64,
    extra_sole_rise_m: f64,
}
/// A command at t can consume only the impulse measured through t - 1.
pub(super) fn transfer_ticks(
    course: Course,
    cycle: &[Frame],
    step: usize,
    touchdown: usize,
) -> Result<Option<usize>> {
    let foot = 1 - step % 2;
    let mut count = 0;
    for pair in cycle.windows(2) {
        let (previous, sample) = (&pair[0], &pair[1]);
        let Some(command) = sample.planted_transfer else {
            continue;
        };
        if sample.robot.tick != touchdown + count + 1
            || command.touchdown_tick != touchdown as u64
            || usize::from(command.step_index) != step
            || command.swing_foot != foot
            || !command.extension_m.is_finite()
            || !command.horizontal_adjustment_m.is_finite()
            || !(0.0..=1.0).contains(&command.minimum_share)
            || command.previous_impulse_ns != previous.robot.floor_impulse_ns[foot]
        {
            return Err(
                format!("inconsistent weight transfer at tick {}", sample.robot.tick).into(),
            );
        }
        count += 1;
    }
    if course.planted() != (count > 0) {
        return Err(format!("unexpected weight transfer on step {step}").into());
    }
    Ok(course.planted().then_some(count))
}

impl Report {
    pub(super) fn is_generated(&self) -> bool {
        self.course.senses_terrain().is_some()
    }

    /// First load-bearing foot center after the selected unloaded interval.
    pub(super) fn touchdown(&self, step: usize) -> Option<(usize, f64)> {
        let step = self.steps.get(step)?;
        Some((step.first_impact_ms, step.landing.as_ref()?.touchdown_x_m))
    }

    pub(super) fn landed_load(&self, index: usize, tick: usize) -> Option<(f64, f64)> {
        let step = self.steps.get(index)?;
        let x = step.landing.as_ref()?.touchdown_x_m;
        (tick >= step.first_impact_ms + 19).then_some((x, step.impulse_20ms_ns))
    }

    /// Compare physical foot positions from the two native runs of one course.
    pub fn compare_landings(fixed: &Self, sensed: &Self) -> Result<Vec<LandingDifference>> {
        match (fixed.course, sensed.course) {
            (
                Course::Unseen {
                    seed: a,
                    sensed: false,
                },
                Course::Unseen {
                    seed: b,
                    sensed: true,
                },
            ) if a == b && fixed.steps.len() == sensed.steps.len() => {}
            _ => return Err("expected the fixed and sensed runs of the same course".into()),
        }
        fixed
            .steps
            .iter()
            .zip(&sensed.steps)
            .enumerate()
            .map(|(i, (a, b))| {
                let fixed = a.landing.as_ref().ok_or("missing fixed landing")?;
                let sensed = b.landing.as_ref().ok_or("missing sensed landing")?;
                let target = sensed.decision.ok_or("missing sensed position")?;
                Ok(LandingDifference {
                    step: i + 1,
                    commanded_shift_m: target.chosen_x_m - target.nominal_x_m,
                    touchdown_shift_m: sensed.touchdown_x_m - fixed.touchdown_x_m,
                    sensed_tracking_error_m: sensed.touchdown_x_m - target.chosen_x_m,
                    fixed_tracking_error_m: fixed.touchdown_x_m - target.nominal_x_m,
                    extra_sole_rise_m: sensed.sole_rise_m - fixed.sole_rise_m,
                })
            })
            .collect()
    }

    pub fn measure(course: Course, trace: &[Frame]) -> Result<Self> {
        if trace.len() != course.ticks() + 1 {
            return Err("incomplete terrain trace".into());
        }
        let decks = course.decks();
        for (tick, s) in trace.iter().enumerate() {
            s.validate(tick, &decks)?;
        }
        let first = &trace[0].robot;
        let last = &trace[course.ticks()].robot;
        let mut steps = Vec::new();
        for k in 0..course.step_count() {
            // Tick t records the command using state t-1. The boundary state
            // starts the next physical cycle but its command ends this one.
            let cycle = &trace[k * CYCLE..=(k + 1) * CYCLE];
            let foot = 1 - k % 2;
            let flight = cycle[..CYCLE]
                .split(|s| s.robot.loaded[foot])
                .max_by_key(|w| w.len())
                .ok_or("missing cycle")?;
            let start = &flight.first().ok_or("no swing")?.robot;
            let end = flight.last().unwrap().robot.tick + 1;
            let clearance = flight
                .iter()
                .map(|s| s.robot.sole_clearance_m[foot])
                .fold(0., f64::max);
            let opposite = flight.iter().filter(|s| s.robot.loaded[1 - foot]).count() as f64
                / flight.len() as f64;
            let advance = trace[end].robot.foot_centers_m[foot][0] - start.foot_centers_m[foot][0];
            if start.tick == k * CYCLE
                || end >= (k + 1) * CYCLE
                || flight.len() < 400
                || clearance < 0.015
                || opposite < 0.9
                || advance < 0.04
            {
                return Err(format!("invalid step {k} at {}..{end}, clearance {clearance}, opposite {opposite}, advance {advance}",start.tick).into());
            }
            let mut tracking_ticks = 0;
            let mut peak_tracking_correction_m = 0.0_f64;
            for feedback in flight.iter().filter_map(|frame| frame.tracking) {
                tracking_ticks += 1;
                peak_tracking_correction_m =
                    peak_tracking_correction_m.max(feedback.correction_m.abs());
            }
            let tracked = course.softened()
                || matches!(course, Course::Tracked { .. } | Course::Changing { .. });
            if tracked != (tracking_ticks > 0) {
                return Err(format!("unexpected touchdown feedback on step {k}").into());
            }
            let soft_approach_ticks = flight.iter().filter(|f| f.soft_touchdown.is_some()).count();
            if course.softened() != (soft_approach_ticks > 0) {
                return Err(format!("unexpected soft approach on step {k}").into());
            }
            steps.push(Step {
                recontact_cushion_ticks: course.cushioned().then(|| {
                    cycle[1..]
                        .iter()
                        .filter(|f| f.recontact_cushion.is_some())
                        .count()
                }),
                planted_transfer_ticks: transfer_ticks(course, cycle, k, end)?,
                soft_approach_ticks,
                landing: MeasuredLanding::observe(course, k, foot, flight, &trace[end])?,
                swing_foot: ["left", "right"][foot],
                liftoff_ms: start.tick,
                first_impact_ms: end,
                clearance_m: clearance,
                advance_m: advance,
                opposite_support_fraction: opposite,
                tracking_ticks,
                peak_tracking_correction_m,
                incoming_foot_com_velocity_m_s: trace[end - 1].foot_com_velocity_m_s[foot],
                impact_impulse_ns: trace[end].robot.floor_impulse_ns[foot],
                impulse_100ms_ns: trace[end..end + 100]
                    .iter()
                    .map(|f| f.robot.floor_impulse_ns[foot])
                    .sum(),
                impulse_20ms_ns: trace[end..end + 20]
                    .iter()
                    .map(|frame| frame.robot.floor_impulse_ns[foot])
                    .sum(),
            });
        }
        let mut supports = vec![];
        for j in 0..decks.len() {
            let mut support = Support::default();
            for s in trace {
                for i in 0..2 {
                    let impulse = s.deck_impulse_ns[j][i];
                    support.vertical_normal_impulse_ns += impulse;
                    // Count motion only under substantial load (50 N mean).
                    if impulse > 0.05 {
                        support.effective_friction = s.friction[j][i];
                        support.loaded_witness_travel_m += 0.001 * s.witness_slip_m_s[j][i];
                    }
                }
            }
            if support.vertical_normal_impulse_ns < 1. || support.effective_friction <= 0. {
                return Err("unused support".into());
            }
            supports.push(support);
        }
        if course == Course::Push
            && !(PUSH_START + 1..=PUSH_END + 150).contains(&steps[2].first_impact_ms)
        {
            return Err("no early recovery landing".into());
        }
        let (loss, return_tick) = if course == Course::Drop {
            let after = &trace[DROP_TICK + 1..=DROP_TICK + 100];
            if !trace[DROP_TICK].robot.loaded[0] || after[0].robot.loaded.iter().any(|&b| b) {
                return Err("floor did not unload".into());
            }
            let t = after
                .iter()
                .find(|s| s.robot.loaded[0])
                .ok_or("support did not return")?
                .robot
                .tick;
            (Some(DROP_TICK + 1), Some(t))
        } else {
            (None, None)
        };
        let mut peak = 0.;
        let mut at = 0;
        for s in trace {
            for gap in s.robot.sole_clearance_m {
                if -gap > peak {
                    peak = -gap;
                    at = s.robot.tick;
                }
            }
        }
        let report = Self {
            course,
            recontact_model: course.cushioned().then_some("three-step-footprint-v1"),
            mass_kg: first.mass_kg,
            steps,
            advance_m: last.com_m[0] - first.com_m[0],
            mean_speed_m_s: (last.com_m[0] - first.com_m[0]) / (course.ticks() as f64 * 0.001),
            final_lateral_m: last.com_m[1],
            final_speed_m_s: DVec3::from(last.velocity_m_s).length(),
            peak_tilt_rad: trace.iter().map(|s| s.robot.tilt_rad).fold(0., f64::max),
            peak_penetration_m: peak,
            peak_penetration_ms: at,
            refined_ticks: trace
                .iter()
                .filter(|s| s.robot.landing_substeps > 1)
                .count(),
            final_double_support_ms: trace
                .iter()
                .rev()
                .take_while(|s| s.robot.loaded == [true; 2])
                .count(),
            supports,
            support_loss_ms: loss,
            support_return_ms: return_tick,
            reset_verified: false,
        };
        if report.advance_m < 0.4
            || report.peak_penetration_m >= 0.001
            || report.final_lateral_m.abs() > 0.05
            || report.final_speed_m_s > 0.05
            || report.final_double_support_ms < 1000
            || report.refined_ticks == 0
        {
            return Err(format!("terrain qualification failed {report:?}").into());
        }
        Ok(report)
    }

    /// Keep every first public interval above 1 N after an unloaded interval.
    /// These events preserve exact touchdown measurements between the 50 ms viewer frames.
    pub(super) fn write_touchdowns(&self, mut out: impl Write, trace: &[Frame]) -> Result<()> {
        let mut unloaded_since = [None; 2];
        for (index, frame) in trace.iter().enumerate() {
            for (foot, since) in unloaded_since.iter_mut().enumerate() {
                let impulse = frame.robot.floor_impulse_ns[foot];
                if impulse <= LOADED_NS {
                    since.get_or_insert(frame.robot.tick);
                } else if let Some(start) = since.take() {
                    let mut event = serde_json::json!({
                        "foot": foot,
                        "unloaded_since_ms": start,
                        "touchdown_ms": frame.robot.tick,
                        "touchdown_x_m": frame.robot.foot_centers_m[foot][0],
                        "preceding_com_velocity_m_s": trace[index-1].foot_com_velocity_m_s[foot],
                        "normal_impulse_ns": impulse,
                        "chosen_x_m": frame.foothold.filter(|d| d.swing_foot == foot).map(|d| d.chosen_x_m),
                    });
                    if matches!(self.course, Course::FollowThrough { .. }) {
                        event["incoming_state_sha256"] =
                            serde_json::json!(trace[index - 1].robot.digest);
                    }
                    serde_json::to_writer(&mut out, &event)?;
                    out.write_all(b"\n")?;
                }
            }
        }
        out.flush()?;
        Ok(())
    }
}

/// Retain each per-deck reaction before any contact threshold or display decimation.
pub(super) fn write_loads(mut out: impl Write, trace: &[Frame], pair: Pair) -> Result<()> {
    #[derive(Serialize)]
    struct Row<'a> {
        tick_ms: usize,
        #[serde(skip_serializing_if = "Option::is_none")]
        landing_substeps: Option<u32>,
        #[serde(skip_serializing_if = "Option::is_none")]
        tracking: Option<TouchdownTracking>,
        #[serde(skip_serializing_if = "Option::is_none")]
        planted_transfer: Option<PlantedTransfer>,
        #[serde(skip_serializing_if = "Option::is_none")]
        loaded_slip_m_s: Option<[f64; 2]>,
        #[serde(skip_serializing_if = "Option::is_none")]
        recontact_cushion: Option<RecontactSample>,
        #[serde(skip_serializing_if = "Option::is_none")]
        settling_support_adjustment: Option<SettlingSupportAdjustment>,
        #[serde(skip_serializing_if = "Option::is_none")]
        walking_support_adjustment: Option<WalkingSupportAdjustment>,
        #[serde(skip_serializing_if = "Option::is_none")]
        footprint_support_adjustment: Option<FootprintSupportAdjustment>,
        #[serde(skip_serializing_if = "Option::is_none")]
        sole_up_local: Option<[[f64; 3]; 2]>,
        #[serde(skip_serializing_if = "Option::is_none")]
        roll_targets_rad: Option<[[f64; 2]; 2]>,
        #[serde(skip_serializing_if = "Option::is_none")]
        foot_roll_rate_rad_s: Option<[f64; 2]>,
        #[serde(skip_serializing_if = "Option::is_none")]
        foot_origin_velocity_m_s: Option<[[f64; 3]; 2]>,
        #[serde(skip_serializing_if = "Option::is_none")]
        ground_reactions: Option<&'a [ground_reactions::ContactImpulse]>,
        #[serde(skip_serializing_if = "Option::is_none")]
        com_velocity_m_s: Option<[f64; 3]>,
        com_z_m: f64,
        com_vz_m_s: f64,
        upward_impulse_ns: [f64; 2],
        deck_impulse_ns: &'a [[f64; 2]],
        foot_x_m: [f64; 2],
        #[serde(skip_serializing_if = "Option::is_none")]
        foot_y_m: Option<[f64; 2]>,
        #[serde(skip_serializing_if = "Option::is_none")]
        sole_forward_xy: Option<[[f64; 2]; 2]>,
        #[serde(skip_serializing_if = "Option::is_none")]
        leg_motor_targets_rad: Option<[[f64; 5]; 2]>,
        #[serde(skip_serializing_if = "Option::is_none")]
        foot_z_m: Option<[f64; 2]>,
        foot_vz_m_s: [f64; 2],
    }
    for f in trace {
        let row = Row {
            tick_ms: f.robot.tick,
            settling_support_adjustment: f.settling_support_adjustment,
            walking_support_adjustment: f.walking_support_adjustment,
            footprint_support_adjustment: f.footprint_support_adjustment,
            sole_up_local: (pair == Pair::Cushioned).then_some(f.sole_up_local),
            roll_targets_rad: (pair == Pair::Cushioned).then_some(f.roll_targets_rad),
            foot_roll_rate_rad_s: (pair == Pair::Cushioned).then_some(f.robot.foot_roll_rate_rad_s),
            foot_origin_velocity_m_s: (pair == Pair::Cushioned)
                .then_some(f.foot_origin_velocity_m_s),
            landing_substeps: matches!(pair, Pair::Planted | Pair::Cushioned)
                .then_some(f.robot.landing_substeps),
            tracking: (pair == Pair::Cushioned).then_some(f.tracking).flatten(),
            planted_transfer: f.planted_transfer,
            loaded_slip_m_s: (pair == Pair::Cushioned).then(|| f.loaded_slip_m_s()),
            recontact_cushion: f.recontact_cushion,
            ground_reactions: f.ground_reactions.as_deref(),
            com_velocity_m_s: f.ground_reactions.as_ref().map(|_| f.robot.velocity_m_s),
            com_z_m: f.robot.com_m[2],
            com_vz_m_s: f.robot.velocity_m_s[2],
            upward_impulse_ns: f.robot.floor_impulse_ns,
            deck_impulse_ns: &f.deck_impulse_ns,
            foot_x_m: f.robot.foot_centers_m.map(|p| p[0]),
            foot_y_m: (pair == Pair::Cushioned).then(|| f.robot.foot_centers_m.map(|p| p[1])),
            sole_forward_xy: (pair == Pair::Cushioned).then_some(f.sole_forward_xy),
            leg_motor_targets_rad: (pair == Pair::Cushioned)
                .then_some(f.leg_motor_targets_rad)
                .flatten(),
            foot_z_m: (pair == Pair::Cushioned).then(|| f.robot.foot_centers_m.map(|p| p[2])),
            foot_vz_m_s: f.foot_com_velocity_m_s.map(|v| v[2]),
        };
        serde_json::to_writer(&mut out, &row)?;
        out.write_all(b"\n")?;
    }
    out.flush()?;
    Ok(())
}

#[cfg(test)]
mod motor_tests {
    use super::leg_motor_targets;

    #[test]
    fn motor_readback_requires_every_leg_axis_exactly_once() {
        let joints = [
            "robot::left_hip_roll",
            "left_ankle_roll",
            "left_hip_pitch",
            "left_knee_pitch",
            "left_ankle_pitch",
            "right_hip_roll",
            "right_ankle_roll",
            "right_hip_pitch",
            "right_knee_pitch",
            "right_ankle_pitch",
        ];
        let read = |name| (Some(name), 0.);
        assert_eq!(
            leg_motor_targets(joints.into_iter().map(read)).unwrap(),
            [[0.; 5]; 2]
        );
        assert!(leg_motor_targets(joints.into_iter().skip(1).map(read)).is_err());
        assert!(leg_motor_targets(joints.into_iter().chain([joints[0]]).map(read)).is_err());
        assert!(leg_motor_targets(joints.into_iter().map(read).chain([(None, 0.)])).is_err());
    }
}
