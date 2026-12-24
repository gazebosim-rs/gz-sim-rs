// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bounded jobs on two fixed crossing lanes, including physical return deliveries.
#![allow(deprecated)]
use crate::warehouse_navigation::{self as nav, MissionPhase};
use crate::warehouse_traffic::{
    DROPOFFS, MIN_SEPARATION_M, STARTS, ZONE_CENTER_M, ZONE_HALF_EXTENT_M,
};
use gz_sim_core::Simulation;
use gz_sim_scene::wheel_guard::{Scan, StopReason, WheelGuard};
use gz_sim_scene::{DiffDriveSample, LidarSample, Velocity, WorldPose};
use serde::{Deserialize, Serialize};
use std::time::Duration;
pub type Result<T> = nav::Result<T>;
pub const WORLD: &str = include_str!("../../../examples/warehouse_traffic.sdf");
pub const DURATION_MS: u64 = 120000;
pub const MAX_JOBS: usize = 8;
pub const MAX_WAIT_MS: u64 = 50000;
const OBSTACLE_TIMEOUT_MS: u64 = 7000;
const CLEAR_STEP: u64 = 6000;
const TOLERANCE: f64 = 0.1;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Scenario {
    Clear,
    Temporary,
    Permanent,
    Inside,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Route {
    Outbound,
    Return,
}
impl Route {
    fn pickup(self, robot: usize) -> [f64; 2] {
        match self {
            Self::Outbound => [STARTS[robot][0], STARTS[robot][1]],
            Self::Return => DROPOFFS[robot],
        }
    }
    fn destination(self, robot: usize) -> [f64; 2] {
        match self {
            Self::Outbound => DROPOFFS[robot],
            Self::Return => [STARTS[robot][0], STARTS[robot][1]],
        }
    }
    fn cleared(self, robot: usize, p: [f64; 3]) -> bool {
        match self {
            Self::Outbound => p[robot] > ZONE_CENTER_M[robot] + ZONE_HALF_EXTENT_M,
            Self::Return => p[robot] < ZONE_CENTER_M[robot] - ZONE_HALF_EXTENT_M,
        }
    }
}
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Job {
    pub id: String,
    pub release_step: u64,
    pub robot: usize,
    pub route: Route,
}
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub schema_version: u32,
    pub scenario: Scenario,
    pub jobs: Vec<Job>,
}
impl Config {
    pub fn default_for(scenario: Scenario) -> Self {
        Self {
            schema_version: 1,
            scenario,
            jobs: (0..4)
                .map(|i| Job {
                    id: format!("delivery-{i}"),
                    release_step: 0,
                    robot: i % 2,
                    route: if i < 2 {
                        Route::Outbound
                    } else {
                        Route::Return
                    },
                })
                .collect(),
        }
    }
    pub fn validate(&self) -> Result<()> {
        if self.schema_version != 1 || self.jobs.is_empty() || self.jobs.len() > MAX_JOBS {
            return Err("shift requires schema version 1 and one to eight jobs".into());
        }
        let mut ids = std::collections::BTreeSet::new();
        let mut counts = [0; 2];
        let mut releases = [0; 2];
        for j in &self.jobs {
            if j.robot >= 2
                || j.id.is_empty()
                || j.id.len() > 64
                || !j
                    .id
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
                || !ids.insert(&j.id)
                || j.release_step >= DURATION_MS
            {
                return Err("invalid shift job ID, robot, release step or duplicate ID".into());
            }
            let route = if counts[j.robot] % 2 == 0 {
                Route::Outbound
            } else {
                Route::Return
            };
            if j.route != route || j.release_step < releases[j.robot] {
                return Err(
                    "each robot queue must alternate outbound/return with ordered release steps"
                        .into(),
                );
            }
            counts[j.robot] += 1;
            releases[j.robot] = j.release_step;
        }
        Ok(())
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Outcome {
    Pending,
    Active,
    Delivered,
    Blocked,
    Unfinished,
}
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct JobState {
    pub id: String,
    pub outcome: Outcome,
}
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Request {
    pub robot: usize,
    pub job: usize,
    pub step: u64,
}
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EventKind {
    Started,
    Requested,
    Granted,
    Released,
    Delivered,
    Blocked,
    Unfinished,
}
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Event {
    pub kind: EventKind,
    pub robot: usize,
    pub job: usize,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotFrame {
    pub job: Option<usize>,
    pub motion: nav::RobotFrame,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Frame {
    pub step: u64,
    pub reservation: Option<usize>,
    pub queue: Vec<Request>,
    pub events: Vec<Event>,
    pub jobs: Vec<JobState>,
    pub robots: Vec<RobotFrame>,
    pub occupancy: [bool; 2],
    pub separation_m: f64,
    pub obstacle_position_m: [f64; 3],
}
impl Frame {
    pub fn all_jobs_completed(&self) -> bool {
        self.jobs.iter().all(|j| j.outcome == Outcome::Delivered)
    }
}
fn occupied(p: [f64; 3]) -> bool {
    (0..2).all(|i| (p[i] - ZONE_CENTER_M[i]).abs() <= ZONE_HALF_EXTENT_M)
}
fn separation(p: [[f64; 3]; 2]) -> f64 {
    (p[0][0] - p[1][0]).hypot(p[0][1] - p[1][1])
}
struct Robot {
    model: u64,
    carrier: u64,
    lidar: u64,
    payload: u64,
    marker: u64,
}
#[derive(Clone)]
struct Input {
    pose: WorldPose,
    velocity: Velocity,
    time: Option<u64>,
    ranges: Option<Vec<f64>>,
}
struct State {
    active: Option<usize>,
    phase: MissionPhase,
    ready_at: u64,
    waiting_since: Option<u64>,
    settled: u32,
    guard: WheelGuard,
    passed: bool,
}
impl Default for State {
    fn default() -> Self {
        Self {
            active: None,
            phase: MissionPhase::ToPickup,
            ready_at: 0,
            waiting_since: None,
            settled: 0,
            guard: WheelGuard::default(),
            passed: false,
        }
    }
}
struct Decision {
    requested: [f64; 2],
    effective: [f64; 2],
    reason: Option<String>,
    attach: bool,
    detach: bool,
}
struct Scheduler {
    states: [State; 2],
    jobs: Vec<JobState>,
    queue: Vec<Request>,
    owner: Option<usize>,
}
impl Scheduler {
    fn new(config: &Config) -> Self {
        Self {
            states: std::array::from_fn(|_| State::default()),
            jobs: config
                .jobs
                .iter()
                .map(|j| JobState {
                    id: j.id.clone(),
                    outcome: Outcome::Pending,
                })
                .collect(),
            queue: Vec::new(),
            owner: None,
        }
    }
    fn event(events: &mut Vec<Event>, kind: EventKind, robot: usize, job: usize) {
        events.push(Event { kind, robot, job });
    }
    fn update(
        &mut self,
        config: &Config,
        step: u64,
        inputs: &[Input; 2],
    ) -> Result<([Decision; 2], Vec<Event>)> {
        let mut events = Vec::new();
        let mut decisions = std::array::from_fn(|_| Decision {
            requested: [0.0; 2],
            effective: [0.0; 2],
            reason: None,
            attach: false,
            detach: false,
        });
        // A previously occupied owner is never evicted by a wait timeout.
        if let Some(i) = self.owner {
            let j = self.states[i]
                .active
                .ok_or("shift reservation without job")?;
            if config.jobs[j].route.cleared(i, inputs[i].pose.translation)
                || (self.states[i].phase.terminal() && !occupied(inputs[i].pose.translation))
            {
                self.states[i].passed = true;
                self.owner = None;
                Self::event(&mut events, EventKind::Released, i, j);
            }
        }
        // Leave half a simulated second for finite-horizon stopping/settling.
        if step == DURATION_MS - 500 {
            for (j, job) in self.jobs.iter_mut().enumerate() {
                if matches!(job.outcome, Outcome::Pending | Outcome::Active) {
                    job.outcome = Outcome::Unfinished;
                    Self::event(&mut events, EventKind::Unfinished, config.jobs[j].robot, j);
                }
            }
            for state in &mut self.states {
                if !state.phase.terminal() {
                    state.phase = MissionPhase::TimedOut;
                }
            }
            self.queue.clear();
        }
        for i in 0..2 {
            let state = &mut self.states[i];
            if state.phase == MissionPhase::Delivered && step >= state.ready_at {
                state.active = None;
            }
            if step < DURATION_MS - 500
                && state.active.is_none()
                && !matches!(state.phase, MissionPhase::Blocked | MissionPhase::TimedOut)
            {
                if let Some(j) = config.jobs.iter().enumerate().find_map(|(j, job)| {
                    (job.robot == i && self.jobs[j].outcome == Outcome::Pending).then_some(j)
                }) {
                    if config.jobs[j].release_step <= step {
                        if nav::distance(
                            [inputs[i].pose.translation[0], inputs[i].pose.translation[1]],
                            config.jobs[j].route.pickup(i),
                        ) > 0.15
                        {
                            return Err("shift job pickup lacks measured chassis arrival".into());
                        }
                        state.active = Some(j);
                        state.phase = MissionPhase::Carrying;
                        state.waiting_since = None;
                        state.settled = 0;
                        state.passed = false;
                        state.guard.reset();
                        self.jobs[j].outcome = Outcome::Active;
                        decisions[i].attach = true;
                        Self::event(&mut events, EventKind::Started, i, j);
                        self.queue.push(Request {
                            robot: i,
                            job: j,
                            step,
                        });
                        Self::event(&mut events, EventKind::Requested, i, j);
                    }
                }
            }
        }
        self.queue.sort_by_key(|r| (r.step, r.robot));
        if self.owner.is_none() && !self.queue.is_empty() {
            let r = self.queue.remove(0);
            self.owner = Some(r.robot);
            Self::event(&mut events, EventKind::Granted, r.robot, r.job);
        }
        for i in 0..2 {
            let state = &mut self.states[i];
            let Some(j) = state.active else { continue };
            if occupied(inputs[i].pose.translation) && self.owner != Some(i) {
                return Err("shift conflict zone occupied without reservation".into());
            }
            let held = !state.passed && self.owner != Some(i);
            if held
                && self
                    .queue
                    .iter()
                    .find(|r| r.robot == i)
                    .is_some_and(|r| step - r.step >= MAX_WAIT_MS)
            {
                state.phase = MissionPhase::TimedOut;
                self.jobs[j].outcome = Outcome::Unfinished;
                self.queue.retain(|r| r.robot != i);
                Self::event(&mut events, EventKind::Unfinished, i, j);
            }
            let input = &inputs[i];
            let clear = input.time.is_some_and(|t| t <= step && step - t <= 150)
                && input
                    .ranges
                    .as_ref()
                    .is_some_and(|r| r.len() == 9 && r.iter().all(|v| !v.is_nan() && *v > 1.0))
                && (config.scenario != Scenario::Temporary
                    || i != 0
                    || input.time.is_some_and(|t| t >= CLEAR_STEP));
            if state.phase == MissionPhase::WaitingObstacle {
                if step
                    - state
                        .waiting_since
                        .ok_or("shift obstacle wait start missing")?
                    >= OBSTACLE_TIMEOUT_MS
                {
                    state.phase = MissionPhase::Blocked;
                    self.jobs[j].outcome = Outcome::Blocked;
                    Self::event(&mut events, EventKind::Blocked, i, j);
                } else if clear {
                    state.guard.reset();
                    state.phase = MissionPhase::Carrying;
                    state.waiting_since = None;
                }
            }
            let target = config.jobs[j].route.destination(i);
            if state.phase == MissionPhase::Carrying
                && nav::distance(
                    [input.pose.translation[0], input.pose.translation[1]],
                    target,
                ) <= TOLERANCE
            {
                state.phase = MissionPhase::Settling;
            }
            if state.phase == MissionPhase::Settling {
                if input
                    .velocity
                    .linear
                    .iter()
                    .chain(&input.velocity.angular)
                    .all(|v| v.abs() < 0.02)
                {
                    state.settled += 1;
                } else {
                    state.settled = 0;
                }
                if state.settled >= 100 {
                    if nav::distance(
                        [input.pose.translation[0], input.pose.translation[1]],
                        target,
                    ) > 0.15
                    {
                        return Err("shift coasted outside delivery tolerance".into());
                    }
                    state.phase = MissionPhase::Delivered;
                    state.ready_at = step + 500;
                    self.jobs[j].outcome = Outcome::Delivered;
                    decisions[i].detach = true;
                    Self::event(&mut events, EventKind::Delivered, i, j);
                }
            }
            let requested = if !held && state.phase == MissionPhase::Carrying {
                nav::controller(input.pose.translation, input.pose.rotation, target)
            } else {
                [0.0; 2]
            };
            if input.ranges.as_ref().is_some_and(|r| r.len() != 9) {
                return Err("shift lidar requires nine beams".into());
            }
            let decision = state.guard.command(
                Duration::from_millis(step),
                0,
                input.ranges.as_ref().zip(input.time).map(|(r, t)| Scan {
                    time: Duration::from_millis(t),
                    epoch: 0,
                    ranges: r,
                }),
                requested,
            );
            if matches!(
                decision.reason,
                Some(StopReason::InvalidScan | StopReason::InvalidCommand)
            ) {
                return Err("invalid shift scan or command".into());
            }
            if state.phase == MissionPhase::Carrying
                && decision.reason == Some(StopReason::Obstacle)
            {
                state.phase = MissionPhase::WaitingObstacle;
                state.waiting_since = Some(step);
            }
            decisions[i].requested = requested;
            decisions[i].effective = decision.velocity;
            decisions[i].reason = decision.reason.map(|r| format!("{r:?}"));
        }
        Ok((decisions, events))
    }
}

pub struct Course {
    simulation: Simulation,
    config: Config,
    robots: [Robot; 2],
    obstacle: u64,
    scheduler: Scheduler,
    inside_inserted: bool,
}
impl Course {
    pub fn new(config: Config) -> Result<Self> {
        Self::from_fixture(config, WORLD)
    }
    fn from_fixture(config: Config, world: &str) -> Result<Self> {
        config.validate()?;
        let simulation = gz_sim_scene::load_world_with_sdf_step(
            world,
            "warehouse_shift.sdf",
            "default",
            &sdformat::NoResources,
            gz_sim_scene::PhysicsEngine::MultiFidelity,
        )?;
        let mut robots = Vec::new();
        for i in 0..2 {
            let name = format!("default::robot_{i}");
            robots.push(Robot {
                model: nav::identity(&simulation, &name)?,
                carrier: nav::identity(&simulation, &format!("{name}::base_link"))?,
                lidar: nav::identity(&simulation, &format!("{name}::base_link::lidar"))?,
                payload: nav::identity(&simulation, &format!("default::payload_{i}"))?,
                marker: nav::identity(&simulation, &format!("default::status_{i}"))?,
            });
        }
        let obstacle = nav::identity(&simulation, "default::navigation_obstacle")?;
        let scheduler = Scheduler::new(&config);
        let mut course = Self {
            simulation,
            config,
            robots: robots.try_into().map_err(|_| "shift needs two robots")?,
            obstacle,
            scheduler,
            inside_inserted: false,
        };
        course.configure()?;
        Ok(course)
    }
    fn configure(&mut self) -> Result<()> {
        if matches!(self.config.scenario, Scenario::Clear | Scenario::Inside) {
            nav::place(&mut self.simulation, self.obstacle, [0.0, 0.0, -2.0])?;
        }
        let sensors = self
            .robots
            .iter()
            .map(|r| nav::entity(&self.simulation, r.lidar))
            .collect::<Result<Vec<_>>>()?;
        gz_sim_scene::set_lidar_interest(&mut self.simulation, sensors);
        Ok(())
    }
    pub fn simulation(&self) -> &Simulation {
        &self.simulation
    }
    pub fn reset(&mut self) -> Result<()> {
        gz_sim_scene::reset_loaded_world(&mut self.simulation, |_| ())?;
        self.scheduler = Scheduler::new(&self.config);
        self.inside_inserted = false;
        self.configure()
    }
    fn inputs(&self) -> Result<[Input; 2]> {
        let mut inputs = Vec::new();
        for r in &self.robots {
            let scan = self
                .simulation
                .world()
                .get::<LidarSample>(nav::entity(&self.simulation, r.lidar)?);
            if scan.is_some_and(|s| s.epoch != self.simulation.epoch()) {
                return Err("shift scan belongs to a different epoch".into());
            }
            inputs.push(Input {
                pose: nav::pose(&self.simulation, r.model)?,
                velocity: *self
                    .simulation
                    .world()
                    .get::<Velocity>(nav::entity(&self.simulation, r.carrier)?)
                    .ok_or("shift velocity missing")?,
                time: scan.map(|s| s.time.as_millis() as u64),
                ranges: scan.map(|s| s.ranges.clone()),
            });
        }
        inputs
            .try_into()
            .map_err(|_| "shift needs two input samples".into())
    }
    pub fn advance(&mut self) -> Result<Frame> {
        let step = self.simulation.elapsed().as_millis() as u64;
        if step >= DURATION_MS {
            return Err("shift duration exhausted".into());
        }
        let inputs = self.inputs()?;
        if self.config.scenario == Scenario::Temporary && step == CLEAR_STEP {
            nav::place(&mut self.simulation, self.obstacle, [0.0, 0.0, -2.0])?;
        }
        if self.config.scenario == Scenario::Inside
            && !self.inside_inserted
            && inputs[0].pose.translation[0] > 0.55
        {
            nav::place(&mut self.simulation, self.obstacle, [1.8, 0.0, 0.5])?;
            self.inside_inserted = true;
        }
        let previous_phases = self.scheduler.states.each_ref().map(|s| s.phase);
        let (decisions, events) = self.scheduler.update(&self.config, step, &inputs)?;
        for (i, d) in decisions.iter().enumerate() {
            let r = &self.robots[i];
            if d.attach {
                let payload = nav::pose(&self.simulation, r.payload)?;
                let body = inputs[i].pose;
                if nav::distance(
                    [payload.translation[0], payload.translation[1]],
                    [body.translation[0], body.translation[1]],
                ) > 0.75
                {
                    return Err("shift payload is not at the measured pickup".into());
                }
                // Preserve the settled cargo's measured relative transform, including
                // height; no ideal-position snap or teleport occurs between jobs.
                gz_sim_scene::attach_payload(&mut self.simulation, r.carrier, r.payload, None)?;
            }
            if d.detach {
                gz_sim_scene::detach_payload(&mut self.simulation, r.payload)?;
            }
            gz_sim_scene::set_diff_drive_command(
                &mut self.simulation,
                r.model,
                d.effective[0],
                d.effective[1],
            )?;
            let column = match self.scheduler.states[i].phase {
                MissionPhase::ToPickup => 0.0,
                MissionPhase::Carrying => 1.0,
                MissionPhase::WaitingObstacle | MissionPhase::Settling => 2.0,
                MissionPhase::Delivered => 3.0,
                _ => 4.0,
            };
            if previous_phases[i] != self.scheduler.states[i].phase {
                nav::place(
                    &mut self.simulation,
                    r.marker,
                    [-1.0 + column * 0.5, if i == 0 { -3.2 } else { 3.2 }, 0.15],
                )?;
            }
        }
        self.simulation
            .step_exact(1)
            .map_err(|e| crate::with_fault(&self.simulation, e))?;
        let mut robots = Vec::new();
        for i in 0..2 {
            let r = &self.robots[i];
            let state = &self.scheduler.states[i];
            let body = nav::pose(&self.simulation, r.model)?;
            let payload = nav::pose(&self.simulation, r.payload)?;
            let velocity = self
                .simulation
                .world()
                .get::<Velocity>(nav::entity(&self.simulation, r.carrier)?)
                .ok_or("shift velocity missing")?;
            robots.push(RobotFrame {
                job: state.active,
                motion: nav::RobotFrame {
                    name: format!("robot_{i}"),
                    phase: state.phase,
                    waypoint_index: state.active.unwrap_or(0),
                    target_xy_m: state
                        .active
                        .map(|j| self.config.jobs[j].route.destination(i))
                        .unwrap_or([STARTS[i][0], STARTS[i][1]]),
                    requested_velocity: decisions[i].requested,
                    effective_velocity: decisions[i].effective,
                    stop_reason: decisions[i].reason.clone(),
                    position_m: body.translation,
                    orientation_xyzw: body.rotation,
                    linear_velocity: velocity.linear,
                    angular_velocity: velocity.angular,
                    odometry_xy_yaw: self
                        .simulation
                        .world()
                        .get::<DiffDriveSample>(nav::entity(&self.simulation, r.model)?)
                        .map(|s| s.pose),
                    payload_position_m: payload.translation,
                    payload_orientation_xyzw: payload.rotation,
                    payload_carried: gz_sim_scene::payload_carrier(&self.simulation, r.payload)
                        .is_some(),
                    status_position_m: nav::pose(&self.simulation, r.marker)?.translation,
                    scan_milliseconds: inputs[i].time,
                    ranges_m: inputs[i]
                        .ranges
                        .as_ref()
                        .map(|v| v.iter().map(|x| x.is_finite().then_some(*x)).collect()),
                },
            });
        }
        let positions = [robots[0].motion.position_m, robots[1].motion.position_m];
        let occupancy = positions.map(occupied);
        let separation_m = separation(positions);
        if separation_m < MIN_SEPARATION_M
            || (0..2).any(|i| occupancy[i] && self.scheduler.owner != Some(i))
        {
            return Err("shift physical separation or exclusive occupancy violated".into());
        }
        Ok(Frame {
            step: step + 1,
            reservation: self.scheduler.owner,
            queue: self.scheduler.queue.clone(),
            events,
            jobs: self.scheduler.jobs.clone(),
            robots,
            occupancy,
            separation_m,
            obstacle_position_m: nav::pose(&self.simulation, self.obstacle)?.translation,
        })
    }
}

fn initial_inputs() -> [Input; 2] {
    std::array::from_fn(|i| {
        let yaw = if i == 0 {
            0.0
        } else {
            std::f64::consts::FRAC_PI_2
        };
        Input {
            pose: WorldPose {
                translation: STARTS[i],
                rotation: [0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()],
            },
            velocity: Velocity {
                linear: [0.0; 3],
                angular: [0.0; 3],
            },
            time: None,
            ranges: None,
        }
    })
}
fn frame_input(frame: &Frame, i: usize) -> Input {
    let r = &frame.robots[i].motion;
    Input {
        pose: WorldPose {
            translation: r.position_m,
            rotation: r.orientation_xyzw,
        },
        velocity: Velocity {
            linear: r.linear_velocity,
            angular: r.angular_velocity,
        },
        time: r.scan_milliseconds,
        ranges: r
            .ranges_m
            .as_ref()
            .map(|v| v.iter().map(|x| x.unwrap_or(f64::INFINITY)).collect()),
    }
}
/// Reconstruct queue decisions from the preceding measured state. Independently
/// check continuous travel, exclusive geometry, payload-relative motion, arrivals,
/// sensor freshness and terminal outcomes rather than accepting completion labels.
pub fn validate(frames: &[Frame], config: &Config) -> Result<()> {
    config.validate()?;
    if frames.len() != DURATION_MS as usize
        || frames
            .iter()
            .enumerate()
            .any(|(i, f)| f.step != i as u64 + 1 || f.robots.len() != 2)
    {
        return Err("shift requires complete contiguous observations of two robots".into());
    }
    let mut scheduler = Scheduler::new(config);
    let mut inputs = initial_inputs();
    let mut offsets: [Option<WorldPose>; 2] = [None, None];
    let mut previous_payloads: [WorldPose; 2] = std::array::from_fn(|i| WorldPose {
        translation: if i == 0 {
            [-0.95, 0.0, 0.2]
        } else {
            [1.5, -1.45, 0.2]
        },
        rotation: [0.0, 0.0, 0.0, 1.0],
    });
    let mut released = previous_payloads.map(|p| (p, 0));
    let mut previous_carried = [false; 2];
    let mut inside_inserted = false;
    let mut blocked_seen = [false; 2];
    let mut resumed = [false; 2];
    let mut delivered = vec![false; config.jobs.len()];
    let mut travelled = vec![0.0; config.jobs.len()];
    for frame in frames {
        let step = frame.step - 1;
        for i in 0..2 {
            let r = &frame.robots[i].motion;
            if !r
                .position_m
                .iter()
                .chain(&r.orientation_xyzw)
                .chain(&r.linear_velocity)
                .chain(&r.angular_velocity)
                .chain(&r.payload_position_m)
                .chain(&r.payload_orientation_xyzw)
                .chain(&r.requested_velocity)
                .chain(&r.effective_velocity)
                .chain(&r.status_position_m)
                .chain(&r.target_xy_m)
                .all(|v| v.is_finite())
                || r.odometry_xy_yaw
                    .is_some_and(|p| p.iter().any(|v| !v.is_finite()))
                || r.ranges_m.as_ref().is_some_and(|v| {
                    v.len() != 9 || v.iter().flatten().any(|v| !v.is_finite() || *v < 0.0)
                })
                || r.scan_milliseconds.is_some_and(|t| t > step)
                || r.ranges_m.is_some() != r.scan_milliseconds.is_some()
            {
                return Err("shift invalid numeric or sensor observation".into());
            }
            inputs[i].time = r.scan_milliseconds;
            inputs[i].ranges = r
                .ranges_m
                .as_ref()
                .map(|v| v.iter().map(|x| x.unwrap_or(f64::INFINITY)).collect());
        }
        if config.scenario == Scenario::Inside && inputs[0].pose.translation[0] > 0.55 {
            inside_inserted = true;
        }
        let obstacle = match config.scenario {
            Scenario::Clear => [0.0, 0.0, -2.0],
            Scenario::Temporary if step >= CLEAR_STEP => [0.0, 0.0, -2.0],
            Scenario::Inside if inside_inserted => [1.8, 0.0, 0.5],
            Scenario::Inside => [0.0, 0.0, -2.0],
            _ => [0.0, 0.0, 0.5],
        };
        let (decisions, events) = scheduler.update(config, step, &inputs)?;
        let positions = [
            frame.robots[0].motion.position_m,
            frame.robots[1].motion.position_m,
        ];
        if frame.reservation != scheduler.owner
            || frame.queue != scheduler.queue
            || frame.events != events
            || frame.jobs != scheduler.jobs
            || frame.obstacle_position_m != obstacle
            || frame.occupancy != positions.map(occupied)
            || !frame.separation_m.is_finite()
            || (frame.separation_m - separation(positions)).abs() > 1e-12
            || frame.separation_m < MIN_SEPARATION_M
            || (0..2).any(|i| occupied(positions[i]) && frame.reservation != Some(i))
        {
            return Err(
                "shift job, FIFO reservation, obstacle or separation evidence is inconsistent"
                    .into(),
            );
        }
        for i in 0..2 {
            let r = &frame.robots[i].motion;
            let state = &scheduler.states[i];
            let d = &decisions[i];
            let before = &inputs[i];
            let displacement = nav::distance(
                [r.position_m[0], r.position_m[1]],
                [before.pose.translation[0], before.pose.translation[1]],
            );
            if r.name != format!("robot_{i}")
                || frame.robots[i].job != state.active
                || r.phase != state.phase
                || r.waypoint_index != state.active.unwrap_or(0)
                || r.target_xy_m
                    != state
                        .active
                        .map(|j| config.jobs[j].route.destination(i))
                        .unwrap_or([STARTS[i][0], STARTS[i][1]])
                || r.requested_velocity != d.requested
                || r.effective_velocity != d.effective
                || r.stop_reason != d.reason
                || r.position_m
                    .iter()
                    .zip(before.pose.translation)
                    .map(|(a, b)| (a - b).powi(2))
                    .sum::<f64>()
                    .sqrt()
                    > 0.002
                || r.status_position_m != nav::marker_position(i, state.phase)
                || (i == 0 && r.position_m[1].abs() > 0.15)
                || (i == 1 && (r.position_m[0] - 1.5).abs() > 0.15)
                || (r.orientation_xyzw.iter().map(|v| v * v).sum::<f64>() - 1.0).abs() > 1e-6
                || (r
                    .payload_orientation_xyzw
                    .iter()
                    .map(|v| v * v)
                    .sum::<f64>()
                    - 1.0)
                    .abs()
                    > 1e-6
            {
                return Err(
                    "shift control, continuous lane travel or job progress is inconsistent".into(),
                );
            }
            if let Some(j) = state.active {
                travelled[j] += displacement;
            }
            let body = WorldPose {
                translation: r.position_m,
                rotation: r.orientation_xyzw,
            };
            let payload = WorldPose {
                translation: r.payload_position_m,
                rotation: r.payload_orientation_xyzw,
            };
            if d.attach {
                if previous_carried[i]
                    || nav::distance(
                        [
                            previous_payloads[i].translation[0],
                            previous_payloads[i].translation[1],
                        ],
                        [before.pose.translation[0], before.pose.translation[1]],
                    ) > 0.75
                {
                    return Err("shift pickup lacks exclusive nearby payload".into());
                }
                offsets[i] = Some(before.pose.inverse().compose(previous_payloads[i]));
            }
            if d.detach {
                if !previous_carried[i] {
                    return Err("shift delivery lacks carried payload".into());
                }
                let j = state.active.ok_or("shift delivery lacks job")?;
                if delivered[j]
                    || travelled[j] < 3.0
                    || nav::distance(
                        [r.position_m[0], r.position_m[1]],
                        config.jobs[j].route.destination(i),
                    ) > 0.15
                {
                    return Err("shift delivered job lacks complete physical travel".into());
                }
                delivered[j] = true;
                offsets[i] = None;
                released[i] = (previous_payloads[i], step);
            }
            if r.payload_carried != offsets[i].is_some() {
                return Err("shift payload attachment evidence is inconsistent".into());
            }
            if let Some(offset) = offsets[i] {
                let expected = body.compose(offset);
                if expected
                    .translation
                    .iter()
                    .zip(payload.translation)
                    .any(|(a, b)| (a - b).abs() > 0.005)
                    || expected
                        .rotation
                        .iter()
                        .zip(payload.rotation)
                        .any(|(a, b)| (a - b).abs() > 0.005)
                {
                    return Err(
                        "shift carried payload does not follow measured relative pose".into(),
                    );
                }
            } else {
                let (release, at) = released[i];
                if payload
                    .translation
                    .iter()
                    .zip(previous_payloads[i].translation)
                    .any(|(a, b)| (a - b).abs() > 0.02)
                    || payload
                        .rotation
                        .iter()
                        .zip(previous_payloads[i].rotation)
                        .any(|(a, b)| (a - b).abs() > 0.02)
                    || nav::distance(
                        [payload.translation[0], payload.translation[1]],
                        [release.translation[0], release.translation[1]],
                    ) > 0.05
                    || (step.saturating_sub(at) >= 300
                        && !(0.08..=0.12).contains(&payload.translation[2]))
                {
                    return Err(
                        "shift released payload lacks continuous settled drop evidence".into(),
                    );
                }
            }
            blocked_seen[i] |= r.phase == MissionPhase::WaitingObstacle;
            if blocked_seen[i] && d.effective[0] > 0.0 {
                resumed[i] = true;
            }
            previous_payloads[i] = payload;
            previous_carried[i] = r.payload_carried;
            inputs[i] = frame_input(frame, i);
        }
    }
    let last = frames.last().ok_or("empty shift trace")?;
    for (j, job) in last.jobs.iter().enumerate() {
        if job.outcome == Outcome::Delivered && !delivered[j] {
            return Err("shift completion lacks delivery transition".into());
        }
        if matches!(job.outcome, Outcome::Pending | Outcome::Active) {
            return Err("shift omitted terminal job outcome".into());
        }
    }
    if config == &Config::default_for(config.scenario) {
        let expected = match config.scenario {
            Scenario::Clear | Scenario::Temporary => vec![Outcome::Delivered; 4],
            Scenario::Permanent => vec![
                Outcome::Blocked,
                Outcome::Delivered,
                Outcome::Unfinished,
                Outcome::Delivered,
            ],
            Scenario::Inside => vec![
                Outcome::Blocked,
                Outcome::Unfinished,
                Outcome::Unfinished,
                Outcome::Unfinished,
            ],
        };
        if last.jobs.iter().map(|j| j.outcome).collect::<Vec<_>>() != expected
            || (config.scenario != Scenario::Clear && !blocked_seen[0])
            || (config.scenario == Scenario::Temporary && !resumed[0])
            || (config.scenario == Scenario::Inside
                && (!last.occupancy[0] || last.reservation != Some(0)))
        {
            return Err("shift scenario lacks required measured terminal outcomes".into());
        }
    }
    for i in 0..2 {
        let r = &last.robots[i].motion;
        if r.linear_velocity
            .iter()
            .chain(&r.angular_velocity)
            .any(|v| v.abs() > 0.03)
        {
            return Err("shift robot did not settle at horizon".into());
        }
        if last
            .jobs
            .iter()
            .enumerate()
            .any(|(j, s)| config.jobs[j].robot == i && s.outcome == Outcome::Delivered)
            && !frames.iter().any(|f| {
                f.robots[i]
                    .motion
                    .odometry_xy_yaw
                    .is_some_and(|p| p[0].hypot(p[1]) > 0.2)
            })
        {
            return Err("shift delivery lacks wheel odometry".into());
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn inputs(step: u64) -> [Input; 2] {
        let mut v = initial_inputs();
        for x in &mut v {
            x.time = Some(step);
            x.ranges = Some(vec![f64::INFINITY; 9]);
        }
        v
    }
    #[test]
    fn admission_rejects_invalid_identity_order_schema_and_bounds() {
        let original = Config::default_for(Scenario::Clear);
        original.validate().unwrap();
        let bad: [fn(&mut Config); 10] = [
            |c| c.schema_version = 2,
            |c| c.jobs.clear(),
            |c| c.jobs = vec![c.jobs[0].clone(); MAX_JOBS + 1],
            |c| c.jobs[0].id.clear(),
            |c| c.jobs[0].id = "x".repeat(65),
            |c| c.jobs[0].id = "bad/path".into(),
            |c| c.jobs[0].robot = 2,
            |c| c.jobs[1].id = c.jobs[0].id.clone(),
            |c| c.jobs[0].release_step = DURATION_MS,
            |c| c.jobs[0].route = Route::Return,
        ];
        for f in bad {
            let mut c = original.clone();
            f(&mut c);
            assert!(c.validate().is_err());
        }
        let mut c = original;
        c.jobs[0].release_step = 2;
        c.jobs[2].release_step = 1;
        assert!(c.validate().is_err());
        assert!(
            serde_json::from_str::<Config>(
                r#"{"schema_version":1,"scenario":"clear","jobs":[],"extra":1}"#
            )
            .is_err()
        );
        assert!(
            serde_json::from_str::<Job>(r#"{"id":"x","release_step":0,"robot":0,"route":"other"}"#)
                .is_err()
        );
    }
    #[test]
    fn fifo_retains_wait_age_and_reacquisition_cannot_overtake() {
        let c = Config::default_for(Scenario::Clear);
        let mut s = Scheduler::new(&c);
        let mut v = inputs(0);
        let (d, e) = s.update(&c, 0, &v).unwrap();
        assert!(d.iter().all(|d| d.attach));
        assert_eq!(s.owner, Some(0));
        assert_eq!(
            s.queue,
            vec![Request {
                robot: 1,
                job: 1,
                step: 0
            }]
        );
        assert_eq!(e.last().unwrap().kind, EventKind::Granted);
        v[0].pose.translation = [3.2, 0.0, 0.2];
        s.update(&c, 1, &v).unwrap();
        assert_eq!(s.owner, Some(1));
        for step in 2..=100 {
            s.update(&c, step, &v).unwrap();
        }
        assert_eq!(s.jobs[0].outcome, Outcome::Delivered);
        let ready = s.states[0].ready_at;
        v[0].time = Some(ready);
        v[1].time = Some(ready);
        let (d, _) = s.update(&c, ready, &v).unwrap();
        assert!(d[0].attach);
        assert_eq!(s.owner, Some(1));
        assert_eq!(s.queue[0].job, 2);
        v[1].pose.translation = [1.5, 2.0, 0.2];
        s.update(&c, ready + 1, &v).unwrap();
        assert_eq!(s.owner, Some(0));
        assert!(!Route::Return.cleared(0, [3.2, 0.0, 0.2]));
        assert!(Route::Return.cleared(0, [-1.5, 0.0, 0.2]));
        let mut c = Config::default_for(Scenario::Clear);
        c.jobs[0].release_step = 10;
        c.jobs[2].release_step = 10;
        let mut s = Scheduler::new(&c);
        s.update(&c, 0, &inputs(0)).unwrap();
        assert_eq!(s.owner, Some(1));
        s.update(&c, 10, &inputs(10)).unwrap();
        assert_eq!(s.queue[0].robot, 0);
    }
    #[test]
    fn occupied_blocked_owner_is_not_evicted_and_waiting_jobs_end_explicitly() {
        let c = Config::default_for(Scenario::Inside);
        let mut s = Scheduler::new(&c);
        let mut v = inputs(0);
        s.update(&c, 0, &v).unwrap();
        v[0].pose.translation = [0.7, 0.0, 0.2];
        v[0].ranges = Some(vec![0.7; 9]);
        s.update(&c, 1, &v).unwrap();
        assert_eq!(s.states[0].phase, MissionPhase::WaitingObstacle);
        s.update(&c, 7001, &v).unwrap();
        assert_eq!(s.jobs[0].outcome, Outcome::Blocked);
        s.update(&c, MAX_WAIT_MS, &v).unwrap();
        assert_eq!(s.owner, Some(0));
        assert!(s.queue.is_empty());
        assert_eq!(s.jobs[1].outcome, Outcome::Unfinished);
        s.update(&c, DURATION_MS - 500, &v).unwrap();
        assert!(
            s.jobs
                .iter()
                .all(|j| !matches!(j.outcome, Outcome::Active | Outcome::Pending))
        );
        v[0].pose.translation = STARTS[0];
        s.update(&c, DURATION_MS - 1, &v).unwrap();
        assert_eq!(s.owner, None);
    }
    #[test]
    fn temporary_block_requires_fresh_clear_scan_and_invalid_scans_fail() {
        let c = Config::default_for(Scenario::Temporary);
        let mut s = Scheduler::new(&c);
        let mut v = inputs(0);
        s.update(&c, 0, &v).unwrap();
        v[0].ranges = Some(vec![0.7; 9]);
        s.update(&c, 1, &v).unwrap();
        v[0].ranges = Some(vec![f64::INFINITY; 9]);
        v[0].time = Some(CLEAR_STEP - 1);
        s.update(&c, CLEAR_STEP, &v).unwrap();
        assert_eq!(s.states[0].phase, MissionPhase::WaitingObstacle);
        v[0].time = Some(CLEAR_STEP);
        let (d, _) = s.update(&c, CLEAR_STEP + 1, &v).unwrap();
        assert_eq!(s.states[0].phase, MissionPhase::Carrying);
        assert!(d[0].effective[0] > 0.0);
        v[0].ranges = Some(vec![1.0; 8]);
        assert!(s.update(&c, CLEAR_STEP + 2, &v).is_err());
        v[0].ranges = Some(vec![f64::NAN; 9]);
        assert!(s.update(&c, CLEAR_STEP + 2, &v).is_err());
        assert!(validate(&[], &c).is_err());
    }
    #[test]
    fn real_reset_reconstructs_jobs_guard_and_payload_without_between_job_teleport() {
        let c = Config::default_for(Scenario::Clear);
        let mut course = Course::new(c).unwrap();
        let first = course.advance().unwrap();
        assert_eq!(first.reservation, Some(0));
        assert!(first.robots.iter().all(|r| r.motion.payload_carried));
        course.reset().unwrap();
        assert_eq!(course.advance().unwrap(), first);
        assert!(!first.all_jobs_completed());
        let mut invalid = Config::default_for(Scenario::Clear);
        invalid.schema_version = 99;
        assert!(Course::new(invalid).is_err());
    }
    #[test]
    fn bad_arrival_unowned_occupancy_and_coasting_are_rejected() {
        let c = Config::default_for(Scenario::Clear);
        let mut s = Scheduler::new(&c);
        let mut v = inputs(0);
        v[0].pose.translation[0] += 1.0;
        assert!(s.update(&c, 0, &v).is_err());
        let mut s = Scheduler::new(&c);
        v = inputs(0);
        s.update(&c, 0, &v).unwrap();
        v[1].pose.translation = [1.5, 0.0, 0.2];
        assert!(s.update(&c, 1, &v).is_err());
        let mut s = Scheduler::new(&c);
        v = inputs(0);
        s.update(&c, 0, &v).unwrap();
        s.states[0].phase = MissionPhase::Settling;
        s.states[0].settled = 99;
        assert!(s.update(&c, 1, &v).is_err());
        let mut s = Scheduler::new(&c);
        s.owner = Some(0);
        assert!(s.update(&c, 0, &inputs(0)).is_err());
    }

    // A kinematic oracle exercises trace rejection independently of the actual
    // Rapier acceptance run. It obeys commanded velocities and preserves cargo.
    fn analytical(scenario: Scenario) -> Vec<Frame> {
        let config = Config::default_for(scenario);
        let mut scheduler = Scheduler::new(&config);
        let mut v = initial_inputs();
        let mut angles = [0.0, std::f64::consts::FRAC_PI_2];
        let mut payloads = [
            WorldPose {
                translation: [-0.95, 0.0, 0.2],
                rotation: [0.0, 0.0, 0.0, 1.0],
            },
            WorldPose {
                translation: [1.5, -1.45, 0.2],
                rotation: [0.0, 0.0, 0.0, 1.0],
            },
        ];
        let mut offsets: [Option<WorldPose>; 2] = [None, None];
        let mut inside = false;
        let mut frames = Vec::new();
        for step in 0..DURATION_MS {
            inside |= scenario == Scenario::Inside && v[0].pose.translation[0] > 0.55;
            let blocked = (matches!(scenario, Scenario::Temporary | Scenario::Permanent)
                && v[0].pose.translation[0] >= -1.05
                && !(scenario == Scenario::Temporary && step >= CLEAR_STEP))
                || inside;
            for i in 0..2 {
                v[i].time = Some(step);
                v[i].ranges = Some(vec![
                    if i == 0 && blocked {
                        0.7
                    } else {
                        f64::INFINITY
                    };
                    9
                ]);
            }
            let (d, events) = scheduler.update(&config, step, &v).unwrap();
            let mut robots = Vec::new();
            for i in 0..2 {
                if d[i].attach {
                    offsets[i] = Some(v[i].pose.inverse().compose(payloads[i]));
                }
                if d[i].detach {
                    offsets[i] = None;
                }
                angles[i] += d[i].effective[1] * 0.001;
                let linear = [
                    d[i].effective[0] * angles[i].cos(),
                    d[i].effective[0] * angles[i].sin(),
                    0.0,
                ];
                v[i].pose.translation[0] += linear[0] * 0.001;
                v[i].pose.translation[1] += linear[1] * 0.001;
                v[i].pose.rotation = [0.0, 0.0, (angles[i] / 2.0).sin(), (angles[i] / 2.0).cos()];
                v[i].velocity = Velocity {
                    linear,
                    angular: [0.0, 0.0, d[i].effective[1]],
                };
                if let Some(offset) = offsets[i] {
                    payloads[i] = v[i].pose.compose(offset);
                } else {
                    payloads[i].translation[2] = (payloads[i].translation[2] - 0.001).max(0.1);
                }
                let state = &scheduler.states[i];
                let column = match state.phase {
                    MissionPhase::ToPickup => 0.0,
                    MissionPhase::Carrying => 1.0,
                    MissionPhase::WaitingObstacle | MissionPhase::Settling => 2.0,
                    MissionPhase::Delivered => 3.0,
                    _ => 4.0,
                };
                robots.push(RobotFrame {
                    job: state.active,
                    motion: nav::RobotFrame {
                        name: format!("robot_{i}"),
                        phase: state.phase,
                        waypoint_index: state.active.unwrap_or(0),
                        target_xy_m: state
                            .active
                            .map(|j| config.jobs[j].route.destination(i))
                            .unwrap_or([STARTS[i][0], STARTS[i][1]]),
                        requested_velocity: d[i].requested,
                        effective_velocity: d[i].effective,
                        stop_reason: d[i].reason.clone(),
                        position_m: v[i].pose.translation,
                        orientation_xyzw: v[i].pose.rotation,
                        linear_velocity: v[i].velocity.linear,
                        angular_velocity: v[i].velocity.angular,
                        odometry_xy_yaw: Some([
                            v[i].pose.translation[0] - STARTS[i][0],
                            v[i].pose.translation[1] - STARTS[i][1],
                            angles[i],
                        ]),
                        payload_position_m: payloads[i].translation,
                        payload_orientation_xyzw: payloads[i].rotation,
                        payload_carried: offsets[i].is_some(),
                        status_position_m: [
                            -1.0 + column * 0.5,
                            if i == 0 { -3.2 } else { 3.2 },
                            0.15,
                        ],
                        scan_milliseconds: Some(step),
                        ranges_m: Some(vec![if i == 0 && blocked { Some(0.7) } else { None }; 9]),
                    },
                });
            }
            let positions = [robots[0].motion.position_m, robots[1].motion.position_m];
            frames.push(Frame {
                step: step + 1,
                reservation: scheduler.owner,
                queue: scheduler.queue.clone(),
                events,
                jobs: scheduler.jobs.clone(),
                robots,
                occupancy: positions.map(occupied),
                separation_m: separation(positions),
                obstacle_position_m: match scenario {
                    Scenario::Clear => [0.0, 0.0, -2.0],
                    Scenario::Temporary if step >= CLEAR_STEP => [0.0, 0.0, -2.0],
                    Scenario::Inside if inside => [1.8, 0.0, 0.5],
                    Scenario::Inside => [0.0, 0.0, -2.0],
                    _ => [0.0, 0.0, 0.5],
                },
            });
        }
        frames
    }
    #[test]
    fn complete_trace_rejects_forged_jobs_queue_geometry_commands_and_payloads() {
        let config = Config::default_for(Scenario::Clear);
        let mut frames = analytical(Scenario::Clear);
        validate(&frames, &config).unwrap();
        assert!(frames.last().unwrap().all_jobs_completed());
        let corruptions: [fn(&mut Frame); 23] = [
            |f| f.step = 0,
            |f| f.robots.clear(),
            |f| f.reservation = Some(1),
            |f| f.queue.clear(),
            |f| f.jobs[0].id = "forged".into(),
            |f| f.jobs[0].outcome = Outcome::Delivered,
            |f| {
                f.events.push(Event {
                    kind: EventKind::Released,
                    robot: 0,
                    job: 0,
                })
            },
            |f| f.separation_m = f64::NAN,
            |f| f.separation_m = 0.0,
            |f| f.occupancy = [true; 2],
            |f| f.obstacle_position_m = [0.0; 3],
            |f| f.robots[0].job = Some(2),
            |f| f.robots[0].motion.effective_velocity = [0.0; 2],
            |f| f.robots[0].motion.position_m[1] = 0.2,
            |f| f.robots[0].motion.payload_carried = false,
            |f| f.robots[0].motion.payload_position_m[0] += 0.1,
            |f| f.robots[0].motion.orientation_xyzw = [0.0; 4],
            |f| f.robots[0].motion.ranges_m = Some(vec![Some(-1.0); 9]),
            |f| f.robots[0].motion.scan_milliseconds = Some(DURATION_MS),
            |f| f.robots[0].motion.odometry_xy_yaw = Some([f64::NAN; 3]),
            |f| f.robots[0].motion.position_m[0] += 0.01,
            |f| f.robots[0].motion.position_m[2] += 1.0,
            |f| f.robots[0].motion.status_position_m[0] += 0.5,
        ];
        let original = frames[200].clone();
        for corrupt in corruptions {
            corrupt(&mut frames[200]);
            assert!(validate(&frames, &config).is_err());
            frames[200] = original.clone();
        }
        let last = frames.last().unwrap().clone();
        frames.last_mut().unwrap().robots[0].motion.linear_velocity = [0.1; 3];
        assert!(validate(&frames, &config).is_err());
        *frames.last_mut().unwrap() = last;
        for position in [[-2.05, 0.0, 1000.0], [-2.05, 0.0, -1.0], [-2.05, 3.0, 0.1]] {
            let old = frames.last().unwrap().clone();
            frames.last_mut().unwrap().robots[0]
                .motion
                .payload_position_m = position;
            assert!(validate(&frames, &config).is_err());
            *frames.last_mut().unwrap() = old;
        }
        let delivery = frames
            .iter()
            .position(|f| f.events.iter().any(|e| e.kind == EventKind::Delivered))
            .unwrap();
        frames[delivery].events.clear();
        assert!(validate(&frames, &config).is_err());
    }
    #[test]
    fn expected_blocked_and_recovered_shifts_have_honest_terminal_outcomes() {
        for scenario in [Scenario::Temporary, Scenario::Permanent, Scenario::Inside] {
            let config = Config::default_for(scenario);
            let mut frames = analytical(scenario);
            validate(&frames, &config).unwrap();
            assert_eq!(
                frames.last().unwrap().all_jobs_completed(),
                scenario == Scenario::Temporary
            );
            let waiting = frames
                .iter()
                .position(|f| f.robots[0].motion.phase == MissionPhase::WaitingObstacle)
                .unwrap();
            frames[waiting].robots[0].motion.ranges_m = Some(vec![None; 9]);
            assert!(validate(&frames, &config).is_err());
        }
    }

    #[test]
    fn deferred_custom_queue_and_horizon_stop_preserve_all_admitted_jobs() {
        let mut c = Config::default_for(Scenario::Clear);
        c.jobs.truncate(1);
        c.jobs[0].release_step = DURATION_MS - 1;
        c.validate().unwrap();
        let mut s = Scheduler::new(&c);
        let (d, _) = s.update(&c, 0, &inputs(0)).unwrap();
        assert_eq!(d[0].effective, [0.0; 2]);
        assert!(s.owner.is_none());
        let (_, e) = s
            .update(&c, DURATION_MS - 500, &inputs(DURATION_MS - 500))
            .unwrap();
        assert_eq!(s.jobs[0].outcome, Outcome::Unfinished);
        assert_eq!(e[0].kind, EventKind::Unfinished);
        let (d, _) = s
            .update(&c, DURATION_MS - 1, &inputs(DURATION_MS - 1))
            .unwrap();
        assert!(!d[0].attach);
        c.jobs[0].release_step = 0;
        let mut s = Scheduler::new(&c);
        s.update(&c, 0, &inputs(0)).unwrap();
        let (d, _) = s
            .update(&c, DURATION_MS - 500, &inputs(DURATION_MS - 500))
            .unwrap();
        assert_eq!(d[0].effective, [0.0; 2]);
        assert_eq!(s.states[0].phase, MissionPhase::TimedOut);
        assert_eq!(s.jobs[0].outcome, Outcome::Unfinished);
    }
    #[test]
    fn missing_stale_future_scans_hold_motion_and_settling_requires_quiet_velocity() {
        let c = Config::default_for(Scenario::Clear);
        let mut s = Scheduler::new(&c);
        let mut v = initial_inputs();
        let (d, _) = s.update(&c, 0, &v).unwrap();
        assert_eq!(d[0].reason.as_deref(), Some("MissingScan"));
        v[0].time = Some(0);
        v[0].ranges = Some(vec![f64::INFINITY; 9]);
        let (d, _) = s.update(&c, 151, &v).unwrap();
        assert_eq!(d[0].reason.as_deref(), Some("StaleScan"));
        v[0].time = Some(153);
        let (d, _) = s.update(&c, 152, &v).unwrap();
        assert_eq!(d[0].effective, [0.0; 2]);
        v[0].pose.translation = [3.2, 0.0, 0.2];
        v[0].velocity.linear = [0.1, 0.0, 0.0];
        s.states[0].settled = 99;
        s.update(&c, 153, &v).unwrap();
        assert_eq!(s.states[0].settled, 0);
        assert_eq!(s.states[0].phase, MissionPhase::Settling);
    }
    #[test]
    fn real_course_rejects_missing_state_foreign_scan_distant_cargo_and_exhaustion() {
        let mut course = Course::new(Config::default_for(Scenario::Clear)).unwrap();
        let payload = course.robots[0].payload;
        nav::place(&mut course.simulation, payload, [-4.0, 0.0, 0.2]).unwrap();
        assert!(
            course
                .advance()
                .unwrap_err()
                .to_string()
                .contains("measured pickup")
        );
        let mut course = Course::new(Config::default_for(Scenario::Clear)).unwrap();
        let carrier = nav::entity(&course.simulation, course.robots[0].carrier).unwrap();
        course
            .simulation
            .world_mut()
            .entity_mut(carrier)
            .remove::<Velocity>();
        assert!(
            course
                .advance()
                .unwrap_err()
                .to_string()
                .contains("velocity missing")
        );
        let mut course = Course::new(Config::default_for(Scenario::Clear)).unwrap();
        course.advance().unwrap();
        let lidar = nav::entity(&course.simulation, course.robots[0].lidar).unwrap();
        if let Some(mut scan) = course.simulation.world_mut().get_mut::<LidarSample>(lidar) {
            scan.epoch += 1;
        } else {
            panic!("first physical step must produce initial lidar sample");
        }
        assert!(
            course
                .advance()
                .unwrap_err()
                .to_string()
                .contains("different epoch")
        );
        let mut course = Course::new(Config::default_for(Scenario::Clear)).unwrap();
        course.simulation = Simulation::new(Duration::from_millis(DURATION_MS)).unwrap();
        course.simulation.step_exact(1).unwrap();
        assert!(
            course
                .advance()
                .unwrap_err()
                .to_string()
                .contains("duration exhausted")
        );
        let mut course = Course::new(Config::default_for(Scenario::Clear)).unwrap();
        course.simulation = Simulation::new(Duration::from_millis(1)).unwrap();
        assert!(course.advance().is_err());
        assert!(course.reset().is_err());
    }

    #[test]
    fn real_obstacle_events_stop_recover_or_retain_an_occupied_reservation() {
        for scenario in [Scenario::Temporary, Scenario::Permanent, Scenario::Inside] {
            let mut course = Course::new(Config::default_for(scenario)).unwrap();
            let mut waited = false;
            let mut proved = false;
            for _ in 0..30000 {
                let f = course.advance().unwrap();
                let r = &f.robots[0].motion;
                waited |= r.phase == MissionPhase::WaitingObstacle;
                if scenario == Scenario::Temporary
                    && waited
                    && f.step > CLEAR_STEP
                    && r.effective_velocity[0] > 0.0
                {
                    assert!(r.scan_milliseconds.unwrap() >= CLEAR_STEP);
                    proved = true;
                    break;
                }
                if scenario != Scenario::Temporary && r.phase == MissionPhase::Blocked {
                    if scenario == Scenario::Inside {
                        assert!(f.occupancy[0]);
                        assert_eq!(f.reservation, Some(0));
                    } else {
                        assert!(!f.occupancy[0]);
                    }
                    proved = true;
                    break;
                }
            }
            assert!(
                waited && proved,
                "{scenario:?} failed bounded physical obstacle proof"
            );
        }
    }
    #[test]
    fn real_delivery_releases_cargo_and_fault_fixture_rejects_close_robots() {
        let mut course = Course::new(Config::default_for(Scenario::Clear)).unwrap();
        let mut delivered = false;
        for _ in 0..25000 {
            let f = course.advance().unwrap();
            if f.jobs[0].outcome == Outcome::Delivered {
                assert!(!f.robots[0].motion.payload_carried);
                delivered = true;
                break;
            }
        }
        assert!(delivered);
        let original = "<pose>1.5 -2 0.2 0 0 1.5707963267948966</pose>";
        let world = WORLD.replacen(
            original,
            "<pose>-1.5 0.9 0.2 0 0 1.5707963267948966</pose>",
            1,
        );
        let mut config = Config::default_for(Scenario::Clear);
        config.jobs.retain(|j| j.robot == 0);
        let mut course = Course::from_fixture(config, &world).unwrap();
        assert!(
            course
                .advance()
                .unwrap_err()
                .to_string()
                .contains("physical separation")
        );
        assert!(Course::from_fixture(Config::default_for(Scenario::Clear), "not SDF").is_err());
    }
}
