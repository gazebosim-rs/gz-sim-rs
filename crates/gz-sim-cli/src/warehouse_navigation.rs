// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bounded waypoint feedback on physical differential-drive robots, not a planner.
//! Pickups carry kinematically; poses, wheel odometry and lidar remain measured.
#![allow(deprecated)]
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::wheel_guard::{Scan, StopReason, WheelGuard};
use gz_sim_scene::{DiffDriveSample, LidarSample, Name, Velocity, WorldPose};
use serde::{Deserialize, Serialize};
use std::error::Error;

pub const WORLD: &str = include_str!("../../../examples/warehouse_navigation.sdf");
pub const ROBOTS: usize = 2;
pub const DURATION_MS: u64 = 24000;
pub const OBSTACLE_CLEAR_STEP: u64 = 6000;
pub type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Scenario {
    Clear,
    Temporary,
    Permanent,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Route {
    /// Chassis coordinates in the world XY plane; payload starts 0.55 m ahead.
    pub pickup: [f64; 2],
    pub waypoints: Vec<[f64; 2]>,
    /// Chassis destination. The released payload remains 0.55 m ahead of it.
    pub dropoff: [f64; 2],
}
impl Route {
    fn points(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        std::iter::once(self.pickup)
            .chain(self.waypoints.iter().copied())
            .chain(std::iter::once(self.dropoff))
    }
    fn target(&self, index: usize) -> [f64; 2] {
        if index == 0 {
            self.pickup
        } else {
            self.waypoints
                .get(index - 1)
                .copied()
                .unwrap_or(self.dropoff)
        }
    }
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Routes {
    pub robots: Vec<Route>,
    pub arrival_tolerance_m: f64,
    pub waypoint_timeout_ms: u64,
    pub obstacle_timeout_ms: u64,
}
impl Default for Routes {
    fn default() -> Self {
        Self {
            robots: [-1.0, 1.0]
                .into_iter()
                .map(|sign| Route {
                    pickup: [0.0, sign * 1.5],
                    waypoints: vec![[1.2, sign * 1.5]],
                    dropoff: [1.2, sign * 2.5],
                })
                .collect(),
            arrival_tolerance_m: 0.1,
            waypoint_timeout_ms: 16000,
            obstacle_timeout_ms: 7000,
        }
    }
}
impl Routes {
    /// Separate bounded lanes avoid robot conflict planning. This is admission,
    /// not a guarantee that arbitrary routes finish before the recording limit.
    pub fn validate(&self) -> Result<()> {
        if self.robots.len() != ROBOTS
            || !self.arrival_tolerance_m.is_finite()
            || !(0.05..=0.15).contains(&self.arrival_tolerance_m)
            || !(100..=30000).contains(&self.waypoint_timeout_ms)
            || !(100..=10000).contains(&self.obstacle_timeout_ms)
        {
            return Err(
                "navigation requires two routes and bounded finite tolerances/timeouts".into(),
            );
        }
        for (index, route) in self.robots.iter().enumerate() {
            let sign = if index == 0 { -1.0 } else { 1.0 };
            if route.waypoints.is_empty()
                || route.waypoints.len() > 6
                || route.points().any(|p| {
                    !p.iter().all(|x| x.is_finite())
                        || !(0.0..=3.0).contains(&p[0])
                        || !(1.0..=2.6).contains(&(p[1] * sign))
                })
            {
                return Err(
                    "navigation routes need one to six waypoints inside separate lanes".into(),
                );
            }
            let points: Vec<_> = route.points().collect();
            let lengths: Vec<_> = points.windows(2).map(|p| distance(p[0], p[1])).collect();
            if lengths.iter().any(|length| *length < 0.3) || lengths.iter().sum::<f64>() > 6.0 {
                return Err(
                    "navigation route segments must be at least 0.3 m and total at most 6 m".into(),
                );
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MissionPhase {
    ToPickup,
    Carrying,
    WaitingObstacle,
    Settling,
    Delivered,
    Blocked,
    TimedOut,
}
impl MissionPhase {
    pub fn terminal(self) -> bool {
        matches!(self, Self::Delivered | Self::Blocked | Self::TimedOut)
    }
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotFrame {
    pub name: String,
    pub phase: MissionPhase,
    /// Zero targets pickup; subsequent indices target waypoints then drop-off.
    pub waypoint_index: usize,
    pub target_xy_m: [f64; 2],
    pub requested_velocity: [f64; 2],
    pub effective_velocity: [f64; 2],
    pub stop_reason: Option<String>,
    pub position_m: [f64; 3],
    pub orientation_xyzw: [f64; 4],
    pub linear_velocity: [f64; 3],
    pub angular_velocity: [f64; 3],
    pub odometry_xy_yaw: Option<[f64; 3]>,
    pub payload_position_m: [f64; 3],
    pub payload_orientation_xyzw: [f64; 4],
    pub payload_carried: bool,
    pub status_position_m: [f64; 3],
    pub scan_milliseconds: Option<u64>,
    /// Null is positive infinity (no return), never an invalid measurement.
    pub ranges_m: Option<Vec<Option<f64>>>,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Frame {
    pub step: u64,
    pub obstacle_position_m: [f64; 3],
    pub robots: Vec<RobotFrame>,
}
struct Robot {
    model: u64,
    carrier: u64,
    lidar: u64,
    payload: u64,
    marker: u64,
    phase: MissionPhase,
    waypoint: usize,
    waypoint_started: u64,
    waiting_since: Option<u64>,
    settled_steps: u32,
    guard: WheelGuard,
}
pub struct Course {
    pub simulation: Simulation,
    robots: Vec<Robot>,
    routes: Routes,
    scenario: Scenario,
    obstacle: u64,
    duration_ms: u64,
    obstacle_xy: [f64; 2],
}
pub(crate) fn identity(simulation: &Simulation, name: &str) -> Result<u64> {
    simulation
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
        .and_then(|e| e.get::<EntityId>().map(EntityId::get))
        .ok_or_else(|| format!("navigation entity missing: {name}").into())
}
pub(crate) fn entity(simulation: &Simulation, id: u64) -> Result<bevy_ecs::entity::Entity> {
    entity_by_id(simulation.world(), id)
        .ok_or_else(|| format!("navigation identity missing: {id}").into())
}
pub(crate) fn pose(simulation: &Simulation, id: u64) -> Result<WorldPose> {
    simulation
        .world()
        .get::<WorldPose>(entity(simulation, id)?)
        .copied()
        .ok_or_else(|| "navigation pose missing".into())
}
pub(crate) fn place(simulation: &mut Simulation, id: u64, translation: [f64; 3]) -> Result<()> {
    gz_sim_scene::set_model_state(
        simulation,
        id,
        gz_sim_scene::ModelState {
            translation,
            rotation: [0.0, 0.0, 0.0, 1.0],
            linear_velocity: [0.0; 3],
            angular_velocity: [0.0; 3],
        },
    )?;
    Ok(())
}
pub(crate) fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
pub(crate) fn yaw(q: [f64; 4]) -> f64 {
    (2.0 * (q[3] * q[2] + q[0] * q[1])).atan2(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]))
}
fn heading_error(target: f64, current: f64) -> f64 {
    (target - current).sin().atan2((target - current).cos())
}
pub(crate) fn controller(position: [f64; 3], orientation: [f64; 4], target: [f64; 2]) -> [f64; 2] {
    let error = heading_error(
        (target[1] - position[1]).atan2(target[0] - position[0]),
        yaw(orientation),
    );
    let speed = if error.abs() > 0.15 {
        0.0
    } else {
        (distance([position[0], position[1]], target) * 1.2).min(0.35)
    };
    [speed, (error * 1.5).clamp(-0.4, 0.4)]
}
pub(crate) fn marker_position(index: usize, phase: MissionPhase) -> [f64; 3] {
    let column = match phase {
        MissionPhase::ToPickup => 0.0,
        MissionPhase::Carrying => 1.0,
        MissionPhase::WaitingObstacle | MissionPhase::Settling => 2.0,
        MissionPhase::Delivered => 3.0,
        MissionPhase::Blocked | MissionPhase::TimedOut => 4.0,
    };
    [
        -1.0 + column * 0.5,
        if index == 0 { -3.2 } else { 3.2 },
        0.15,
    ]
}
impl Course {
    pub fn new(scenario: Scenario, routes: Routes) -> Result<Self> {
        routes.validate()?;
        Self::from_fixture(scenario, routes, WORLD, DURATION_MS, [1.4, -1.5])
    }
    /// Trusted bounded fixtures supply their own route geometry; user routes still
    /// enter exclusively through `new` and its separate-lane admission.
    pub(crate) fn from_fixture(
        scenario: Scenario,
        routes: Routes,
        world: &str,
        duration_ms: u64,
        obstacle_xy: [f64; 2],
    ) -> Result<Self> {
        let simulation = gz_sim_scene::load_world_with_sdf_step(
            world,
            "warehouse_navigation.sdf",
            "default",
            &sdformat::NoResources,
            gz_sim_scene::PhysicsEngine::MultiFidelity,
        )?;
        if simulation.step_duration() != std::time::Duration::from_millis(1) {
            return Err("navigation fixture requires a one-millisecond timestep".into());
        }
        let obstacle = identity(&simulation, "default::navigation_obstacle")?;
        let mut robots = Vec::with_capacity(ROBOTS);
        for index in 0..ROBOTS {
            let name = format!("default::robot_{index}");
            robots.push(Robot {
                model: identity(&simulation, &name)?,
                carrier: identity(&simulation, &format!("{name}::base_link"))?,
                lidar: identity(&simulation, &format!("{name}::base_link::lidar"))?,
                payload: identity(&simulation, &format!("default::payload_{index}"))?,
                marker: identity(&simulation, &format!("default::status_{index}"))?,
                phase: MissionPhase::ToPickup,
                waypoint: 0,
                waypoint_started: 0,
                waiting_since: None,
                settled_steps: 0,
                guard: WheelGuard::default(),
            });
        }
        let mut course = Self {
            simulation,
            robots,
            routes,
            scenario,
            obstacle,
            duration_ms,
            obstacle_xy,
        };
        course.configure()?;
        Ok(course)
    }
    fn configure(&mut self) -> Result<()> {
        for (index, route) in self.routes.robots.iter().enumerate() {
            let initial = pose(&self.simulation, self.robots[index].model)?;
            let initial_yaw = yaw(initial.rotation);
            place(
                &mut self.simulation,
                self.robots[index].payload,
                [
                    route.pickup[0] + 0.55 * initial_yaw.cos(),
                    route.pickup[1] + 0.55 * initial_yaw.sin(),
                    0.2,
                ],
            )?;
            let prior = *route
                .waypoints
                .last()
                .ok_or("navigation route has no waypoints")?;
            let heading = (route.dropoff[1] - prior[1]).atan2(route.dropoff[0] - prior[0]);
            let delivery = identity(&self.simulation, &format!("default::delivery_{index}"))?;
            place(
                &mut self.simulation,
                delivery,
                [
                    route.dropoff[0] + 0.55 * heading.cos(),
                    route.dropoff[1] + 0.55 * heading.sin(),
                    0.002,
                ],
            )?;
        }
        if self.scenario == Scenario::Clear {
            place(
                &mut self.simulation,
                self.obstacle,
                [self.obstacle_xy[0], self.obstacle_xy[1], -2.0],
            )?;
        }
        let sensors = self
            .robots
            .iter()
            .map(|r| entity(&self.simulation, r.lidar))
            .collect::<Result<Vec<_>>>()?;
        gz_sim_scene::set_lidar_interest(&mut self.simulation, sensors);
        Ok(())
    }
    /// Reset physics, payload ownership, obstacle, route progress, controller and sensors.
    pub fn reset(&mut self) -> Result<()> {
        gz_sim_scene::reset_loaded_world(&mut self.simulation, |_| ())?;
        for robot in &mut self.robots {
            robot.phase = MissionPhase::ToPickup;
            robot.waypoint = 0;
            robot.waypoint_started = 0;
            robot.waiting_since = None;
            robot.settled_steps = 0;
            robot.guard.reset();
        }
        self.configure()
    }
    pub fn complete(&self) -> bool {
        self.robots.iter().all(|r| r.phase.terminal())
    }
    /// One simulation-millisecond step; no command or obstacle event uses wall time.
    pub fn advance(&mut self) -> Result<Frame> {
        self.advance_with_holds([false; ROBOTS])
    }
    pub(crate) fn positions(&self) -> Result<[[f64; 3]; ROBOTS]> {
        Ok([
            pose(&self.simulation, self.robots[0].model)?.translation,
            pose(&self.simulation, self.robots[1].model)?.translation,
        ])
    }
    pub(crate) fn phases(&self) -> [MissionPhase; ROBOTS] {
        [self.robots[0].phase, self.robots[1].phase]
    }
    pub(crate) fn advance_with_holds(&mut self, holds: [bool; ROBOTS]) -> Result<Frame> {
        self.simulation.validate_steps(1)?;
        let step = self.simulation.elapsed().as_millis() as u64;
        if step >= self.duration_ms {
            return Err("navigation trace duration exhausted".into());
        }
        if self.scenario == Scenario::Temporary && step == OBSTACLE_CLEAR_STEP {
            place(
                &mut self.simulation,
                self.obstacle,
                [self.obstacle_xy[0], self.obstacle_xy[1], -2.0],
            )?;
        }
        let now = self.simulation.elapsed();
        let epoch = self.simulation.epoch();
        let mut decisions = Vec::with_capacity(ROBOTS);
        for (index, robot) in self.robots.iter_mut().enumerate() {
            let previous = robot.phase;
            // A coordinator hold consumes its own bounded waiting budget rather
            // than the route-motion timeout. Physics and sensors still advance.
            if holds[index] {
                robot.waypoint_started += 1;
            }
            let route = &self.routes.robots[index];
            let body = pose(&self.simulation, robot.model)?;
            let velocity = *self
                .simulation
                .world()
                .get::<Velocity>(entity(&self.simulation, robot.carrier)?)
                .ok_or("navigation velocity missing")?;
            if !robot.phase.terminal()
                && step.saturating_sub(robot.waypoint_started) >= self.routes.waypoint_timeout_ms
            {
                robot.phase = MissionPhase::TimedOut;
            }
            if matches!(robot.phase, MissionPhase::ToPickup | MissionPhase::Carrying)
                && distance(
                    [body.translation[0], body.translation[1]],
                    route.target(robot.waypoint),
                ) <= self.routes.arrival_tolerance_m
            {
                if robot.waypoint == 0 {
                    gz_sim_scene::attach_payload(
                        &mut self.simulation,
                        robot.carrier,
                        robot.payload,
                        Some(WorldPose {
                            translation: [0.55, 0.0, 0.0],
                            rotation: [0.0, 0.0, 0.0, 1.0],
                        }),
                    )?;
                    robot.phase = MissionPhase::Carrying;
                    robot.waypoint += 1;
                    robot.waypoint_started = step;
                } else if robot.waypoint <= route.waypoints.len() {
                    robot.waypoint += 1;
                    robot.waypoint_started = step;
                } else {
                    robot.phase = MissionPhase::Settling;
                }
            }
            if robot.phase == MissionPhase::Settling {
                if velocity
                    .linear
                    .iter()
                    .chain(&velocity.angular)
                    .all(|v| v.abs() < 0.02)
                {
                    robot.settled_steps += 1;
                } else {
                    robot.settled_steps = 0;
                }
                if robot.settled_steps >= 100 {
                    if distance([body.translation[0], body.translation[1]], route.dropoff)
                        > self.routes.arrival_tolerance_m + 0.05
                    {
                        return Err("navigation coasted outside drop-off tolerance".into());
                    }
                    gz_sim_scene::detach_payload(&mut self.simulation, robot.payload)?;
                    robot.phase = MissionPhase::Delivered;
                }
            }
            let lidar = entity(&self.simulation, robot.lidar)?;
            let scan = self.simulation.world().get::<LidarSample>(lidar);
            // Hysteresis never resets a latch on missing/stale/foreign/invalid data.
            let clear = scan.is_some_and(|s| {
                s.epoch == epoch
                    && now
                        .checked_sub(s.time)
                        .is_some_and(|age| age <= std::time::Duration::from_millis(150))
                    && (self.scenario != Scenario::Temporary
                        || index != 0
                        || s.time.as_millis() >= u128::from(OBSTACLE_CLEAR_STEP))
                    && s.ranges.len() == 9
                    && s.ranges.iter().all(|r| !r.is_nan() && *r > 1.0)
            });
            if robot.phase == MissionPhase::WaitingObstacle {
                if step - robot.waiting_since.ok_or("navigation wait start missing")?
                    >= self.routes.obstacle_timeout_ms
                {
                    robot.phase = MissionPhase::Blocked;
                } else if clear {
                    robot.guard.reset();
                    robot.phase = if robot.waypoint == 0 {
                        MissionPhase::ToPickup
                    } else {
                        MissionPhase::Carrying
                    };
                    robot.waiting_since = None;
                }
            }
            let requested = if !holds[index]
                && matches!(robot.phase, MissionPhase::ToPickup | MissionPhase::Carrying)
            {
                controller(
                    body.translation,
                    body.rotation,
                    route.target(robot.waypoint),
                )
            } else {
                [0.0; 2]
            };
            if scan.is_some_and(|s| s.ranges.len() != 9) {
                return Err("navigation lidar requires nine beams".into());
            }
            let decision = robot.guard.command(
                now,
                epoch,
                scan.map(|s| Scan {
                    time: s.time,
                    epoch: s.epoch,
                    ranges: &s.ranges,
                }),
                requested,
            );
            if decision.reason == Some(StopReason::InvalidScan) {
                return Err("invalid navigation lidar scan".into());
            }
            if matches!(robot.phase, MissionPhase::ToPickup | MissionPhase::Carrying)
                && decision.reason == Some(StopReason::Obstacle)
            {
                robot.phase = MissionPhase::WaitingObstacle;
                robot.waiting_since = Some(step);
            }
            let time = scan.map(|s| s.time.as_millis() as u64);
            let ranges = scan.map(|s| {
                s.ranges
                    .iter()
                    .map(|r| r.is_finite().then_some(*r))
                    .collect()
            });
            gz_sim_scene::set_diff_drive_command(
                &mut self.simulation,
                robot.model,
                decision.velocity[0],
                decision.velocity[1],
            )?;
            if previous != robot.phase {
                place(
                    &mut self.simulation,
                    robot.marker,
                    marker_position(index, robot.phase),
                )?;
            }
            decisions.push((requested, decision, time, ranges));
        }
        self.simulation
            .step_exact(1)
            .map_err(|e| crate::with_fault(&self.simulation, e))?;
        let mut robots = Vec::with_capacity(ROBOTS);
        for (index, (robot, (requested, decision, scan_milliseconds, ranges_m))) in
            self.robots.iter().zip(decisions).enumerate()
        {
            let body = pose(&self.simulation, robot.model)?;
            let payload = pose(&self.simulation, robot.payload)?;
            let velocity = self
                .simulation
                .world()
                .get::<Velocity>(entity(&self.simulation, robot.carrier)?)
                .ok_or("navigation velocity missing")?;
            robots.push(RobotFrame {
                name: format!("robot_{index}"),
                phase: robot.phase,
                waypoint_index: robot.waypoint,
                target_xy_m: self.routes.robots[index].target(robot.waypoint),
                requested_velocity: requested,
                effective_velocity: decision.velocity,
                stop_reason: decision.reason.map(|r| format!("{r:?}")),
                position_m: body.translation,
                orientation_xyzw: body.rotation,
                linear_velocity: velocity.linear,
                angular_velocity: velocity.angular,
                odometry_xy_yaw: self
                    .simulation
                    .world()
                    .get::<DiffDriveSample>(entity(&self.simulation, robot.model)?)
                    .map(|s| s.pose),
                payload_position_m: payload.translation,
                payload_orientation_xyzw: payload.rotation,
                payload_carried: gz_sim_scene::payload_carrier(&self.simulation, robot.payload)
                    .is_some(),
                status_position_m: pose(&self.simulation, robot.marker)?.translation,
                scan_milliseconds,
                ranges_m,
            });
        }
        Ok(Frame {
            step: self.simulation.committed_update_info()?.iteration,
            obstacle_position_m: pose(&self.simulation, self.obstacle)?.translation,
            robots,
        })
    }
}

pub(crate) fn invalid_state(frame: &Frame, index: usize, routes: &Routes) -> bool {
    let r = &frame.robots[index];
    let route = &routes.robots[index];
    let mut values = r
        .position_m
        .iter()
        .chain(&r.orientation_xyzw)
        .chain(&r.linear_velocity)
        .chain(&r.angular_velocity)
        .chain(&r.payload_position_m)
        .chain(&r.payload_orientation_xyzw)
        .chain(&r.requested_velocity)
        .chain(&r.effective_velocity)
        .chain(&r.target_xy_m)
        .chain(&r.status_position_m)
        .chain(r.odometry_xy_yaw.iter().flatten());
    !values.all(|v| v.is_finite())
        || r.name != format!("robot_{index}")
        || r.waypoint_index > route.waypoints.len() + 1
        || r.target_xy_m != route.target(r.waypoint_index)
        || r.status_position_m != marker_position(index, r.phase)
        || r.scan_milliseconds.is_some() != r.ranges_m.is_some()
        || (frame.step > 150 && r.ranges_m.is_none())
        || (frame.step > 100 && r.odometry_xy_yaw.is_none())
        || r.scan_milliseconds
            .is_some_and(|time| time >= frame.step || frame.step - time > 151)
        || r.ranges_m.as_ref().is_some_and(|ranges| {
            ranges.len() != 9 || ranges.iter().flatten().any(|v| !v.is_finite() || *v < 0.0)
        })
        || [r.requested_velocity, r.effective_velocity]
            .iter()
            .any(|v| !(0.0..=0.4).contains(&v[0]) || v[1].abs() > 0.4)
        || r.stop_reason.as_ref().is_some_and(|reason| {
            !matches!(reason.as_str(), "MissingScan" | "StaleScan" | "Obstacle")
        })
        || (r.stop_reason.is_none() && r.effective_velocity != r.requested_velocity)
        || (r.stop_reason.is_some() && r.effective_velocity != [0.0; 2])
        || (matches!(r.phase, MissionPhase::Delivered | MissionPhase::ToPickup)
            && r.payload_carried)
        || (matches!(r.phase, MissionPhase::Carrying | MissionPhase::Settling)
            && !r.payload_carried)
        || (r.phase.terminal() && r.effective_velocity != [0.0; 2])
        || (r.orientation_xyzw.iter().map(|v| v * v).sum::<f64>() - 1.0).abs() > 1e-4
        || (r
            .payload_orientation_xyzw
            .iter()
            .map(|v| v * v)
            .sum::<f64>()
            - 1.0)
            .abs()
            > 1e-4
}

/// Verify full step-contiguous traces against geometry, sensor evidence and payload
/// state. A timeout or short run never qualifies as a delivered mission.
pub fn validate(frames: &[Frame], scenario: Scenario, routes: &Routes) -> Result<()> {
    routes.validate()?;
    if frames.len() != DURATION_MS as usize
        || frames
            .iter()
            .enumerate()
            .any(|(i, f)| f.step != i as u64 + 1 || f.robots.len() != ROBOTS)
    {
        return Err(
            "navigation requires the complete bounded trace and stable robot roster".into(),
        );
    }
    for frame in frames {
        let below = scenario == Scenario::Clear
            || (scenario == Scenario::Temporary && frame.step > OBSTACLE_CLEAR_STEP);
        if !below
            && (frame.robots[0].position_m[0] + 0.4 > 1.3
                || frame.robots[0].payload_position_m[0] + 0.1 * 3.0_f64.sqrt() > 1.3)
        {
            return Err("navigation contacted the present obstacle with chassis or payload".into());
        }
        if frame.obstacle_position_m != [1.4, -1.5, if below { -2.0 } else { 0.5 }]
            || (0..ROBOTS).any(|i| invalid_state(frame, i, routes))
        {
            return Err("navigation trace has invalid physical, controller or sensor state".into());
        }
    }
    for (index, route) in routes.robots.iter().enumerate() {
        let sign = if index == 0 { -1.0 } else { 1.0 };
        let last = &frames[frames.len() - 1].robots[index];
        let previous = &frames[frames.len() - 501].robots[index];
        let blocked = scenario == Scenario::Permanent && index == 0;
        let terminal = if blocked {
            MissionPhase::Blocked
        } else {
            MissionPhase::Delivered
        };
        let first_terminal = frames
            .iter()
            .find(|f| f.robots[index].phase == terminal)
            .ok_or("navigation expected terminal phase missing")?;
        if last.phase != terminal
            || first_terminal.step + 500 > DURATION_MS
            || last
                .linear_velocity
                .iter()
                .chain(&last.angular_velocity)
                .any(|v| v.abs() > 0.03)
            || last
                .position_m
                .iter()
                .zip(previous.position_m)
                .any(|(a, b)| (a - b).abs() > 0.025)
            || last
                .payload_position_m
                .iter()
                .zip(previous.payload_position_m)
                .any(|(a, b)| (a - b).abs() > 0.025)
            || !frames.iter().any(|f| f.robots[index].payload_carried)
            || !frames.iter().any(|f| {
                f.robots[index]
                    .odometry_xy_yaw
                    .is_some_and(|p| p[0].hypot(p[1]) > 0.2)
            })
            || frames.iter().any(|f| {
                let r = &f.robots[index];
                r.position_m[1] * sign < 0.7
                    || r.position_m[1] * sign > 3.1
                    || r.phase == MissionPhase::TimedOut
            })
        {
            return Err(
                "navigation lacks measured motion, terminal settling, or lane separation".into(),
            );
        }
        // Validate each progress change against the measured pre-step position.
        let mut old_index = 0;
        let mut old_position = [0.0, sign * 1.5];
        let mut old_phase = MissionPhase::ToPickup;
        for frame in frames {
            let r = &frame.robots[index];
            if r.waypoint_index < old_index
                || r.waypoint_index > old_index + 1
                || (r.waypoint_index != old_index
                    && distance(old_position, route.target(old_index))
                        > routes.arrival_tolerance_m + 1e-6)
                || (old_phase.terminal() && r.phase != old_phase)
                || (r.phase == MissionPhase::Delivered
                    && !matches!(old_phase, MissionPhase::Settling | MissionPhase::Delivered))
            {
                return Err("navigation progress is inconsistent with physical arrivals".into());
            }
            old_index = r.waypoint_index;
            old_position = [r.position_m[0], r.position_m[1]];
            old_phase = r.phase;
        }
        if blocked {
            if !last.payload_carried
                || last.stop_reason.as_deref() != Some("Obstacle")
                || frames.iter().any(|f| {
                    let r = &f.robots[index];
                    r.position_m[0] + 0.4 > 1.3
                        || r.payload_position_m[0] + 0.1 * 3.0_f64.sqrt() > 1.3
                })
            {
                return Err(
                    "navigation blocked payload or chassis lacks obstacle clearance".into(),
                );
            }
        } else {
            for point in route.points() {
                if !frames.iter().any(|f| {
                    distance(
                        [f.robots[index].position_m[0], f.robots[index].position_m[1]],
                        point,
                    ) <= routes.arrival_tolerance_m + 0.001
                }) {
                    return Err("navigation skipped a physical route point".into());
                }
            }
            let prior = *route
                .waypoints
                .last()
                .ok_or("navigation waypoint missing")?;
            let direction = (route.dropoff[1] - prior[1]).atan2(route.dropoff[0] - prior[0]);
            let cargo = [
                route.dropoff[0] + 0.55 * direction.cos(),
                route.dropoff[1] + 0.55 * direction.sin(),
            ];
            if last.payload_carried
                || last.waypoint_index != route.waypoints.len() + 1
                || distance([last.position_m[0], last.position_m[1]], route.dropoff)
                    > routes.arrival_tolerance_m + 0.05
                || distance(
                    [last.payload_position_m[0], last.payload_position_m[1]],
                    cargo,
                ) > 0.25
                || !(0.08..=0.12).contains(&last.payload_position_m[2])
                || heading_error(yaw(last.orientation_xyzw), direction).abs() > 0.25
            {
                return Err(
                    "navigation did not release a settled payload at the configured drop-off"
                        .into(),
                );
            }
            if direction.abs() > 0.6
                && (!frames
                    .iter()
                    .any(|f| yaw(f.robots[index].orientation_xyzw).abs() > 0.5)
                    || !frames.iter().any(|f| {
                        f.robots[index]
                            .odometry_xy_yaw
                            .is_some_and(|p| p[2].abs() > 0.5)
                    }))
            {
                return Err("navigation turn lacks physical and wheel-odometry evidence".into());
            }
        }
        if index == 0 && scenario != Scenario::Clear {
            let waiting = frames
                .iter()
                .find(|f| f.robots[index].phase == MissionPhase::WaitingObstacle)
                .ok_or("navigation obstacle was not sensed")?;
            if waiting.robots[index].effective_velocity != [0.0; 2]
                || waiting.robots[index].stop_reason.as_deref() != Some("Obstacle")
                || !waiting.robots[index]
                    .ranges_m
                    .as_ref()
                    .is_some_and(|rs| rs.iter().flatten().any(|r| *r <= 0.75))
            {
                return Err("navigation obstacle stop lacks range evidence".into());
            }
            if scenario == Scenario::Temporary {
                let resumed = frames
                    .iter()
                    .find(|f| f.step > waiting.step && f.robots[index].effective_velocity[0] > 0.0)
                    .ok_or("navigation temporary stop never resumed")?;
                if resumed.step <= OBSTACLE_CLEAR_STEP
                    || resumed.robots[index]
                        .scan_milliseconds
                        .is_none_or(|time| time < OBSTACLE_CLEAR_STEP)
                    || resumed.robots[index].stop_reason.is_some()
                    || !resumed.robots[index]
                        .ranges_m
                        .as_ref()
                        .is_some_and(|rs| rs.iter().flatten().all(|r| *r > 1.0))
                {
                    return Err("navigation resumed without fresh safe clearance".into());
                }
            } else if first_terminal.step - waiting.step < routes.obstacle_timeout_ms {
                return Err(
                    "navigation permanent obstacle terminal preceded its wait timeout".into(),
                );
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn routes_reject_unbounded_ambiguous_and_nonfinite_inputs() {
        let default = Routes::default();
        default.validate().unwrap();
        let mutations: [fn(&mut Routes); 12] = [
            |r| {
                let _ = r.robots.pop();
            },
            |r| r.arrival_tolerance_m = f64::NAN,
            |r| r.arrival_tolerance_m = 0.01,
            |r| r.waypoint_timeout_ms = 0,
            |r| r.obstacle_timeout_ms = 10001,
            |r| r.robots[0].waypoints.clear(),
            |r| r.robots[0].waypoints = vec![[1.0, -1.5]; 7],
            |r| r.robots[1].pickup[0] = f64::INFINITY,
            |r| r.robots[0].dropoff[1] = 1.5,
            |r| r.robots[0].dropoff[0] = 4.0,
            |r| r.robots[0].waypoints[0] = r.robots[0].pickup,
            |r| r.robots[0].waypoints = vec![[3.0, -1.0], [0.0, -2.6], [3.0, -1.0]],
        ];
        for mutate in mutations {
            let mut routes = default.clone();
            mutate(&mut routes);
            assert!(routes.validate().is_err());
            assert!(Course::new(Scenario::Clear, routes).is_err());
        }
        let mut json = serde_json::to_value(&default).unwrap();
        json["unrecognized"] = true.into();
        assert!(serde_json::from_value::<Routes>(json).is_err());
        let mut json = serde_json::to_value(&default).unwrap();
        json["robots"][0]["unrecognized"] = true.into();
        assert!(serde_json::from_value::<Routes>(json).is_err());
        assert!(heading_error(-3.0, 3.0) > 0.0);
        assert_eq!(
            controller([0.0; 3], [0.0, 0.0, 0.0, 1.0], [1.0, 0.0]),
            [0.35, 0.0]
        );
        assert_eq!(
            controller([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0, 1.0]),
            [0.0, 0.4]
        );
        assert_eq!(
            controller([0.0; 3], [0.0, 0.0, 0.0, 1.0], [0.0, -1.0]),
            [0.0, -0.4]
        );
    }
    #[test]
    fn timeout_reset_and_invalid_scan_preserve_explicit_failures() {
        let mut routes = Routes::default();
        routes.robots[0].pickup = [0.5, -1.5];
        routes.waypoint_timeout_ms = 100;
        let mut course = Course::new(Scenario::Clear, routes).unwrap();
        let first = course.advance().unwrap();
        assert!(!course.complete());
        for _ in 1..101 {
            course.advance().unwrap();
        }
        assert!(course.complete());
        assert!(
            course
                .robots
                .iter()
                .all(|r| r.phase == MissionPhase::TimedOut)
        );
        course.reset().unwrap();
        assert_eq!(first, course.advance().unwrap());
        let lidar = entity(&course.simulation, course.robots[0].lidar).unwrap();
        // Inject an actual sensor component fault, not a phase label.
        for _ in 1..60 {
            course.advance().unwrap();
        }
        {
            let mut scan = course
                .simulation
                .world_mut()
                .get_mut::<LidarSample>(lidar)
                .unwrap();
            scan.ranges[0] = f64::NAN;
        }
        let iteration = course.simulation.elapsed();
        assert!(
            course
                .advance()
                .unwrap_err()
                .to_string()
                .contains("invalid navigation lidar")
        );
        assert_eq!(course.simulation.elapsed(), iteration);
        course
            .simulation
            .world_mut()
            .get_mut::<LidarSample>(lidar)
            .unwrap()
            .ranges
            .pop();
        assert!(
            course
                .advance()
                .unwrap_err()
                .to_string()
                .contains("nine beams")
        );
        assert!(identity(&course.simulation, "missing").is_err());
        assert!(entity(&course.simulation, u64::MAX).is_err());
        let model = entity(&course.simulation, course.robots[0].model).unwrap();
        course
            .simulation
            .world_mut()
            .entity_mut(model)
            .remove::<WorldPose>();
        assert!(pose(&course.simulation, course.robots[0].model).is_err());
    }

    // Analytical validator controls only. Actual physics/reset behavior is proved
    // by the executable regression for all three scenarios, never by these traces.
    fn analytical_trace(scenario: Scenario) -> Vec<Frame> {
        (1..=DURATION_MS)
            .map(|step| Frame {
                step,
                obstacle_position_m: [
                    1.4,
                    -1.5,
                    if scenario == Scenario::Clear
                        || (scenario == Scenario::Temporary && step > OBSTACLE_CLEAR_STEP)
                    {
                        -2.0
                    } else {
                        0.5
                    },
                ],
                robots: (0..ROBOTS)
                    .map(|index| {
                        let sign = if index == 0 { -1.0 } else { 1.0 };
                        let affected = index == 0 && scenario != Scenario::Clear;
                        let blocked = affected && scenario == Scenario::Permanent;
                        let delay = if affected { 5000 } else { 0 };
                        let waiting = affected && step >= 1000 && (blocked || step <= 6000);
                        let travel = if affected {
                            if step < 1000 {
                                step
                            } else if step <= 6000 {
                                1000
                            } else {
                                step - delay
                            }
                        } else {
                            step
                        };
                        let x = if affected && travel <= 1000 {
                            0.25 * travel as f64 / 1000.0
                        } else if travel <= 4000 {
                            if affected {
                                0.25 + 0.95 * (travel - 1000) as f64 / 3000.0
                            } else {
                                1.2 * travel as f64 / 4000.0
                            }
                        } else {
                            1.2
                        };
                        let x = if blocked { x.min(0.25) } else { x };
                        let angle = if blocked {
                            0.0
                        } else {
                            sign * std::f64::consts::FRAC_PI_2
                                * ((travel.saturating_sub(4000) as f64) / 1000.0).min(1.0)
                        };
                        let y = sign
                            * (1.5
                                + if blocked {
                                    0.0
                                } else {
                                    ((travel.saturating_sub(5000) as f64) / 3000.0).min(1.0)
                                });
                        let phase = if blocked && step >= 8000 {
                            MissionPhase::Blocked
                        } else if waiting {
                            MissionPhase::WaitingObstacle
                        } else if travel > 8200 {
                            MissionPhase::Delivered
                        } else if travel > 8000 {
                            MissionPhase::Settling
                        } else {
                            MissionPhase::Carrying
                        };
                        let waypoint_index = if !blocked && travel > 4000 { 2 } else { 1 };
                        let stop_reason =
                            matches!(phase, MissionPhase::WaitingObstacle | MissionPhase::Blocked)
                                .then(|| "Obstacle".into());
                        let effective = if affected && !blocked && step > 6000 && travel <= 4000 {
                            [0.3, 0.0]
                        } else {
                            [0.0; 2]
                        };
                        let carried = phase != MissionPhase::Delivered;
                        RobotFrame {
                            name: format!("robot_{index}"),
                            phase,
                            waypoint_index,
                            target_xy_m: if waypoint_index == 1 {
                                [1.2, sign * 1.5]
                            } else {
                                [1.2, sign * 2.5]
                            },
                            requested_velocity: effective,
                            effective_velocity: effective,
                            stop_reason,
                            position_m: [x, y, 0.2],
                            orientation_xyzw: [0.0, 0.0, (angle / 2.0).sin(), (angle / 2.0).cos()],
                            linear_velocity: [0.0; 3],
                            angular_velocity: [0.0; 3],
                            odometry_xy_yaw: Some([x, y - sign * 1.5, angle]),
                            payload_position_m: [
                                x + 0.55 * angle.cos(),
                                y + 0.55 * angle.sin(),
                                if carried { 0.2 } else { 0.1 },
                            ],
                            payload_orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                            payload_carried: carried,
                            status_position_m: marker_position(index, phase),
                            scan_milliseconds: Some(step - 1),
                            ranges_m: Some(vec![
                                if affected && step <= 6000 || blocked {
                                    Some(0.7)
                                } else {
                                    None
                                };
                                9
                            ]),
                        }
                    })
                    .collect(),
            })
            .collect()
    }
    #[test]
    fn validator_rejects_corruption_and_false_progress_with_positive_controls() {
        let routes = Routes::default();
        let mut frames = analytical_trace(Scenario::Clear);
        validate(&frames, Scenario::Clear, &routes).unwrap();
        let corruptions: [fn(&mut RobotFrame); 20] = [
            |r| r.name = "other".into(),
            |r| r.position_m[0] = f64::NAN,
            |r| r.orientation_xyzw[0] = f64::INFINITY,
            |r| r.orientation_xyzw = [0.0; 4],
            |r| r.payload_orientation_xyzw = [0.0; 4],
            |r| r.odometry_xy_yaw = Some([f64::NAN; 3]),
            |r| r.odometry_xy_yaw = None,
            |r| r.ranges_m = Some(vec![Some(-1.0); 9]),
            |r| r.ranges_m = Some(vec![Some(f64::NAN); 9]),
            |r| r.ranges_m = Some(vec![None; 8]),
            |r| r.scan_milliseconds = None,
            |r| r.scan_milliseconds = Some(u64::MAX),
            |r| r.effective_velocity = [0.4, 0.5],
            |r| r.requested_velocity = [f64::NAN; 2],
            |r| r.stop_reason = Some("InvalidScan".into()),
            |r| r.payload_carried = false,
            |r| r.waypoint_index = 2,
            |r| r.target_xy_m = [99.0; 2],
            |r| r.status_position_m = [0.0; 3],
            |r| r.angular_velocity[2] = f64::NAN,
        ];
        for corrupt in corruptions {
            let old = frames[200].robots[0].clone();
            corrupt(&mut frames[200].robots[0]);
            assert!(validate(&frames, Scenario::Clear, &routes).is_err());
            frames[200].robots[0] = old;
        }
        frames[200].step = 0;
        assert!(validate(&frames, Scenario::Clear, &routes).is_err());
        frames[200].step = 201;
        let old = frames[200].obstacle_position_m;
        frames[200].obstacle_position_m[2] = 0.5;
        assert!(validate(&frames, Scenario::Clear, &routes).is_err());
        frames[200].obstacle_position_m = old;
        let last = frames.last_mut().unwrap();
        last.robots[0].payload_position_m[2] = 0.3;
        assert!(validate(&frames, Scenario::Clear, &routes).is_err());
        assert!(validate(&frames[..500], Scenario::Clear, &routes).is_err());
        assert!(validate(&[], Scenario::Clear, &routes).is_err());
        let mut frames = analytical_trace(Scenario::Temporary);
        validate(&frames, Scenario::Temporary, &routes).unwrap();
        let original = frames[2000].robots[0].payload_position_m;
        frames[2000].robots[0].payload_position_m[0] = 1.25;
        assert!(validate(&frames, Scenario::Temporary, &routes).is_err());
        frames[2000].robots[0].payload_position_m = original;
        frames[6000].robots[0].scan_milliseconds = Some(5999);
        assert!(validate(&frames, Scenario::Temporary, &routes).is_err());
        let mut frames = analytical_trace(Scenario::Permanent);
        validate(&frames, Scenario::Permanent, &routes).unwrap();
        frames[2000].robots[0].position_m[0] = 1.1;
        assert!(validate(&frames, Scenario::Permanent, &routes).is_err());
    }
    #[test]
    fn pickup_wait_hysteresis_rejects_stale_data_and_resumes_without_attaching() {
        let mut routes = Routes::default();
        routes.robots[0].pickup = [0.5, -1.5];
        let mut course = Course::new(Scenario::Clear, routes).unwrap();
        for _ in 0..60 {
            course.advance().unwrap();
        }
        let lidar = entity(&course.simulation, course.robots[0].lidar).unwrap();
        let epoch = course.simulation.epoch();
        let now = course.simulation.elapsed();
        {
            let mut sample = course
                .simulation
                .world_mut()
                .get_mut::<LidarSample>(lidar)
                .unwrap();
            sample.time = now;
            sample.epoch = epoch;
            sample.ranges.fill(0.7);
        }
        let stopped = course.advance().unwrap();
        assert_eq!(stopped.robots[0].phase, MissionPhase::WaitingObstacle);
        assert_eq!(stopped.robots[0].waypoint_index, 0);
        assert!(!stopped.robots[0].payload_carried);
        // Neither the hysteresis boundary nor foreign/future data may release a stop.
        for (stamp, sample_epoch, range) in [
            (now, epoch, 1.0),
            (now, epoch + 1, 2.0),
            (now + std::time::Duration::from_secs(1), epoch, 2.0),
        ] {
            {
                let mut sample = course
                    .simulation
                    .world_mut()
                    .get_mut::<LidarSample>(lidar)
                    .unwrap();
                sample.time = stamp;
                sample.epoch = sample_epoch;
                sample.ranges.fill(range);
            }
            let frame = course.advance().unwrap();
            assert_eq!(frame.robots[0].phase, MissionPhase::WaitingObstacle);
            assert_eq!(frame.robots[0].effective_velocity, [0.0; 2]);
        }
        let now = course.simulation.elapsed();
        {
            let mut sample = course
                .simulation
                .world_mut()
                .get_mut::<LidarSample>(lidar)
                .unwrap();
            sample.time = now;
            sample.epoch = epoch;
            sample.ranges.fill(1.01);
        }
        let resumed = course.advance().unwrap();
        assert_eq!(resumed.robots[0].phase, MissionPhase::ToPickup);
        assert!(resumed.robots[0].effective_velocity[0] > 0.0);
        assert_eq!(resumed.robots[0].status_position_m, [-1.0, -3.2, 0.15]);
        assert!(!resumed.robots[0].payload_carried);
        assert!(place(&mut course.simulation, u64::MAX, [0.0; 3]).is_err());
        // Invalid owned identity must fail rather than silently resetting different cargo.
        let cargo = course.robots[0].payload;
        course.robots[0].payload = u64::MAX;
        assert!(course.configure().is_err());
        course.robots[0].payload = cargo;
        course.reset().unwrap();
        assert_eq!(course.robots[0].phase, MissionPhase::ToPickup);
    }

    #[test]
    fn coasting_outside_drop_zone_keeps_payload_and_duration_rejects_before_scene_access() {
        let mut course = Course::new(Scenario::Clear, Routes::default()).unwrap();
        course.advance().unwrap();
        let carrier = entity(&course.simulation, course.robots[0].carrier).unwrap();
        *course
            .simulation
            .world_mut()
            .get_mut::<Velocity>(carrier)
            .unwrap() = Velocity {
            linear: [0.0; 3],
            angular: [0.0; 3],
        };
        // Fault injection models state displacement after the arrival transition.
        course.robots[0].phase = MissionPhase::Settling;
        course.robots[0].settled_steps = 99;
        let before = course.simulation.elapsed();
        assert!(
            course
                .advance()
                .unwrap_err()
                .to_string()
                .contains("coasted outside")
        );
        assert_eq!(course.simulation.elapsed(), before);
        assert!(
            gz_sim_scene::payload_carrier(&course.simulation, course.robots[0].payload).is_some()
        );
        // The public simulation can be replaced by an embedder. Duration admission
        // must reject an already-expired clock even if it has no scene entities.
        let mut expired = Simulation::new(std::time::Duration::from_millis(DURATION_MS)).unwrap();
        expired.step_exact(1).unwrap();
        course.simulation = expired;
        assert!(
            course
                .advance()
                .unwrap_err()
                .to_string()
                .contains("duration exhausted")
        );
    }

    fn rejects_with(frames: &[Frame], scenario: Scenario, routes: &Routes, diagnostic: &str) {
        let error = validate(frames, scenario, routes).unwrap_err().to_string();
        assert!(
            error.contains(diagnostic),
            "expected {diagnostic:?}, got {error:?}"
        );
    }

    #[test]
    fn validator_distinguishes_skipped_arrivals_terminal_flaps_and_bad_drop_evidence() {
        let routes = Routes::default();
        let original = analytical_trace(Scenario::Clear);
        validate(&original, Scenario::Clear, &routes).unwrap();
        let mut frames = original.clone();
        frames[200].robots[0].waypoint_index = 2;
        frames[200].robots[0].target_xy_m = routes.robots[0].dropoff;
        rejects_with(&frames, Scenario::Clear, &routes, "physical arrivals");
        let mut frames = original.clone();
        frames[200].robots[0].waypoint_index = 0;
        frames[200].robots[0].target_xy_m = routes.robots[0].pickup;
        rejects_with(&frames, Scenario::Clear, &routes, "physical arrivals");
        let mut frames = original.clone();
        let robot = &mut frames[20000].robots[0];
        robot.phase = MissionPhase::Carrying;
        robot.status_position_m = marker_position(0, robot.phase);
        robot.payload_carried = true;
        rejects_with(&frames, Scenario::Clear, &routes, "physical arrivals");
        let mut frames = original.clone();
        // Remove every actual pickup visit while leaving later waypoint evidence intact.
        for frame in &mut frames[..700] {
            frame.robots[0].position_m[0] = 0.21;
        }
        rejects_with(
            &frames,
            Scenario::Clear,
            &routes,
            "skipped a physical route point",
        );
        for change in [
            (0, 0.4), // Cargo released laterally outside the drop zone.
            (2, 0.3), // Cargo never reached the floor after release.
        ] {
            let mut frames = original.clone();
            for frame in &mut frames[8200..] {
                if change.0 == 0 {
                    frame.robots[0].payload_position_m[0] += change.1;
                } else {
                    frame.robots[0].payload_position_m[2] = change.1;
                }
            }
            rejects_with(&frames, Scenario::Clear, &routes, "configured drop-off");
        }
        let mut frames = original.clone();
        for frame in &mut frames[8200..] {
            frame.robots[0].orientation_xyzw = [0.0, 0.0, 0.0, 1.0];
        }
        rejects_with(&frames, Scenario::Clear, &routes, "configured drop-off");
        let mut frames = original;
        for frame in &mut frames {
            frame.robots[0].odometry_xy_yaw.as_mut().unwrap()[2] = 0.0;
        }
        rejects_with(&frames, Scenario::Clear, &routes, "wheel-odometry evidence");
    }

    #[test]
    fn validator_rejects_unsupported_block_resume_and_timeout_claims() {
        let routes = Routes::default();
        let original = analytical_trace(Scenario::Permanent);
        validate(&original, Scenario::Permanent, &routes).unwrap();
        for remove_payload in [false, true] {
            let mut frames = original.clone();
            let last = &mut frames.last_mut().unwrap().robots[0];
            if remove_payload {
                last.payload_carried = false;
            } else {
                last.stop_reason = None;
            }
            rejects_with(
                &frames,
                Scenario::Permanent,
                &routes,
                "blocked payload or chassis",
            );
        }
        let mut frames = original.clone();
        frames[999].robots[0].ranges_m = Some(vec![None; 9]);
        rejects_with(
            &frames,
            Scenario::Permanent,
            &routes,
            "stop lacks range evidence",
        );
        let mut frames = original.clone();
        for frame in &mut frames[6999..7999] {
            let robot = &mut frame.robots[0];
            robot.phase = MissionPhase::Blocked;
            robot.status_position_m = marker_position(0, robot.phase);
        }
        rejects_with(
            &frames,
            Scenario::Permanent,
            &routes,
            "preceded its wait timeout",
        );
        let mut frames = original;
        for frame in &mut frames {
            let robot = &mut frame.robots[0];
            if robot.phase == MissionPhase::WaitingObstacle {
                robot.phase = MissionPhase::Carrying;
                robot.status_position_m = marker_position(0, robot.phase);
            }
        }
        rejects_with(
            &frames,
            Scenario::Permanent,
            &routes,
            "obstacle was not sensed",
        );
        let original = analytical_trace(Scenario::Temporary);
        validate(&original, Scenario::Temporary, &routes).unwrap();
        let mut frames = original.clone();
        for frame in &mut frames {
            frame.robots[0].requested_velocity = [0.0; 2];
            frame.robots[0].effective_velocity = [0.0; 2];
        }
        rejects_with(&frames, Scenario::Temporary, &routes, "never resumed");
        let mut frames = original;
        frames[6000].robots[0].ranges_m = Some(vec![Some(0.9); 9]);
        rejects_with(
            &frames,
            Scenario::Temporary,
            &routes,
            "fresh safe clearance",
        );
    }
    #[test]
    fn missing_scene_bindings_and_wait_state_fail_before_committing_a_step() {
        let mut course = Course::new(Scenario::Clear, Routes::default()).unwrap();
        let before = course.simulation.elapsed();
        assert!(
            pose(&course.simulation, u64::MAX)
                .unwrap_err()
                .to_string()
                .contains("identity missing")
        );
        let carrier = entity(&course.simulation, course.robots[0].carrier).unwrap();
        let velocity = *course.simulation.world().get::<Velocity>(carrier).unwrap();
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
                .contains("navigation velocity missing")
        );
        assert_eq!(course.simulation.elapsed(), before);
        course
            .simulation
            .world_mut()
            .entity_mut(carrier)
            .insert(velocity);
        course.robots[0].phase = MissionPhase::WaitingObstacle;
        course.robots[0].waiting_since = None;
        assert!(
            course
                .advance()
                .unwrap_err()
                .to_string()
                .contains("navigation wait start missing")
        );
        assert_eq!(course.simulation.elapsed(), before);
        course.robots[0].phase = MissionPhase::ToPickup;
        let lidar = course.robots[0].lidar;
        course.robots[0].lidar = u64::MAX;
        assert!(
            course
                .configure()
                .unwrap_err()
                .to_string()
                .contains("identity missing")
        );
        assert_eq!(course.simulation.elapsed(), before);
        course.robots[0].lidar = lidar;
        course.reset().unwrap();
        let restored = course.advance().unwrap();
        assert_eq!(restored.step, 1);
        assert!(
            restored
                .robots
                .iter()
                .all(|robot| robot.phase == MissionPhase::Carrying)
        );
    }

    #[test]
    fn validation_requires_admitted_routes_delivery_and_the_settling_transition() {
        let mut invalid = Routes::default();
        invalid.robots.clear();
        rejects_with(&[], Scenario::Clear, &invalid, "two routes");
        let routes = Routes::default();
        let original = analytical_trace(Scenario::Clear);
        validate(&original, Scenario::Clear, &routes).unwrap();
        let mut frames = original.clone();
        // Complete motion with a different terminal label cannot claim delivery.
        for frame in &mut frames {
            let robot = &mut frame.robots[0];
            if robot.phase == MissionPhase::Delivered {
                robot.phase = MissionPhase::Blocked;
                robot.status_position_m = marker_position(0, robot.phase);
            }
        }
        rejects_with(
            &frames,
            Scenario::Clear,
            &routes,
            "expected terminal phase missing",
        );
        let mut frames = original;
        // Keep all physical arrival/drop evidence, but omit the required settling
        // state immediately before delivery. Earlier settling does not excuse it.
        let before_delivery = &mut frames[8199].robots[0];
        assert_eq!(before_delivery.phase, MissionPhase::Settling);
        assert!(before_delivery.payload_carried);
        before_delivery.phase = MissionPhase::Carrying;
        before_delivery.status_position_m = marker_position(0, before_delivery.phase);
        assert_eq!(frames[8200].robots[0].phase, MissionPhase::Delivered);
        rejects_with(&frames, Scenario::Clear, &routes, "physical arrivals");
    }
}
