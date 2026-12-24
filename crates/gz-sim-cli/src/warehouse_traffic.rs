// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Deterministic reservation for two fixed crossing routes. This is not a planner.
use crate::warehouse_navigation::{self as navigation, MissionPhase, Route, Routes};
use gz_sim_core::Simulation;
pub use navigation::Scenario;
use serde::{Deserialize, Serialize};
pub type Result<T> = navigation::Result<T>;
pub const WORLD: &str = include_str!("../../../examples/warehouse_traffic.sdf");
pub const DURATION_MS: u64 = 40000;
pub const MIN_SEPARATION_M: f64 = 1.0;
/// The 0.3 m tile half-width plus a conservative 0.75 m robot/cargo envelope.
pub const ZONE_HALF_EXTENT_M: f64 = 1.05;
pub const ZONE_CENTER_M: [f64; 2] = [1.5, 0.0];
pub const MAX_YIELD_MS: u64 = 30000;
pub const STARTS: [[f64; 3]; 2] = [[-1.5, 0.0, 0.2], [1.5, -2.0, 0.2]];
pub const DROPOFFS: [[f64; 2]; 2] = [[3.2, 0.0], [1.5, 2.0]];

fn routes() -> Routes {
    Routes {
        robots: vec![
            Route {
                pickup: [-1.5, 0.0],
                waypoints: vec![[1.5, 0.0]],
                dropoff: DROPOFFS[0],
            },
            Route {
                pickup: [1.5, -2.0],
                waypoints: vec![[1.5, 0.0]],
                dropoff: DROPOFFS[1],
            },
        ],
        arrival_tolerance_m: 0.1,
        waypoint_timeout_ms: 25000,
        obstacle_timeout_ms: 7000,
    }
}
fn occupied(position: [f64; 3]) -> bool {
    (position[0] - ZONE_CENTER_M[0]).abs() <= ZONE_HALF_EXTENT_M
        && (position[1] - ZONE_CENTER_M[1]).abs() <= ZONE_HALF_EXTENT_M
}
fn separation(positions: [[f64; 3]; 2]) -> f64 {
    (positions[0][0] - positions[1][0]).hypot(positions[0][1] - positions[1][1])
}
fn beyond(index: usize, position: [f64; 3]) -> bool {
    position[index] > ZONE_CENTER_M[index] + ZONE_HALF_EXTENT_M
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Frame {
    pub step: u64,
    /// Reservation held for the transition that produced this observation.
    pub reservation: Option<usize>,
    pub occupancy: [bool; 2],
    pub separation_m: f64,
    pub yielded: [bool; 2],
    pub navigation: navigation::Frame,
}
#[derive(Default)]
struct Coordinator {
    owner: Option<usize>,
    passed: [bool; 2],
    waiting_since: [Option<u64>; 2],
}
impl Coordinator {
    fn update(
        &mut self,
        step: u64,
        positions: [[f64; 3]; 2],
        phases: [MissionPhase; 2],
    ) -> Result<[bool; 2]> {
        if !positions.iter().flatten().all(|v| v.is_finite()) {
            return Err("traffic requires finite measured poses".into());
        }
        if let Some(owner) = self.owner {
            // A blocked carrier inside the zone keeps ownership: never transfer
            // merely because its command has stopped. The bounded yield then fails.
            if beyond(owner, positions[owner])
                || (phases[owner].terminal() && !occupied(positions[owner]))
            {
                self.passed[owner] = true;
                self.owner = None;
            }
        }
        if self.owner.is_none() {
            self.owner = (0..2).find(|i| !self.passed[*i]);
        }
        let holds = std::array::from_fn(|i| !self.passed[i] && self.owner != Some(i));
        for i in 0..2 {
            if holds[i] {
                let since = *self.waiting_since[i].get_or_insert(step);
                if step.saturating_sub(since) >= MAX_YIELD_MS {
                    return Err("traffic reservation wait exceeded bounded timeout".into());
                }
            } else {
                self.waiting_since[i] = None;
            }
            if occupied(positions[i]) && self.owner != Some(i) {
                return Err("traffic conflict zone occupied without reservation".into());
            }
        }
        Ok(holds)
    }
}

pub struct Course {
    navigation: navigation::Course,
    coordinator: Coordinator,
}
impl Course {
    pub fn new(scenario: Scenario) -> Result<Self> {
        Ok(Self {
            navigation: navigation::Course::from_fixture(
                scenario,
                routes(),
                WORLD,
                DURATION_MS,
                [0.0, 0.0],
            )?,
            coordinator: Coordinator::default(),
        })
    }
    pub fn simulation(&self) -> &Simulation {
        &self.navigation.simulation
    }
    pub fn reset(&mut self) -> Result<()> {
        self.navigation.reset()?;
        self.coordinator = Coordinator::default();
        Ok(())
    }
    pub fn advance(&mut self) -> Result<Frame> {
        let step = self.simulation().elapsed().as_millis() as u64;
        let yielded = self.coordinator.update(
            step,
            self.navigation.positions()?,
            self.navigation.phases(),
        )?;
        let navigation = self.navigation.advance_with_holds(yielded)?;
        let positions = [
            navigation.robots[0].position_m,
            navigation.robots[1].position_m,
        ];
        let occupancy = positions.map(occupied);
        let separation_m = separation(positions);
        if separation_m < MIN_SEPARATION_M
            || (0..2).any(|i| occupancy[i] && self.coordinator.owner != Some(i))
        {
            return Err("traffic physical separation or exclusive occupancy violated".into());
        }
        Ok(Frame {
            step: navigation.step,
            reservation: self.coordinator.owner,
            occupancy,
            separation_m,
            yielded,
            navigation,
        })
    }
}
fn near(a: [f64; 3], b: [f64; 2], tolerance: f64) -> bool {
    (a[0] - b[0]).hypot(a[1] - b[1]) <= tolerance
}

/// Independent replay of reservations plus measured geometry, arrivals, sensor
/// clearance and settled payload delivery. Labels alone cannot establish success.
pub fn validate(frames: &[Frame], scenario: Scenario) -> Result<()> {
    if frames.len() != DURATION_MS as usize
        || frames.iter().enumerate().any(|(i, f)| {
            f.step != i as u64 + 1 || f.navigation.step != f.step || f.navigation.robots.len() != 2
        })
    {
        return Err("traffic requires complete contiguous observations of two robots".into());
    }
    let routes = routes();
    let mut coordinator = Coordinator::default();
    let mut positions = STARTS;
    let mut phases = [MissionPhase::ToPickup; 2];
    let mut waypoints = [0; 2];
    let mut visits = [[false; 3]; 2];
    let mut occupied_once = [false; 2];
    let mut yielded_once = false;
    for frame in frames {
        let holds = coordinator.update(frame.step - 1, positions, phases)?;
        let actual_positions = [
            frame.navigation.robots[0].position_m,
            frame.navigation.robots[1].position_m,
        ];
        let measured = separation(actual_positions);
        if frame.reservation != coordinator.owner
            || frame.yielded != holds
            || frame.occupancy != actual_positions.map(occupied)
            || !frame.separation_m.is_finite()
            || (frame.separation_m - measured).abs() > 1e-12
            || measured < MIN_SEPARATION_M
            || (0..2).any(|i| frame.occupancy[i] && frame.reservation != Some(i))
        {
            return Err(
                "traffic reservation or measured separation evidence is inconsistent".into(),
            );
        }
        let below = scenario == Scenario::Clear
            || (scenario == Scenario::Temporary && frame.step > navigation::OBSTACLE_CLEAR_STEP);
        if frame.navigation.obstacle_position_m != [0.0, 0.0, if below { -2.0 } else { 0.5 }] {
            return Err("traffic obstacle event is inconsistent".into());
        }
        for i in 0..2 {
            let r = &frame.navigation.robots[i];
            if navigation::invalid_state(&frame.navigation, i, &routes)
                || (holds[i] && r.effective_velocity != [0.0; 2])
                || r.phase == MissionPhase::TimedOut
                || (i == 0 && r.position_m[1].abs() > 0.15)
                || (i == 1 && (r.position_m[0] - 1.5).abs() > 0.15)
                || (!below && i == 0 && r.payload_position_m[0] + 0.1 * 3.0_f64.sqrt() > -0.1)
            {
                return Err("traffic physical state, hold or obstacle clearance is invalid".into());
            }
            let points = [
                routes.robots[i].pickup,
                routes.robots[i].waypoints[0],
                routes.robots[i].dropoff,
            ];
            if r.waypoint_index < waypoints[i]
                || r.waypoint_index > waypoints[i] + 1
                || (r.waypoint_index != waypoints[i]
                    && !near(positions[i], points[waypoints[i]], 0.100001))
                || (phases[i].terminal() && phases[i] != r.phase)
                || (r.phase == MissionPhase::Delivered
                    && !matches!(phases[i], MissionPhase::Settling | MissionPhase::Delivered))
            {
                return Err(
                    "traffic progress lacks physical arrival or terminal continuity".into(),
                );
            }
            for (j, p) in points.into_iter().enumerate() {
                visits[i][j] |= near(r.position_m, p, 0.101);
            }
            occupied_once[i] |= frame.occupancy[i];
            yielded_once |= i == 1 && holds[i];
            positions[i] = r.position_m;
            phases[i] = r.phase;
            waypoints[i] = r.waypoint_index;
        }
    }
    if !yielded_once {
        return Err("traffic has no measured yielding episode".into());
    }
    for i in 0..2 {
        let blocked = scenario == Scenario::Permanent && i == 0;
        let terminal = if blocked {
            MissionPhase::Blocked
        } else {
            MissionPhase::Delivered
        };
        let first = frames
            .iter()
            .find(|f| f.navigation.robots[i].phase == terminal)
            .ok_or("traffic expected terminal outcome missing")?;
        let last = &frames.last().unwrap().navigation.robots[i];
        let old = &frames[frames.len() - 501].navigation.robots[i];
        if last.phase != terminal
            || first.step + 500 > DURATION_MS
            || last
                .linear_velocity
                .iter()
                .chain(&last.angular_velocity)
                .any(|v| v.abs() > 0.03)
            || last
                .position_m
                .iter()
                .zip(old.position_m)
                .any(|(a, b)| (a - b).abs() > 0.025)
            || last
                .payload_position_m
                .iter()
                .zip(old.payload_position_m)
                .any(|(a, b)| (a - b).abs() > 0.025)
            || !frames
                .iter()
                .any(|f| f.navigation.robots[i].payload_carried)
            || !frames.iter().any(|f| {
                f.navigation.robots[i]
                    .odometry_xy_yaw
                    .is_some_and(|p| p[0].hypot(p[1]) > 0.1)
            })
        {
            return Err("traffic lacks settled terminal motion and payload evidence".into());
        }
        if blocked {
            if !last.payload_carried
                || last.stop_reason.as_deref() != Some("Obstacle")
                || occupied_once[i]
            {
                return Err(
                    "traffic blocked carrier did not remain outside the shared zone".into(),
                );
            }
        } else {
            let cargo = if i == 0 { [3.75, 0.0] } else { [1.5, 2.55] };
            if !occupied_once[i]
                || !visits[i].iter().all(|v| *v)
                || last.payload_carried
                || last.waypoint_index != 2
                || !near(last.position_m, DROPOFFS[i], 0.15)
                || !near(last.payload_position_m, cargo, 0.25)
                || !(0.08..=0.12).contains(&last.payload_position_m[2])
            {
                return Err("traffic delivery lacks route, zone or released cargo evidence".into());
            }
        }
        if i == 0 && scenario != Scenario::Clear {
            let waiting = frames
                .iter()
                .find(|f| f.navigation.robots[0].phase == MissionPhase::WaitingObstacle)
                .ok_or("traffic obstacle was not sensed")?;
            let robot = &waiting.navigation.robots[0];
            if robot.effective_velocity != [0.0; 2]
                || robot.stop_reason.as_deref() != Some("Obstacle")
                || !robot
                    .ranges_m
                    .as_ref()
                    .is_some_and(|r| r.iter().flatten().any(|v| *v <= 0.75))
            {
                return Err("traffic obstacle stop lacks lidar evidence".into());
            }
            if blocked {
                if first.step - waiting.step < routes.obstacle_timeout_ms {
                    return Err("traffic blockage preceded wait timeout".into());
                }
            } else {
                let resumed = frames
                    .iter()
                    .find(|f| {
                        f.step > waiting.step && f.navigation.robots[0].effective_velocity[0] > 0.0
                    })
                    .ok_or("traffic obstacle stop never resumed")?;
                let robot = &resumed.navigation.robots[0];
                if resumed.step <= navigation::OBSTACLE_CLEAR_STEP
                    || robot
                        .scan_milliseconds
                        .is_none_or(|t| t < navigation::OBSTACLE_CLEAR_STEP)
                    || robot.stop_reason.is_some()
                    || !robot
                        .ranges_m
                        .as_ref()
                        .is_some_and(|r| r.iter().flatten().all(|v| *v > 1.0))
                {
                    return Err("traffic resumed without fresh lidar clearance".into());
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn analytical(scenario: Scenario) -> Vec<Frame> {
        let mut coordinator = Coordinator::default();
        let mut positions = STARTS;
        let mut phases = [MissionPhase::ToPickup; 2];
        let mut progress_one = 0u64;
        (1..=DURATION_MS)
            .map(|step| {
                let yielded = coordinator.update(step - 1, positions, phases).unwrap();
                if !yielded[1] {
                    progress_one += 1;
                }
                let robots = (0..2)
                    .map(|i| {
                        let t = step - 1;
                        let affected = i == 0 && scenario != Scenario::Clear;
                        let waiting =
                            affected && t >= 1000 && (scenario == Scenario::Permanent || t < 6000);
                        let progress = if i == 1 {
                            progress_one
                        } else if waiting {
                            1000
                        } else if affected && t >= 6000 {
                            t - 5000
                        } else {
                            t
                        };
                        let end = if i == 0 { 11750 } else { 10000 };
                        let phase = if waiting {
                            if t >= 8000 {
                                MissionPhase::Blocked
                            } else {
                                MissionPhase::WaitingObstacle
                            }
                        } else if progress >= end + 100 {
                            MissionPhase::Delivered
                        } else if progress >= end {
                            MissionPhase::Settling
                        } else {
                            MissionPhase::Carrying
                        };
                        let mut p = STARTS[i];
                        p[i] += (progress.min(end) as f64) * 0.0004;
                        let angle = if i == 0 {
                            0.0
                        } else {
                            std::f64::consts::FRAC_PI_2
                        };
                        let waypoint_index = if progress > (if i == 0 { 7500 } else { 5000 }) {
                            2
                        } else {
                            1
                        };
                        let carried = phase != MissionPhase::Delivered;
                        let velocity = if phase == MissionPhase::Carrying && !yielded[i] {
                            [0.4, 0.0]
                        } else {
                            [0.0; 2]
                        };
                        let column = match phase {
                            MissionPhase::Carrying => 1.0,
                            MissionPhase::WaitingObstacle | MissionPhase::Settling => 2.0,
                            MissionPhase::Delivered => 3.0,
                            _ => 4.0,
                        };
                        navigation::RobotFrame {
                            name: format!("robot_{i}"),
                            phase,
                            waypoint_index,
                            target_xy_m: if waypoint_index == 1 {
                                [1.5, 0.0]
                            } else {
                                DROPOFFS[i]
                            },
                            requested_velocity: velocity,
                            effective_velocity: velocity,
                            stop_reason: waiting.then(|| "Obstacle".into()),
                            position_m: p,
                            orientation_xyzw: [0.0, 0.0, (angle / 2.0).sin(), (angle / 2.0).cos()],
                            linear_velocity: [0.0; 3],
                            angular_velocity: [0.0; 3],
                            odometry_xy_yaw: Some([p[0] - STARTS[i][0], p[1] - STARTS[i][1], 0.0]),
                            payload_position_m: [
                                p[0] + 0.55 * angle.cos(),
                                p[1] + 0.55 * angle.sin(),
                                if carried { 0.2 } else { 0.1 },
                            ],
                            payload_orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                            payload_carried: carried,
                            status_position_m: [
                                -1.0 + column * 0.5,
                                if i == 0 { -3.2 } else { 3.2 },
                                0.15,
                            ],
                            scan_milliseconds: Some(step - 1),
                            ranges_m: Some(vec![if waiting { Some(0.7) } else { None }; 9]),
                        }
                    })
                    .collect::<Vec<_>>();
                positions = [robots[0].position_m, robots[1].position_m];
                phases = [robots[0].phase, robots[1].phase];
                let below =
                    scenario == Scenario::Clear || (scenario == Scenario::Temporary && step > 6000);
                Frame {
                    step,
                    reservation: coordinator.owner,
                    occupancy: positions.map(occupied),
                    separation_m: separation(positions),
                    yielded,
                    navigation: navigation::Frame {
                        step,
                        obstacle_position_m: [0.0, 0.0, if below { -2.0 } else { 0.5 }],
                        robots,
                    },
                }
            })
            .collect()
    }
    #[test]
    fn validator_rejects_forged_coordination_geometry_arrivals_and_outcomes() {
        let mut frames = analytical(Scenario::Clear);
        validate(&frames, Scenario::Clear).unwrap();
        let mutations: [fn(&mut Frame); 14] = [
            |f| f.step = 0,
            |f| f.navigation.step = 0,
            |f| f.navigation.robots.clear(),
            |f| f.reservation = Some(1),
            |f| f.yielded = [false; 2],
            |f| f.occupancy = [true; 2],
            |f| f.separation_m = f64::NAN,
            |f| f.separation_m = 0.0,
            |f| f.navigation.obstacle_position_m[2] = 0.5,
            |f| f.navigation.robots[0].position_m[1] = 0.2,
            |f| f.navigation.robots[1].effective_velocity = [0.1, 0.0],
            |f| f.navigation.robots[0].phase = MissionPhase::TimedOut,
            |f| f.navigation.robots[0].waypoint_index = 2,
            |f| f.navigation.robots[0].payload_carried = false,
        ];
        for mutate in mutations {
            let original = frames[200].clone();
            mutate(&mut frames[200]);
            assert!(validate(&frames, Scenario::Clear).is_err());
            frames[200] = original;
        }
        let last = frames.last().unwrap().clone();
        for mutate in [
            (|f: &mut Frame| f.navigation.robots[0].linear_velocity[0] = 0.1) as fn(&mut Frame),
            |f| f.navigation.robots[0].payload_position_m[2] = 0.3,
            |f| f.navigation.robots[0].payload_position_m[0] += 0.3,
        ] {
            mutate(frames.last_mut().unwrap());
            assert!(validate(&frames, Scenario::Clear).is_err());
            *frames.last_mut().unwrap() = last.clone();
        }
        let mut temporary = analytical(Scenario::Temporary);
        validate(&temporary, Scenario::Temporary).unwrap();
        temporary[6000].navigation.robots[0].scan_milliseconds = Some(5999);
        assert!(validate(&temporary, Scenario::Temporary).is_err());
        temporary[6000].navigation.robots[0].scan_milliseconds = Some(6000);
        temporary[1000].navigation.robots[0].ranges_m = Some(vec![None; 9]);
        assert!(validate(&temporary, Scenario::Temporary).is_err());
        let mut permanent = analytical(Scenario::Permanent);
        validate(&permanent, Scenario::Permanent).unwrap();
        permanent.last_mut().unwrap().navigation.robots[0].payload_carried = false;
        assert!(validate(&permanent, Scenario::Permanent).is_err());
        let mut permanent = analytical(Scenario::Permanent);
        for frame in &mut permanent[7000..8000] {
            let r = &mut frame.navigation.robots[0];
            r.phase = MissionPhase::Blocked;
            r.status_position_m = [1.0, -3.2, 0.15];
        }
        assert!(validate(&permanent, Scenario::Permanent).is_err());
    }
    #[test]
    fn reset_restores_reservations_and_sensor_guard_and_overlap_fails() {
        let mut course = Course::new(Scenario::Clear).unwrap();
        let first = course.advance().unwrap();
        assert_eq!(first.reservation, Some(0));
        assert_eq!(first.yielded, [false, true]);
        course.reset().unwrap();
        assert_eq!(course.advance().unwrap(), first);
        // Articulated robots cannot be teleported with set_model_state. Load a
        // separate real-physics fault fixture: the bodies do not intersect, but
        // their measured chassis separation violates the required one meter.
        let original_pose = "<pose>1.5 -2 0.2 0 0 1.5707963267948966</pose>";
        assert_eq!(WORLD.matches(original_pose).count(), 1);
        let close_world = WORLD.replacen(
            original_pose,
            "<pose>-1.5 0.9 0.2 0 0 1.5707963267948966</pose>",
            1,
        );
        let mut course = Course {
            navigation: navigation::Course::from_fixture(
                Scenario::Clear,
                routes(),
                &close_world,
                DURATION_MS,
                [0.0, 0.0],
            )
            .unwrap(),
            coordinator: Coordinator::default(),
        };
        assert!(
            course
                .advance()
                .unwrap_err()
                .to_string()
                .contains("physical separation")
        );
    }
    fn rejects_as(frames: &[Frame], scenario: Scenario, expected: &str) {
        let actual = validate(frames, scenario).unwrap_err().to_string();
        assert!(
            actual.contains(expected),
            "expected {expected:?}; got {actual:?}"
        );
    }

    #[test]
    fn validator_requires_settling_complete_delivery_and_stable_cargo_location() {
        let original = analytical(Scenario::Clear);
        validate(&original, Scenario::Clear).unwrap();
        let delivered = original
            .iter()
            .position(|f| f.navigation.robots[0].phase == MissionPhase::Delivered)
            .unwrap();
        let mut frames = original.clone();
        let before = &mut frames[delivered - 1].navigation.robots[0];
        assert_eq!(before.phase, MissionPhase::Settling);
        before.phase = MissionPhase::Carrying;
        before.status_position_m = [-0.5, -3.2, 0.15];
        rejects_as(
            &frames,
            Scenario::Clear,
            "physical arrival or terminal continuity",
        );

        let mut frames = original.clone();
        for frame in &mut frames[delivered..] {
            let robot = &mut frame.navigation.robots[0];
            robot.phase = MissionPhase::Settling;
            robot.payload_carried = true;
            robot.status_position_m = [0.0, -3.2, 0.15];
        }
        rejects_as(
            &frames,
            Scenario::Clear,
            "expected terminal outcome missing",
        );

        let mut frames = original;
        // A payload can be perfectly stable and still have landed outside its
        // configured drop zone. Alter the whole terminal interval, not one row.
        for frame in &mut frames[delivered..] {
            frame.navigation.robots[0].payload_position_m[1] += 0.3;
        }
        rejects_as(
            &frames,
            Scenario::Clear,
            "delivery lacks route, zone or released cargo evidence",
        );
    }

    #[test]
    fn validator_requires_observed_wait_duration_and_actual_fresh_clearance_resume() {
        let original = analytical(Scenario::Permanent);
        validate(&original, Scenario::Permanent).unwrap();
        let mut frames = original.clone();
        for frame in &mut frames {
            let r = &mut frame.navigation.robots[0];
            if r.phase == MissionPhase::WaitingObstacle {
                r.phase = MissionPhase::Carrying;
                r.status_position_m = [-0.5, -3.2, 0.15];
            }
        }
        rejects_as(&frames, Scenario::Permanent, "obstacle was not sensed");
        let mut frames = original;
        // Keep the actual terminal time but move the first recorded wait later;
        // a blocked label must not bypass the required complete wait interval.
        for frame in &mut frames[1000..2000] {
            let r = &mut frame.navigation.robots[0];
            assert_eq!(r.phase, MissionPhase::WaitingObstacle);
            r.phase = MissionPhase::Carrying;
            r.status_position_m = [-0.5, -3.2, 0.15];
        }
        rejects_as(
            &frames,
            Scenario::Permanent,
            "blockage preceded wait timeout",
        );

        let original = analytical(Scenario::Temporary);
        validate(&original, Scenario::Temporary).unwrap();
        let mut frames = original.clone();
        for frame in &mut frames[1000..] {
            let r = &mut frame.navigation.robots[0];
            r.requested_velocity = [0.0; 2];
            r.effective_velocity = [0.0; 2];
        }
        rejects_as(&frames, Scenario::Temporary, "obstacle stop never resumed");
        let mut frames = original;
        let resumed = &mut frames[6000].navigation.robots[0];
        assert_eq!(resumed.scan_milliseconds, Some(6000));
        assert!(resumed.effective_velocity[0] > 0.0);
        resumed.ranges_m = Some(vec![Some(0.9); 9]);
        rejects_as(
            &frames,
            Scenario::Temporary,
            "resumed without fresh lidar clearance",
        );
    }

    #[test]
    fn validator_replays_reservation_timeout_instead_of_accepting_endless_holds() {
        let first = analytical(Scenario::Clear).remove(0);
        let frames = (1..=DURATION_MS)
            .map(|step| {
                let mut frame = first.clone();
                frame.step = step;
                frame.navigation.step = step;
                for robot in &mut frame.navigation.robots {
                    robot.requested_velocity = [0.0; 2];
                    robot.effective_velocity = [0.0; 2];
                    robot.scan_milliseconds = Some(step - 1);
                }
                frame
            })
            .collect::<Vec<_>>();
        rejects_as(
            &frames,
            Scenario::Clear,
            "reservation wait exceeded bounded timeout",
        );
    }

    #[test]
    #[allow(deprecated)]
    fn course_propagates_missing_scene_state_and_unowned_zone_errors() {
        let mut missing = Course::new(Scenario::Clear).unwrap();
        missing.navigation.simulation =
            Simulation::new(std::time::Duration::from_millis(1)).unwrap();
        assert!(
            missing
                .advance()
                .unwrap_err()
                .to_string()
                .contains("identity missing")
        );
        assert!(missing.reset().is_err());

        let mut missing_velocity = Course::new(Scenario::Clear).unwrap();
        let carrier = missing_velocity
            .simulation()
            .world()
            .iter_entities()
            .find(|e| {
                e.get::<gz_sim_scene::Name>()
                    .is_some_and(|n| n.0 == "default::robot_0::base_link")
            })
            .map(|e| e.id())
            .unwrap();
        missing_velocity
            .navigation
            .simulation
            .world_mut()
            .entity_mut(carrier)
            .remove::<gz_sim_scene::Velocity>();
        assert!(
            missing_velocity
                .advance()
                .unwrap_err()
                .to_string()
                .contains("velocity missing")
        );
        assert_eq!(
            missing_velocity.simulation().elapsed(),
            std::time::Duration::ZERO
        );

        let initial = "<pose>1.5 -2 0.2 0 0 1.5707963267948966</pose>";
        assert_eq!(WORLD.matches(initial).count(), 1);
        let unowned_world =
            WORLD.replacen(initial, "<pose>1.5 0 0.2 0 0 1.5707963267948966</pose>", 1);
        let mut unowned = Course {
            navigation: navigation::Course::from_fixture(
                Scenario::Clear,
                routes(),
                &unowned_world,
                DURATION_MS,
                [0.0, 0.0],
            )
            .unwrap(),
            coordinator: Coordinator::default(),
        };
        assert!(
            unowned
                .advance()
                .unwrap_err()
                .to_string()
                .contains("occupied without reservation")
        );
        assert_eq!(unowned.simulation().elapsed(), std::time::Duration::ZERO);
    }

    #[test]
    fn exclusive_priority_release_and_bounded_failure() {
        let mut c = Coordinator::default();
        assert_eq!(
            c.update(0, STARTS, [MissionPhase::Carrying; 2]).unwrap(),
            [false, true]
        );
        assert_eq!(c.owner, Some(0));
        let mut p = STARTS;
        p[0] = [1.5, 0.0, 0.2];
        assert_eq!(
            c.update(100, p, [MissionPhase::Blocked, MissionPhase::Carrying])
                .unwrap(),
            [false, true]
        );
        assert!(
            c.update(
                MAX_YIELD_MS,
                p,
                [MissionPhase::Blocked, MissionPhase::Carrying]
            )
            .is_err()
        );
        p[0][0] = 2.6;
        assert_eq!(
            c.update(MAX_YIELD_MS, p, [MissionPhase::Carrying; 2])
                .unwrap(),
            [false, false]
        );
        assert_eq!(c.owner, Some(1));
        p[1][1] = 1.1;
        c.update(MAX_YIELD_MS + 1, p, [MissionPhase::Carrying; 2])
            .unwrap();
        assert_eq!(c.owner, None);
        assert!(c.passed.iter().all(|v| *v));
        let mut c = Coordinator::default();
        c.update(0, STARTS, [MissionPhase::Carrying; 2]).unwrap();
        c.update(
            7000,
            STARTS,
            [MissionPhase::Blocked, MissionPhase::Carrying],
        )
        .unwrap();
        assert_eq!(c.owner, Some(1));
        let mut p = STARTS;
        p[0][0] = f64::NAN;
        assert!(c.update(7001, p, [MissionPhase::Carrying; 2]).is_err());
        let mut c = Coordinator::default();
        p = STARTS;
        p[1] = [1.5, 0.0, 0.2];
        assert!(c.update(0, p, [MissionPhase::Carrying; 2]).is_err());
        assert!(occupied([1.5, 1.05, 0.2]));
        assert!(!occupied([1.5, 1.051, 0.2]));
        assert!(validate(&[], Scenario::Clear).is_err());
    }
}
