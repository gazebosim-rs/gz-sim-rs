// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Two fixed warehouse lanes with sensed stops and kinematic payload carrying.
//!
//! This is a bounded local demonstration, not a route planner or physical lift.
#![allow(deprecated)]
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::wheel_guard::{Scan, StopReason, WheelGuard};
use gz_sim_scene::{DiffDriveSample, LidarSample, Name, Velocity, WorldPose};
use serde::{Deserialize, Serialize};
use std::error::Error;

pub const WORLD: &str = include_str!("../../../examples/warehouse.sdf");
pub const BLOCKED_WORLD: &str = include_str!("../../../examples/warehouse_blocked.sdf");
pub const ROBOTS: usize = 2;
pub const DESTINATION_X: f64 = 1.2;
pub type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MissionPhase {
    Pickup,
    Carrying,
    Settling,
    Delivered,
    Blocked,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotFrame {
    pub name: String,
    pub phase: MissionPhase,
    pub effective_velocity: [f64; 2],
    pub stop_reason: Option<String>,
    pub position_m: [f64; 3],
    pub orientation_xyzw: [f64; 4],
    pub linear_velocity: [f64; 3],
    pub odometry_xy_yaw: Option<[f64; 3]>,
    pub payload_position_m: [f64; 3],
    pub payload_orientation_xyzw: [f64; 4],
    pub payload_carried: bool,
    pub status_position_m: [f64; 3],
    pub scan_milliseconds: Option<u64>,
    /// Positive infinity (no return) is represented as null; invalid scans fail.
    pub ranges_m: Option<Vec<Option<f64>>>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Frame {
    /// Commands in this frame were applied immediately before this fixed step.
    pub step: u64,
    pub robots: Vec<RobotFrame>,
}

struct Robot {
    model: u64,
    carrier: u64,
    lidar: u64,
    payload: u64,
    marker: u64,
    marker_y: f64,
    phase: MissionPhase,
    settled_steps: u32,
    guard: WheelGuard,
}

pub struct Course {
    pub simulation: Simulation,
    robots: Vec<Robot>,
}

fn identity(simulation: &Simulation, name: &str) -> Result<u64> {
    simulation
        .world()
        .iter_entities()
        .find(|entity| entity.get::<Name>().is_some_and(|n| n.0 == name))
        .and_then(|entity| entity.get::<EntityId>().map(EntityId::get))
        .ok_or_else(|| format!("warehouse entity missing: {name}").into())
}

fn entity(simulation: &Simulation, id: u64) -> Result<bevy_ecs::entity::Entity> {
    entity_by_id(simulation.world(), id)
        .ok_or_else(|| format!("warehouse identity missing: {id}").into())
}

fn pose(simulation: &Simulation, id: u64) -> Result<WorldPose> {
    simulation
        .world()
        .get::<WorldPose>(entity(simulation, id)?)
        .copied()
        .ok_or_else(|| "warehouse pose missing".into())
}

impl Course {
    pub fn new(xml: &str) -> Result<Self> {
        let simulation = gz_sim_scene::load_world_with_sdf_step(
            xml,
            "warehouse.sdf",
            "default",
            &sdformat::NoResources,
            gz_sim_scene::PhysicsEngine::MultiFidelity,
        )?;
        if simulation.step_duration() != std::time::Duration::from_millis(1) {
            return Err("warehouse fixture requires a one-millisecond timestep".into());
        }
        let mut robots = Vec::with_capacity(ROBOTS);
        for index in 0..ROBOTS {
            let model = format!("default::robot_{index}");
            robots.push(Robot {
                model: identity(&simulation, &model)?,
                carrier: identity(&simulation, &format!("{model}::base_link"))?,
                lidar: identity(&simulation, &format!("{model}::base_link::lidar"))?,
                payload: identity(&simulation, &format!("default::payload_{index}"))?,
                marker: identity(&simulation, &format!("default::status_{index}"))?,
                marker_y: if index == 0 { -3.2 } else { 3.2 },
                phase: MissionPhase::Pickup,
                settled_steps: 0,
                guard: WheelGuard::default(),
            });
        }
        let mut course = Self { simulation, robots };
        course.subscribe_lidars()?;
        Ok(course)
    }

    fn subscribe_lidars(&mut self) -> Result<()> {
        let sensors = self
            .robots
            .iter()
            .map(|robot| entity(&self.simulation, robot.lidar))
            .collect::<Result<Vec<_>>>()?;
        gz_sim_scene::set_lidar_interest(&mut self.simulation, sensors);
        Ok(())
    }

    /// Restore scene state, carries, controller latches and mission progress together.
    pub fn reset(&mut self) -> Result<()> {
        gz_sim_scene::reset_loaded_world(&mut self.simulation, |_| ())?;
        for robot in &mut self.robots {
            robot.phase = MissionPhase::Pickup;
            robot.settled_steps = 0;
            robot.guard.reset();
        }
        self.subscribe_lidars()
    }

    /// Every mission is terminal, including a correctly reported blocked lane.
    pub fn complete(&self) -> bool {
        self.robots
            .iter()
            .all(|robot| matches!(robot.phase, MissionPhase::Delivered | MissionPhase::Blocked))
    }

    /// Apply the requested velocities at one fixed-step boundary. Sensors and
    /// destination stops can only reduce them; terminal missions always command zero.
    /// All input validation precedes mutation. No wall-clock timing enters this path.
    pub fn advance(&mut self, requested: &[[f64; 2]]) -> Result<Frame> {
        if requested.len() != ROBOTS
            || requested.iter().any(|v| {
                !v.iter().all(|value| value.is_finite())
                    || !(0.0..=0.4).contains(&v[0])
                    || v[1].abs() > 0.4
            })
        {
            return Err("warehouse expects two finite forward commands, speed 0..=0.4 and yaw rate -0.4..=0.4".into());
        }
        self.simulation.validate_steps(1)?;
        let now = self.simulation.elapsed();
        let epoch = self.simulation.epoch();
        let mut decisions = Vec::with_capacity(ROBOTS);
        for (robot, requested) in self.robots.iter_mut().zip(requested) {
            let previous_phase = robot.phase;
            if robot.phase == MissionPhase::Pickup {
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
            }
            let robot_entity = entity(&self.simulation, robot.carrier)?;
            let robot_pose = pose(&self.simulation, robot.model)?;
            if robot.phase == MissionPhase::Carrying && robot_pose.translation[0] >= DESTINATION_X {
                robot.phase = MissionPhase::Settling;
            }
            let lidar = entity(&self.simulation, robot.lidar)?;
            let scan = self.simulation.world().get::<LidarSample>(lidar);
            let velocity = if robot.phase == MissionPhase::Carrying {
                *requested
            } else {
                [0.0; 2]
            };
            let decision = robot.guard.command(
                now,
                epoch,
                scan.map(|scan| Scan {
                    time: scan.time,
                    epoch: scan.epoch,
                    ranges: &scan.ranges,
                }),
                velocity,
            );
            if decision.reason == Some(StopReason::InvalidScan) {
                return Err("invalid warehouse lidar scan".into());
            }
            if robot.phase == MissionPhase::Carrying
                && decision.reason == Some(StopReason::Obstacle)
            {
                robot.phase = MissionPhase::Blocked;
            }
            let scan_milliseconds = scan.map(|scan| scan.time.as_millis() as u64);
            let ranges = scan.map(|scan| {
                scan.ranges
                    .iter()
                    .map(|r| r.is_finite().then_some(*r))
                    .collect()
            });
            if robot.phase == MissionPhase::Settling {
                let velocity = self
                    .simulation
                    .world()
                    .get::<Velocity>(robot_entity)
                    .ok_or("warehouse robot velocity missing")?;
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
                    if (robot_pose.translation[0] - DESTINATION_X).abs() > 0.3
                        || (robot_pose.translation[1] - robot.marker_y.signum() * 1.5).abs() > 0.3
                    {
                        return Err("warehouse robot coasted outside its delivery zone".into());
                    }
                    gz_sim_scene::detach_payload(&mut self.simulation, robot.payload)?;
                    robot.phase = MissionPhase::Delivered;
                }
            }
            gz_sim_scene::set_diff_drive_command(
                &mut self.simulation,
                robot.model,
                decision.velocity[0],
                decision.velocity[1],
            )?;
            if robot.phase != previous_phase {
                let phase_index = match robot.phase {
                    MissionPhase::Pickup => 0,
                    MissionPhase::Carrying => 1,
                    MissionPhase::Settling => 2,
                    MissionPhase::Delivered => 3,
                    MissionPhase::Blocked => 4,
                };
                gz_sim_scene::set_model_state(
                    &mut self.simulation,
                    robot.marker,
                    gz_sim_scene::ModelState {
                        translation: [-1.0 + f64::from(phase_index) * 0.5, robot.marker_y, 0.15],
                        rotation: [0.0, 0.0, 0.0, 1.0],
                        linear_velocity: [0.0; 3],
                        angular_velocity: [0.0; 3],
                    },
                )?;
            }
            decisions.push((decision, scan_milliseconds, ranges));
        }
        self.simulation
            .step_exact(1)
            .map_err(|error| crate::with_fault(&self.simulation, error))?;
        let mut frames = Vec::with_capacity(ROBOTS);
        for (index, (robot, (decision, scan_milliseconds, ranges_m))) in
            self.robots.iter().zip(decisions).enumerate()
        {
            let robot_entity = entity(&self.simulation, robot.model)?;
            let robot_pose = pose(&self.simulation, robot.model)?;
            let payload = pose(&self.simulation, robot.payload)?;
            frames.push(RobotFrame {
                name: format!("robot_{index}"),
                phase: robot.phase,
                effective_velocity: decision.velocity,
                stop_reason: decision.reason.map(|r| format!("{r:?}")),
                position_m: robot_pose.translation,
                orientation_xyzw: robot_pose.rotation,
                linear_velocity: self
                    .simulation
                    .world()
                    .get::<Velocity>(entity(&self.simulation, robot.carrier)?)
                    .ok_or("warehouse velocity missing")?
                    .linear,
                odometry_xy_yaw: self
                    .simulation
                    .world()
                    .get::<DiffDriveSample>(robot_entity)
                    .map(|sample| sample.pose),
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
            robots: frames,
        })
    }
}

/// Check physical delivery, sensor braking and post-release settling, not only phase labels.
/// The fixed fixture duration includes at least half a second after the last transition.
pub fn validate(frames: &[Frame], blocked: bool) -> Result<()> {
    let last = frames.last().ok_or("empty warehouse trace")?;
    if frames.len() > 20000
        || frames
            .iter()
            .enumerate()
            .any(|(index, frame)| frame.step != index as u64 + 1 || frame.robots.len() != ROBOTS)
    {
        return Err("warehouse trace is incomplete or has the wrong robot roster".into());
    }
    for index in 0..ROBOTS {
        let final_robot = &last.robots[index];
        let expected_y: f64 = if index == 0 { -1.5 } else { 1.5 };
        if frames.iter().any(|frame| {
            let r = &frame.robots[index];
            r.name != format!("robot_{index}")
                || !r
                    .position_m
                    .iter()
                    .chain(&r.orientation_xyzw)
                    .chain(&r.linear_velocity)
                    .chain(&r.payload_position_m)
                    .chain(&r.payload_orientation_xyzw)
                    .chain(&r.effective_velocity)
                    .chain(&r.status_position_m)
                    .chain(r.odometry_xy_yaw.iter().flatten())
                    .all(|v| v.is_finite())
                || r.ranges_m.is_some() != r.scan_milliseconds.is_some()
                || r.ranges_m.as_ref().is_some_and(|ranges| {
                    ranges.len() != 9 || ranges.iter().flatten().any(|r| !r.is_finite() || *r < 0.0)
                })
                || r.scan_milliseconds.is_some_and(|time| time >= frame.step)
        }) {
            return Err("warehouse trace has invalid state or sensor samples".into());
        }
        let is_blocked = blocked && index == 0;
        let terminal = if is_blocked {
            MissionPhase::Blocked
        } else {
            MissionPhase::Delivered
        };
        let first_terminal = frames
            .iter()
            .find(|frame| frame.robots[index].phase == terminal)
            .ok_or("warehouse mission never reached its expected terminal state")?;
        let prior = frames
            .iter()
            .rev()
            .find(|frame| frame.step + 500 <= last.step)
            .ok_or("warehouse trace lacks a settling interval")?;
        let still = final_robot
            .position_m
            .iter()
            .zip(prior.robots[index].position_m)
            .all(|(a, b)| (a - b).abs() < 0.025)
            && final_robot
                .payload_position_m
                .iter()
                .zip(prior.robots[index].payload_position_m)
                .all(|(a, b)| (a - b).abs() < 0.025);
        if final_robot.phase != terminal
            || first_terminal.step + 500 > last.step
            || !still
            || final_robot.effective_velocity != [0.0; 2]
            || final_robot
                .linear_velocity
                .iter()
                .any(|v| !v.is_finite() || v.abs() > 0.03)
            || !frames
                .iter()
                .any(|frame| frame.robots[index].payload_carried)
            || !frames.iter().any(|frame| {
                frame.robots[index]
                    .ranges_m
                    .as_ref()
                    .is_some_and(|ranges| ranges.len() == 9)
            })
            || final_robot.odometry_xy_yaw.is_none_or(|odom| odom[0] < 0.2)
        {
            return Err(
                "warehouse mission lacks valid motion, sensing or stable terminal state".into(),
            );
        }
        if is_blocked {
            if !final_robot.payload_carried
                || final_robot.stop_reason.as_deref() != Some("Obstacle")
                || frames.iter().any(|frame| {
                    let robot = &frame.robots[index];
                    // The payload's bounding sphere remains conservative under rotation.
                    robot.position_m[0] + 0.4 >= 1.55
                        || robot.payload_position_m[0] + 0.1 * 3.0_f64.sqrt() >= 1.55
                })
                || final_robot.status_position_m != [1.0, -3.2, 0.15]
            {
                return Err(
                    "blocked warehouse lane failed its stop/clearance/carry criteria".into(),
                );
            }
        } else if final_robot.payload_carried
            || (final_robot.position_m[0] - DESTINATION_X).abs() > 0.3
            || (final_robot.position_m[1] - expected_y).abs() > 0.3
            || (final_robot.payload_position_m[0] - (DESTINATION_X + 0.55)).abs() > 0.35
            || (final_robot.payload_position_m[1] - expected_y).abs() > 0.3
            || (final_robot.payload_position_m[2] - 0.1).abs() > 0.05
            || final_robot.status_position_m != [0.5, expected_y.signum() * 3.2, 0.15]
        {
            return Err("warehouse payload was not released inside its delivery zone".into());
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn input_validation_is_atomic_and_reset_restores_carry_and_marker() {
        bevy_tasks::ComputeTaskPool::get_or_init(|| {
            bevy_tasks::TaskPoolBuilder::new().num_threads(1).build()
        });
        let mut course = Course::new(WORLD).unwrap();
        assert!(!course.complete());
        for commands in [
            vec![],
            vec![[0.3, 0.0]],
            vec![[f64::NAN, 0.0]; 2],
            vec![[0.41, 0.0]; 2],
            vec![[-0.1, 0.0]; 2],
            vec![[0.3, 0.41]; 2],
        ] {
            assert!(course.advance(&commands).is_err());
            assert_eq!(course.simulation.elapsed(), std::time::Duration::ZERO);
            assert_eq!(course.robots[0].phase, MissionPhase::Pickup);
            assert!(
                gz_sim_scene::payload_carrier(&course.simulation, course.robots[0].payload)
                    .is_none()
            );
        }
        let first = course.advance(&[[0.3, 0.0]; 2]).unwrap();
        assert!(
            first
                .robots
                .iter()
                .all(|r| r.phase == MissionPhase::Carrying
                    && r.payload_carried
                    && r.effective_velocity == [0.0; 2])
        );
        course.reset().unwrap();
        assert_eq!(course.robots[0].phase, MissionPhase::Pickup);
        assert!(
            gz_sim_scene::payload_carrier(&course.simulation, course.robots[0].payload).is_none()
        );
        assert_eq!(
            pose(&course.simulation, course.robots[0].marker)
                .unwrap()
                .translation,
            [-1.0, -3.2, 0.15]
        );
        assert_eq!(first, course.advance(&[[0.3, 0.0]; 2]).unwrap());
        assert!(Course::new("not SDF").is_err());
        assert!(
            Course::new(&WORLD.replace("<max_step_size>0.001", "<max_step_size>0.01")).is_err()
        );
        assert!(Course::new(&WORLD.replace("robot_1", "other_robot")).is_err());
        assert!(validate(&[], false).is_err());
        assert!(validate(&[first], false).is_err());
    }
    // A compact admitted trace is a positive control for the validator's rejection
    // tests. The executable integration tests establish actual physical behavior.
    fn admitted_trace(blocked: bool) -> Vec<Frame> {
        (1..=1000)
            .map(|step| Frame {
                step,
                robots: (0..ROBOTS)
                    .map(|index| {
                        let y = if index == 0 { -1.5 } else { 1.5 };
                        let stopped = blocked && index == 0;
                        let terminal = step >= 200;
                        let x = if stopped { 0.5 } else { DESTINATION_X };
                        RobotFrame {
                            name: format!("robot_{index}"),
                            phase: if !terminal {
                                MissionPhase::Carrying
                            } else if stopped {
                                MissionPhase::Blocked
                            } else {
                                MissionPhase::Delivered
                            },
                            effective_velocity: if terminal { [0.0; 2] } else { [0.35, 0.0] },
                            stop_reason: stopped.then(|| "Obstacle".into()),
                            position_m: [x, y, 0.2],
                            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                            linear_velocity: [0.0; 3],
                            odometry_xy_yaw: Some([x, 0.0, 0.0]),
                            payload_position_m: [x + 0.55, y, if stopped { 0.2 } else { 0.1 }],
                            payload_orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                            payload_carried: !terminal || stopped,
                            status_position_m: [
                                if stopped { 1.0 } else { 0.5 },
                                if index == 0 { -3.2 } else { 3.2 },
                                0.15,
                            ],
                            scan_milliseconds: Some(step - 1),
                            ranges_m: Some(vec![None; 9]),
                        }
                    })
                    .collect(),
            })
            .collect()
    }

    #[test]
    fn acceptance_rejects_corrupted_intermediate_states_and_false_delivery() {
        let original = admitted_trace(false);
        validate(&original, false).unwrap();
        let corruptions: [fn(&mut RobotFrame); 13] = [
            |r| r.name = "wrong_robot".into(),
            |r| r.position_m[0] = f64::NAN,
            |r| r.orientation_xyzw[0] = f64::INFINITY,
            |r| r.odometry_xy_yaw = Some([f64::NAN, 0.0, 0.0]),
            |r| r.effective_velocity[0] = f64::NAN,
            |r| r.payload_position_m[0] = f64::NAN,
            |r| r.payload_orientation_xyzw[0] = f64::NAN,
            |r| r.status_position_m[0] = f64::NAN,
            |r| r.ranges_m = Some(vec![Some(1.0); 8]),
            |r| r.ranges_m = Some(vec![Some(-1.0); 9]),
            |r| r.ranges_m = Some(vec![Some(f64::NAN); 9]),
            |r| r.scan_milliseconds = None,
            |r| r.scan_milliseconds = Some(9999),
        ];
        for corrupt in corruptions {
            let mut trace = original.clone();
            corrupt(&mut trace[20].robots[0]);
            assert!(validate(&trace, false).is_err());
        }
        let mut trace = original.clone();
        trace[20].step = 99;
        assert!(validate(&trace, false).is_err());
        let mut trace = original.clone();
        trace[20].robots.pop();
        assert!(validate(&trace, false).is_err());
        let mut trace = original.clone();
        trace.last_mut().unwrap().robots[0].payload_carried = true;
        assert!(validate(&trace, false).is_err());
        let mut trace = original.clone();
        trace.last_mut().unwrap().robots[0].payload_position_m[2] = 0.4;
        assert!(validate(&trace, false).is_err());
        let mut trace = original.clone();
        trace.last_mut().unwrap().robots[0].linear_velocity[0] = 0.1;
        assert!(validate(&trace, false).is_err());
        let mut blocked = admitted_trace(true);
        validate(&blocked, true).unwrap();
        // Chassis clearance alone would pass; cargo crosses the wall boundary.
        blocked[20].robots[0].payload_position_m[0] = 1.5;
        assert!(validate(&blocked, true).is_err());
        let mut blocked = admitted_trace(true);
        blocked.last_mut().unwrap().robots[0].stop_reason = None;
        assert!(validate(&blocked, true).is_err());
        assert!(validate(&original, true).is_err());
    }

    #[test]
    fn decorative_colliders_stay_below_the_ground_and_visible_pads_stay_above() {
        fn values(node: roxmltree::Node<'_, '_>) -> Vec<f64> {
            node.text()
                .unwrap()
                .split_whitespace()
                .map(|v| v.parse().unwrap())
                .collect()
        }
        for xml in [WORLD, BLOCKED_WORLD] {
            let doc = roxmltree::Document::parse(xml).unwrap();
            let mut count = 0;
            for model in doc.descendants().filter(|node| node.has_tag_name("model")) {
                let Some(visual) = model.descendants().find(|node| {
                    node.has_tag_name("visual")
                        && matches!(node.attribute("name"), Some("zone" | "status_pad"))
                }) else {
                    continue;
                };
                count += 1;
                assert_eq!(
                    model
                        .children()
                        .find(|n| n.has_tag_name("static"))
                        .unwrap()
                        .text(),
                    Some("true")
                );
                let model_pose = values(model.children().find(|n| n.has_tag_name("pose")).unwrap());
                assert_eq!(&model_pose[3..], &[0.0; 3]);
                let link = model.children().find(|n| n.has_tag_name("link")).unwrap();
                assert!(!link.children().any(|n| n.has_tag_name("pose")));
                let collisions: Vec<_> = link
                    .children()
                    .filter(|n| n.has_tag_name("collision"))
                    .collect();
                assert_eq!(collisions.len(), 1);
                let collision = collisions[0];
                assert_eq!(collision.attribute("name"), Some("buried_display_anchor"));
                let collision_pose = values(
                    collision
                        .children()
                        .find(|n| n.has_tag_name("pose"))
                        .unwrap(),
                );
                assert_eq!(&collision_pose[3..], &[0.0; 3]);
                let size = values(
                    collision
                        .descendants()
                        .find(|n| n.has_tag_name("size"))
                        .unwrap(),
                );
                assert_eq!(size.len(), 3);
                assert!(size.iter().all(|value| *value > 0.0 && value.is_finite()));
                // The existing ground spans z=-0.2..0. No display collider can
                // contact a robot/cargo above it or reach the horizontal lidars.
                assert!(model_pose[2] + collision_pose[2] + size[2] / 2.0 < -0.2);
                assert!(!visual.children().any(|n| n.has_tag_name("pose")));
                let visual_size = values(
                    visual
                        .descendants()
                        .find(|n| n.has_tag_name("size"))
                        .unwrap(),
                );
                assert!(model_pose[2] - visual_size[2] / 2.0 >= 0.0);
            }
            assert_eq!(count, 12, "two delivery pads and ten mission-state pads");
        }
    }
}
