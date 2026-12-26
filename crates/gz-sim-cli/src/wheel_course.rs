// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Fixed, reproducible wheel-course demonstration using the existing local Rapier-backed mixed-joint and sensor APIs.
#![allow(deprecated)]
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::wheel_guard::{Scan, StopReason, WheelGuard};
use gz_sim_scene::{DiffDriveSample, LidarSample, Name, WorldPose};
use serde::Serialize;
use std::{error::Error, time::Duration};

pub const WORLD: &str = include_str!("../../../examples/wheel_course.sdf");
pub type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Observation {
    pub milliseconds: u64,
    pub scan_milliseconds: Option<u64>,
    /// Null denotes positive infinity (no return), never a missing scan.
    pub ranges_m: Option<Vec<Option<f64>>>,
    pub commanded_velocity: [f64; 2],
    pub stop_reason: Option<String>,
    pub position_m: [f64; 3],
    pub orientation_xyzw: [f64; 4],
    pub odometry_xy_yaw: Option<[f64; 3]>,
    pub encoder_velocity: Option<[f64; 2]>,
}

/// One fixed-step owner. Reset restores both the loaded world and the controller latch.
pub struct Course {
    pub simulation: Simulation,
    guard: WheelGuard,
    model: u64,
    robot: bevy_ecs::entity::Entity,
    lidar: bevy_ecs::entity::Entity,
    lidar_id: u64,
}
impl Course {
    pub fn new(xml: &str) -> Result<Self> {
        let mut simulation = gz_sim_scene::load_world_with_sdf_step(
            xml,
            "wheel_course.sdf",
            "default",
            &sdformat::NoResources,
            gz_sim_scene::PhysicsEngine::MultiFidelity,
        )?;
        let robot = simulation
            .world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::robot"))
            .ok_or("robot missing")?
            .id();
        let model = simulation
            .world()
            .get::<EntityId>(robot)
            .ok_or("robot identity missing")?
            .get();
        let lidar = simulation
            .world()
            .iter_entities()
            .find(|e| {
                e.get::<Name>()
                    .is_some_and(|n| n.0 == "default::robot::base_link::lidar")
            })
            .ok_or("lidar missing")?
            .id();
        let lidar_id = simulation
            .world()
            .get::<EntityId>(lidar)
            .ok_or("lidar identity missing")?
            .get();
        gz_sim_scene::set_lidar_interest(&mut simulation, [lidar]);
        Ok(Self {
            simulation,
            guard: WheelGuard::default(),
            model,
            robot,
            lidar,
            lidar_id,
        })
    }

    pub fn reset(&mut self) -> Result<()> {
        gz_sim_scene::reset_loaded_world(&mut self.simulation, |_| ())?;
        // Loaded reset recreates ECS entities while preserving public EntityId values.
        let robot = entity_by_id(self.simulation.world(), self.model)
            .ok_or("restored robot identity missing")?;
        let lidar = entity_by_id(self.simulation.world(), self.lidar_id)
            .ok_or("restored lidar identity missing")?;
        self.robot = robot;
        self.lidar = lidar;
        self.guard.reset();
        gz_sim_scene::set_lidar_interest(&mut self.simulation, [self.lidar]);
        Ok(())
    }

    /// A brief left turn followed by straight travel, always subordinate to lidar braking.
    pub fn advance(&mut self) -> Result<Observation> {
        let now = self.simulation.elapsed();
        let epoch = self.simulation.epoch();
        let requested = if now < Duration::from_secs(1) {
            [0.4, 0.15]
        } else {
            [0.4, 0.0]
        };
        let sample = self.simulation.world().get::<LidarSample>(self.lidar);
        let decision = self.guard.command(
            now,
            epoch,
            sample.map(|s| Scan {
                time: s.time,
                epoch: s.epoch,
                ranges: &s.ranges,
            }),
            requested,
        );
        if decision.reason == Some(StopReason::InvalidScan) {
            return Err("invalid lidar return cannot be recorded as a no-return ray".into());
        }
        let scan_milliseconds = sample.map(|s| s.time.as_millis() as u64);
        let ranges_m = sample.map(|s| {
            s.ranges
                .iter()
                .map(|v| v.is_finite().then_some(*v))
                .collect()
        });
        gz_sim_scene::set_diff_drive_command(
            &mut self.simulation,
            self.model,
            decision.velocity[0],
            decision.velocity[1],
        )?;
        self.simulation
            .step_exact(1)
            .map_err(|error| crate::with_fault(&self.simulation, error))?;
        let pose = self
            .simulation
            .world()
            .get::<WorldPose>(self.robot)
            .ok_or("robot pose missing")?;
        let odom = self.simulation.world().get::<DiffDriveSample>(self.robot);
        Ok(Observation {
            milliseconds: self.simulation.elapsed().as_millis() as u64,
            scan_milliseconds,
            ranges_m,
            commanded_velocity: decision.velocity,
            stop_reason: decision.reason.map(|reason| format!("{reason:?}")),
            position_m: pose.translation,
            orientation_xyzw: pose.rotation,
            odometry_xy_yaw: odom.map(|s| s.pose),
            encoder_velocity: odom.map(|s| s.twist),
        })
    }
}

/// Reject a trace that did not drive, turn, brake before contact, and settle.
pub fn validate(observations: &[Observation], obstacle_front: f64) -> Result<u64> {
    let first = observations.first().ok_or("empty course trace")?;
    let last = observations.last().ok_or("empty course trace")?;
    let stop = observations
        .iter()
        .find(|s| s.stop_reason.as_deref() == Some("Obstacle"))
        .ok_or("course did not stop using lidar")?;
    let halfway = observations
        .iter()
        .rev()
        .find(|s| {
            s.milliseconds
                .checked_add(500)
                .is_some_and(|time| time <= last.milliseconds)
        })
        .ok_or("course lacks settling interval")?;
    let finite = |sample: &Observation| {
        sample
            .position_m
            .into_iter()
            .chain(sample.orientation_xyzw)
            .chain(sample.commanded_velocity)
            .chain(sample.odometry_xy_yaw.into_iter().flatten())
            .chain(sample.encoder_velocity.into_iter().flatten())
            .all(f64::is_finite)
            && sample
                .ranges_m
                .as_ref()
                .is_none_or(|ranges| ranges.iter().flatten().all(|r| r.is_finite() && *r >= 0.0))
    };
    let [qx, qy, qz, qw] = last.orientation_xyzw;
    let world_yaw = (2.0 * (qw * qz + qx * qy)).atan2(1.0 - 2.0 * (qy * qy + qz * qz));
    if !obstacle_front.is_finite()
        || !observations.iter().all(finite)
        || world_yaw.abs() < 0.03
        || last.position_m[0] - first.position_m[0] < 0.3
        || observations
            .iter()
            .any(|s| s.position_m[0] + 0.4 >= obstacle_front)
        || (last.position_m[0] - halfway.position_m[0]).abs() > 0.025
        || (last.position_m[1] - halfway.position_m[1]).abs() > 0.025
        || stop
            .milliseconds
            .checked_add(500)
            .is_none_or(|time| time > last.milliseconds)
        || (last.position_m[2] - first.position_m[2]).abs() > 0.05
        || last.orientation_xyzw[0].abs() > 0.15
        || last.orientation_xyzw[1].abs() > 0.15
        || last.commanded_velocity != [0.0; 2]
        || last
            .odometry_xy_yaw
            .is_none_or(|o| o[0] < 0.3 || o[2].abs() < 0.03)
    {
        return Err(
            "course failed motion, turning, clearance, odometry or braking criteria".into(),
        );
    }
    Ok(stop.milliseconds)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn valid_trace() -> Vec<Observation> {
        [1, 1000, 7000, 8000]
            .into_iter()
            .map(|milliseconds| Observation {
                milliseconds,
                scan_milliseconds: Some(milliseconds.saturating_sub(1)),
                ranges_m: Some(vec![Some(0.7)]),
                commanded_velocity: if milliseconds == 1 {
                    [0.4, 0.15]
                } else {
                    [0.0; 2]
                },
                stop_reason: (milliseconds != 1).then(|| "Obstacle".into()),
                position_m: [if milliseconds == 1 { 0.0 } else { 1.0 }, 0.1, 0.2],
                orientation_xyzw: [0.0, 0.0, 0.05_f64.sin(), 0.05_f64.cos()],
                odometry_xy_yaw: Some([1.0, 0.1, 0.1]),
                encoder_velocity: Some([0.0; 2]),
            })
            .collect()
    }
    #[test]
    fn validator_refuses_nonfinite_intermediate_states_and_unturned_body() {
        let baseline = valid_trace();
        assert_eq!(validate(&baseline, 2.65).unwrap(), 1000);
        for field in 0..5 {
            let mut bad = baseline.clone();
            match field {
                0 => bad[1].position_m[0] = f64::NAN,
                1 => bad[1].orientation_xyzw[0] = f64::INFINITY,
                2 => bad[1].odometry_xy_yaw.as_mut().unwrap()[0] = f64::NAN,
                3 => bad[1].encoder_velocity.as_mut().unwrap()[0] = f64::INFINITY,
                _ => bad[1].ranges_m.as_mut().unwrap()[0] = Some(f64::NEG_INFINITY),
            }
            assert!(validate(&bad, 2.65).is_err());
        }
        let mut slipping = baseline.clone();
        slipping.last_mut().unwrap().orientation_xyzw = [0.0, 0.0, 0.0, 1.0];
        assert!(validate(&slipping, 2.65).is_err());
        assert!(validate(&baseline, f64::NAN).is_err());
        assert!(validate(&[], 2.65).is_err());
        let mut no_stop = baseline.clone();
        for sample in &mut no_stop {
            sample.stop_reason = None;
        }
        assert!(validate(&no_stop, 2.65).is_err());
        assert!(validate(&baseline[1..2], 2.65).is_err());
        let mut collision = baseline;
        collision[1].position_m[0] = 2.5;
        assert!(validate(&collision, 2.65).is_err());
    }
    #[test]
    fn reset_rebinds_recreated_entities_and_rearms_lidar() {
        bevy_tasks::ComputeTaskPool::get_or_init(|| {
            bevy_tasks::TaskPoolBuilder::new().num_threads(1).build()
        });
        let mut course = Course::new(WORLD).unwrap();
        let old_robot = course.robot;
        let old_lidar = course.lidar;
        let original_model_id = course.model;
        let original_lidar_id = course.lidar_id;
        let before = (0..60)
            .map(|_| course.advance().unwrap())
            .collect::<Vec<_>>();
        assert!(before.last().unwrap().scan_milliseconds.is_some());
        course.reset().unwrap();
        assert_ne!(course.robot, old_robot);
        assert_ne!(course.lidar, old_lidar);
        assert!(
            course
                .simulation
                .world()
                .get::<WorldPose>(old_robot)
                .is_none()
        );
        assert!(
            course
                .simulation
                .world()
                .get::<LidarSample>(old_lidar)
                .is_none()
        );
        assert_eq!(
            entity_by_id(course.simulation.world(), original_model_id),
            Some(course.robot)
        );
        assert_eq!(
            entity_by_id(course.simulation.world(), original_lidar_id),
            Some(course.lidar)
        );
        assert!(
            course
                .simulation
                .world()
                .get::<LidarSample>(course.lidar)
                .is_none()
        );
        let repeated = (0..60)
            .map(|_| course.advance().unwrap())
            .collect::<Vec<_>>();
        assert_eq!(before, repeated);
    }

    #[test]
    fn invalid_sensor_data_is_not_recorded_as_no_return() {
        let mut course = Course::new(WORLD).unwrap();
        course
            .simulation
            .world_mut()
            .entity_mut(course.lidar)
            .insert(LidarSample {
                time: Duration::ZERO,
                epoch: 0,
                ranges: vec![f64::NAN],
                intensities: vec![0.0],
                world_pose: WorldPose {
                    translation: [0.0; 3],
                    rotation: [0.0, 0.0, 0.0, 1.0],
                },
            });
        assert!(course.advance().is_err());
        assert_eq!(course.simulation.elapsed(), Duration::ZERO);
    }
    #[test]
    fn course_rejects_malformed_or_missing_robot_inputs() {
        assert!(Course::new("not XML").is_err());
        assert!(Course::new("<sdf version='1.12'><world name='default'/></sdf>").is_err());
        assert!(Course::new(&WORLD.replace("name=\"lidar\"", "name=\"other_lidar\"")).is_err());
    }
}
