// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Two runs of one world, a robot that drives away from a scanner: one has
//! faults, the other shows what it would have read without them.
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    DiffDriveSample, FaultError, ImuSample, LidarSample, Name, PhysicsEngine, SensorFault,
    drive_stalled, load_world_with_sdf_step, reset_loaded_world, sensor_fault,
    set_diff_drive_command, set_drive_stalled, set_sensor_fault,
};
use sdformat::NoResources;
use std::time::Duration;

const NOISE: &str = "<noise type='gaussian'><mean>0</mean><stddev>0.01</stddev></noise>";
const LASER: &str = "default::scanner::body::laser";
const IMU: &str = "default::robot::base_link::imu";

fn load() -> Simulation {
    let scanner = format!(
        "<model name='scanner'><static>true</static><pose>-2 0 0.2 0 0 0</pose><link name='body'>\
         <sensor name='laser' type='lidar'><update_rate>100</update_rate><topic>/scan</topic><lidar>\
         <scan><horizontal><samples>3</samples><resolution>1</resolution><min_angle>-1</min_angle>\
         <max_angle>1</max_angle></horizontal></scan>\
         <range><min>0.1</min><max>10</max><resolution>0.01</resolution></range>{}</lidar></sensor>\
         <collision name='c'><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision>\
         </link></model>",
        "<noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>"
    );
    let imu = format!(
        "<sensor name='imu' type='imu'><update_rate>100</update_rate><topic>/imu</topic><imu>\
         <angular_velocity><z>{NOISE}</z></angular_velocity></imu></sensor></link>\
         <link name=\"left_wheel\">"
    );
    let xml = include_str!("../../../examples/m8_diff_drive.sdf")
        .replacen("</world>", &format!("{scanner}</world>"), 1)
        .replacen("</link>\n    <link name=\"left_wheel\">", &imu, 1);
    let engine = PhysicsEngine::Rapier;
    let mut sim =
        load_world_with_sdf_step(&xml, "faults.sdf", "default", &NoResources, engine).unwrap();
    let robot = id(&sim, "default::robot");
    set_diff_drive_command(&mut sim, robot, 0.5, 0.0).unwrap();
    sim
}

fn id(sim: &Simulation, name: &str) -> u64 {
    let mut entities = sim.world().iter_entities();
    let named = entities.find(|e| e.get::<Name>().is_some_and(|n| n.0 == name));
    let named = named.unwrap_or_else(|| panic!("no {name}"));
    named.get::<EntityId>().unwrap().get()
}

fn scan(sim: &Simulation) -> Option<(Duration, f64)> {
    let laser = entity_by_id(sim.world(), id(sim, LASER)).unwrap();
    let sample = sim.world().get::<LidarSample>(laser)?;
    assert_eq!(sample.ranges[0], f64::INFINITY);
    Some((sample.time, sample.ranges[1]))
}

fn imu(sim: &Simulation) -> Option<(Duration, [f64; 3], [f64; 3])> {
    let imu = entity_by_id(sim.world(), id(sim, IMU)).unwrap();
    let sample = sim.world().get::<ImuSample>(imu)?;
    let reading = sample.reading.as_ref().unwrap();
    Some((
        sample.time,
        reading.angular_velocity,
        reading.specific_force,
    ))
}

fn both(sims: &mut [Simulation; 2], steps: u64) {
    for sim in sims {
        sim.step_exact(steps).unwrap();
    }
}

fn set(sim: &mut Simulation, sensor: &str, fault: Option<SensorFault>) {
    let sensor = id(sim, sensor);
    set_sensor_fault(sim, sensor, fault).unwrap();
    assert_eq!(sensor_fault(sim, sensor), fault);
}

#[test]
fn a_dropped_sensor_is_silent_until_it_is_cleared() {
    let mut sims = [load(), load()];
    both(&mut sims, 100);
    assert!(scan(&sims[0]).is_some() && imu(&sims[0]).is_some());
    set(&mut sims[0], LASER, Some(SensorFault::Drop));
    both(&mut sims, 1);
    assert_eq!(scan(&sims[0]), None);
    // Only the sensor that has the fault.
    assert_eq!(imu(&sims[0]), imu(&sims[1]));
    set(&mut sims[0], IMU, Some(SensorFault::Drop));
    both(&mut sims, 100);
    assert_eq!((scan(&sims[0]), imu(&sims[0])), (None, None));
    for sensor in [LASER, IMU] {
        set(&mut sims[0], sensor, None);
    }
    // As if there had been no fault, noise included.
    both(&mut sims, 10);
    assert!(scan(&sims[0]).is_some());
    assert_eq!(scan(&sims[0]), scan(&sims[1]));
    assert_eq!(imu(&sims[0]), imu(&sims[1]));
}

#[test]
fn a_frozen_sensor_repeats_a_reading_at_new_times() {
    let mut sims = [load(), load()];
    // The scanner has read and the IMU is frozen before it has.
    set(&mut sims[0], IMU, Some(SensorFault::Freeze));
    both(&mut sims, 1000);
    let (_, held) = scan(&sims[0]).unwrap();
    set(&mut sims[0], LASER, Some(SensorFault::Freeze));
    let mut turns = Vec::new();
    for _ in 0..5 {
        both(&mut sims, 100);
        // Setting the same fault again does not thaw it.
        set(&mut sims[0], LASER, Some(SensorFault::Freeze));
        let ((time, range), (now, live)) = (scan(&sims[0]).unwrap(), scan(&sims[1]).unwrap());
        assert_eq!((time, range), (now, held));
        assert!((live - held).abs() > 0.01, "{live} is not a new range");
        turns.push(imu(&sims[0]).unwrap().1);
        assert_eq!(imu(&sims[0]).unwrap().0, imu(&sims[1]).unwrap().0);
        assert_ne!(imu(&sims[1]).unwrap().1, turns[0]);
    }
    assert!(turns.iter().all(|turn| *turn == turns[0]));
}

#[test]
fn an_offset_is_added_once_to_each_reading() {
    let mut sims = [load(), load()];
    set(&mut sims[0], LASER, Some(SensorFault::LidarOffset(0.25)));
    let offset = SensorFault::ImuOffset {
        angular_velocity: [0.0, 0.0, 0.5],
        specific_force: [1.0, 0.0, 0.0],
    };
    set(&mut sims[0], IMU, Some(offset));
    // Between samples, a paused world and at the next ones.
    for steps in [100, 3, 4, 93] {
        both(&mut sims, steps);
        sims[0].set_paused(true);
        sims[0].tick().unwrap();
        let ((_, range), (_, clean)) = (scan(&sims[0]).unwrap(), scan(&sims[1]).unwrap());
        assert_eq!(range, clean + 0.25);
        let ((_, turn, force), (_, turned, forced)) =
            (imu(&sims[0]).unwrap(), imu(&sims[1]).unwrap());
        assert_eq!(turn, [turned[0], turned[1], turned[2] + 0.5]);
        assert_eq!(force, [forced[0] + 1.0, forced[1], forced[2]]);
    }
    // A return stays within the lidar's range.
    set(&mut sims[0], LASER, Some(SensorFault::LidarOffset(-9.0)));
    both(&mut sims, 10);
    assert_eq!(scan(&sims[0]).unwrap().1, 0.1);
}

#[test]
fn a_stalled_drive_stops_and_then_takes_up_its_latest_command() {
    let mut sim = load();
    let robot = id(&sim, "default::robot");
    // From the wheels: the chassis rocks on them.
    let odometry = |sim: &Simulation| {
        let robot = entity_by_id(sim.world(), robot).unwrap();
        sim.world().get::<DiffDriveSample>(robot).unwrap().pose[0]
    };
    sim.step_exact(1000).unwrap();
    set_drive_stalled(&mut sim, robot, true).unwrap();
    assert!(drive_stalled(&sim, robot));
    sim.step_exact(100).unwrap();
    let stopped = odometry(&sim);
    assert!(stopped > 0.4, "{stopped}");
    set_diff_drive_command(&mut sim, robot, -0.5, 0.0).unwrap();
    sim.step_exact(500).unwrap();
    let held = odometry(&sim);
    assert!((held - stopped).abs() < 1e-3, "{held} is not {stopped}");
    set_drive_stalled(&mut sim, robot, false).unwrap();
    assert!(!drive_stalled(&sim, robot));
    sim.step_exact(500).unwrap();
    assert!((odometry(&sim) - (stopped - 0.25)).abs() < 0.02);
}

#[test]
fn a_reset_clears_every_fault() {
    let mut sims = [load(), load()];
    let robot = id(&sims[0], "default::robot");
    sims[0].step_exact(500).unwrap();
    set(&mut sims[0], LASER, Some(SensorFault::Freeze));
    set(&mut sims[0], IMU, Some(SensorFault::Drop));
    set_drive_stalled(&mut sims[0], robot, true).unwrap();
    sims[0].step_exact(500).unwrap();
    for sim in &mut sims {
        reset_loaded_world(sim, |_| ()).unwrap();
        set_diff_drive_command(sim, robot, 0.5, 0.0).unwrap();
    }
    for sensor in [LASER, IMU] {
        assert_eq!(sensor_fault(&sims[0], id(&sims[0], sensor)), None);
    }
    assert!(!drive_stalled(&sims[0], robot));
    both(&mut sims, 1000);
    assert_eq!(scan(&sims[0]), scan(&sims[1]));
    assert_eq!(imu(&sims[0]), imu(&sims[1]));
}

#[test]
fn faults_that_do_not_fit_are_refused() {
    let mut sim = load();
    let [laser, imu, robot] = [LASER, IMU, "default::robot"].map(|name| id(&sim, name));
    let turn = |z| SensorFault::ImuOffset {
        angular_velocity: [0.0, 0.0, z],
        specific_force: [0.0; 3],
    };
    for (sensor, fault, error) in [
        (robot, SensorFault::Drop, FaultError::NoSensor),
        (9999, SensorFault::Drop, FaultError::NoSensor),
        (imu, SensorFault::LidarOffset(1.0), FaultError::WrongSensor),
        (laser, turn(1.0), FaultError::WrongSensor),
        (
            laser,
            SensorFault::LidarOffset(f64::NAN),
            FaultError::InvalidOffset,
        ),
        (imu, turn(f64::INFINITY), FaultError::InvalidOffset),
    ] {
        assert_eq!(set_sensor_fault(&mut sim, sensor, Some(fault)), Err(error));
        assert_eq!(sensor_fault(&sim, sensor), None);
    }
    assert_eq!(
        set_drive_stalled(&mut sim, laser, true),
        Err(FaultError::NoDrive)
    );
    assert!(!drive_stalled(&sim, laser));
}

/// What a system of an embedder reads on the way out of a step.
#[derive(bevy_ecs::prelude::Resource, Default)]
struct Seen(Option<f64>);

fn look(lidars: bevy_ecs::prelude::Query<&LidarSample>, mut seen: bevy_ecs::prelude::ResMut<Seen>) {
    seen.0 = lidars.iter().next().map(|sample| sample.ranges[1]);
}

#[test]
fn publish_systems_see_only_the_faulty_reading() {
    for before in [true, false] {
        let mut sims = [load(), load()];
        sims[0].world_mut().init_resource::<Seen>();
        if before {
            sims[0].add_systems(gz_sim_core::Phase::Publish, look);
        }
        set(&mut sims[0], LASER, Some(SensorFault::LidarOffset(0.25)));
        if !before {
            sims[0].add_systems(gz_sim_core::Phase::Publish, look);
        }
        both(&mut sims, 10);
        let clean = scan(&sims[1]).unwrap().1;
        assert_eq!(sims[0].world().resource::<Seen>().0, Some(clean + 0.25));
        set(&mut sims[0], LASER, Some(SensorFault::Drop));
        both(&mut sims, 10);
        assert_eq!(sims[0].world().resource::<Seen>().0, None);
    }
}

#[test]
fn a_cleared_fault_leaves_nothing_for_a_freeze_to_hold() {
    for clear in [true, false] {
        let mut sims = [load(), load()];
        set(&mut sims[0], LASER, Some(SensorFault::LidarOffset(0.25)));
        let turn = SensorFault::ImuOffset {
            angular_velocity: [0.0, 0.0, 0.5],
            specific_force: [0.0; 3],
        };
        set(&mut sims[0], IMU, Some(turn));
        both(&mut sims, 103);
        assert_ne!(scan(&sims[0]), scan(&sims[1]));
        if clear {
            for sensor in [LASER, IMU] {
                set(&mut sims[0], sensor, None);
            }
            assert_eq!(scan(&sims[0]), scan(&sims[1]));
            assert_eq!(imu(&sims[0]), imu(&sims[1]));
        }
        let (held, turned) = (scan(&sims[1]).unwrap().1, imu(&sims[1]).unwrap().1);
        for sensor in [LASER, IMU] {
            set(&mut sims[0], sensor, Some(SensorFault::Freeze));
        }
        both(&mut sims, 500);
        assert_eq!(scan(&sims[0]).unwrap().1, held);
        assert_eq!(imu(&sims[0]).unwrap().1, turned);
    }
}
