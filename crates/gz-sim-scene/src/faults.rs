// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Hardware faults set while a world runs: a sensor that falls silent, repeats
//! itself or reads wrong, and a drive that stops turning. Each acts from the
//! next step until it is cleared. `reset_loaded_world` replaces the entities that
//! hold faults, which clears them.
use super::*;
use gz_sim_core::entity_by_id;

/// What is wrong with a lidar or an IMU. Its sampling and noise go on
/// underneath, so clearing a fault gives the readings of a run without one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SensorFault {
    /// No readings.
    Drop,
    /// The latest reading again at each new sample time, or the next one if there is none.
    Freeze,
    /// Metres added to each return of a lidar, within its range.
    LidarOffset(f64),
    /// Added to the readings of an IMU, in its frame.
    ImuOffset {
        /// rad/s.
        angular_velocity: [f64; 3],
        /// m/s².
        specific_force: [f64; 3],
    },
}

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum FaultError {
    #[error("no lidar or IMU has this id")]
    NoSensor,
    #[error("the fault does not apply to this sensor")]
    WrongSensor,
    #[error("a fault's offset must be finite")]
    InvalidOffset,
    #[error("model has no differential drive")]
    NoDrive,
}

#[derive(Clone)]
enum Reading {
    /// Ranges and intensities.
    Lidar(Vec<f64>, Vec<f64>),
    Imu(Result<gz_sensors::ImuReading, gz_sensors::InvalidImuInput>),
}

#[derive(Component)]
struct Faulty {
    fault: SensorFault,
    /// What a frozen sensor repeats.
    held: Option<Reading>,
}

/// On a model whose drive wheels hold still.
#[derive(Component)]
pub(super) struct Stalled;

#[derive(Resource)]
struct Installed;

/// Give the lidar or IMU with public id `sensor` a fault, in place of any it
/// has, or clear it with `None`.
pub fn set_sensor_fault(
    sim: &mut Simulation,
    sensor: u64,
    fault: Option<SensorFault>,
) -> Result<(), FaultError> {
    let entity = entity_by_id(sim.world(), sensor).ok_or(FaultError::NoSensor)?;
    let row = sim.world().entity(entity);
    let lidar = row.contains::<LidarPublication>();
    if !lidar && !row.contains::<ImuPublication>() {
        return Err(FaultError::NoSensor);
    }
    let finite = |values: &[f64]| values.iter().all(|value| value.is_finite());
    let (fits, valid) = match fault {
        Some(SensorFault::LidarOffset(offset)) => (lidar, offset.is_finite()),
        Some(SensorFault::ImuOffset {
            angular_velocity,
            specific_force,
        }) => (!lidar, finite(&angular_velocity) && finite(&specific_force)),
        Some(SensorFault::Drop | SensorFault::Freeze) | None => (true, true),
    };
    if !fits {
        return Err(FaultError::WrongSensor);
    }
    if !valid {
        return Err(FaultError::InvalidOffset);
    }
    let Some(fault) = fault else {
        sim.world_mut().entity_mut(entity).remove::<Faulty>();
        return Ok(());
    };
    let held = match fault {
        SensorFault::Freeze => match row.get::<Faulty>() {
            // Frozen already: what it repeats stays.
            Some(faulty) if faulty.fault == fault => faulty.held.clone(),
            _ => row
                .get::<LidarSample>()
                .map(|s| Reading::Lidar(s.ranges.clone(), s.intensities.clone()))
                .or_else(|| row.get::<ImuSample>().map(|s| Reading::Imu(s.reading))),
        },
        _ => None,
    };
    install(sim);
    let mut entity = sim.world_mut().entity_mut(entity);
    entity.insert(Faulty { fault, held });
    Ok(())
}

/// The fault of a lidar or an IMU.
pub fn sensor_fault(sim: &Simulation, sensor: u64) -> Option<SensorFault> {
    let entity = entity_by_id(sim.world(), sensor)?;
    sim.world().get::<Faulty>(entity).map(|faulty| faulty.fault)
}

/// Hold the wheels of a `DiffDrive` model still, as motors that brake whatever
/// the command, or let them go. A drive let go speeds up to its latest command.
pub fn set_drive_stalled(
    sim: &mut Simulation,
    model: u64,
    stalled: bool,
) -> Result<(), FaultError> {
    let entity = entity_by_id(sim.world(), model)
        .filter(|&entity| sim.world().entity(entity).contains::<diff_drive::Drive>())
        .ok_or(FaultError::NoDrive)?;
    install(sim);
    let mut entity = sim.world_mut().entity_mut(entity);
    if stalled {
        entity.insert(Stalled);
    } else {
        entity.remove::<Stalled>();
    }
    Ok(())
}

/// Whether [`set_drive_stalled`] holds a model's wheels.
pub fn drive_stalled(sim: &Simulation, model: u64) -> bool {
    let entity = entity_by_id(sim.world(), model);
    entity.is_some_and(|entity| sim.world().entity(entity).contains::<Stalled>())
}

fn install(sim: &mut Simulation) {
    if sim.world().contains_resource::<Installed>() {
        return;
    }
    sim.world_mut().insert_resource(Installed);
    // After every sensor has sampled.
    sim.add_systems(Phase::Publish, spoil);
}

type Sensors<'w, 's> = Query<
    'w,
    's,
    (
        Entity,
        &'static mut Faulty,
        Option<(&'static mut LidarSample, &'static LidarPublication)>,
        Option<&'static mut ImuSample>,
    ),
>;

fn spoil(time: Res<UpdateInfo>, mut sensors: Sensors, mut commands: Commands) {
    if time.dt.is_zero() {
        return;
    }
    for (entity, mut faulty, lidar, imu) in &mut sensors {
        let Faulty { fault, held } = &mut *faulty;
        if *fault == SensorFault::Drop {
            let mut entity = commands.entity(entity);
            entity.remove::<(LidarSample, ImuSample)>();
            continue;
        }
        // A sample stays until the next one, and is spoilt once.
        if let Some((mut sample, publication)) = lidar.filter(|l| l.0.time == time.sim_time) {
            match *fault {
                SensorFault::LidarOffset(offset) => {
                    let config = &publication.config;
                    for range in sample.ranges.iter_mut().filter(|r| r.is_finite()) {
                        *range = (*range + offset).clamp(config.range_min, config.range_max);
                    }
                }
                _ => match held {
                    Some(Reading::Lidar(ranges, intensities)) => {
                        sample.ranges.clone_from(ranges);
                        sample.intensities.clone_from(intensities);
                    }
                    _ => {
                        let (ranges, intensities) = (&sample.ranges, &sample.intensities);
                        *held = Some(Reading::Lidar(ranges.clone(), intensities.clone()));
                    }
                },
            }
        }
        if let Some(mut sample) = imu.filter(|sample| sample.time == time.sim_time) {
            match *fault {
                SensorFault::ImuOffset {
                    angular_velocity,
                    specific_force,
                } => {
                    if let Ok(reading) = &mut sample.reading {
                        for axis in 0..3 {
                            reading.angular_velocity[axis] += angular_velocity[axis];
                            reading.specific_force[axis] += specific_force[axis];
                        }
                    }
                }
                _ => match held {
                    Some(Reading::Imu(reading)) => sample.reading = *reading,
                    _ => *held = Some(Reading::Imu(sample.reading)),
                },
            }
        }
    }
}
