// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Loaded, demand-selected planar CPU lidar. No renderer or transport ownership.
use super::visual_rays::VisualRays;
use super::*;
use gz_physics::RayCaster;
use gz_sensors::lidar::{PlanarLidar, PlanarLidarConfig};
use gz_sensors::{GaussianNoise, GaussianParameters, InvalidNoise, NoiseStream};
use std::collections::HashMap;

/// Planar lidars a world may load: two for each of [`MAX_DIFF_DRIVES`] robots.
pub const MAX_PLANAR_LIDARS: usize = 2 * MAX_DIFF_DRIVES;

/// Rays due on one step below which starting tasks costs more than it saves.
const PARALLEL_RAYS: usize = 1024;

#[derive(Clone)]
struct LidarNoise {
    channel: GaussianNoise,
    stream: NoiseStream,
    seed: [u8; 32],
    identity: u64,
}

impl LidarNoise {
    fn new(
        config: &sdformat::Noise,
        seed: [u8; 32],
        identity: u64,
    ) -> Result<Option<Box<Self>>, InvalidNoise> {
        if config.kind == sdformat::NoiseKind::None {
            return if *config == sdformat::Noise::default() {
                Ok(None)
            } else {
                Err(InvalidNoise)
            };
        }
        if config.kind != sdformat::NoiseKind::Gaussian
            || !config.mean.is_finite()
            || !config.stddev.is_finite()
            || config.stddev < 0.0
            || config.bias_mean != 0.0
            || config.bias_stddev != 0.0
            || config.dynamic_bias_stddev != 0.0
            || config.dynamic_bias_correlation_time != 0.0
            || config.precision != 0.0
        {
            return Err(InvalidNoise);
        }
        // CpuLidarSensor uses math::equal's inclusive 1e-6 activation boundary.
        if config.mean.abs() <= 1e-6 && config.stddev <= 1e-6 {
            return Ok(None);
        }
        let mut stream = NoiseStream::new(seed, identity);
        let channel = GaussianNoise::new(
            GaussianParameters {
                mean: config.mean,
                stddev: config.stddev,
                ..Default::default()
            },
            &mut stream,
        )?;
        Ok(Some(Box::new(Self {
            channel,
            stream,
            seed,
            identity,
        })))
    }

    fn range(&mut self, hit: Option<f64>, minimum: f64, maximum: f64) -> Result<f64, String> {
        let Some(hit) = hit else {
            return Ok(f64::INFINITY);
        };
        if !hit.is_finite() || hit < 0.0 || hit > maximum {
            return Err("invalid raw CPU-lidar hit".into());
        }
        // Rays start at the sensor, so clip a hit in front of the minimum first.
        let hit = hit.max(minimum);
        // Native finite beams consume this one stream in index order, dt=0.
        // GaussianNoise rejects nonfinite output BEFORE any clipping can hide it.
        let noisy = self
            .channel
            .apply(hit, 0.0, &mut self.stream)
            .map_err(|error| error.to_string())?;
        Ok(noisy.clamp(minimum, maximum))
    }

    fn reset(&mut self) {
        self.stream = NoiseStream::new(self.seed, self.identity);
        self.channel = GaussianNoise::new(self.channel.parameters(), &mut self.stream)
            .expect("same seed and validated parameters reconstruct the finite initial bias");
    }
}

#[derive(Component, Clone)]
pub(super) struct Lidar {
    link: u64,
    target: Target,
    model: PlanarLidar,
    schedule: SampleSchedule,
    noise: Option<Box<LidarNoise>>,
}

#[derive(Component, Debug)]
pub struct LidarSample {
    pub time: Duration,
    pub epoch: u64,
    /// Actual acquisition frame, not the later publication frame.
    pub world_pose: WorldPose,
    /// Continuous metres, positive infinity for a ray with no return. A
    /// `gpu_lidar` reads negative infinity for a visual nearer than its minimum.
    pub ranges: Vec<f64>,
    /// One per range: the `laser_retro` of the collision or visual met, or zero.
    pub intensities: Vec<f64>,
}

/// The `laser_retro` of each of a link's collisions, on links with a nonzero one.
#[derive(Component, Debug, Clone)]
pub(super) struct LaserRetros(Box<[f64]>);

impl LaserRetros {
    /// Of a body's collisions, in the order it holds them.
    pub(super) fn of<'a>(
        collisions: impl IntoIterator<Item = &'a sdformat::Collision>,
    ) -> Option<Self> {
        let retros = collisions.into_iter().map(|c| c.laser_retro.unwrap_or(0.0));
        let retros: Box<[f64]> = retros.collect();
        let declared = retros.iter().any(|&retro| retro != 0.0);
        declared.then_some(Self(retros))
    }
}

type Retros<'a> = HashMap<BodyId, &'a [f64]>;

/// Ranges and intensities, one of each per beam.
type Scan = (Vec<f64>, Vec<f64>);

#[derive(Component, Debug, Clone, PartialEq)]
pub struct LidarPublication {
    pub entity_name: String,
    pub frame_id: String,
    pub topic: String,
    pub config: PlanarLidarConfig,
    pub angle_step: f64,
}

#[derive(Resource)]
pub(super) struct Installed;
#[derive(Resource, Default)]
pub(super) struct Interest(Vec<u64>);

/// Select connected consumers. No selection resource means local/manual acquisition;
/// an explicitly empty selection performs no ray queries and owns no stale scan.
pub fn set_lidar_interest(sim: &mut Simulation, connected: impl IntoIterator<Item = Entity>) {
    let world = sim.world_mut();
    if !world.contains_resource::<Installed>() {
        world.remove_resource::<Interest>();
        return;
    }
    world.init_resource::<Interest>();
    world.resource_scope(|world, mut interest: Mut<Interest>| {
        interest.0.clear();
        interest.0.extend(
            connected
                .into_iter()
                .filter_map(|entity| world.get::<EntityId>(entity).map(EntityId::get)),
        );
        interest.0.sort_unstable();
        interest.0.dedup();
        let stale: Vec<_> = world
            .iter_entities()
            .filter(|entity| {
                entity.contains::<LidarSample>()
                    && entity
                        .get::<EntityId>()
                        .is_none_or(|id| interest.0.binary_search(&id.get()).is_err())
            })
            .map(|entity| entity.id())
            .collect();
        for entity in stale {
            world.entity_mut(entity).remove::<LidarSample>();
        }
    });
}

pub fn clear_lidar_interest(sim: &mut Simulation) {
    sim.world_mut().remove_resource::<Interest>();
}

pub(super) struct Parent<'a> {
    pub link: &'a sdformat::Link,
    pub entity: Entity,
    pub id: u64,
    pub topic: &'a str,
}

pub(super) fn is_lidar(sensor: &sdformat::Sensor) -> bool {
    use sdformat::SensorType::{GpuLidar, Lidar};
    matches!(sensor.effective_type(), Some(Lidar | GpuLidar))
}

pub(super) fn spawn(
    sdf: &Sdf,
    model: &Model,
    sensor: &sdformat::Sensor,
    context: &SceneContext<'_>,
    sim: &mut Simulation,
    backend: Option<&PhysicsBackend>,
    parent: Parent<'_>,
) -> Result<(), LoadError> {
    let name = format!("{}::{}", parent.link.scoped_name, sensor.name);
    require(is_lidar(sensor), &name, "CPU lidar type")?;
    require(
        backend.is_some_and(|backend| matches!(backend.engine(), "rapier" | "multifidelity")),
        &name,
        "non-IMU sensors",
    )?;
    if context.engine == PhysicsEngine::MultiFidelity {
        let rigid_world = sdf
            .worlds
            .iter()
            .find(|world| world.name == context.world)
            .is_some_and(|world| !world.plugins.iter().any(deformable::is_plugin));
        require(rigid_world, &name, "CPU lidar on deformable geometry")?;
    }
    require(
        sim.world()
            .iter_entities()
            .filter(|entity| entity.contains::<Lidar>())
            .count()
            < MAX_PLANAR_LIDARS,
        &name,
        "multiple CPU lidars",
    )?;
    let config = sensor.lidar().expect("caller selected lidar configuration");
    let sees_visuals = sensor.effective_type() == Some(sdformat::SensorType::GpuLidar);
    require(
        config.horizontal.resolution == 1.0
            && config.vertical.samples == 1
            && config.vertical.resolution == 1.0
            && config.vertical.min_angle == 0.0
            && config.vertical.max_angle == 0.0,
        &name,
        "non-planar or interpolated lidar",
    )?;
    require(
        config.range_resolution.is_finite()
            && config.range_resolution >= 0.0
            && (sees_visuals || config.visibility_mask == u32::MAX),
        &name,
        "lidar resolution, noise or visibility mask",
    )?;
    let ray_model = PlanarLidar::new(PlanarLidarConfig {
        samples: config.horizontal.samples as usize,
        angle_min: config.horizontal.min_angle,
        angle_max: config.horizontal.max_angle,
        range_min: config.range_min,
        range_max: config.range_max,
    })
    .map_err(|_| LoadError::Unsupported {
        entity: name.clone(),
        feature: "invalid bounded planar lidar",
    })?;
    let schedule = SampleSchedule::new(sensor.update_rate).map_err(|_| LoadError::Unsupported {
        entity: name.clone(),
        feature: "unrepresentable sensor rate",
    })?;
    let local = sdf.resolve_pose(
        &sensor.pose,
        &model.scoped_name,
        &parent.link.scoped_name,
        &parent.link.scoped_name,
    )?;
    let world = sdf.resolve_pose(
        &sensor.pose,
        &model.scoped_name,
        &parent.link.scoped_name,
        context.world,
    )?;
    let entity_name = name
        .strip_prefix(&format!("{}::", context.world))
        .expect("loaded scene scope")
        .to_owned();
    let frame_id = if sensor.frame_id.is_empty() {
        sensor
            .gz_frame_id
            .clone()
            .unwrap_or_else(|| entity_name.clone())
    } else {
        sensor.frame_id.clone()
    };
    let topic = if sensor.topic.is_empty() {
        format!(
            "{}/link/{}/sensor/{}/scan",
            parent.topic, parent.link.name, sensor.name
        )
    } else {
        sensor.topic.clone()
    };
    let publication = LidarPublication {
        entity_name,
        frame_id,
        topic,
        config: *ray_model.config(),
        angle_step: ray_model.angle_step(),
    };
    let entity = spawn_node(
        sim,
        Some(parent.entity),
        &name,
        EntityKind::Sensor,
        local,
        world,
    )?;
    let identity = sim
        .world()
        .get::<EntityId>(entity)
        .expect("spawn_node assigns public sensor identity")
        .get();
    let noise = LidarNoise::new(&config.noise, context.noise_seed, identity).map_err(|_| {
        LoadError::Unsupported {
            entity: name.clone(),
            feature: "unsupported CPU lidar noise",
        }
    })?;
    sim.world_mut().entity_mut(entity).insert((
        AttachedPose,
        publication,
        Lidar {
            link: parent.id,
            target: if sees_visuals {
                Target::Visuals {
                    mask: config.visibility_mask,
                }
            } else {
                Target::Collisions {
                    exclude_parent: !parent.link.collisions.is_empty(),
                }
            },
            model: ray_model,
            schedule,
            noise,
        },
    ));
    Ok(())
}

/// Whether a loaded lidar sees visuals.
pub(super) fn sees_visuals(world: &World) -> bool {
    let mut entities = world.iter_entities();
    entities.any(|entity| entity.get::<Lidar>().is_some_and(Lidar::sees_visuals))
}

pub(super) fn install(sim: &mut Simulation) {
    if sim.world().contains_resource::<Installed>()
        || !sim
            .world()
            .iter_entities()
            .any(|entity| entity.contains::<Lidar>())
    {
        return;
    }
    sim.add_systems(Phase::PostStep, sample);
    sim.add_systems(Phase::Reset, reset.after(sync_attached_poses));
    sim.world_mut().insert_resource(Installed);
}

pub(super) fn retire_if_unused(
    sim: &mut Simulation,
) -> Result<(), bevy_ecs::schedule::ScheduleError> {
    if !sim.world().contains_resource::<Installed>()
        || sim
            .world()
            .iter_entities()
            .any(|entity| entity.contains::<Lidar>())
    {
        return Ok(());
    }
    sim.initialize_schedules()?;
    sim.remove_systems_in_set(Phase::PostStep, sample)?;
    sim.remove_systems_in_set(Phase::Reset, reset)?;
    sim.world_mut().remove_resource::<Installed>();
    sim.world_mut().remove_resource::<Interest>();
    Ok(())
}

#[derive(Debug, thiserror::Error)]
#[error("lidar {entity:?}: {message}")]
struct LidarFault {
    entity: Entity,
    message: String,
}

/// What the rays of a lidar meet.
#[derive(Clone, Copy)]
enum Target {
    Collisions {
        exclude_parent: bool,
    },
    /// Those whose visibility flags share a bit with the mask.
    Visuals {
        mask: u32,
    },
}

impl Lidar {
    fn sees_visuals(&self) -> bool {
        matches!(self.target, Target::Visuals { .. })
    }

    /// The range that a hit reads, through the sensor's noise.
    fn range(&mut self, hit: Option<f64>) -> Result<f64, String> {
        let config = self.model.config();
        match self.noise.as_mut() {
            Some(noise) => noise.range(hit, config.range_min, config.range_max),
            None => self.model.range(hit).map_err(|error| error.to_string()),
        }
    }
}

/// One sensor whose scan is due on this step.
struct Due<'a> {
    entity: Entity,
    pose: WorldPose,
    sensor: Mut<'a, Lidar>,
    excluded: Option<BodyId>,
    scan: Result<Scan, String>,
}

impl Due<'_> {
    fn cast(
        &mut self,
        backend: &PhysicsBackend,
        rays: Option<&dyn RayCaster>,
        retros: &Retros,
        visuals: &VisualRays,
    ) -> Result<Scan, String> {
        if let Target::Visuals { mask } = self.sensor.target {
            return self.see(visuals, mask);
        }
        let rotation = DQuat::from_array(self.pose.rotation);
        let origin = self.pose.translation;
        let sensor = &mut *self.sensor;
        let reach = sensor.model.config().range_max;
        (0..sensor.model.directions().len())
            .map(|beam| {
                let direction = DVec3::from_array(sensor.model.directions()[beam]);
                let direction = (rotation * direction).to_array();
                let (hit, intensity) = if retros.is_empty() {
                    let hit = match rays {
                        Some(rays) => rays.cast_ray(origin, direction, reach, self.excluded),
                        None => backend.cast_ray(origin, direction, reach, self.excluded),
                    };
                    (hit.map_err(|error| error.to_string())?, 0.0)
                } else {
                    let hit = match rays {
                        Some(rays) => rays.cast_ray_hit(origin, direction, reach, self.excluded),
                        None => backend.cast_ray_hit(origin, direction, reach, self.excluded),
                    }
                    .map_err(|error| error.to_string())?;
                    let retro = hit
                        .and_then(|hit| retros.get(&hit.body?)?.get(hit.part))
                        .copied();
                    (hit.map(|hit| hit.distance), retro.unwrap_or(0.0))
                };
                Ok((sensor.range(hit)?, intensity))
            })
            .collect()
    }

    /// Upstream renders this scan into the faces of a cube, so it reads what is drawn.
    fn see(&mut self, visuals: &VisualRays, mask: u32) -> Result<Scan, String> {
        let rotation = DQuat::from_array(self.pose.rotation);
        let origin = DVec3::from_array(self.pose.translation);
        let sensor = &mut *self.sensor;
        let config = sensor.model.config();
        let (near, reach) = (config.range_min, config.range_max);
        (0..sensor.model.directions().len())
            .map(|beam| {
                let direction = DVec3::from_array(sensor.model.directions()[beam]);
                // The near planes of the cube's faces fit inside the minimum range,
                // and nothing in front of them is drawn.
                let clip = near / (3_f64.sqrt() * direction.abs().max_element());
                let direction = rotation * direction;
                let start = origin + direction * clip;
                let Some((distance, retro)) = visuals.cast(start, direction, reach - clip, mask)
                else {
                    return Ok((f64::INFINITY, 0.0));
                };
                let hit = clip + distance;
                let range = if hit < near {
                    f64::NEG_INFINITY
                } else {
                    sensor.range(Some(hit.min(reach)))?
                };
                Ok((range, retro.clamp(0.0, 2000.0)))
            })
            .collect()
    }
}

pub(super) fn sample(
    (time, interest): (Res<UpdateInfo>, Option<Res<Interest>>),
    backend: Res<PhysicsBackend>,
    fault: Res<StepFault>,
    identities: EntityLookup,
    (bodies, links, visuals): (
        Query<&BodyHandle>,
        Query<(&BodyHandle, &LaserRetros)>,
        Query<visual_rays::Visual>,
    ),
    mut sensors: Query<(Entity, &EntityId, &WorldPose, &mut Lidar)>,
    mut commands: Commands,
) {
    if time.dt.is_zero() {
        return;
    }
    let mut due = Vec::new();
    for (entity, id, pose, mut sensor) in &mut sensors {
        if interest
            .as_ref()
            .is_some_and(|interest| interest.0.binary_search(&id.get()).is_err())
        {
            continue;
        }
        let excluded = (|| {
            if !sensor
                .schedule
                .take_sample(time.sim_time, false)
                .map_err(|error| error.to_string())?
            {
                return Ok(None);
            }
            let parent = identities.get(sensor.link).ok_or("missing lidar link")?;
            if let Target::Collisions {
                exclude_parent: true,
            } = sensor.target
            {
                let body = bodies.get(parent).map_err(|error| error.to_string())?;
                Ok(Some(Some(body.id())))
            } else {
                Ok(Some(None))
            }
        })();
        let (excluded, scan) = match excluded {
            Ok(None) => continue,
            Ok(Some(excluded)) => (excluded, Ok(Scan::default())),
            Err(message) => (None, Err(message)),
        };
        let failed = scan.is_err();
        due.push(Due {
            entity,
            pose: *pose,
            sensor,
            excluded,
            scan,
        });
        if failed {
            break;
        }
    }
    if due.is_empty() {
        return;
    }
    let ready = due.iter().take_while(|due| due.scan.is_ok()).count();
    let beams = |sees_visuals| -> usize {
        due[..ready]
            .iter()
            .filter(|due| due.sensor.sees_visuals() == sees_visuals)
            .map(|due| due.sensor.model.config().samples)
            .sum()
    };
    let (physical, visual) = (beams(false), beams(true));
    let rays = backend.ray_caster(physical);
    let rays = rays.as_deref();
    let retros: Retros = links
        .iter()
        .filter(|_| physical > 0)
        .map(|(body, retros)| (body.id(), &*retros.0))
        .collect();
    let retros = &retros;
    let visuals = &VisualRays::new(visuals.iter().filter(|_| visual > 0));
    if ready > 1 && physical + visual >= PARALLEL_RAYS {
        let backend = &*backend;
        bevy_tasks::ComputeTaskPool::get_or_init(bevy_tasks::TaskPool::new).scope(|scope| {
            for due in &mut due[..ready] {
                scope.spawn(async move {
                    due.scan = due.cast(backend, rays, retros, visuals);
                });
            }
        });
    } else {
        for due in &mut due[..ready] {
            due.scan = due.cast(&backend, rays, retros, visuals);
        }
    }
    // Sensors stay in query order, so the reported fault does not depend on
    // which task finished first.
    for Due {
        entity, pose, scan, ..
    } in due
    {
        match scan {
            Ok((ranges, intensities)) => {
                commands.entity(entity).insert(LidarSample {
                    time: time.sim_time,
                    epoch: time.epoch,
                    world_pose: pose,
                    ranges,
                    intensities,
                });
            }
            Err(message) => {
                commands.entity(entity).remove::<LidarSample>();
                fault.report(LidarFault { entity, message });
                return;
            }
        }
    }
}

fn reset(mut sensors: Query<(Entity, &mut Lidar)>, mut commands: Commands) {
    for (entity, mut sensor) in &mut sensors {
        sensor.schedule.reset();
        if let Some(noise) = &mut sensor.noise {
            noise.reset();
        }
        commands.entity(entity).remove::<LidarSample>();
    }
}

#[cfg(test)]
#[path = "../tests/private/lidar.rs"]
mod tests;

#[cfg(test)]
#[path = "../tests/private/multiple_lidars_native.rs"]
mod multiple_lidars_native_tests;
