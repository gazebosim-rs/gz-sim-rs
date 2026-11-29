// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Pick up a loose cable, measure it at rest, and release onto an actuated scale.
use super::*;
use gz_physics::{BodyId, BodyState, PhysicsBackend};
use gz_sim_scene::BodyHandle;
use std::{
    ffi::OsString,
    fs::File,
    io::{BufWriter, Write},
};

const MASS_KG: f64 = 1.;
const BASE_Z: f64 = 0.574;
const STROKE: f64 = 0.030;
const G: f64 = 9.81;
const HOLD_START: usize = 4201;
const HOLD_TICKS: usize = 400;
const HOLD_END: usize = 5400;
const FINAL_START: usize = END - 499;

const WORLD: &str = include_str!("../../../../examples/worlds/local_moving_cable.sdf");

fn world(substeps: u32) -> String {
    WORLD.replace(
        r#"name="cable" substeps="2""#,
        &format!(r#"name="cable" substeps="{substeps}""#),
    )
}

struct Receiver {
    body: BodyId,
    guide: u64,
}
impl Receiver {
    fn bind(sim: &Simulation) -> Result<Self> {
        let entity = |name: &str| {
            sim.world()
                .iter_entities()
                .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
                .ok_or("missing moving shelf entity")
        };
        let body = entity("default::receiver::shelf")?
            .get::<BodyHandle>()
            .ok_or("missing moving shelf body")?
            .id();
        let guide = entity("default::receiver::guide")?
            .get::<EntityId>()
            .ok_or("missing moving shelf guide")?
            .get();
        Ok(Self { body, guide })
    }
    fn state(&self, sim: &Simulation) -> Result<BodyState> {
        Ok(sim
            .world()
            .resource::<PhysicsBackend>()
            .state(self.body)
            .ok_or("moving shelf retired")?)
    }
    fn drive(&self, sim: &mut Simulation, tick: usize) -> Result<f64> {
        let state = self.state(sim)?;
        let duration_s = 3.;
        let t = ((tick as f64 * DT - 9.5) / duration_s).clamp(0., 1.);
        let z = BASE_Z + STROKE * t * t * (3. - 2. * t);
        let vz = STROKE * 6. * t * (1. - t) / duration_s;
        let effort = MASS_KG * G + 250. * (z - state.position[2]) + 32. * (vz - state.velocity[2]);
        JointForceCommand::set_batch(sim, [(self.guide, effort)])?;
        Ok(effort)
    }
}

#[derive(Serialize, PartialEq, Debug)]
struct Reading {
    tick: usize,
    cable_momentum_ns: [f64; 3],
    boundary_impulses_ns: [[f64; 3]; 5],
    shelf_z_m: f64,
    shelf_vz_m_s: f64,
    shelf_drive_n: f64,
    cable_center_m: [f64; 3],
    tip_sag_m: f64,
    max_segment_strain: f64,
    release_commanded: bool,
    cable_peak_speed_m_s: f64,
    shelf_margin_m: f64,
}

#[derive(Default, Serialize, Debug)]
struct Outcome {
    cable_mass_kg: f64,
    shelf_mass_kg: f64,
    dt_s: f64,
    soft_substeps: u32,
    open_jaws: bool,
    hold_mean_jaw_weight_n: [f64; 3],
    measured_weight_n: f64,
    lift_m: f64,
    max_hold_sag_m: f64,
    max_segment_strain: f64,
    first_shelf_contact_tick: Option<usize>,
    first_contact_shelf_velocity_m_s: Option<f64>,
    release_command_tick: Option<usize>,
    final_mean_shelf_load_n: f64,
    final_mean_drive_minus_empty_n: f64,
    terminal_max_particle_speed_m_s: f64,
    terminal_min_footprint_margin_m: f64,
    peak_cable_momentum_residual_ns: f64,
    peak_shelf_momentum_residual_ns: f64,
}
impl Outcome {
    fn observe(&mut self, r: &Reading, previous: &Reading) {
        let j = r.boundary_impulses_ns;
        let shelf_load = -j[3][2] / DT;
        let delta = DVec3::from(r.cable_momentum_ns) - DVec3::from(previous.cable_momentum_ns);
        let reaction: DVec3 = j.into_iter().map(DVec3::from).sum();
        let residual = delta + DVec3::Z * (self.cable_mass_kg * G * DT) + reaction;
        self.peak_cable_momentum_residual_ns =
            self.peak_cable_momentum_residual_ns.max(residual.length());
        // The articulated contact wrench is consumed on the next rigid solve.
        let rigid_residual = MASS_KG * (r.shelf_vz_m_s - previous.shelf_vz_m_s)
            - (r.shelf_drive_n - MASS_KG * G) * DT
            - previous.boundary_impulses_ns[3][2];
        self.peak_shelf_momentum_residual_ns = self
            .peak_shelf_momentum_residual_ns
            .max(rigid_residual.abs());
        self.max_segment_strain = self.max_segment_strain.max(r.max_segment_strain);
        if (HOLD_START..=HOLD_END).contains(&r.tick) {
            let window = (r.tick - HOLD_START) / HOLD_TICKS;
            self.hold_mean_jaw_weight_n[window] -= (j[0][2] + j[1][2]) / (DT * HOLD_TICKS as f64);
            if r.tick == HOLD_END {
                let mut weights = self.hold_mean_jaw_weight_n;
                weights.sort_by(f64::total_cmp);
                self.measured_weight_n = weights[1];
            }
            self.max_hold_sag_m = self.max_hold_sag_m.max(r.tip_sag_m);
        }
        if self.first_shelf_contact_tick.is_none() && shelf_load > 0.001 {
            self.first_shelf_contact_tick = Some(r.tick);
            self.first_contact_shelf_velocity_m_s = Some(r.shelf_vz_m_s);
        }
        if r.tick >= FINAL_START {
            self.final_mean_shelf_load_n += shelf_load / 500.;
            self.final_mean_drive_minus_empty_n += (r.shelf_drive_n - MASS_KG * G) / 500.;
            self.terminal_min_footprint_margin_m =
                self.terminal_min_footprint_margin_m.min(r.shelf_margin_m);
            self.terminal_max_particle_speed_m_s = self
                .terminal_max_particle_speed_m_s
                .max(r.cable_peak_speed_m_s);
        }
    }
}

/// Read authoritative particle and receiver states before or after a public tick.
fn read(
    sim: &Simulation,
    robot: &Robot,
    receiver: &Receiver,
    tick: usize,
    drive: f64,
    released: bool,
) -> Result<Reading> {
    let body = deformable::bodies(sim)
        .find(|(name, _)| *name == "cable")
        .ok_or("missing cable")?
        .1;
    let particles = body.particles();
    let mut boundary_impulses_ns = [[0.; 3]; 5];
    if tick > 0 {
        let impulses: [_; 5] = body.last_boundary_impulses().try_into()?;
        boundary_impulses_ns = impulses.map(|i| i.linear);
    }
    let shelf = receiver.state(sim)?;
    let surface = robot.shelf.at(sim)?;
    let mut total_mass = 0.;
    let mut first_moment = DVec3::ZERO;
    let mut momentum = DVec3::ZERO;
    let mut peak_speed: f64 = 0.;
    let mut margin = f64::INFINITY;
    for p in particles {
        let mass = p.inverse_mass.recip();
        total_mass += mass;
        let position = DVec3::from(p.position);
        let velocity = DVec3::from(p.velocity);
        first_moment += mass * position;
        momentum += mass * velocity;
        peak_speed = peak_speed.max(velocity.length());
        let distance = surface.distances(position);
        margin = margin.min(-distance.x.max(distance.y) - RADIUS);
    }
    let max_segment_strain = particles
        .windows(2)
        .map(|pair| {
            let length = DVec3::from(pair[0].position).distance(pair[1].position.into());
            (length / SPACING - 1.).abs()
        })
        .fold(0., f64::max);
    Ok(Reading {
        tick,
        cable_momentum_ns: momentum.into(),
        boundary_impulses_ns,
        shelf_z_m: shelf.position[2],
        shelf_vz_m_s: shelf.velocity[2],
        shelf_drive_n: drive,
        cable_center_m: (first_moment / total_mass).into(),
        tip_sag_m: particles[5].position[2]
            - particles[0].position[2].min(particles[10].position[2]),
        max_segment_strain,
        release_commanded: released,
        cable_peak_speed_m_s: peak_speed,
        shelf_margin_m: margin,
    })
}

fn simulate(
    sim: &mut Simulation,
    sdf: &sdformat::Sdf,
    substeps: u32,
    open: bool,
    mut observe: impl FnMut(&Simulation, &Reading, Option<&'static str>) -> Result<()>,
) -> Result<Outcome> {
    let robot = Robot::load(sim, sdf)?;
    let receiver = Receiver::bind(sim)?;
    let mut previous = read(sim, &robot, &receiver, 0, 0., false)?;
    observe(sim, &previous, Some("start"))?;
    let initial_z = previous.cable_center_m[2];
    let mut out = Outcome {
        cable_mass_kg: WEIGHT / G,
        shelf_mass_kg: MASS_KG,
        dt_s: DT,
        soft_substeps: substeps,
        open_jaws: open,
        terminal_min_footprint_margin_m: f64::INFINITY,
        ..Default::default()
    };
    let mut dwell = 0;
    let mut release = None;
    for tick in 1..=END {
        // Stop at the weighing position when an empty grasp fails the load check.
        let control_tick = if tick > HOLD_END && out.measured_weight_n < 0.035 {
            HOLD_END
        } else {
            tick
        };
        robot.drive(sim, control_tick, open, release, 2.7)?;
        let drive = receiver.drive(sim, tick)?;
        sim.step_exact(1)
            .map_err(|e| format!("tick {tick}: {e}: {:?}", sim.fault()))?;
        let row = read(sim, &robot, &receiver, tick, drive, release.is_some())?;
        out.observe(&row, &previous);
        if tick == HOLD_END {
            out.lift_m = row.cable_center_m[2] - initial_z;
        }
        let shelf_load = -row.boundary_impulses_ns[3][2] / DT;
        if tick > 9600 && out.measured_weight_n > 0.035 && shelf_load > 0.9 * out.measured_weight_n
        {
            dwell += 1;
        } else {
            dwell = 0;
        }
        if release.is_none() && dwell == 30 {
            release = Some(tick);
            out.release_command_tick = Some(tick + 1);
        }
        let event = match tick {
            700 => Some("pickup"),
            HOLD_END => Some("weigh"),
            7350 => Some("bar"),
            END => Some("rest"),
            _ if out.first_shelf_contact_tick == Some(tick) => Some("touchdown"),
            _ if out.release_command_tick == Some(tick) => Some("release"),
            _ => None,
        };
        observe(sim, &row, event)?;
        previous = row;
    }
    Ok(out)
}

impl Outcome {
    fn qualify(&self) -> Result<()> {
        let weight = self.cable_mass_kg * G;
        let balanced = self.peak_shelf_momentum_residual_ns < 1e-8
            && self.peak_cable_momentum_residual_ns < 1e-8
            && self.terminal_max_particle_speed_m_s < 0.001;
        let handled = if self.open_jaws {
            self.release_command_tick.is_none()
                && self.first_shelf_contact_tick.is_none()
                && self.measured_weight_n.abs() < 0.001
                && self.lift_m.abs() < 0.001
                && self.final_mean_shelf_load_n.abs() < 0.001
                && self.final_mean_drive_minus_empty_n.abs() < 0.001
        } else {
            self.release_command_tick.is_some()
                && self
                    .first_contact_shelf_velocity_m_s
                    .is_some_and(|vz| vz > 0.01)
                && (self.measured_weight_n - weight).abs() < 0.01 * weight
                && (self.final_mean_shelf_load_n - weight).abs() < 0.001
                && (self.final_mean_drive_minus_empty_n - weight).abs() < 0.001
                && self.lift_m > 0.10
                && self.terminal_min_footprint_margin_m > 0.
                && self.max_hold_sag_m > 0.01
                && self.max_segment_strain < 0.01
        };
        if !(balanced && handled) {
            return Err(format!("moving cable qualification failed: {self:?}").into());
        }
        Ok(())
    }
}

fn trial(path: &Path, substeps: u32, open: bool) -> Result<()> {
    let xml = world(substeps);
    let sdf = sdformat::load_str(&xml, "cable-scale.sdf", &sdformat::NoResources)?;
    let mut sim = load_world_with_sdf_step(
        &xml,
        "cable-scale.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    std::fs::create_dir(path)?;
    std::fs::write(path.join("world.sdf"), &xml)?;
    let mut writer = BufWriter::new(File::create(path.join("trace.jsonl"))?);
    let mut frames = Vec::new();
    let mut coords = Vec::new();
    let mut captures = std::collections::BTreeMap::new();
    let out = simulate(&mut sim, &sdf, substeps, open, |sim, row, event| {
        serde_json::to_writer(&mut writer, row)?;
        writer.write_all(b"\n")?;
        if row.tick % 70 == 0 || event.is_some() {
            if let Some(name) = event {
                captures.insert(name, frames.len());
            }
            capture(sim, &sdf, &mut frames, &mut coords)?;
        }
        Ok(())
    })?;
    out.qualify()?;
    writer.flush()?;
    gz_sim_cli::export_archive(&path.join("replay"), Default::default(), frames)?;
    std::fs::write(
        path.join("particle-frames.json"),
        serde_json::to_vec(&coords)?,
    )?;
    let plan = serde_json::json!({
        "kind":"authored-archive-v1", "dt_ns":1, "camera":"front",
        "particle_visuals": (0..11).map(|i| format!("default::stand::post::cable_{i}")).collect::<Vec<_>>(),
        "captures": captures
    });
    std::fs::write(path.join("frames.json"), serde_json::to_vec(&plan)?)?;
    std::fs::write(path.join("result.json"), serde_json::to_vec_pretty(&out)?)?;
    println!(
        "{} soft substeps, open jaws {}: {:.3} g in gripper, {:.6} N on shelf",
        substeps,
        open,
        out.measured_weight_n * 1000. / G,
        out.final_mean_shelf_load_n
    );
    Ok(())
}

pub(super) fn record(mut args: impl Iterator<Item = OsString>) -> Result<()> {
    let out = args
        .next()
        .ok_or("supply a fresh moving-support output directory")?;
    if args.next().is_some() {
        return Err("expected just the moving-support output directory".into());
    }
    let path = Path::new(&out);
    if path.try_exists()? {
        return Err("output directory already exists".into());
    }
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let staging = tempfile::tempdir_in(parent)?;
    for (name, n, open) in [
        ("soft1", 1, false),
        ("soft2", 2, false),
        ("soft4", 4, false),
        ("open", 2, true),
    ] {
        trial(&staging.path().join(name), n, open)?;
    }
    // Reserve the fresh destination atomically before publishing completed artifacts.
    std::fs::create_dir(path)?;
    std::fs::rename(staging.path(), path)?;
    Ok(())
}

#[cfg(test)]
#[path = "moving_support/tests.rs"]
mod tests;
