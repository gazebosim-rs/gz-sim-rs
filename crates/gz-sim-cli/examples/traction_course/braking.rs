// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Braking on a surveyed route using stopping distances measured on this vehicle.
use super::*;
use clap::Subcommand;
use serde::Deserialize;

#[derive(Subcommand)]
pub(super) enum Study {
    /// Turn across an unsurveyed traction boundary, brake on measured slip, and replay the commands at 0.25 ms.
    TurnStop {
        /// Physical boundary in world metres. Only the world builder reads this coordinate.
        #[arg(long, default_value_t = 1.07)]
        seam_x: f64,
    },
    /// Measure three stopping distances on a uniform dry or icy course.
    CalibrateBrake,
    /// Stop the axle between two posts at the supplied world X coordinate (metres).
    StopAt {
        #[arg(long, allow_hyphen_values = true)]
        marker_x: f64,
        #[arg(long)]
        dry: PathBuf,
        #[arg(long)]
        ice: PathBuf,
        #[arg(long, value_enum, default_value = "mapped")]
        mode: Mode,
        /// Measured command transport latency, in public one-millisecond ticks.
        #[arg(long, default_value_t = 0, value_parser=clap::value_parser!(u16).range(0..=250))]
        delay_ms: u16,
        #[arg(long, default_value_t = 0.5)]
        speed: f64,
        /// Run a separate forward crossing at 0.32 m/s and locate the loaded wheel transition.
        #[arg(long)]
        survey_edge: bool,
    },
}
#[derive(Clone, Copy, Debug, ValueEnum, Serialize)]
pub(super) enum Mode {
    Mapped,
    /// Use only steady rolling curves, ignoring measured wheel spin.
    Rolling,
    Dry,
    AtLine,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
struct Point {
    speed_m_s: f64,
    distance_m: f64,
}

#[derive(Debug, Deserialize, Serialize)]
struct Curve {
    version: u8,
    surface: Surface,
    motion: Motion,
    points: [Point; 3],
}

impl Curve {
    fn check(&self, surface: Surface, motion: Motion) -> Result<()> {
        if self.version != 1 || self.surface != surface || self.motion != motion {
            return Err("braking profile version, direction or surface mismatch".into());
        }
        let mut prev = (0., 0.);
        for p in self.points {
            if !p.speed_m_s.is_finite()
                || !p.distance_m.is_finite()
                || p.speed_m_s <= prev.0
                || p.distance_m <= prev.1
            {
                return Err(
                    "braking profile needs three increasing finite speed/distance pairs".into(),
                );
            }
            prev = (p.speed_m_s, p.distance_m);
        }
        Ok(())
    }

    // Interpolate work against speed squared. The outer segment also covers
    // the small difference between steady calibration and instantaneous speed.
    fn interpolate(&self, input: f64, inverse: bool) -> f64 {
        let (mut a, mut b) = (0., 0.);
        for (i, p) in self.points.iter().enumerate() {
            let (x, y) = if inverse {
                (p.distance_m, p.speed_m_s.powi(2))
            } else {
                (p.speed_m_s.powi(2), p.distance_m)
            };
            if input <= x || i == 2 {
                return b + (input - a) * (y - b) / (x - a);
            }
            (a, b) = (x, y);
        }
        unreachable!()
    }
    fn distance(&self, speed: f64) -> f64 {
        self.interpolate(speed * speed, false)
    }
}

struct Map {
    dry: Curve,
    ice: Curve,
}
impl Map {
    fn load(dry: &Path, ice: &Path, motion: Motion) -> Result<Self> {
        let read = |path, surface| -> Result<Curve> {
            let curve: Curve = serde_json::from_slice(&fs::read(path)?)?;
            curve.check(surface, motion)?;
            Ok(curve)
        };
        Ok(Self {
            dry: read(dry, Surface::Dry)?,
            ice: read(ice, Surface::Ice)?,
        })
    }
    fn distance(&self, surface: Surface, seam: f64, x: f64, speed: f64, sign: f64) -> f64 {
        let (entry, exit) = match surface {
            Surface::Dry => return self.dry.distance(speed),
            Surface::Ice => return self.ice.distance(speed),
            Surface::DryToIce => (&self.dry, &self.ice),
            Surface::IceToDry => (&self.ice, &self.dry),
            _ => unreachable!("validated longitudinal route"),
        };

        let (current, next) = if sign > 0. {
            (entry, exit)
        } else {
            (exit, entry)
        };
        let to_seam = sign * (seam - x);
        if to_seam <= 0. {
            return next.distance(speed);
        }
        let stopping = current.distance(speed);
        if stopping <= to_seam {
            return stopping;
        }
        let exit_speed_sq = current.interpolate(stopping - to_seam, true);
        to_seam + next.interpolate(exit_speed_sq, false)
    }
}

/// The stock SDF drive slews its wheel target at 1 m/s². While the wheels
/// spin down to rolling speed, the chassis is still accelerating under traction.
/// Estimate those two speeds from the last committed 20 ms observation window.
fn approach(s: &Sample, previous: &Sample, sign: f64, demand: f64, delay: u16) -> (f64, f64) {
    let v = (sign * s.forward_m_s).max(0.);
    let interval = (s.ms - previous.ms) as f64 * 0.001;
    let accel = (sign * (s.forward_m_s - previous.forward_m_s) / interval).clamp(0., 1.);
    let encoder_elapsed = (s.encoder_ms - previous.encoder_ms) as f64 * 0.001;
    let wheel = if encoder_elapsed > 0. {
        let displacement = DVec2::new(
            s.encoder_pose[0] - previous.encoder_pose[0],
            s.encoder_pose[1] - previous.encoder_pose[1],
        );
        displacement.length() / encoder_elapsed
    } else {
        v
    };
    let latency = f64::from(delay) * 0.001;
    let at_command = (v + accel * latency).min(demand).max(v);
    let spin_time = (wheel - at_command).max(0.) / (1. + accel);
    let at_roll = (at_command + accel * spin_time).min(demand).max(at_command);
    let distance = (v + at_command) * 0.5 * latency + (at_command + at_roll) * 0.5 * spin_time;
    (distance, at_roll)
}

enum Action<'a> {
    Calibrate,
    Stop {
        map: &'a Map,
        seam: f64,
        marker: f64,
        mode: Mode,
        delay: u16,
    },
}
struct Episode {
    epoch: u64,
    trace: Vec<Sample>,
    frames: Vec<(String, String)>,
    costs: Vec<u64>,
    trigger: usize,
    brake: usize,
}

fn episode(
    args: &Args,
    sim: &mut Simulation,
    sdf: &sdformat::Sdf,
    speed: f64,
    action: &Action,
    record: bool,
) -> Result<Episode> {
    let rig = Rig::bind(sim)?;
    let mut s = rig.observe(sim, 0)?;
    let sign = if args.motion == Motion::Reverse {
        -1.
    } else {
        1.
    };
    if let Action::Stop { marker, .. } = action
        && !(0.10..=6.).contains(&((*marker - s.axle_m[0]) * sign))
    {
        return Err("marker must lie 0.10 to 6 metres ahead of the axle on this route".into());
    }
    let mut trigger = None;
    let mut brake = None;
    let mut steady = 0;
    let mut stopped = 0;
    let mut trace: Vec<Sample> = Vec::new();
    let mut frames = Vec::new();
    let mut costs = Vec::new();
    loop {
        let ms = s.ms;
        let v = (sign * s.forward_m_s).max(0.);
        if ms >= 500 && trigger.is_none() {
            let (fire, delay) = match action {
                Action::Calibrate => {
                    steady = if (speed - v).abs() < 0.005 {
                        steady + 1
                    } else {
                        0
                    };
                    (steady >= 100, 0)
                }
                Action::Stop {
                    map,
                    marker,
                    seam,
                    mode,
                    delay,
                } => {
                    let lag = v * f64::from(*delay) * 0.001;
                    let prediction = match mode {
                        Mode::AtLine => 0.,
                        Mode::Dry => lag + map.dry.distance(v),
                        Mode::Mapped => {
                            let (travel, roll) =
                                approach(&s, &trace[ms as usize - 20], sign, speed, *delay);
                            travel
                                + map.distance(
                                    args.surface,
                                    *seam,
                                    s.axle_m[0] + sign * travel,
                                    roll,
                                    sign,
                                )
                        }
                        Mode::Rolling => {
                            lag + map.distance(
                                args.surface,
                                *seam,
                                s.axle_m[0] + sign * lag,
                                v,
                                sign,
                            )
                        }
                    };
                    (prediction >= sign * (marker - s.axle_m[0]), *delay)
                }
            };
            if fire {
                trigger = Some(ms);
                brake = Some(ms + u64::from(delay));
            }
        }
        let braking = brake.is_some_and(|at| ms >= at);
        stopped = if braking && s.speed_m_s < 0.005 {
            stopped + 1
        } else {
            0
        };
        let finished = stopped >= 150;
        if record && (ms % 100 == 0 || trigger == Some(ms) || brake == Some(ms) || finished) {
            frames.push(gz_sim_cli::primitive_frame(
                sim,
                sdf,
                "default",
                frames.len() as u64 + 1,
            )?);
        }
        s.command = [
            if ms < 500 || braking {
                0.
            } else {
                sign * speed
            },
            0.,
        ];
        let cmd = s.command;
        trace.push(s);
        if finished {
            break;
        }
        if ms == 45_000 {
            return Err(format!(
                "course timed out at requested speed {speed}, measured {v}, brake {brake:?}"
            )
            .into());
        }
        let start = Instant::now();
        s = advance(sim, &rig, ms + 1, cmd, args.half_step)?;
        costs.push(start.elapsed().as_nanos() as u64);
    }
    Ok(Episode {
        epoch: sim.epoch(),
        trace,
        frames,
        costs,
        trigger: trigger.unwrap() as usize,
        brake: brake.unwrap() as usize,
    })
}

fn save(path: &Path, run: Episode, marker: Option<f64>, sign: f64) -> Result<(Value, Point)> {
    let Episode {
        epoch,
        trace,
        frames,
        mut costs,
        trigger,
        brake,
    } = run;
    let last = trace.last().unwrap();
    let start = &trace[brake];
    let point = Point {
        speed_m_s: sign * start.forward_m_s,
        distance_m: sign * (last.axle_m[0] - start.axle_m[0]),
    };
    let error = marker.map(|x| sign * (last.axle_m[0] - x));
    let worst = marker.map(|x| {
        trace
            .iter()
            .map(|s| sign * (s.axle_m[0] - x))
            .fold(0., f64::max)
    });
    let report = json!({"trigger_ms":trigger,"zero_command_ms":brake,"stopped_through_ms":last.ms,"final_axle_m":last.axle_m,"braking":point,"signed_marker_error_m":error,"peak_overshoot_m":worst});
    fs::create_dir_all(path)?;
    let mut writer = BufWriter::new(File::create(path.join("trace.jsonl"))?);
    for s in &trace {
        serde_json::to_writer(&mut writer, s)?;
        writer.write_all(b"\n")?;
    }
    writer.flush()?;
    costs.sort_unstable();
    let rank = |p| costs[(costs.len() * p as usize).div_ceil(100) - 1];
    write(
        path,
        "timings.json",
        &json!({"p95_ns":rank(95),"p99_ns":rank(99)}),
    )?;
    write(path, "result.json", &report)?;
    gz_sim_cli::export_archive_at(
        &path.join("replay"),
        Default::default(),
        epoch,
        std::time::Duration::ZERO,
        frames,
    )?;
    Ok((report, point))
}
/// Survey the physical footprint with an independent, slower open-loop crossing.
fn survey(args: &Args, xml: &str, out: &Path, sdf: &sdformat::Sdf) -> Result<f64> {
    let mut sim = load_world_with_sdf_step(
        xml,
        "traction.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    let rig = Rig::bind(&sim)?;
    let mut s = rig.observe(&sim, 0)?;
    let mut prev_x = s.axle_m[0];
    let mut frames = Vec::new();
    for ms in 0..6000 {
        let loaded = s
            .wheels
            .iter()
            .all(|w| w.normal_ns > 0.001 && w.exit_load_ns >= 0.9 * w.normal_ns);
        if ms % 100 == 0 || loaded {
            frames.push(gz_sim_cli::primitive_frame(
                &sim,
                sdf,
                "default",
                frames.len() as u64 + 1,
            )?);
        }
        if loaded {
            let boundary = (prev_x + s.axle_m[0]) * 0.5;
            write(
                out,
                "survey.json",
                &json!({"crossing_ms":ms,"last_axle_x_m":prev_x,"loaded_axle_x_m":s.axle_m[0],"boundary_x_m":boundary,"wheels":s.wheels}),
            )?;
            gz_sim_cli::export_archive(&out.join("survey-replay"), Default::default(), frames)?;
            return Ok(boundary);
        }
        prev_x = s.axle_m[0];
        s = advance(
            &mut sim,
            &rig,
            ms + 1,
            [if ms < 500 { 0. } else { 0.32 }, 0.],
            args.half_step,
        )?;
    }
    Err("independent traverse did not reach the exit support".into())
}

fn write(path: &Path, name: &str, value: &impl Serialize) -> Result<()> {
    Ok(fs::write(
        path.join(name),
        serde_json::to_vec_pretty(value)?,
    )?)
}

pub(super) fn execute(
    study: &Study,
    args: &Args,
    out: &Path,
    xml: &str,
    sdf: &sdformat::Sdf,
    sim: &mut Simulation,
) -> Result<Value> {
    if let Study::TurnStop { seam_x } = study {
        return super::turn_stop::execute(*seam_x, args, out, xml, sdf, sim);
    }
    if args.governor
        || args.motion == Motion::Turn
        || !matches!(
            args.surface,
            Surface::Dry | Surface::Ice | Surface::DryToIce | Surface::IceToDry
        )
    {
        return Err(
            "braking requires a straight longitudinal route with the traction governor off".into(),
        );
    }
    fs::write(out.join("world.sdf"), xml)?;
    let sign = if args.motion == Motion::Reverse {
        -1.
    } else {
        1.
    };
    let mut run = |speed, action, path: &Path, marker| {
        let t = episode(args, sim, sdf, speed, &action, true)?;
        if args.verify_reset {
            sim.reset()?;
            let repeat = episode(args, sim, sdf, speed, &action, false)?;
            verify_repeat(&t.trace, &repeat.trace)?;
        }
        let result = save(path, t, marker, sign)?;
        sim.reset()?;
        Ok::<_, Box<dyn Error>>(result)
    };
    match study {
        Study::TurnStop { .. } => unreachable!("turn study dispatched above"),
        Study::CalibrateBrake => {
            if !matches!(args.surface, Surface::Dry | Surface::Ice) {
                return Err("calibration needs a uniform dry or ice surface".into());
            }
            let mut points = Vec::new();
            for (speed, folder) in [(0.20, "slow"), (0.35, "medium"), (0.50, "fast")] {
                points.push(run(speed, Action::Calibrate, &out.join(folder), None)?.1);
            }
            let curve = Curve {
                version: 1,
                surface: args.surface,
                motion: args.motion,
                points: points.try_into().unwrap(),
            };
            curve.check(args.surface, args.motion)?;
            write(out, "profile.json", &curve)?;
            Ok(serde_json::to_value(curve)?)
        }
        Study::StopAt {
            marker_x,
            dry,
            ice,
            mode,
            delay_ms,
            speed,
            survey_edge,
        } => {
            if !(0.1..=0.5).contains(speed) {
                return Err("requested speed must be 0.10 to 0.50 m/s".into());
            }
            let map = Map::load(dry, ice, args.motion)?;
            let seam = if *survey_edge {
                if !matches!(args.surface, Surface::DryToIce | Surface::IceToDry)
                    || args.motion != Motion::Forward
                    || !matches!(mode, Mode::Mapped)
                {
                    return Err("the load survey requires a forward mapped route across a material boundary".into());
                }
                survey(args, xml, out, sdf)?
            } else {
                course::seam(args.surface)
            };
            let (result, _) = run(
                *speed,
                Action::Stop {
                    map: &map,
                    seam,
                    marker: *marker_x,
                    mode: *mode,
                    delay: *delay_ms,
                },
                out,
                Some(*marker_x),
            )?;
            Ok(result)
        }
    }
}

#[cfg(test)]
#[path = "braking_tests.rs"]
mod tests;
