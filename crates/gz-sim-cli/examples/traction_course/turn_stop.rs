// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Contact-triggered braking in a turn, with a continuous fine replay of each external command.
use super::*;

const START_MS: u64 = 500;
const TURN_MS: u64 = 1700;
const SCHEDULED_STOP_MS: u64 = 3500;
const HOLD: usize = 200;
const TIMEOUT_MS: u64 = 30_000;

#[derive(Default)]
struct Driver {
    sliding_ticks: u32,
    brake: Option<(u64, &'static str)>,
}

impl Driver {
    // Only the measured wheel motion and load are available to the controller.
    fn command(&mut self, ms: u64, wheels: &[sensing::Wheel; 2]) -> [f64; 2] {
        if self.brake.is_some() || ms < START_MS {
            return [0., 0.];
        }
        if ms < TURN_MS {
            return [0.50, 0.];
        }
        if wheels
            .iter()
            .any(|w| w.normal_ns > 0.0001 && w.slip_m_s > 0.22)
        {
            self.sliding_ticks += 1;
        } else {
            self.sliding_ticks = 0;
        }
        if self.sliding_ticks >= 20 {
            self.brake = Some((ms, "loaded-slip"));
        } else if ms >= SCHEDULED_STOP_MS {
            self.brake = Some((ms, "timed-stop"));
        } else {
            return [0.35, 0.80];
        }
        [0., 0.]
    }
}

fn angle(delta: f64) -> f64 {
    delta.sin().atan2(delta.cos())
}

fn quiet(prev: &Sample, end: &Sample) -> bool {
    end.speed_m_s < 0.005 && angle(end.yaw_rad - prev.yaw_rad).abs() < 0.00001
}

struct Run {
    trial: Trial,
    rig: Rig,
    rest_ticks: usize,
}

impl Run {
    fn new(sim: &Simulation) -> Result<Self> {
        let rig = Rig::bind(sim)?;
        Ok(Self {
            trial: Trial {
                samples: vec![rig.observe(sim, 0)?],
                frames: Vec::new(),
                costs: Vec::new(),
            },
            rig,
            rest_ticks: 0,
        })
    }

    fn step(
        &mut self,
        sim: &mut Simulation,
        cmd: [f64; 2],
        substeps: usize,
        braking: bool,
    ) -> Result<()> {
        let prev = self.trial.samples.last_mut().expect("initial observation");
        prev.command = cmd;
        let ms = prev.ms + 1;
        let start = Instant::now();
        set_diff_drive_command(sim, self.rig.id, cmd[0], cmd[1])?;
        let mut wheels = [sensing::Wheel::default(); 2];
        let mut native_step = || -> Result<Sample> {
            sim.step_exact(1)?;
            let s = self.rig.observe(sim, ms)?;
            for (total, w) in wheels.iter_mut().zip(s.wheels) {
                total.normal_ns += w.normal_ns;
                total.exit_load_ns += w.exit_load_ns;
                // Integrate tangential distance using the native clock, including unloaded steps as zero.
                total.slip_m_s += w.slip_m_s / substeps as f64;
            }
            Ok(s)
        };
        let mut s = native_step()?;
        for _ in 1..substeps {
            s = native_step()?;
        }
        s.wheels = wheels;
        self.trial.costs.push(start.elapsed().as_nanos() as u64);
        self.rest_ticks = if braking && quiet(prev, &s) {
            self.rest_ticks + 1
        } else {
            0
        };
        self.trial.samples.push(s);
        Ok(())
    }

    fn frame(&mut self, sim: &Simulation, sdf: &sdformat::Sdf) -> Result<()> {
        self.trial.frames.push(gz_sim_cli::primitive_frame(
            sim,
            sdf,
            "default",
            self.trial.frames.len() as u64 + 1,
        )?);
        Ok(())
    }

    fn stop_ms(&self) -> usize {
        self.trial.samples.len() - self.rest_ticks
    }

    fn save(self, out: &Path, fine: bool) -> Result<()> {
        let prefix = if fine { "fine-" } else { "" };
        let mut file = BufWriter::new(File::create(out.join(format!("{prefix}trace.jsonl")))?);
        for s in self.trial.samples {
            serde_json::to_writer(&mut file, &s)?;
            file.write_all(b"\n")?;
        }
        file.flush()?;
        gz_sim_cli::export_archive(
            &out.join(format!("{prefix}replay")),
            Default::default(),
            self.trial.frames,
        )?;
        Ok(())
    }
}

#[derive(Serialize)]
struct Metrics {
    stop_ms: usize,
    braking_path_m: f64,
    heading_rad: f64,
    loaded_slip_m: [f64; 2],
    first_exit_load_ms: [Option<u64>; 2],
    p95_step_ns: u64,
}

fn metrics(run: &Run, brake: usize, end_cost: usize) -> Metrics {
    let stop = run.stop_ms();
    let samples = &run.trial.samples[..=stop];
    let path = samples[brake..]
        .windows(2)
        .map(|p| DVec2::from(p[0].axle_m).distance(p[1].axle_m.into()))
        .sum();
    let mut timing = run.trial.costs[brake..end_cost].to_vec();
    timing.sort_unstable();
    Metrics {
        stop_ms: stop,
        braking_path_m: path,
        heading_rad: samples[stop].yaw_rad,
        loaded_slip_m: std::array::from_fn(|i| {
            samples[1..]
                .iter()
                .map(|s| s.wheels[i].slip_m_s * 0.001)
                .sum()
        }),
        first_exit_load_ms: std::array::from_fn(|i| {
            samples
                .iter()
                .find(|s| s.wheels[i].exit_load_ns > 0.0001)
                .map(|s| s.ms)
        }),
        p95_step_ns: timing[(timing.len() * 95).div_ceil(100) - 1],
    }
}

pub(super) fn execute(
    seam_x: f64,
    args: &Args,
    out: &Path,
    xml: &str,
    sdf: &sdformat::Sdf,
    sim: &mut Simulation,
) -> Result<Value> {
    if !(0.95..=1.35).contains(&seam_x)
        || !matches!(args.surface, Surface::DryToIce | Surface::Dry)
        || args.half_step
        || args.governor
        || args.motion != Motion::Forward
    {
        return Err("turn-stop requires a seam from 0.95 to 1.35 m, dry-to-ice or dry, and its own turn and physics clocks".into());
    }
    let fine_xml = xml.replace(">0.001</max_step_size>", ">0.00025</max_step_size>");
    if fine_xml == xml {
        return Err("turn-stop requires a 1 ms primary clock".into());
    }
    let mut fine = load_world_with_sdf_step(
        &fine_xml,
        "turn-fine.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    let paired = |sim: &mut Simulation, fine: &mut Simulation, record: bool| -> Result<_> {
        let mut driver = Driver::default();
        let mut primary = Run::new(sim)?;
        let mut reference = Run::new(fine)?;
        for ms in 0..=TIMEOUT_MS {
            let end = primary.rest_ticks >= HOLD && reference.rest_ticks >= HOLD;
            let sample = primary.trial.samples.last().expect("initial observation");
            let cmd = driver.command(ms, &sample.wheels);
            let brake = driver.brake.map(|p| p.0);
            if record && (ms % 50 == 0 || ms == TURN_MS || brake == Some(ms) || end) {
                primary.frame(sim, sdf)?;
                reference.frame(fine, sdf)?;
            }
            if end {
                return Ok((
                    primary,
                    reference,
                    driver.brake.expect("rest requires braking"),
                ));
            }
            if ms == TIMEOUT_MS {
                break;
            }
            // Alternate execution order to avoid consistently timing one world first.
            if ms % 2 == 0 {
                primary.step(sim, cmd, 1, brake.is_some())?;
                reference.step(fine, cmd, 4, brake.is_some())?;
            } else {
                reference.step(fine, cmd, 4, brake.is_some())?;
                primary.step(sim, cmd, 1, brake.is_some())?;
            }
        }
        Err("turn-stop exceeded 30 simulated seconds before both robots settled".into())
    };
    let (primary, reference, (brake, trigger)) = paired(sim, &mut fine, true)?;
    if args.verify_reset {
        sim.reset()?;
        fine.reset()?;
        let (a, b, _) = paired(sim, &mut fine, false)?;
        verify_repeat(&primary.trial.samples, &a.trial.samples)?;
        verify_repeat(&reference.trial.samples, &b.trial.samples)?;
    }
    let end_cost = primary.stop_ms().max(reference.stop_ms());
    let p = metrics(&primary, brake as usize, end_cost);
    let r = metrics(&reference, brake as usize, end_cost);
    let report = json!({
        "surface":args.surface, "seam_x_m":seam_x, "turn_ms":TURN_MS, "brake_ms":brake, "trigger":trigger,
        "public_command_ms":1, "primary_step_ms":1., "fine_step_ms":0.25, "primary":p, "fine":r,
        "difference":{"braking_path_m":p.braking_path_m-r.braking_path_m,"heading_rad":angle(p.heading_rad-r.heading_rad),
        "loaded_slip_m":[p.loaded_slip_m[0]-r.loaded_slip_m[0],p.loaded_slip_m[1]-r.loaded_slip_m[1]]}
    });
    fs::write(out.join("world.sdf"), xml)?;
    fs::write(out.join("result.json"), serde_json::to_vec_pretty(&report)?)?;
    fs::write(
        out.join("timings.json"),
        serde_json::to_vec(
            &json!({"primary_ns":primary.trial.costs,"fine_ns":reference.trial.costs}),
        )?,
    )?;
    primary.save(out, false)?;
    reference.save(out, true)?;
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn brake_requires_consecutive_loaded_slip_and_latches() {
        let mut driver = Driver::default();
        let mut wheels = [sensing::Wheel::default(); 2];
        wheels[1].slip_m_s = 1.;
        for ms in TURN_MS..TURN_MS + 30 {
            assert_ne!(driver.command(ms, &wheels), [0., 0.]);
        }
        wheels[1].normal_ns = 0.001;
        for ms in TURN_MS + 30..TURN_MS + 49 {
            assert_ne!(driver.command(ms, &wheels), [0., 0.]);
        }
        wheels[1].slip_m_s = 0.22;
        driver.command(TURN_MS + 49, &wheels);
        wheels[1].slip_m_s = 0.23;
        for ms in TURN_MS + 50..TURN_MS + 69 {
            assert_ne!(driver.command(ms, &wheels), [0., 0.]);
        }
        assert_eq!(driver.command(TURN_MS + 69, &wheels), [0., 0.]);
        assert_eq!(driver.command(TURN_MS + 70, &Default::default()), [0., 0.]);
        assert_eq!(driver.brake, Some((TURN_MS + 69, "loaded-slip")));
    }

    #[test]
    fn settling_requires_translation_and_rotation_including_at_heading_wrap() {
        use std::f64::consts::PI;
        let prev = Sample {
            yaw_rad: PI - 0.000001,
            ..Default::default()
        };
        let mut end = Sample {
            yaw_rad: -PI + 0.000001,
            ..Default::default()
        };
        assert!(quiet(&prev, &end));
        end.speed_m_s = 0.005;
        assert!(!quiet(&prev, &end));
        end.speed_m_s = 0.;
        end.yaw_rad += 0.00002;
        assert!(!quiet(&prev, &end));
    }

    #[test]
    fn both_wheels_cross_in_the_turn_and_dry_steering_does_not_trigger_the_brake() -> Result<()> {
        let root = tempfile::tempdir()?;
        for (name, surface, seam) in [
            ("cross", "dry-to-ice", "1.07"),
            ("split", "dry-to-ice", "1.28"),
            ("dry", "dry", "1.07"),
        ] {
            let output = root.path().join(name);
            let mut flags = vec!["drive", output.to_str().unwrap(), "--surface", surface];
            if name == "cross" {
                flags.push("--verify-reset");
            }
            flags.extend(["turn-stop", "--seam-x", seam]);
            let args = Args::parse_from(flags);
            if name == "cross" {
                assert_eq!(
                    course::world(&args),
                    include_str!("../../../../examples/worlds/local_wheel_turn_stop.sdf")
                );
            }
            run(args)?;
            let result: Value = serde_json::from_slice(&fs::read(output.join("result.json"))?)?;
            let brake = result["brake_ms"].as_u64().unwrap();
            let enter = &result["primary"]["first_exit_load_ms"];
            let trigger = &result["trigger"];
            match name {
                "cross" => {
                    assert_eq!(trigger, "loaded-slip");
                    let mut times = enter
                        .as_array()
                        .unwrap()
                        .iter()
                        .map(|v| v.as_u64().unwrap());
                    let left = times.next().unwrap();
                    let right = times.next().unwrap();
                    assert!(TURN_MS < right && right < left && left < brake);
                }
                "split" => {
                    assert_eq!(trigger, "loaded-slip");
                    assert!(enter[0].is_null() && enter[1].as_u64().unwrap() < brake);
                }
                _ => {
                    assert_eq!(trigger, "timed-stop");
                    assert_eq!(brake, SCHEDULED_STOP_MS);
                }
            }
            let difference = &result["difference"];
            assert!(difference["braking_path_m"].as_f64().unwrap().abs() < 0.02);
            assert!(difference["heading_rad"].as_f64().unwrap().abs() < 1_f64.to_radians());
            assert!(
                difference["loaded_slip_m"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .all(|x| x.as_f64().unwrap().abs() < 0.02)
            );
            assert!(result["primary"]["p95_step_ns"].as_u64().unwrap() > 0);
            assert!(result["fine"]["p95_step_ns"].as_u64().unwrap() > 0);
        }
        Ok(())
    }

    #[test]
    fn invalid_seams_and_incompatible_controls_leave_no_output() {
        let temp = tempfile::tempdir().unwrap();
        let out = temp.path().join("out");
        for flags in [
            vec!["--surface", "left-ice", "turn-stop"],
            vec!["--half-step", "turn-stop"],
            vec!["--governor", "turn-stop"],
            vec!["--motion", "reverse", "turn-stop"],
            vec!["turn-stop", "--seam-x", "1.36"],
            vec!["turn-stop", "--seam-x", "0.94"],
        ] {
            let args = Args::parse_from(["drive", out.to_str().unwrap()].into_iter().chain(flags));
            assert!(run(args).is_err());
            assert!(!out.exists());
        }
    }
}

#[cfg(test)]
#[path = "turn_stop_errors.rs"]
mod errors;
