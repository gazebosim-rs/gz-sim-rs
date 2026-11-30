// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Reclose a moving pair of articulated jaws after both pads lose the parcel.
#[path = "moving_grip_catch/compare.rs"]
mod compare;
#[path = "moving_grip_catch/control.rs"]
mod control;
#[path = "moving_grip_catch/impact.rs"]
mod impact;
#[path = "moving_grip_catch/landing.rs"]
mod landing;
#[path = "moving_grip_catch/landing_recorder.rs"]
mod landing_recorder;
#[path = "closed_loop_carry/payload.rs"]
mod payload;
#[path = "regrasp_setdown/rig.rs"]
mod rig;

use bevy_tasks::{ComputeTaskPool, TaskPoolBuilder};
use clap::Parser;
use control::{Case, END};
use gz_sim_scene::grasp_guard::{AirborneCatch, AirbornePhase as Phase, AirborneReading};
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step};
use rig::{Grid, Rig};
use serde::Serialize;
use std::{
    error::Error,
    fs,
    io::{BufWriter, Write},
    path::{Path, PathBuf},
    time::{Duration, Instant},
};
type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Parser)]
struct Args {
    #[arg(value_enum)]
    case: Case,
    /// A new directory for coarse/fine observations, replay archives and comparison.
    output: PathBuf,
    /// Bevy compute workers for this local run.
    #[arg(long, default_value_t=1, value_parser=clap::value_parser!(u16).range(1..=64))]
    threads: u16,
    /// Shift just the narrow receiver along world X, in micrometres from its authored position.
    #[arg(long, default_value_t=0, allow_hyphen_values=true, value_parser=clap::value_parser!(i32).range(-1000..=1000))]
    receiver_shift_um: i32,
    /// Refine ground impacts after the moving-jaw guard detects an irreversible miss.
    #[arg(long)]
    refine_landing: bool,
    #[arg(long, requires = "refine_landing", default_value_t = 200, value_parser=clap::value_parser!(u32).range(1..=800))]
    landing_steps: u32,
    /// Native solves on every reference tick when qualifying a refined landing.
    #[arg(long, requires = "refine_landing", default_value_t = 200, value_parser=clap::value_parser!(u32).range(1..=800))]
    reference_steps: u32,
    /// Repeat the fine approach and measure the first stand impact on four clocks.
    #[arg(long, conflicts_with = "refine_landing")]
    impact_study: bool,
    /// Reflect the three-dimensional incoming parcel state about the stand midplane.
    #[arg(long, conflicts_with_all = ["refine_landing", "impact_study"])]
    mirror_study: bool,
    /// Native subdivisions of the 200 µs public tick after the mirrored checkpoint.
    #[arg(long, requires = "mirror_study", default_value_t = 200, value_parser=clap::value_parser!(u32).range(1..=800))]
    mirror_steps: u32,
    /// Fixed-time PGS passes through the first millisecond of impact (four temporal steps stay fixed).
    #[arg(long, requires = "mirror_study", default_value_t = 1, value_parser=clap::value_parser!(u32).range(1..=32))]
    mirror_pgs: u32,
}
#[derive(Serialize)]
struct Metrics {
    fault_pad_v_m_s: f64,
    airborne_ticks: u32,
    detected_tick: Option<u32>,
    close_tick: Option<u32>,
    catch_tick: Option<u32>,
    place_tick: Option<u32>,
    max_airborne_drop_m: f64,
    catch_height_m: Option<f64>,
    ballistic_velocity_error_m_s: f64,
    peak_reclosure_tactile_slip_m_s: f64,
    catch_pad_vertical_ns: f64,
    last_deck_force_n: f64,
    last_basin_force_n: f64,
    first_receiver_tick: u32,
    #[serde(skip)]
    parcel_history: Vec<[f64; 3]>,
    last_jaw_force_n: [f64; 2],
    last_parcel_m: [f64; 3],
    final_phase: String,
    p95_step_us: f64,
}
fn run(
    case: Case,
    grid: Grid,
    xml: &str,
    dir: &Path,
    landing_steps: Option<u32>,
    mut study: Option<&mut impact::Study>,
) -> Result<Metrics> {
    if study.is_none() {
        fs::create_dir(dir)?;
    }
    let file = "moving_grip_catch.sdf";
    let sdf = sdformat::load_str(xml, file, &sdformat::NoResources)?;
    let mut sim = load_world_with_sdf_step(
        xml,
        file,
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    if let (Grid::Fine, Some(calls)) = (grid, landing_steps) {
        rig::interval::set_native_calls(&mut sim, calls)?;
    } else {
        rig::configure(&mut sim, grid)?;
    }
    let rig = Rig::new(&mut sim, false);
    let mut landing = landing_steps
        .filter(|_| grid == Grid::Adaptive)
        .map(|_| landing::Landing::bind(&sim, &sdf))
        .transpose()?;
    let mut recorder = landing_steps
        .map(|_| landing_recorder::Recorder::new(&sim, dir))
        .transpose()?;
    if let Some(r) = &mut recorder {
        r.record(&sim, &sdf, 0)?;
    }
    let visual = gz_sim_cli::ArchiveVisuals::new(&sim)?;
    let mut frames = vec![visual.frame(&sim, &sdf, "default", 1)?];
    let mut log = BufWriter::new(fs::File::create(dir.join("trace.csv"))?);
    writeln!(
        log,
        "tick,state,pad_z_m,pad_vz_m_s,parcel_z_m,parcel_vz_m_s,left_n,right_n,receiver_n,left_vertical_n,right_vertical_n,gap_m,clearance_m,native_steps"
    )?;
    let mut c = AirborneCatch::new(rig::DT * case.delay(), 0.074, case.mass() * 9.81).unwrap();
    let mut phase = Phase::Holding;
    let (mut sensed, mut closed, mut caught, mut placed) = (None, None, None, None);
    let mut first_loss = None;
    let mut ballistic_max = 0.0_f64;
    let mut tactile_slip = 0.0_f64;
    rig.drive(&mut sim, [7.; 2], (0.56 + case.mass()) * 9.81)?;
    let mut fault_v = 0.;
    let mut relative_at_fault = 0.;
    let mut max_drop = 0.0_f64;
    let mut catch_j = 0.;
    let mut catch_height = None;
    let mut airborne_ticks = 0;
    let mut costs = Vec::new();
    let mut native_calls = 0_u64;
    let mut deck = 0.;
    let mut basin = 0.;
    let mut arrival = None;
    let mut transfer = false;
    let mut history = Vec::with_capacity(END as usize);
    let mut final_jaw = [0.; 2];
    let mut final_position = [0.; 3];
    for tick in 1..=END {
        let t = Instant::now();
        sim.step_exact(1)?;
        costs.push(t.elapsed().as_secs_f64() * 1e6);
        let o = rig.read(&sim);
        native_calls += u64::from(o.native);
        if let Some(r) = &mut recorder {
            r.record(&sim, &sdf, tick)?;
        }
        let relative_z = o.parcel_com[2] - o.pad_z;
        let relative_v = o.parcel_velocity[2] - o.pad_v;
        phase = c.observe(
            rig::DT,
            AirborneReading {
                jaw_n: o.jaw,
                relative_z_m: relative_z,
                relative_v_m_s: relative_v,
                receiver_n: o.receiver,
            },
        );
        match phase {
            Phase::Sensed => {
                sensed.get_or_insert(tick);
            }
            Phase::Closing => {
                closed.get_or_insert(tick);
            }
            Phase::Caught => {
                caught.get_or_insert(tick);
            }
            Phase::Placed => {
                placed.get_or_insert(tick);
            }
            _ => {}
        }
        if tick < END
            && let (Grid::Adaptive, Some(policy), Some(calls)) = (grid, &mut landing, landing_steps)
        {
            policy.prepare(&mut sim, phase, o.other_vertical, calls)?;
        }
        history.push(o.parcel_com);
        if tick > case.fault() && o.receiver > 0.2 * case.mass() * 9.81 {
            arrival.get_or_insert(tick);
            transfer |= phase == Phase::Caught;
        }
        let jaw = match phase {
            Phase::Caught if transfer => 0.05,
            Phase::Holding if tick < case.fault() => 7.,
            Phase::Closing | Phase::Caught => 7.,
            _ => -3.5,
        };
        let free = o.jaw.iter().all(|n| *n < 0.01) && o.receiver < 0.01;
        if tick > case.fault() && closed.is_none() && free && phase != Phase::Missed {
            let (first, v) = *first_loss.get_or_insert((tick, o.parcel_velocity[2]));
            ballistic_max = ballistic_max.max(
                (o.parcel_velocity[2] - v + 9.81 * f64::from(tick - first) * rig::DT.as_secs_f64())
                    .abs(),
            );
        }
        if tick >= case.fault()
            && phase == Phase::Closing
            && let Some(v) = rig.tactile(&sim)
        {
            tactile_slip = tactile_slip.max(v.abs());
        }
        if tick == case.fault() {
            fault_v = o.pad_v;
            relative_at_fault = relative_z;
        }
        if tick >= case.fault() && caught.is_none() && phase != Phase::Missed {
            max_drop = max_drop.max(relative_at_fault - relative_z);
            if o.jaw.iter().all(|n| *n < 0.01) && o.receiver < 0.01 {
                airborne_ticks += 1;
            }
        }
        if closed.is_some_and(|start| tick > start)
            && caught.is_none_or(|end| tick <= end)
            && phase != Phase::Missed
        {
            catch_j += o.pad_vertical.iter().sum::<f64>() * rig::DT.as_secs_f64();
        }
        if caught == Some(tick) {
            catch_height = Some(o.parcel_com[2]);
        }
        let holding = (phase == Phase::Holding && tick < case.fault())
            || matches!(phase, Phase::Closing | Phase::Caught);
        let lift = control::lift_force(tick, o.pad_z, o.pad_v, case.mass(), holding);
        rig.drive(&mut sim, [jaw; 2], lift)?;
        if let Some(probe) = study.as_deref_mut() {
            probe.after_tick(&mut sim, tick, dir, &o, jaw, lift)?;
        }
        writeln!(
            log,
            "{tick},{:?},{},{},{},{},{},{},{},{},{},{},{},{}",
            phase,
            o.pad_z,
            o.pad_v,
            o.parcel_com[2],
            o.parcel_velocity[2],
            o.jaw[0],
            o.jaw[1],
            o.receiver,
            o.pad_vertical[0],
            o.pad_vertical[1],
            o.pad_gap,
            o.clearance,
            o.native
        )?;
        if tick % 50 == 0 || (study.is_some() && (impact::CUT..=impact::CUT + 53).contains(&tick)) {
            frames.push(visual.frame(&sim, &sdf, "default", frames.len() as u64 + 1)?);
        }
        if tick > END - 200 {
            deck += o.receiver / 200.;
            basin += o.other_vertical / 200.;
            for (f, n) in final_jaw.iter_mut().zip(o.jaw) {
                *f += n / 200.;
            }
        }
        final_position = o.parcel_com;
    }
    log.flush()?;
    if let Some(r) = recorder {
        r.finish(dir)?;
    }
    if let Some(l) = landing {
        fs::write(
            dir.join("landing.json"),
            serde_json::to_vec_pretty(&l.counts)?,
        )?;
    }
    gz_sim_cli::export_archive_at(
        &dir.join("replay"),
        visual.files(),
        sim.epoch(),
        Duration::ZERO,
        frames,
    )?;
    costs.sort_by(f64::total_cmp);
    if let Some(calls) = landing_steps {
        let report = serde_json::json!({"requested_native_calls":calls,"public_ticks":costs.len(),"actual_native_calls":native_calls,"physics_step_time_ms":costs.iter().sum::<f64>()/1000.,"physics_p95_us":costs[(costs.len()*95).div_ceil(100)-1]});
        fs::write(
            dir.join("landing-cost.json"),
            serde_json::to_vec_pretty(&report)?,
        )?;
    }
    Ok(Metrics {
        fault_pad_v_m_s: fault_v,
        airborne_ticks,
        detected_tick: sensed,
        close_tick: closed,
        catch_tick: caught,
        place_tick: placed,
        max_airborne_drop_m: max_drop,
        catch_height_m: catch_height,
        ballistic_velocity_error_m_s: ballistic_max,
        peak_reclosure_tactile_slip_m_s: tactile_slip,
        catch_pad_vertical_ns: catch_j,
        last_deck_force_n: deck,
        last_basin_force_n: basin,
        first_receiver_tick: arrival.unwrap_or(END),
        parcel_history: history,
        last_jaw_force_n: final_jaw,
        last_parcel_m: final_position,
        final_phase: format!("{phase:?}"),
        p95_step_us: costs[(costs.len() * 95).div_ceil(100) - 1],
    })
}
fn run_study(xml: &str, dir: &Path, study: &mut impact::Study) -> Result<()> {
    run(Case::Miss, Grid::Fine, xml, dir, None, Some(study)).map(|_| ())
}

fn main() -> Result<()> {
    let args = Args::parse();
    ComputeTaskPool::get_or_init(|| {
        TaskPoolBuilder::new()
            .num_threads(usize::from(args.threads))
            .build()
    });
    if (args.impact_study || args.mirror_study) && args.case != Case::Miss {
        return Err("impact study requires the missed catch".into());
    }
    fs::create_dir(&args.output)?;
    // A broad lower plate catches a parcel that tips off the narrow receiver.
    let basin = r#"<model name="catch_basin"><static>true</static><link name="floor">
      <pose>0 0 0.22 0 0 0</pose>
      <collision name="plate"><geometry><box><size>0.36 0.20 0.01</size></box></geometry></collision>
      <visual name="plate"><geometry><box><size>0.36 0.20 0.01</size></box></geometry>
      <material><diffuse>0.35 0.40 0.44 1</diffuse></material></visual>
      </link></model></world>"#;
    let xml = rig::world(
        args.case.mass(),
        false,
        0.003 + f64::from(args.receiver_shift_um) * 1e-6,
        0.,
        0.2875,
        false,
    )?
    .replace("  </world>", basin);
    fs::write(args.output.join("world.sdf"), &xml)?;
    if args.mirror_study {
        return impact::mirror::execute(&xml, &args.output, args.mirror_steps, args.mirror_pgs);
    }
    if args.impact_study {
        return impact::execute(&xml, &args.output);
    }
    let public = run(
        args.case,
        Grid::Adaptive,
        &xml,
        &args.output.join("adaptive"),
        args.refine_landing.then_some(args.landing_steps),
        None,
    )?;
    let reference = run(
        args.case,
        Grid::Fine,
        &xml,
        &args.output.join("fine"),
        args.refine_landing.then_some(args.reference_steps),
        None,
    )?;
    let comparison = compare::compare(args.case, &public, &reference);
    let mut summary = serde_json::json!({"case":args.case,"adaptive":public,"fine":reference,"comparison":comparison});
    let placement_pass = if args.refine_landing && args.case == Case::Miss {
        let pass =
            comparison.final_position_error_m < 0.010 && comparison.max_path_error_full_m < 0.030;
        summary["landing_accuracy"] = serde_json::json!({"landing_steps":args.landing_steps,"reference_steps":args.reference_steps,"endpoint_limit_m":0.010,"peak_path_limit_m":0.030,"pass":pass});
        pass
    } else {
        true
    };
    let json = serde_json::to_string_pretty(&summary)?;
    fs::write(args.output.join("summary.json"), &json)?;
    println!("{json}");
    if !comparison.pass || !placement_pass {
        return Err("moving catch exceeded its qualification limits".into());
    }
    Ok(())
}
