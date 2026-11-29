// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Measure four discrete trigger volumes and ordinary Bevy observations on a prescribed SDF fleet.
#[cfg(target_os = "linux")]
#[path = "kinematic_gates/cache_placement.rs"]
mod cache_placement;
#[allow(dead_code)]
#[path = "../../gz-sim-scene/examples/support/fleet_observation.rs"]
mod fleet;
#[path = "kinematic_gates/motion_read.rs"]
mod motion_read;
#[allow(dead_code)]
#[path = "../../gz-physics-distributed/examples/support/primitive_replay_view.rs"]
mod primitive_replay_view;

use bevy_ecs::prelude::*;
use clap::{Parser, ValueEnum};
use gz_physics::{BodyId, PhysicsBackend};
use gz_sim_core::{EntityId, Phase, UpdateInfo};
use gz_sim_scene::{BodyHandle, ImuSample, LocalPose, Name, Velocity, WorldPose};
use serde_json::json;
use std::{error::Error, fs, hint::black_box, path::PathBuf, time::Instant};

const GATES: [[f64; 2]; 4] = [[0.7, 0.], [-0.2, 4.], [1.0, 8.], [0.25, 10.]];
const HALF: [f64; 3] = [0.05, 0.40, 0.15];
#[derive(Clone, Copy, ValueEnum)]
enum Reader {
    Sparse,
    Full,
    /// Consume every public pose and velocity using ordinary ECS rows.
    Scalar,
    /// Consume the same fields from borrowed component columns.
    Bulk,
}
#[derive(Parser)]
struct Args {
    #[arg(long, default_value_t = 100_000)]
    decks: usize,
    #[arg(long, default_value_t = 240)]
    ticks: usize,
    #[arg(long, value_enum, default_value = "sparse")]
    reader: Reader,
    /// Combine native link and flat hierarchy publication on the swept warehouse.
    #[arg(long, requires = "swept")]
    fused_publication: bool,
    /// On Linux, place workers on distinct allowed cores sharing one L3 cache.
    /// Prefer the most cores and then the largest cache.
    #[arg(long)]
    prefer_shared_cache: bool,
    /// Arrange decks on a square 4 m grid and sweep four sensors across their lanes.
    #[arg(long)]
    swept: bool,
    /// Remove a deck at a paused boundary and check restoration after a loaded reset.
    #[arg(long)]
    check_lifecycle: bool,
    #[arg(long)]
    replay: Option<PathBuf>,
}

#[derive(Resource, Default)]
struct GateReadings {
    swept: bool,
    centers_y: [f64; 4],
    members: [Vec<BodyId>; 4],
    calls: u64,
    transitions: Vec<(u64, usize, bool)>,
    elapsed_ns: u64,
}

fn sample_gates(
    info: Res<UpdateInfo>,
    backend: Res<PhysicsBackend>,
    mut sensor: ResMut<GateReadings>,
) {
    let start = Instant::now();
    for (i, [x, y]) in GATES.into_iter().enumerate() {
        // Oscillate across the lane. The endpoint probes miss a deck in
        // the lane even when the sensor traverses its entire width.
        let (start_y, end_y) = scan_path(info.start_time, info.sim_time, y, sensor.swept);
        sensor.centers_y[i] = end_y;
        let min = [x - HALF[0], start_y - HALF[1], -HALF[2]];
        let max = [x + HALF[0], start_y + HALF[1], HALF[2]];
        let hits = if sensor.swept {
            // Translate the starting query into the bodies' end-of-tick frame.
            let shift = 0.25 * info.dt.as_secs_f64();
            backend.bodies_swept_by_aabb(
                [min[0] + shift, min[1], min[2]],
                [max[0] + shift, max[1], max[2]],
                [-shift, end_y - start_y, 0.],
            )
        } else {
            backend.bodies_overlapping_aabb(min, max)
        }
        .expect("finite registered trigger");
        if sensor.members[i] != hits {
            sensor
                .transitions
                .push((info.iteration, i, !hits.is_empty()));
        }
        sensor.members[i] = hits;
    }
    sensor.calls += 1;
    sensor.elapsed_ns = start.elapsed().as_nanos() as u64;
}

fn scan_path(
    start: std::time::Duration,
    end: std::time::Duration,
    y: f64,
    swept: bool,
) -> (f64, f64) {
    let at = |t: std::time::Duration| {
        if !swept {
            y
        } else if (t.as_millis() / 10).is_multiple_of(2) {
            y - 1.05
        } else {
            y + 1.05
        }
    };
    (at(start), at(end))
}

fn record(tick: usize, decks: &[[f64; 3]; 3], sensor: &GateReadings) -> (String, String) {
    let mut view = primitive_replay_view::View::default();
    for (i, p) in decks.iter().enumerate() {
        view.cuboid(
            10 + 2 * i as u64,
            &format!("deck_{i}"),
            *p,
            [1., 1., 0.2],
            [0.26, 0.57, 0.69, 1.],
        );
    }
    for (i, [x, _]) in GATES.into_iter().enumerate() {
        let y = sensor.centers_y[i];
        view.cuboid(
            20 + 4 * i as u64,
            &format!("gate_{i}"),
            [x, y, 0.],
            HALF.map(|v| 2. * v),
            [0.92, 0.66, 0.19, 1.],
        );
        let z = if sensor.members[i].is_empty() {
            -0.32
        } else {
            0.44
        };
        view.cuboid(
            22 + 4 * i as u64,
            &format!("occupied_{i}"),
            [x, y, z],
            [0.12; 3],
            [0.30, 0.93, 0.40, 1.],
        );
    }
    view.finish(tick as u64)
}

fn run(args: Args) -> Result<(), Box<dyn Error>> {
    if args.decks < 3 || args.ticks == 0 {
        return Err("at least three decks and one measured tick are required".into());
    }
    if args.swept && args.decks > 100_000 {
        return Err("the warehouse supports up to 100000 decks".into());
    }
    let last_tick = args
        .ticks
        .checked_add(20)
        .ok_or("tick count overflows the warm-up interval")?;
    let mut sim = if args.swept {
        // Fill columns from y=0 with one deck per 4 m square cell.
        let side = args.decks.isqrt();
        let columns = (side + usize::from(side * side != args.decks)).max(3);
        fleet::grid_scene_with_publication(
            args.decks,
            false,
            columns,
            true,
            true,
            args.fused_publication,
        )?
    } else {
        fleet::scene(args.decks, false)?
    };
    sim.world_mut().insert_resource(GateReadings {
        swept: args.swept,
        ..Default::default()
    });
    sim.add_systems(Phase::Publish, sample_gates);
    let ids = [0, 1, 2].map(|n| {
        let name = format!("default::deck_{n}::body");
        let e = sim
            .world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|v| v.0 == name))
            .unwrap();
        (
            e.id(),
            e.get::<EntityId>().unwrap().get(),
            e.get::<BodyHandle>().unwrap().id(),
        )
    });
    let imu = sim
        .world()
        .iter_entities()
        .find(|e| {
            e.get::<Name>()
                .is_some_and(|n| n.0 == "default::deck_0::body::imu")
        })
        .unwrap()
        .id();
    let mut poses = sim
        .world_mut()
        .query::<(&EntityId, &WorldPose, &LocalPose)>();
    let mut twists = sim.world_mut().query::<&Velocity>();
    let mut scalar = motion_read::Scalar::new(sim.world_mut());
    let mut columns = gz_sim_scene::MotionColumns::new(sim.world_mut());
    let mut motion_samples = Vec::new();
    let mut times = Vec::new();
    let mut first_step = [0; 2];
    let mut first_digest = String::new();
    let mut frames = Vec::new();
    let mut trace = Vec::new();
    if let Some(out) = &args.replay {
        fs::create_dir(out)?;
    }
    let first = usize::from(args.replay.is_none());
    for tick in first..=last_tick {
        let start = Instant::now();
        if tick == 0 {
            sim.set_paused(true);
            sim.tick()?;
            sim.set_paused(false);
        } else {
            sim.step_exact(1)?;
        }
        let world = sim.world();
        let readout = world.resource::<GateReadings>();
        let state = ids.map(|(entity, id, _)| {
            let e = world.entity(entity);
            assert_eq!(e.get::<EntityId>().unwrap().get(), id);
            assert_eq!(e.get::<Velocity>().unwrap().linear, [0.25, 0., 0.]);
            black_box(e.get::<LocalPose>().unwrap());
            e.get::<WorldPose>().unwrap().translation
        });
        let time = sim.elapsed();
        let x = 0.25 * time.as_secs_f64();
        for (i, [gate_x, gate_y]) in GATES.into_iter().enumerate() {
            let start = time.saturating_sub(std::time::Duration::from_millis(10));
            let (from, to) = scan_path(start, time, gate_y, args.swept);
            let expected: Vec<_> = ids
                .iter()
                .enumerate()
                .filter(|(j, _)| {
                    let y = 4. * (*j as f64);
                    if to == from {
                        return x - 0.5 <= gate_x + HALF[0]
                            && x + 0.5 >= gate_x - HALF[0]
                            && y - 0.5 <= to + HALF[1]
                            && y + 0.5 >= to - HALF[1];
                    }
                    // Solve the y crossing window first, then evaluate actual
                    // deck x at both ends. This oracle uses no backend bounds.
                    let a = (y - 0.5 - HALF[1] - from) / (to - from);
                    let b = (y + 0.5 + HALF[1] - from) / (to - from);
                    let lo = a.min(b).max(0.);
                    let hi = a.max(b).min(1.);
                    let x_at =
                        |t| 0.25 * start.as_secs_f64() + (x - 0.25 * start.as_secs_f64()) * t;
                    lo <= hi
                        && x_at(lo) - 0.5 <= gate_x + HALF[0]
                        && x_at(hi) + 0.5 >= gate_x - HALF[0]
                })
                .map(|(_, (_, _, id))| *id)
                .collect();
            assert_eq!(readout.members[i], expected);
        }
        if tick != 0 {
            let sample = world.get::<ImuSample>(imu).unwrap();
            assert_eq!(sample.time, time);
            assert_eq!(
                sample.reading.as_ref().unwrap().specific_force,
                [0., 0., 9.81]
            );
        }
        let native = world.resource::<PhysicsBackend>();
        let ray = native
            .cast_ray([x + 0.35, 0., 1.], [0., 0., -1.], 2., None)?
            .unwrap();
        assert!((ray - 0.9).abs() < 1e-12);
        if matches!(args.reader, Reader::Full) {
            for (id, w, l) in poses.iter(world) {
                black_box((id.get(), *w, *l));
            }
            for v in twists.iter(world) {
                black_box(*v);
            }
        }
        let observation = match args.reader {
            Reader::Bulk | Reader::Scalar => {
                let timer = Instant::now();
                let sum = if matches!(args.reader, Reader::Bulk) {
                    motion_read::bulk(&mut columns, world)
                } else {
                    scalar.read(world)
                };
                Some((sum, timer.elapsed().as_nanos() as u64))
            }
            _ => None,
        };
        let elapsed = [start.elapsed().as_nanos() as u64, readout.elapsed_ns];
        if tick == 1 {
            first_step = elapsed;
            if args.check_lifecycle {
                first_digest = public_state_digest(world);
            }
        }
        if tick > 20 {
            times.push(elapsed);
            if let Some(sample) = observation {
                motion_samples.push(sample);
            }
        }
        if args.replay.is_some() {
            frames.push(record(tick, &state, readout));
            trace.push(json!({"tick":tick,"time_ns":time.as_nanos(),"decks":state,"occupied":readout.members.each_ref().map(|v| !v.is_empty()),"gate_y":readout.centers_y,"body_ids":readout.members.each_ref().map(|v| v.iter().map(|id| id.raw()).collect::<Vec<_>>())}));
        }
    }
    let sensor = sim.world().resource::<GateReadings>();
    if let Some(out) = args.replay {
        gz_sim_cli::export_archive(&out.join("replay"), Default::default(), frames)?;
        fs::write(out.join("trace.json"), serde_json::to_vec(&trace)?)?;
    }
    let mut result = json!({"decks":args.decks,"swept":args.swept,"step_ns":10_000_000,"warmup":20,"poses":poses.iter(sim.world()).count(),"twists":twists.iter(sim.world()).count(),"calls":sensor.calls,"transitions":sensor.transitions,"sample_columns":["total_ns","four_gates_ns"],"first_advancing_step":first_step,"samples":times});
    if !motion_samples.is_empty() {
        result["motion_samples"] = serde_json::to_value(motion_samples)?;
    }
    if args.check_lifecycle {
        let last_digest = public_state_digest(sim.world());
        lifecycle(&mut sim, ids[1].1, ids[1].2)?;
        let reset_digest = public_state_digest(sim.world());
        assert_eq!(reset_digest, first_digest);
        result["lifecycle"] = json!({"removed_while_paused":true,"first_sha256":first_digest,"last_sha256":last_digest,"reset_first_sha256":reset_digest});
    }
    println!("{result}");
    Ok(())
}

// Sort by public identity so archetype moves and thread scheduling cannot
// reorder the bytes. Inventory and all public pose/twist components are hashed.
fn public_state_digest(world: &World) -> String {
    use sha2::{Digest, Sha256};
    let mut rows: Vec<_> = world
        .iter_entities()
        .filter_map(|e| {
            Some((
                e.get::<EntityId>()?.get(),
                e.get::<WorldPose>()?,
                e.get::<LocalPose>()?,
                e.get::<Velocity>(),
            ))
        })
        .collect();
    rows.sort_unstable_by_key(|r| r.0);
    let mut digest = Sha256::new();
    for (id, w, l, velocity) in rows {
        digest.update(id.to_le_bytes());
        for pose in [w, &l.0] {
            for n in pose.translation.into_iter().chain(pose.rotation) {
                digest.update(n.to_le_bytes());
            }
        }
        digest.update([u8::from(velocity.is_some())]);
        if let Some(v) = velocity {
            for n in v.linear.into_iter().chain(v.angular) {
                digest.update(n.to_le_bytes());
            }
        }
    }
    format!("{:x}", digest.finalize())
}

fn lifecycle(
    sim: &mut gz_sim_core::Simulation,
    link_id: u64,
    body: BodyId,
) -> Result<(), Box<dyn Error>> {
    let model = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::deck_1"))
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    let lookup = |sim: &gz_sim_core::Simulation, x: f64| {
        let start = [x, 2., 0.];
        sim.world()
            .resource::<PhysicsBackend>()
            .bodies_swept_by_aabb(start, start, [0., 4., 0.])
    };
    let x = sim
        .world()
        .resource::<PhysicsBackend>()
        .state(body)
        .unwrap()
        .position[0];
    assert_eq!(lookup(sim, x)?, [body]);
    sim.set_paused(true);
    let time = sim.elapsed();
    let removed = gz_sim_scene::remove_model(sim, model)?;
    assert!(removed.contains(&link_id));
    sim.tick()?;
    assert_eq!(sim.elapsed(), time);
    assert!(lookup(sim, x)?.is_empty());
    gz_sim_scene::reset_loaded_world(sim, |_| ())?;
    let link = gz_sim_core::entity_by_id(sim.world(), link_id).unwrap();
    let restored = sim.world().get::<BodyHandle>(link).unwrap().id();
    sim.step_exact(1)?;
    assert_eq!(lookup(sim, 0.0025)?, [restored]);
    assert_eq!(
        sim.world().get::<WorldPose>(link).unwrap().translation,
        [0.0025, 4., 0.]
    );
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let args = Args::parse();
    if args.prefer_shared_cache {
        #[cfg(target_os = "linux")]
        cache_placement::apply()?;
        #[cfg(not(target_os = "linux"))]
        return Err("--prefer-shared-cache requires Linux CPU topology and affinity".into());
    }
    run(args)
}

#[cfg(test)]
mod tests {
    use super::*;
    use gz_sim_scene::{queue_link_world_velocity, reset_loaded_world};

    #[test]
    fn cross_a_gate_then_change_velocity_while_paused_and_repeat_after_reset() {
        let mut sim = fleet::scene(256, false).unwrap();
        sim.world_mut().init_resource::<GateReadings>();
        sim.add_systems(Phase::Publish, sample_gates);
        let id = sim
            .world()
            .iter_entities()
            .find(|e| {
                e.get::<Name>()
                    .is_some_and(|n| n.0 == "default::deck_0::body")
            })
            .unwrap()
            .get::<EntityId>()
            .unwrap()
            .get();
        sim.step_exact(100).unwrap();
        let before = sim.world().resource::<GateReadings>().transitions.clone();
        assert!(!sim.world().resource::<GateReadings>().members[0].is_empty());
        sim.set_paused(true);
        queue_link_world_velocity(&mut sim, id, [-1., 0., 0.], [0.; 3]).unwrap();
        sim.tick().unwrap();
        assert_eq!(sim.world().resource::<GateReadings>().transitions, before);
        sim.step_exact(20).unwrap();
        assert!(sim.world().resource::<GateReadings>().members[0].is_empty());
        reset_loaded_world(&mut sim, |_| ()).unwrap();
        *sim.world_mut().resource_mut::<GateReadings>() = GateReadings::default();
        sim.step_exact(100).unwrap();
        assert_eq!(sim.world().resource::<GateReadings>().transitions, before);
    }

    #[test]
    fn recorded_callbacks_include_the_initial_occupancy_and_both_clocked_crossings() {
        let tmp = tempfile::tempdir().unwrap();
        let output = tmp.path().join("run");
        run(Args {
            fused_publication: false,
            prefer_shared_cache: false,
            decks: 3,
            swept: false,
            check_lifecycle: false,
            ticks: 160,
            reader: Reader::Full,
            replay: Some(output.clone()),
        })
        .unwrap();
        let frames: serde_json::Value =
            serde_json::from_slice(&fs::read(output.join("trace.json")).unwrap()).unwrap();
        let rows = frames.as_array().unwrap();
        assert_eq!(rows.len(), 181);
        for (tick, occupancy) in [
            (0, [false, true, false, false]),
            (60, [true, true, false, false]),
            (141, [true, false, false, false]),
            (180, [true, false, true, false]),
        ] {
            assert_eq!(rows[tick]["time_ns"], tick as u64 * 10_000_000);
            assert_eq!(rows[tick]["occupied"], serde_json::json!(occupancy));
        }
        run(Args {
            fused_publication: false,
            prefer_shared_cache: false,
            decks: 3,
            swept: false,
            check_lifecycle: false,
            ticks: 1,
            reader: Reader::Sparse,
            replay: None,
        })
        .unwrap();
    }

    #[test]
    fn crossing_between_samples_survives_removal_and_reset() {
        let tmp = tempfile::tempdir().unwrap();
        let out = tmp.path().join("warehouse");
        run(Args {
            fused_publication: false,
            prefer_shared_cache: false,
            decks: 256,
            ticks: 160,
            reader: Reader::Full,
            swept: true,
            check_lifecycle: true,
            replay: Some(out.clone()),
        })
        .unwrap();
        let rows: serde_json::Value =
            serde_json::from_slice(&fs::read(out.join("trace.json")).unwrap()).unwrap();
        assert_eq!(rows[0]["occupied"][1], false);
        assert_eq!(rows[1]["occupied"][1], true);
        assert_eq!(rows[1]["gate_y"][1], 5.05);
    }

    #[test]
    fn invalid_sizes_and_existing_output_are_refused() {
        assert!(
            run(Args {
                fused_publication: false,
                prefer_shared_cache: false,
                decks: 100_001,
                ticks: 1,
                reader: Reader::Sparse,
                swept: true,
                check_lifecycle: false,
                replay: None
            })
            .is_err()
        );
        for (decks, ticks) in [(2, 1), (3, 0), (3, usize::MAX)] {
            assert!(
                run(Args {
                    fused_publication: false,
                    prefer_shared_cache: false,
                    decks,
                    swept: false,
                    check_lifecycle: false,
                    ticks,
                    reader: Reader::Sparse,
                    replay: None
                })
                .is_err()
            );
        }
        assert!(
            run(Args {
                fused_publication: false,
                prefer_shared_cache: false,
                decks: 3,
                swept: false,
                check_lifecycle: false,
                ticks: 1,
                reader: Reader::Full,
                replay: Some(std::env::current_dir().unwrap())
            })
            .is_err()
        );
    }
}

#[cfg(test)]
#[path = "kinematic_gates/motion_read_tests.rs"]
mod motion_read_tests;
