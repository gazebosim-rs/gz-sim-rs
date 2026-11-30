// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use sensing::Wheel;

#[test]
fn cap_uses_loaded_contacts_preserves_curvature_and_allows_braking() {
    let mut s = Sample {
        forward_m_s: 0.1,
        ..Default::default()
    };
    let demand = [0.4, 0.8];
    s.wheels[0] = Wheel {
        slip_m_s: 1.5,
        ..Default::default()
    };
    assert_eq!(course::command(demand, &s, true), demand);
    s.wheels[0].normal_ns = 0.02;
    assert_eq!(course::command(demand, &s, false), demand);
    assert_eq!(course::command([0., 0.], &s, true), [0., 0.]);
    let out = course::command(demand, &s, true);
    assert!((out[0] - 0.14).abs() < 1e-10);
    assert_eq!(out[1], out[0] * 2.);
    assert!((course::command([-0.4, 0.], &s, true)[0] + 0.04).abs() < 1e-10);
}

#[test]
fn intervals_preserve_support_impulse_and_use_load_weighted_slip() {
    let mut first = Sample::default();
    let mut second = Sample::default();
    first.wheels[0] = Wheel {
        normal_ns: 0.25,
        slip_m_s: 2.,
        exit_load_ns: 0.1,
    };
    second.wheels[0] = Wheel {
        normal_ns: 0.75,
        slip_m_s: 0.,
        exit_load_ns: 0.4,
    };
    sensing::combine(&first, &mut second);
    assert_eq!(
        second.wheels[0],
        Wheel {
            normal_ns: 1.,
            slip_m_s: 0.5,
            exit_load_ns: 0.5
        }
    );
    assert_eq!(second.wheels[1], Wheel::default());
}

fn result(surface: &str, flags: &[&str]) -> Result<Value> {
    let root = tempfile::tempdir()?;
    let out = root.path().join("walk");
    let make_args = || {
        Args::parse_from(
            ["drive", out.to_str().unwrap(), "--surface", surface]
                .into_iter()
                .chain(flags.iter().copied()),
        )
    };
    run(make_args())?;
    assert!(run(make_args()).is_err());
    Ok(serde_json::from_slice(&fs::read(out.join("result.json"))?)?)
}

#[test]
fn grounded_wheels_measure_asymmetric_slip_and_opposite_yaw() -> Result<()> {
    let left = result("left-ice", &["--verify-reset"])?;
    let right = result("right-ice", &[])?;
    let limited = result("left-ice", &["--governor", "--half-step"])?;
    let slip = |r: &Value, i: usize| r["loaded_slip_path_m"][i].as_f64().unwrap();
    assert!(slip(&left, 0) > 1. && slip(&left, 1) < 0.005);
    assert!(slip(&right, 1) > 1. && slip(&right, 0) < 0.005);
    assert!(left["final_yaw_rad"].as_f64().unwrap() > 0.8);
    assert!(right["final_yaw_rad"].as_f64().unwrap() < -0.8);
    assert!(slip(&limited, 0) < 0.35);
    Ok(())
}

#[test]
fn airborne_encoders_cannot_request_a_traction_cut() -> Result<()> {
    let s = result("stand", &["--governor", "--motion", "reverse"])?;
    assert_eq!(s["wheel_normal_impulse_ns"], json!([0., 0.]));
    assert_eq!(s["limited_ticks"], 0);
    assert!(s["peak_encoder_position_error_m"].as_f64().unwrap() > 1.);
    Ok(())
}

#[test]
fn production_inputs_require_an_intact_physical_vehicle_and_supports() -> Result<()> {
    use gz_sim_scene::{BodyHandle, Name};
    let args = Args::parse_from(["drive", "out"]);
    let xml = course::world(&args);
    let load = || {
        load_world_with_sdf_step(
            &xml,
            "test.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::MultiFidelity,
        )
    };
    let mut links: Vec<_> = course::TILES
        .iter()
        .map(|s| format!("default::{s}::surface"))
        .collect();
    links
        .extend(["chassis", "left_wheel", "right_wheel"].map(|s| format!("default::vehicle::{s}")));
    for name in &links {
        let mut sim = load()?;
        let entity = sim
            .world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == *name))
            .unwrap()
            .id();
        sim.world_mut().entity_mut(entity).remove::<BodyHandle>();
        assert!(Rig::bind(&sim).is_err());
        sim.world_mut().entity_mut(entity).remove::<Name>();
        assert!(Rig::bind(&sim).is_err());
    }
    let mut sim = load()?;
    let model = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::vehicle"))
        .unwrap()
        .id();
    sim.world_mut().entity_mut(model).remove::<EntityId>();
    assert!(Rig::bind(&sim).is_err());
    sim.world_mut().entity_mut(model).remove::<Name>();
    let sdf = sdformat::load_str(&xml, "test.sdf", &sdformat::NoResources)?;
    assert!(drive(&mut sim, &sdf, &args, false).is_err());
    for name in &links[4..] {
        let mut sim = load()?;
        let rig = Rig::bind(&sim)?;
        let id = sim
            .world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == *name))
            .unwrap()
            .get::<BodyHandle>()
            .unwrap()
            .id();
        assert!(sim.world_mut().resource_mut::<PhysicsBackend>().remove(id));
        assert!(rig.observe(&sim, 1).is_err());
        assert!(drive(&mut sim, &sdf, &args, false).is_err());
    }
    Ok(())
}

#[test]
fn invalid_worlds_incomplete_reset_and_blocked_writes_are_errors() -> Result<()> {
    let root = tempfile::tempdir()?;
    let args = Args::parse_from(["drive", "out"]);
    let xml = course::world(&args);
    assert!(execute(&args, root.path(), "<oops").is_err());
    assert!(
        execute(
            &args,
            root.path(),
            &xml.replace("world name=\"default\"", "world name=\"other\"")
        )
        .is_err()
    );
    assert!(verify_repeat(&[Sample::default()], &[]).is_err());
    assert!(
        verify_repeat(
            &[Sample::default()],
            &[Sample {
                ms: 1,
                ..Default::default()
            }]
        )
        .is_err()
    );
    let bad = root.path().join("missing/out");
    assert!(run(Args::parse_from(["drive", bad.to_str().unwrap()])).is_err());
    for file in [
        "world.sdf",
        "trace.jsonl",
        "result.json",
        "timings.json",
        "replay",
    ] {
        let dest = tempfile::tempdir_in(root.path())?;
        fs::create_dir(dest.path().join(file))?;
        assert!(execute(&args, dest.path(), &xml).is_err(), "{file}");
    }
    Ok(())
}
