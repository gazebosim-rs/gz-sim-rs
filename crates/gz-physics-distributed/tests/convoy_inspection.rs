// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#[path = "../examples/support/inspection_series.rs"]
mod fixture;
use serde_json::Value;
use std::{error::Error, fs, path::Path, process::Command};

#[test]
fn comparison_locates_placement_then_pending_input_then_different_physics()
-> Result<(), Box<dyn Error + Send + Sync>> {
    let tmp = tempfile::tempdir()?;
    let data = tmp.path().join("series");
    fixture::generate(Path::new(env!("CARGO_BIN_EXE_physics_worker")), &data)?;
    let inspect = env!("CARGO_BIN_EXE_convoy_inspect");
    let manifest = data.join("series.json");
    let run = || {
        Command::new(inspect)
            .arg("--series")
            .arg(&manifest)
            .output()
    };
    let result = run()?;
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let series: Value = serde_json::from_slice(&result.stdout)?;
    assert_eq!(series["rows_checked"], 7);
    assert_eq!(series["first_archive_difference"]["row"], 1);
    assert_eq!(
        series["first_archive_difference"]["comparison"]["classification"],
        "placement_change"
    );
    assert_eq!(series["first_logical_difference"]["row"], 3);
    assert_eq!(
        series["first_logical_difference"]["comparison"]["classification"],
        "pending_input_change"
    );
    assert_eq!(series["first_physical_difference"]["row"], 4);
    let difference = &series["first_physical_difference"]["comparison"];
    assert_eq!(difference["classification"], "physical_divergence");
    assert_eq!(difference["left"]["tick"], 151);
    assert!(
        difference["physical_errors"]["max_linear_velocity_m_s"]
            .as_f64()
            .unwrap()
            > 0.
    );
    let ref_file = data.join("reference-151.gzmultisphere");
    let same = Command::new(inspect)
        .arg("--compare")
        .arg(&ref_file)
        .arg(&ref_file)
        .output()?;
    assert!(same.status.success());
    assert_eq!(
        serde_json::from_slice::<Value>(&same.stdout)?["classification"],
        "identical_archive"
    );
    let mut pairs: Vec<Value> = serde_json::from_slice(&fs::read(&manifest)?)?;
    pairs.swap(5, 6);
    fs::write(&manifest, serde_json::to_vec(&pairs)?)?;
    let backwards = run()?;
    assert!(!backwards.status.success());
    assert!(
        String::from_utf8_lossy(&backwards.stderr).contains("backwards checkpoint clock at row 7")
    );
    Ok(())
}

#[test]
fn inspector_distinguishes_clock_recipe_and_generation_between_published_cuts()
-> Result<(), Box<dyn Error + Send + Sync>> {
    use gz_physics_distributed::multi_sphere::MultiSpherePool;
    use gz_sim_scene::distributed_hinge::distributed_multi_sphere_spec;
    use serde_json::json;
    let root = tempfile::tempdir()?;
    let cwd = root.path();
    let run = |args: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_convoy_inspect"))
            .args(args)
            .current_dir(cwd)
            .output()
    };
    let report = |args: &[&str]| -> Result<Value, Box<dyn Error + Send + Sync>> {
        let output = run(args)?;
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        Ok(serde_json::from_slice(&output.stdout)?)
    };
    for flag in ["--help", "-h"] {
        let output = run(&[flag])?;
        assert!(output.status.success());
        assert!(String::from_utf8_lossy(&output.stdout).contains("--series MANIFEST.json"));
    }
    let spec = distributed_multi_sphere_spec(
        include_str!("../../../examples/distributed_sphere_pair_island.sdf"),
        "inspection.sdf",
        "default",
    )?;
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let mut pool = MultiSpherePool::create(worker, &cwd.join("one"), 3, spec)?;
    let copy = |name: &str| fs::copy(cwd.join("one/barrier.gzmultisphere"), cwd.join(name));
    copy("cold")?;
    pool.queue_effort(spec.hinge.joint_id, 0.25)?;
    copy("queued")?;
    let [hinge, sphere, _] = pool.owners();
    pool.transfer(sphere)?;
    pool.transfer(hinge)?;
    copy("same-effort")?;
    let generation = report(&["--compare", "queued", "same-effort"])?;
    assert_eq!(generation["classification"], "generation_change");
    assert_eq!(generation["equal"]["physical_observations"], true);
    pool.advance()?;
    copy("warm")?;
    let clock = report(&["--compare", "queued", "warm"])?;
    assert_eq!(clock["classification"], "clock_mismatch");
    assert!(clock["physical_errors"].is_null());
    let mut other_spec = spec;
    other_spec.spheres[0].mass *= 1.25;
    let other = MultiSpherePool::create(worker, &cwd.join("two"), 3, other_spec)?;
    let recipe = report(&["--compare", "cold", "two/barrier.gzmultisphere"])?;
    assert_eq!(recipe["classification"], "recipe_mismatch");
    fs::write(cwd.join("broken"), b"interrupted archive")?;
    for args in [
        &["--compare", "broken", "cold"][..],
        &["--compare", "cold", "broken"],
        &["broken"],
        &["--series", "missing.json"],
        &["--unsupported", "cold"],
    ] {
        assert!(!run(args)?.status.success(), "{args:?}");
    }
    let manifest = cwd.join("series.json");
    for (rows, reason) in [
        (json!([]), "empty checkpoint comparison series"),
        (
            json!([{"reference":"bad","candidate":"warm"}]),
            "row 1, bad",
        ),
        (
            json!([{"reference":"cold","candidate":"warm"},{"reference":"warm","candidate":"broken"}]),
            "row 2, broken",
        ),
    ] {
        fs::write(&manifest, serde_json::to_vec(&rows)?)?;
        let output = run(&["--series", "series.json"])?;
        assert!(!output.status.success());
        assert!(String::from_utf8_lossy(&output.stderr).contains(reason));
    }
    fs::write(
        &manifest,
        serde_json::to_vec(
            &json!([{"reference":"cold","candidate":"cold"},{"reference":"cold","candidate":"warm"}]),
        )?,
    )?;
    let series = report(&["--series", "series.json"])?;
    assert_eq!(series["rows_checked"], 2);
    assert_eq!(series["incomparable_physical_observations"], 1);
    assert!(series["first_physical_difference"].is_null());
    assert_eq!(pool.observation().hinge.tick, 1);
    assert_eq!(other.observation().hinge.tick, 0);
    assert_eq!(
        fs::read(cwd.join("warm"))?,
        fs::read(cwd.join("one/barrier.gzmultisphere"))?
    );
    Ok(())
}

#[test]
fn inspector_compares_si_units_and_identifies_unmatched_bodies_and_joints()
-> Result<(), Box<dyn Error + Send + Sync>> {
    use gz_physics_distributed::multi_sphere::MultiSpherePool;
    use gz_sim_scene::distributed_hinge::distributed_multi_sphere_spec;
    use serde_json::json;

    let root = tempfile::tempdir()?;
    let spec = distributed_multi_sphere_spec(
        include_str!("../../../examples/distributed_sphere_pair_island.sdf"),
        "inspection.sdf",
        "default",
    )?;
    let publish = |name: &str, recipe| -> Result<_, Box<dyn Error + Send + Sync>> {
        let folder = root.path().join(name);
        let pool = MultiSpherePool::create(
            Path::new(env!("CARGO_BIN_EXE_physics_worker")),
            &folder,
            3,
            recipe,
        )?;
        assert_eq!(pool.observation().hinge.tick, 0);
        Ok(folder.join("barrier.gzmultisphere"))
    };
    let run = |args: &[&Path]| -> Result<Value, Box<dyn Error + Send + Sync>> {
        let output = Command::new(env!("CARGO_BIN_EXE_convoy_inspect"))
            .args(args)
            .output()?;
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        Ok(serde_json::from_slice(&output.stdout)?)
    };
    let reference = publish("reference", spec)?;
    #[cfg(target_os = "linux")]
    {
        let before = fs::read(&reference)?;
        let output = Command::new(env!("CARGO_BIN_EXE_convoy_inspect"))
            .arg("--compare")
            .arg(&reference)
            .arg(&reference)
            .stdout(fs::OpenOptions::new().write(true).open("/dev/full")?)
            .stderr(std::process::Stdio::piped())
            .spawn()?
            .wait_with_output()?;
        assert_eq!(output.status.code(), Some(1), "{output:?}");
        assert!(String::from_utf8_lossy(&output.stderr).contains("No space left"));
        assert_eq!(fs::read(&reference)?, before);
    }
    let radians: f64 = 2.5e-10;
    let mut shifted = spec;
    let sphere = &mut shifted.spheres[0];
    sphere.position[0] += 0.003;
    sphere.position[1] -= 0.004;
    sphere.velocity[1] += 0.3;
    sphere.velocity[2] -= 0.4;
    sphere.angular_velocity[0] -= 0.12;
    sphere.angular_velocity[1] += 0.16;
    assert_eq!(sphere.orientation, [0., 0., 0., 1.]);
    sphere.orientation = [0., 0., (0.5 * radians).sin(), (0.5 * radians).cos()];
    let candidate = publish("shifted", shifted)?;
    let report = run(&[Path::new("--compare"), &reference, &candidate])?;
    assert_eq!(report["classification"], "recipe_mismatch");
    let errors = &report["physical_errors"];
    for (field, expected) in [
        ("max_position_m", 0.005),
        ("max_linear_velocity_m_s", 0.5),
        ("max_angular_velocity_rad_s", 0.2),
        ("max_rotation_rad", radians),
    ] {
        let actual = errors[field].as_f64().unwrap();
        assert!(
            (actual - expected).abs() <= expected * 1e-12,
            "{field}: {actual} versus {expected}"
        );
    }
    let mut rows = Vec::new();
    for name in ["body", "joint"] {
        let mut renamed = spec;
        if name == "body" {
            renamed.spheres[1].id += 1000;
        } else {
            renamed.hinge.joint_id -= 1;
        }
        let path = publish(name, renamed)?;
        let report = run(&[Path::new("--compare"), &reference, &path])?;
        assert_eq!(report["classification"], "body_or_joint_identity_mismatch");
        assert_eq!(report["equal"]["recipe"], false);
        assert!(report["equal"]["physical_observations"].is_null());
        assert!(report["physical_errors"].is_null());
        rows.push(json!({"reference":reference,"candidate":path}));
    }
    let manifest = root.path().join("pairs.json");
    fs::write(&manifest, serde_json::to_vec(&rows)?)?;
    let report = run(&[Path::new("--series"), &manifest])?;
    assert_eq!(report["incomparable_physical_observations"], 2);
    assert!(report["first_physical_difference"].is_null());
    assert_eq!(
        report["first_logical_difference"]["comparison"]["classification"],
        "body_or_joint_identity_mismatch"
    );
    Ok(())
}

#[test]
fn checkpoint_impulse_errors_match_momentum_at_an_isolated_two_sphere_impact()
-> Result<(), Box<dyn Error + Send + Sync>> {
    use gz_physics_distributed::multi_sphere::MultiSpherePool;
    use gz_sim_scene::distributed_hinge::distributed_multi_sphere_spec;

    let root = tempfile::tempdir()?;
    let collide = |name: &str,
                   axis: usize,
                   speed: f64,
                   slide: f64|
     -> Result<_, Box<dyn Error + Send + Sync>> {
        let mut spec = distributed_multi_sphere_spec(
            include_str!("../../../examples/distributed_sphere_pair_island.sdf"),
            "impact.sdf",
            "default",
        )?;
        let spacing = spec.spheres.iter().map(|b| b.radius).sum::<f64>() - 0.0002;
        for (i, body) in spec.spheres.iter_mut().enumerate() {
            let sign = if i == 0 { -1. } else { 1. };
            body.position = [0., 4., 0.];
            body.position[axis] += sign * spacing * 0.5;
            body.velocity = [0.; 3];
            body.velocity[axis] = -sign * speed;
            body.velocity[2] = sign * slide;
            body.angular_velocity = [0.; 3];
        }
        let dir = root.path().join(name);
        let mut pool = MultiSpherePool::create(
            Path::new(env!("CARGO_BIN_EXE_physics_worker")),
            &dir,
            3,
            spec,
        )?;
        let before = pool.observation().spheres[0].velocity;
        pool.advance()?;
        let sample = pool.observation();
        let contact = sample.sphere_reaction;
        assert!(contact.active && contact.normal_impulse > 0., "{contact:?}");
        assert!(sample.reactions.iter().flatten().all(|r| !r.active));
        for (component, (&u, &v)) in before.iter().zip(&sample.spheres[0].velocity).enumerate() {
            let delta_p = (v - u) * spec.spheres[0].mass;
            let impulse = contact.normal[component] * contact.normal_impulse
                + contact.tangent_impulse[component];
            assert!(
                (delta_p - impulse).abs() < 1e-9,
                "{name}: axis {component}, momentum {delta_p}, impulse {impulse}, {contact:?}"
            );
        }
        Ok((dir.join("barrier.gzmultisphere"), contact))
    };
    let (left, a) = collide("left", 0, 0.7, 0.)?;
    let (right, b) = collide("right", 1, 1.1, 0.3)?;
    let result = Command::new(env!("CARGO_BIN_EXE_convoy_inspect"))
        .arg("--compare")
        .arg(left)
        .arg(right)
        .output()?;
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let report: Value = serde_json::from_slice(&result.stdout)?;
    let e = &report["physical_errors"];
    let distance = |v: [f64; 3], w: [f64; 3]| {
        v.into_iter()
            .zip(w)
            .map(|(v, w)| (v - w).powi(2))
            .sum::<f64>()
            .sqrt()
    };
    for (field, expected) in [
        (
            "max_contact_normal_vector_error",
            distance(a.normal, b.normal),
        ),
        (
            "max_normal_impulse_n_s",
            (a.normal_impulse - b.normal_impulse).abs(),
        ),
        (
            "max_warmstart_normal_impulse_n_s",
            (a.warmstart_normal_impulse - b.warmstart_normal_impulse).abs(),
        ),
        (
            "max_tangent_impulse_n_s",
            distance(a.tangent_impulse, b.tangent_impulse),
        ),
    ] {
        let measured = e[field].as_f64().unwrap();
        assert!(
            (measured - expected).abs() < 1e-11,
            "{field}: measured {measured} expected {expected}"
        );
    }
    assert!(e["max_normal_impulse_n_s"].as_f64().unwrap() > 0.);
    assert!(e["max_tangent_impulse_n_s"].as_f64().unwrap() > 0.);
    eprintln!(
        "Isolated sphere impacts at 1 ms: normal error {} N·s, tangential error {} N·s",
        e["max_normal_impulse_n_s"], e["max_tangent_impulse_n_s"]
    );

    Ok(())
}
