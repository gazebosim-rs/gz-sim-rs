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
