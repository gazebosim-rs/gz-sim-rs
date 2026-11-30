// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn constant(surface: Surface, k: f64) -> Curve {
    Curve {
        version: 1,
        surface,
        motion: Motion::Forward,
        points: [0.2_f64, 0.35, 0.5].map(|v| Point {
            speed_m_s: v,
            distance_m: k * v * v,
        }),
    }
}

#[test]
fn profile_admission_and_interpolation() -> Result<()> {
    let mut c = constant(Surface::Dry, 2.);
    c.check(Surface::Dry, Motion::Forward)?;
    assert!(c.check(Surface::Ice, Motion::Forward).is_err());
    assert!(c.check(Surface::Dry, Motion::Reverse).is_err());
    c.version = 2;
    assert!(c.check(Surface::Dry, Motion::Forward).is_err());
    c.version = 1;
    for v in [0., 0.05, 0.2, 0.32, 0.35, 0.499, 0.51] {
        assert!((c.distance(v) - 2. * v * v).abs() < 1e-12);
        assert!((c.interpolate(c.distance(v), true) - v * v).abs() < 1e-12);
    }
    for (v, d) in [
        (f64::NAN, 1.),
        (0.4, f64::INFINITY),
        (0.2, 0.3),
        (0.35, 0.01),
    ] {
        c.points[1] = Point {
            speed_m_s: v,
            distance_m: d,
        };
        assert!(c.check(Surface::Dry, Motion::Forward).is_err());
    }
    Ok(())
}

#[test]
fn crossing_integrates_work_on_the_correct_side_in_both_directions() {
    let m = Map {
        dry: constant(Surface::Dry, 1.),
        ice: constant(Surface::Ice, 4.),
    };
    let route = Surface::DryToIce;
    let x = course::seam(route);
    for (pos, sign, expected) in [
        (x, 1., 1.),
        (x, -1., 0.25),
        (x - 0.5, 1., 0.25),
        (x - 0.125, 1., 0.625),
        (x + 0.5, -1., 0.625),
        (x + 0.4, 1., 1.),
        (x - 0.2, -1., 0.25),
    ] {
        assert!((m.distance(route, x, pos, 0.5, sign) - expected).abs() < 1e-12);
    }
    assert_eq!(m.distance(Surface::Dry, x, x, 0.5, 1.), 0.25);
    assert_eq!(m.distance(Surface::Ice, x, x, 0.5, 1.), 1.);
    assert!((m.distance(Surface::IceToDry, 0.64, 0.64 - 0.5, 0.5, 1.) - 0.625).abs() < 1e-12);
}

#[test]
fn invalid_routes_files_and_profiles_fail_without_publishing_a_trial() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let dir = temp.path();
    write(dir, "dry", &constant(Surface::Dry, 1.))?;
    write(dir, "ice", &constant(Surface::Ice, 4.))?;
    fs::write(dir.join("bad"), b"broken")?;
    let path = |s: &str| dir.join(s).display().to_string();
    let trial = |flags: &[&str]| {
        let output = path("out");
        let args = Args::parse_from(
            ["drive", output.as_str()]
                .into_iter()
                .chain(flags.iter().copied()),
        );
        assert!(run(args).is_err());
        assert!(!dir.join("out").exists());
    };
    for extra in [
        &["--governor"][..],
        &["--motion", "turn"],
        &["--surface", "stand"],
        &["--surface", "left-ice"],
        &[],
    ] {
        let mut flags = extra.to_vec();
        flags.push("calibrate-brake");
        trial(&flags);
    }
    for (d, i, x, v) in [
        ("dry", "missing", "1.5", "0.4"),
        ("bad", "ice", "1.5", "0.4"),
        ("ice", "dry", "1.5", "0.4"),
        ("dry", "ice", "1.5", "0.8"),
        ("dry", "ice", "0", "0.4"),
    ] {
        trial(&[
            "stop-at",
            "--dry",
            &path(d),
            "--ice",
            &path(i),
            "--marker-x",
            x,
            "--speed",
            v,
        ]);
    }
    Ok(())
}

#[test]
fn physical_profiles_stop_the_stock_robot_on_held_out_routes() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let trial = |name: &str, flags: &[&str]| -> Result<PathBuf> {
        let out = dir.path().join(name);
        let args = Args::parse_from(
            ["drive", out.to_str().unwrap()]
                .into_iter()
                .chain(flags.iter().copied()),
        );
        run(args)?;
        Ok(out)
    };
    let dry = trial("dry", &["--surface", "dry", "calibrate-brake"])?.join("profile.json");
    let ice = trial("ice", &["--surface", "ice", "calibrate-brake"])?.join("profile.json");
    for (n, surface, mode, delay, fine, survey) in [
        ("ice", "ice", "mapped", "100", false, false),
        ("dry", "dry", "mapped", "0", false, false),
        ("edge", "dry-to-ice", "mapped", "0", true, true),
        ("line", "dry-to-ice", "at-line", "0", false, false),
    ] {
        let mut args = vec!["--surface", surface, "--verify-reset"];
        if fine {
            args.push("--half-step");
        }
        args.extend([
            "stop-at",
            "--speed",
            "0.42",
            "--marker-x",
            "1.55",
            "--dry",
            dry.to_str().unwrap(),
            "--ice",
            ice.to_str().unwrap(),
            "--mode",
            mode,
            "--delay-ms",
            delay,
        ]);
        if survey {
            args.push("--survey-edge");
        }
        let path = trial(&format!("stop-{n}"), &args)?;
        let result: Value = serde_json::from_slice(&fs::read(path.join("result.json"))?)?;
        let error = result["signed_marker_error_m"].as_f64().unwrap();
        if mode == "at-line" {
            assert!(error > 1.);
        } else {
            assert!(error.abs() < 0.05, "{n} {error}");
        }
        let rows = fs::read_to_string(path.join("trace.jsonl"))?
            .lines()
            .map(serde_json::from_str)
            .collect::<std::result::Result<Vec<Value>, _>>()?;
        let trigger = result["trigger_ms"].as_u64().unwrap() as usize;
        let brake = result["zero_command_ms"].as_u64().unwrap() as usize;
        assert_eq!(brake - trigger, delay.parse::<usize>()?);
        for (i, row) in rows.iter().enumerate() {
            assert_eq!(row["ms"], i);
            assert_eq!(
                row["command"],
                if (500..brake).contains(&i) {
                    json!([0.42, 0.])
                } else {
                    json!([0., 0.])
                }
            );
        }
        assert!(
            rows[rows.len() - 150..]
                .iter()
                .all(|r| r["speed_m_s"].as_f64().unwrap() < 0.005)
        );
        let last = rows.last().unwrap()["axle_m"][0].as_f64().unwrap();
        assert!((last - 1.55 - error).abs() < 1e-12);
        let frames = fs::read_to_string(path.join("replay/frames.jsonl"))?;
        let mut observed = Vec::new();
        for line in frames.lines() {
            let rec: Value = serde_json::from_str(line)?;
            if rec["kind"] != "frame" {
                continue;
            }
            let scene: Value = serde_json::from_str(rec["scene"].as_str().unwrap())?;
            let ms = (scene["seconds"].as_u64().unwrap() * 1000
                + scene["nanoseconds"].as_u64().unwrap() / 1_000_000) as usize;
            observed.push(ms);
            let visuals = scene["visuals"].as_array().unwrap();
            let center = |side| {
                visuals
                    .iter()
                    .find(|v| v["name"] == format!("default::vehicle::{side}_wheel::visual"))
                    .unwrap()["translation"][0]
                    .as_f64()
                    .unwrap()
            };
            assert!(
                ((center("left") + center("right")) * 0.5
                    - rows[ms]["axle_m"][0].as_f64().unwrap())
                .abs()
                    < 1e-7
            );
        }
        assert_eq!(observed.last(), Some(&(rows.len() - 1)));
        assert!(observed.contains(&trigger) && observed.contains(&brake));
    }
    Ok(())
}

#[test]
fn blocked_storage_and_missing_ground_do_not_report_a_successful_stop() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let load = |xml: &str| {
        load_world_with_sdf_step(
            xml,
            "test.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::MultiFidelity,
        )
    };
    let base = Args::parse_from(["course", "out", "--surface", "dry"]);
    let xml = course::world(&base);
    let sdf = sdformat::load_str(&xml, "test.sdf", &sdformat::NoResources)?;
    let mut sim = load(&xml)?;
    let bad_world = xml.replace("approach_left", "missing_tile");
    let mut broken = load(&bad_world)?;
    assert!(episode(&base, &mut broken, &sdf, 0.3, &Action::Calibrate, false).is_err());
    assert!(survey(&base, &bad_world, dir.path(), &sdf).is_err());
    assert!(survey(&base, "invalid", dir.path(), &sdf).is_err());
    let mut stand = Args::parse_from(["course", "out", "--surface", "stand"]);
    let stand_xml = course::world(&stand);
    let mut stand_sim = load(&stand_xml)?;
    assert!(episode(&stand, &mut stand_sim, &sdf, 0.5, &Action::Calibrate, false).is_err());
    assert!(survey(&stand, &stand_xml, dir.path(), &sdf).is_err());
    for name in ["survey.json", "survey-replay"] {
        let temp = tempfile::tempdir_in(dir.path())?;
        fs::create_dir(temp.path().join(name))?;
        assert!(survey(&base, &xml, temp.path(), &sdf).is_err());
    }
    for name in [
        "world.sdf",
        "slow",
        "profile.json",
        "slow/trace.jsonl",
        "slow/replay",
        "slow/timings.json",
        "slow/result.json",
    ] {
        let temp = tempfile::tempdir_in(dir.path())?;
        if name == "slow" {
            fs::write(temp.path().join(name), "file")?;
        } else {
            fs::create_dir_all(temp.path().join(name))?;
        }
        let mut sim = load(&xml)?;
        assert!(
            execute(
                &Study::CalibrateBrake,
                &base,
                temp.path(),
                &xml,
                &sdf,
                &mut sim
            )
            .is_err(),
            "{name}"
        );
    }
    let dry = dir.path().join("dry");
    let ice = dir.path().join("ice");
    write(dir.path(), "dry", &constant(Surface::Dry, 1.))?;
    write(dir.path(), "ice", &constant(Surface::Ice, 4.))?;
    let mut study = Study::StopAt {
        marker_x: 1.4,
        dry,
        ice,
        mode: Mode::Mapped,
        delay_ms: 0,
        speed: 0.4,
        survey_edge: true,
    };
    assert!(execute(&study, &base, dir.path(), &xml, &sdf, &mut sim).is_err());
    stand.surface = Surface::DryToIce;
    if let Study::StopAt { mode, .. } = &mut study {
        *mode = Mode::Dry;
    }
    assert!(execute(&study, &stand, dir.path(), &xml, &sdf, &mut sim).is_err());
    let mut current = Sample {
        ms: 20,
        forward_m_s: 0.25,
        ..Default::default()
    };
    let prev = Sample {
        forward_m_s: 0.25,
        ..Default::default()
    };
    assert_eq!(approach(&current, &prev, 1., 0.4, 100), (0.025, 0.25));
    current.encoder_ms = 20;
    current.encoder_pose[0] = 0.01;
    assert!(approach(&current, &prev, 1., 0.5, 100).0 > 0.025);
    Ok(())
}
