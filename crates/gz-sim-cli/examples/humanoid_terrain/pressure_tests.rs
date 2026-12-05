// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_physics::{BodySpec, DynamicBackend, Inertia, PlaneSpec, Shape};
use std::time::Duration;

#[test]
fn stationary_offset_masses_load_the_projected_com_in_both_pair_orders() -> Result<()> {
    // Left foot is allocated before its supporting floor, right after its sill.
    // These supports are translated in all three axes, so a foot-relative lever
    // or an absolute anchor translated twice cannot satisfy moment balance.
    let mut be = MultiFidelityBackend::new([0., 0., -9.81])?;
    let spawn_foot = |be: &mut MultiFidelityBackend, pos, center| {
        be.spawn_link(
            BodySpec {
                shape: Shape::Box {
                    half_extents: [0.125, 0.06, 0.05],
                },
                mass: Some(2.),
                position: pos,
                velocity: [0.; 3],
            },
            Default::default(),
            Some(Inertia {
                center,
                orientation: [0., 0., 0., 1.],
                tensor: [0.01, 0.02, 0.02, 0., 0., 0.],
            }),
        )
    };
    let offsets = [[0.045, -0.018, 0.], [-0.035, 0.02, 0.]];
    let left = spawn_foot(&mut be, [1.4, -0.8, 0.4], offsets[0])?;
    let floor = be.spawn_static_plane(PlaneSpec {
        size: [6.; 2],
        position: [2., -0.75, 0.35],
        orientation: [0., 0., 0., 1.],
    })?;
    let sill = be.spawn_link(
        BodySpec {
            shape: Shape::Box {
                half_extents: [0.3, 0.3, 0.025],
            },
            mass: None,
            position: [2.3, -0.7, 0.375],
            velocity: [0.; 3],
        },
        Default::default(),
        None,
    )?;
    let right = spawn_foot(&mut be, [2.25, -0.75, 0.45], offsets[1])?;
    let feet = [left, right];
    for foot in feet {
        be.keep_body_awake(foot)?;
    }
    let dt = Duration::from_micros(250);
    for _ in 0..800 {
        be.step(dt)?;
    }
    let mut sensor = FootPressure::new(feet, floor, Some(sill), true, false);
    for cut in 0..4 {
        be.step(dt)?;
        sensor.sample_cut(&be);
        for (foot, surface) in [(Foot::Left, Surface::Floor), (Foot::Right, Surface::Sill)] {
            assert!(sensor.points.iter().any(|p| p.substep == cut
                && p.foot as usize == foot as usize
                && matches!(
                    (p.surface, surface),
                    (Surface::Floor, Surface::Floor) | (Surface::Sill, Surface::Sill)
                )
                && p.normal_impulse_ns > 0.));
        }
    }
    let sample = Sample::default();
    let record = sensor.record(&sample);
    for i in 0..2 {
        let state = be.state(feet[i]).unwrap();
        let com = DVec3::from(state.position)
            + DQuat::from_array(state.orientation) * DVec3::from(offsets[i]);
        let point = DVec3::from(record.cop_world_m[i].unwrap());
        assert!(
            (point.truncate() - com.truncate()).length() < 0.001,
            "point {point} COM {com}"
        );
        assert!((point.z - [0.35, 0.4][i]).abs() < 0.002);
        let impulse = record
            .points
            .iter()
            .filter(|p| p.foot as usize == i)
            .map(|p| p.normal_z_on_foot * p.normal_impulse_ns)
            .sum::<f64>();
        assert!((impulse - 2. * 9.81 * 0.001).abs() < 1e-5);
    }
    // A later unloaded cut must not erase the earlier load; a new public
    // interval must drop that history and omit both centers entirely.
    let old = record.cop_world_m;
    for foot in feet {
        let mut state = be.state(foot).unwrap();
        state.position[2] += 1.;
        be.set_body_state(foot, state)?;
    }
    be.step(dt)?;
    sensor.sample_cut(&be);
    assert_eq!(sensor.record(&sample).cop_world_m, old);
    sensor.begin();
    sensor.sample_cut(&be);
    assert_eq!(sensor.record(&sample).cop_world_m, [None; 2]);
    Ok(())
}

#[test]
fn centers_integrate_loads_instead_of_averaging_sites_or_substeps() {
    let mut sensor = FootPressure::new(
        [BodyId::from_raw(1), BodyId::from_raw(2)],
        BodyId::from_raw(0),
        None,
        true,
        false,
    );
    for (substep, foot, x, z, j) in [
        (0, Foot::Left, 1., 1., 1.),
        (1, Foot::Left, 3., 0.5, 6.),
        (1, Foot::Left, 9., -1., 8.),
        (1, Foot::Right, 11., 0., 3.),
    ] {
        sensor.points.push(Point {
            substep,
            foot,
            surface: Surface::Floor,
            world_m: [x, 0., 0.],
            normal_z_on_foot: z,
            normal_impulse_ns: j,
        });
    }
    assert_eq!(
        sensor.record(&Sample::default()).cop_world_m,
        [Some([2.5, 0., 0.]), None]
    );
}

#[test]
fn journal_clock_and_policy_match_the_step_that_delivered_each_load() -> Result<()> {
    for (flags, expected, cuts) in [
        (vec![], "ordinary", 1),
        (vec!["--reference-substeps", "2"], "continuous_fine", 2),
        (
            vec!["--reference-substeps", "4", "--auto-landing"],
            "auto_landing",
            1,
        ),
        (
            vec!["--reference-substeps", "4", "--auto-transfer"],
            "auto_transfer",
            1,
        ),
        (
            vec!["--reference-substeps", "4", "--landing-window", "0..30"],
            "fixed_window",
            4,
        ),
    ] {
        let mut args = Args::parse_from(
            [
                "humanoid_terrain",
                "trial",
                "--continuous",
                "--ticks",
                "40",
                "--foot-pressure",
            ]
            .into_iter()
            .chain(flags),
        );
        let on = tempfile::tempdir()?;
        let with = run(&args, on.path())?;
        let file = std::fs::read_to_string(on.path().join("pressure.jsonl"))?;
        let rows: Vec<serde_json::Value> = file
            .lines()
            .map(serde_json::from_str)
            .collect::<std::result::Result<_, _>>()?;
        assert_eq!(rows.len(), 41);
        assert_eq!(rows[0]["substeps"], 0);
        assert_eq!(rows[0]["cop_world_m"], serde_json::json!([null, null]));
        assert_eq!(rows[30]["substeps"], cuts);
        assert_eq!(rows[30]["tick"], 30);
        assert_eq!(with.foot_pressure_policy, Some(expected));
        assert!(
            rows[30]["points"]
                .as_array()
                .unwrap()
                .iter()
                .all(|p| p["substep"].as_u64().unwrap() < cuts)
        );
        args.foot_pressure = false;
        let off = tempfile::tempdir()?;
        let without = run(&args, off.path())?;
        assert!(without.foot_pressure_policy.is_none());
        assert!(!off.path().join("pressure.jsonl").exists());
        assert_eq!(
            std::fs::read(on.path().join("trace.jsonl"))?,
            std::fs::read(off.path().join("trace.jsonl"))?
        );
    }
    Ok(())
}

#[test]
fn policy_centers_match_the_journal_without_storing_its_points() {
    for (journal, policy) in [(true, false), (true, true), (false, true)] {
        let mut sensor = FootPressure::new(
            [BodyId::from_raw(1), BodyId::from_raw(2)],
            BodyId::from_raw(0),
            None,
            journal,
            policy,
        );
        for (foot, x, impulse) in [
            (Foot::Right, 8., 1.),
            (Foot::Left, 2., 0.5),
            (Foot::Right, 0., 3.),
        ] {
            sensor.observe_point(Point {
                substep: 0,
                foot,
                surface: Surface::Floor,
                world_m: [x, 0., 0.],
                normal_z_on_foot: 1.,
                normal_impulse_ns: impulse,
            });
        }
        assert_eq!(sensor.centers(), [Some([2., 0., 0.]); 2]);
        assert_eq!(sensor.points.len(), if journal { 3 } else { 0 });
        sensor.begin();
        assert_eq!(sensor.centers(), [None; 2]);
        assert!(sensor.points.is_empty());
    }
}
