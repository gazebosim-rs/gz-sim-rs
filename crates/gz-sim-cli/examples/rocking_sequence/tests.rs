// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn one_command_matches_independent_solutions_and_mirrors() -> Result<()> {
    let mut json = Vec::new();
    write_report(&mut json, cases())?;
    let report: serde_json::Value = serde_json::from_slice(&json)?;
    let trials = report["trials"].as_array().unwrap();
    assert_eq!(trials.len(), 5);
    for t in trials {
        let landings = t["single_step"].as_array().unwrap();
        assert_eq!(landings.len(), 5);
        let mut time = 0.;
        let mut normal = 1.;
        for (i, e) in landings.iter().enumerate() {
            let t = e["time_s"].as_f64().unwrap();
            let n = e["normal_impulse_ns"].as_f64().unwrap();
            assert!(t > time && t < 0.2 && n > 0. && n < normal);
            assert!(
                (n - trials[0]["single_step"][i]["normal_impulse_ns"]
                    .as_f64()
                    .unwrap())
                .abs()
                    < 1e-9
            );
            time = t;
            normal = n;
        }
    }
    Ok(())
}

#[test]
fn ordinary_rocking_reset_pause_and_removal() -> Result<()> {
    let mut s = Scene::new(cases().next().unwrap())?;
    let dt = Duration::from_millis(200);
    let w = &mut s.world;
    assert!(w.track_rocking_ankle(s.joint, s.leg).is_err());
    w.track_rocking_ankle(s.joint, s.plane)?;
    w.step(dt)?;
    w.step(Duration::ZERO)?;
    let expected = w.take_rocking_sequence().unwrap();
    assert_eq!(expected.impacts.len(), 5);
    assert!(w.take_rocking_sequence().is_none());
    w.reset()?;
    w.step(dt)?;
    assert_eq!(w.take_rocking_sequence(), Some(expected));
    w.reset()?;
    w.step(dt)?;
    w.reset()?;
    assert!(w.take_rocking_sequence().is_none());
    w.step(dt)?;
    assert!(w.remove_joint(s.joint));
    assert!(w.take_rocking_sequence().is_none());
    w.step(Duration::from_millis(1))?;
    Ok(())
}

#[test]
fn touchdown_grid_matches_manual_refinement_with_held_torque() -> Result<()> {
    let c = cases().next().unwrap();
    let build = || {
        Scene::with_motion(
            c,
            HZ + 0.00865,
            c.leg_z() + 0.00865,
            [0., 0., -1.],
            DQuat::IDENTITY,
        )
    };
    let mut auto = build()?;
    let mut direct = build()?;
    let w = &mut auto.world;
    let d = &mut direct.world;
    let (foot, plane) = (auto.body, auto.plane);
    assert!(w.refine_foot_landings(&[], plane, 4).is_err());
    assert!(w.refine_foot_landings(&[foot], plane, 1).is_err());
    assert!(w.refine_foot_landings(&[foot, foot], plane, 4).is_err());
    assert!(w.refine_foot_landings(&[foot], auto.leg, 4).is_err());
    w.refine_foot_landings(&[foot], plane, 4)?;
    let dt = Duration::from_millis(1);
    assert_eq!(w.last_landing_substeps(), 0);
    let mut touched = false;
    let mut refined = false;
    for i in 0..20 {
        w.add_joint_effort(auto.joint, 0.02)?;
        d.add_joint_effort(direct.joint, 0.02)?;
        w.step(dt)?;
        let calls = w.last_landing_substeps();
        let mut expected;
        if calls == 4 {
            refined = true;
            let receipt = d.step_contact_interval(dt, 4, d.ordinary_contact_iterations())?;
            expected = d.normal_reaction_on(direct.body, direct.plane)?.unwrap();
            if let Some(p) = receipt
                .pairs
                .iter()
                .find(|p| [p.a, p.b].contains(&direct.plane) && [p.a, p.b].contains(&direct.body))
            {
                expected.magnitude = p.normal_impulse;
                expected.impulse = [0., 0., p.normal_impulse];
            }
        } else {
            assert_eq!(calls, 1);
            d.step(dt)?;
            expected = d.normal_reaction_on(direct.body, direct.plane)?.unwrap();
        }
        if i == 0 {
            assert!(!refined);
        }
        assert_eq!(w.state(foot), d.state(direct.body));
        assert_eq!(w.state(auto.leg), d.state(direct.leg));
        let r = w.normal_reaction_on(foot, plane)?.unwrap();
        assert_eq!(r, expected);
        if !touched && r.magnitude > 0. {
            assert!(
                r.magnitude
                    > d.normal_reaction_on(direct.body, direct.plane)?
                        .unwrap()
                        .magnitude
            );
            assert_eq!(calls, 4);
            touched = true;
        }
        w.step(Duration::ZERO)?;
        assert_eq!(w.last_landing_substeps(), calls);
    }
    assert!(touched && refined);
    assert_eq!(w.last_landing_substeps(), 1);
    w.reset()?;
    assert_eq!(w.last_landing_substeps(), 0);
    w.step(dt)?;
    assert_eq!(w.last_landing_substeps(), 1);
    assert!(w.remove(plane));
    assert_eq!(w.last_landing_substeps(), 0);
    w.step(dt)?;
    Ok(())
}

#[test]
fn policy_is_local_to_the_registered_bodies_and_keeps_failures_atomic() -> Result<()> {
    let c = cases().next().unwrap();
    let mut s = Scene::new(c)?;
    let mut other = Scene::new(c)?;
    let w = &mut s.world;
    let (j, foot, floor) = (s.joint, s.body, s.plane);
    let initial = w.initial_state();
    w.track_rocking_ankle(j, floor)?;
    let dt = Duration::from_millis(200);
    w.step(dt)?;
    let direct = other
        .world
        .step_rocking_sequence(other.joint, other.plane, dt)?;
    assert_eq!(w.take_rocking_sequence().unwrap(), direct);
    assert_eq!(w.state(foot), other.world.state(other.body));
    let prepared = w.prepare_initial(&initial)?;
    w.apply_initial(prepared)?;
    w.add_joint_effort(j, 1.)?;
    let before = w.state(foot);
    assert!(w.step(dt).is_err());
    assert_eq!(before, w.state(foot));
    assert!(w.take_rocking_sequence().is_none());
    w.reset()?;
    w.step(dt)?;
    assert!(w.remove(s.leg));
    assert!(w.take_rocking_sequence().is_none());
    assert!(w.refine_foot_landings(&[s.leg], floor, 4).is_err());
    w.refine_foot_landings(&[foot], floor, 4)?;
    w.step(Duration::from_millis(1))?;
    assert!(w.last_landing_substeps() > 0);
    assert!(w.remove(foot));
    assert_eq!(w.last_landing_substeps(), 0);
    Ok(())
}

#[test]
fn a_short_landing_tick_can_be_retried_without_losing_effort() -> Result<()> {
    let mut s = Scene::new(cases().next().unwrap())?;
    let w = &mut s.world;
    w.refine_foot_landings(&[s.body], s.plane, 4)?;
    w.add_joint_effort(s.joint, 0.1)?;
    let before = w.state(s.body);
    assert!(w.step(Duration::from_nanos(3)).is_err());
    assert_eq!(w.last_landing_substeps(), 0);
    assert_eq!(w.state(s.body), before);
    w.step(Duration::from_millis(1))?;
    assert_eq!(w.last_landing_substeps(), 4);
    assert_ne!(w.joint_state(s.joint).unwrap().velocity, 0.);
    Ok(())
}

#[test]
fn corrupted_single_command_cannot_match_the_split_solution() -> Result<()> {
    let c = cases().next().unwrap();
    let trace = run::trial(c)?;
    let mut s = Scene::new(c)?;
    let report =
        s.world
            .step_rocking_sequence(s.joint, s.plane, Duration::from_nanos(horizon(c)))?;
    let end = s.read()?;
    verify(c, &trace, &report, end)?;
    let reject = |change: fn(&mut MovingAnkleStep)| {
        let mut corrupt = report.clone();
        change(&mut corrupt.impacts[3]);
        assert!(verify(c, &trace, &corrupt, end).is_err());
    };
    reject(|v| v.strike.impact = None);
    reject(|v| v.strike.impact.as_mut().unwrap().time_s *= 0.5);
    reject(|v| v.strike.impact.as_mut().unwrap().normal_impulse_ns = 0.);
    reject(|v| v.sole = None);
    reject(|v| v.sole.as_mut().unwrap()[1].impact.normal_impulse_ns += 0.001);
    reject(|v| v.tangential_impulse_ns[0] += 0.001);
    let mut missing = report.clone();
    missing.impacts.remove(1);
    assert!(verify(c, &trace, &missing, end).is_err());
    for change in [0, 1, 2] {
        let mut corrupt = end;
        match change {
            0 => corrupt.foot.position[0] = f64::NAN,
            1 => corrupt.leg.position[1] += 0.001,
            _ => corrupt.normal = 0.,
        }
        assert!(verify(c, &trace, &report, corrupt).is_err());
    }
    Ok(())
}

#[test]
fn unrelated_resets_and_invalid_registration_leave_the_policy_intact() -> Result<()> {
    let mut s = Scene::new(cases().next().unwrap())?;
    let w = &mut s.world;
    let mut other = MultiFidelityBackend::new_per_point_coulomb([0., 0., -G])?;
    let foreign = other.prepare_initial(&other.initial_state())?;
    let local = w.prepare_initial(&w.initial_state())?;
    w.apply_initial(local)?;
    w.reset()?;
    let extra = w.spawn_link(
        BodySpec {
            shape: Shape::Sphere { radius: 0.1 },
            mass: Some(1.),
            position: [2., 0., 1.],
            velocity: [0.; 3],
        },
        Default::default(),
        None,
    )?;
    w.refine_foot_landings(&[s.body], s.plane, 4)?;
    assert!(w.refine_foot_landings(&[extra], s.plane, 4).is_err());
    assert!(w.apply_initial(foreign).is_err());
    assert!(w.remove(extra));
    assert!(w.remove_joint(s.joint));
    w.step(Duration::from_millis(1))?;
    assert_eq!(w.last_landing_substeps(), 4);
    other.step(Duration::from_millis(1))?;
    Ok(())
}
