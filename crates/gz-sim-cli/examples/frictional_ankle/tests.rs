// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use bevy_ecs::prelude::{Res, ResMut};
use gz_physics::{PhysicsBackend, install_with_step};
use gz_sim_core::{Simulation, StepFault, UpdateInfo};

fn named(name: &str) -> DropCase {
    grid(2000)
        .unwrap()
        .into_iter()
        .find(|d| d.motion.name == name)
        .unwrap()
}

#[test]
fn friction_redirects_the_toe_and_changes_normal_impulse_at_fixed_compliance() -> Result<()> {
    let none = trial(named("frictionless"))?;
    let slip = trial(named("sliding"))?;
    let stick = trial(named("sticking"))?;
    let (a, b, c) = (
        none.landing.resolved_impact,
        slip.landing.resolved_impact,
        stick.landing.resolved_impact,
    );
    assert!(a.normal_impulse_ns < b.normal_impulse_ns && b.normal_impulse_ns < c.normal_impulse_ns);
    for t in [&none, &slip, &stick] {
        assert_eq!(t.incoming.velocity_m_s, none.incoming.velocity_m_s);
        let h = t.landing.resolved_impact;
        assert!((h.effective_mass_kg - a.effective_mass_kg).abs() < 1e-10);
        assert!((h.outgoing_speed_m_s + E * h.incoming_speed_m_s).abs() < 1e-10);
        let r = DVec3::from(h.point_m) - DVec3::from(t.incoming.position_m);
        let impulse = DVec3::from(t.contact.tangential_impulse_ns).with_z(h.normal_impulse_ns);
        assert!(r.cross(impulse).distance(h.angular_impulse_nms.into()) < 1e-10);
        assert!(t.contact.energy_loss_j > 0.);
    }
    assert_eq!(none.contact.tangential_impulse_ns, [0.; 3]);
    let p = DVec3::from(slip.contact.tangential_impulse_ns);
    let v = DVec3::from(slip.contact.outgoing_tangent_m_s);
    assert!((p.length() - slip.friction * b.normal_impulse_ns).abs() < 1e-10);
    assert!(p.dot(v) < 0. && p.cross(v).length() < 1e-10);
    // The incoming motion is along X. Its direction would predict no Y load.
    assert!(p.y.abs() > 0.1);
    assert!(
        stick.contact.sticking && DVec3::from(stick.contact.outgoing_tangent_m_s).length() < 1e-10
    );
    assert!(stick.samples[11].foot.corner_m[2] > 0.);
    Ok(())
}

#[test]
fn swapping_the_materials_and_refining_the_clock_preserve_the_stick_threshold() -> Result<()> {
    for name in ["below_threshold", "above_threshold"] {
        let d = named(name);
        let expected = trial(d)?;
        assert_eq!(expected.contact.sticking, name == "above_threshold");
        for step_us in [2000, 1000, 500, 250] {
            let actual = trial(DropCase {
                motion: Case {
                    step_us,
                    ..d.motion
                },
                foot: d.plane,
                plane: d.foot,
            })?;
            let h = actual.landing.resolved_impact;
            assert_eq!(actual.contact.sticking, expected.contact.sticking);
            assert!(
                (h.normal_impulse_ns - expected.landing.resolved_impact.normal_impulse_ns).abs()
                    < 1e-10
            );
            assert!((actual.friction - actual.stick_threshold).abs() < 1.1e-6);
            assert!(
                (actual.landing.average_ground_force_n * step_us as f64 * 1e-6
                    - h.normal_impulse_ns)
                    .abs()
                    < 1e-10
            );
        }
    }
    Ok(())
}

#[test]
fn nanosecond_neighbors_and_swinging_initial_contact_are_owned_once() -> Result<()> {
    for (name, ns) in [
        ("early", 20_000_000),
        ("late", 22_000_000),
        ("swinging", 2_000_000),
        ("oblique", 22_000_000),
    ] {
        let d = named(name);
        let t = trial(d)?;
        let times = t
            .samples
            .iter()
            .filter(|x| x.foot.normal_impulse_ns > 0.)
            .map(|x| x.time_ns)
            .collect::<Vec<_>>();
        assert_eq!(times, [ns]);
        assert!((t.landing.incoming_rate_rad_s - d.motion.rate).abs() < 1e-10);
        assert!((t.landing.resolved_impact.time_s - d.motion.hit_ns as f64 * 1e-9).abs() < 1e-12);
    }
    Ok(())
}

#[test]
fn an_energy_creating_jump_leaves_both_links_and_joint_untouched() -> Result<()> {
    // Newton restitution and the no-slip requirement can do positive work
    // on this heavy shank moving backwards. The equations must refuse it.
    let c = Case {
        shank_mass: 9.,
        contact_velocity: DVec3::new(-3., -0.5, -1.8),
        hit_ns: 0,
        ..SHANK
    };
    let cone = Cone::new(c)?;
    assert!(cone.threshold < 0.3);
    assert!(cone.jump(0.3).err().unwrap().to_string().contains("energy"));
    let r = Reference::new(c)?;
    let (mut pair, leg, joint) = Scene::ankle(&r, 0.3, 0.3)?;
    let read = |s: &Scene| {
        (
            s.world.state(s.body),
            s.world.state(leg),
            s.world.joint_state(joint),
        )
    };
    let before = read(&pair);
    assert!(
        pair.world
            .step_moving_ankle_plane(joint, pair.plane, Duration::from_millis(2))
            .is_err()
    );
    assert_eq!(read(&pair), before);
    assert_eq!(pair.reaction(pair.body, 0.)?, 0.);
    Ok(())
}

#[test]
fn stale_signed_and_nonfinite_reports_fail_validation() -> Result<()> {
    let d = named("sliding");
    let r = Cone::new(d.motion)?.jump(d.plane)?;
    let (mut s, _, j) = Scene::ankle(&r, d.foot, d.plane)?;
    let mut step = || {
        s.world
            .step_moving_ankle_plane(j, s.plane, Duration::from_millis(2))
    };
    for _ in 0..9 {
        step()?;
    }
    let h = step()?;
    let ns = d.motion.hit_ns;
    contact(&r, d.plane, false, ns, h)?;
    assert!(contact(&r, d.plane, false, ns + 2_000_000, h).is_err());
    for bad in [
        MovingAnkleStep::default(),
        MovingAnkleStep {
            incoming_tangent_m_s: [f64::NAN; 3],
            ..h
        },
        MovingAnkleStep {
            outgoing_tangent_m_s: [0.; 3],
            ..h
        },
        MovingAnkleStep {
            tangential_impulse_ns: h.tangential_impulse_ns.map(|x| -x),
            ..h
        },
        MovingAnkleStep {
            sticking: true,
            ..h
        },
    ] {
        assert!(contact(&r, d.plane, false, ns, bad).is_err());
    }
    assert!(contact(&r, 0.1, false, ns, h).is_err());
    assert!(contact(&r, 0.4, false, ns, h).is_err());
    Ok(())
}

#[test]
fn bevy_keeps_paused_samples_and_repeats_the_coupled_friction_jump_on_reset() -> Result<()> {
    let d = named("sticking");
    let r = Cone::new(d.motion)?.jump(d.foot)?;
    let (Scene { world, body, plane }, leg, joint) = Scene::ankle(&r, d.foot, d.plane)?;
    let mut sim = Simulation::new(Duration::from_millis(2))?;
    install_with_step(
        &mut sim,
        world,
        move |t: Res<UpdateInfo>, fault: Res<StepFault>, mut be: ResMut<PhysicsBackend>| {
            let solver = be.downcast_mut::<MultiFidelityBackend>().unwrap();
            if let Err(e) = solver.step_moving_ankle_plane(joint, plane, t.dt) {
                fault.report(e);
            }
        },
    )?;
    let read = |s: &Simulation| {
        let be = s
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<MultiFidelityBackend>()
            .unwrap();
        (
            be.state(body).unwrap(),
            be.state(leg).unwrap(),
            be.joint_state(joint).unwrap(),
            be.normal_reaction_on(body, plane).unwrap().unwrap().impulse[2],
        )
    };
    let start = read(&sim);
    sim.set_paused(true);
    sim.step_exact(9)?;
    let before = read(&sim);
    assert_eq!(before.3, 0.);
    sim.tick()?;
    assert_eq!(read(&sim), before);
    sim.step_exact(1)?;
    let hit = read(&sim);
    let foot = State::from(hit.0);
    let toe = foot.v + foot.w.cross(foot.q * CORNER);
    assert!(toe.truncate().length() < 1e-10 && toe.z > 0.);
    assert!((hit.3 - r.hit.normal_impulse_ns).abs() < 1e-10);
    assert!((hit.2.velocity - r.outgoing_rate).abs() < 1e-10);
    sim.tick()?;
    assert_eq!(read(&sim), hit);
    sim.step_exact(1)?;
    assert_eq!(read(&sim).3, 0.);
    sim.reset()?;
    assert_eq!(read(&sim), start);
    sim.step_exact(10)?;
    assert_eq!(read(&sim), hit);
    Ok(())
}

#[test]
fn invalid_inputs_and_interrupted_reports_return_errors() -> Result<()> {
    let d = named("sliding");
    for motion in [
        Case {
            shank_mass: 0.,
            ..SHANK
        },
        Case {
            contact_velocity: DVec3::ZERO,
            ..SHANK
        },
        Case {
            hit_ns: 60_000_000,
            ..SHANK
        },
    ] {
        assert!(trial(DropCase { motion, ..d }).is_err());
    }
    assert!(
        trial(DropCase {
            foot: f64::NAN,
            ..d
        })
        .is_err()
    );
    assert!(trial(DropCase { plane: -1., ..d }).is_err());
    let mut bytes = Vec::new();
    write_report(&mut bytes, &[2000])?;
    let data: serde_json::Value = serde_json::from_slice(&bytes)?;
    assert_eq!(data["trials"].as_array().unwrap().len(), 9);
    assert!(write_report(&mut &mut [0u8; 8][..], &[2000]).is_err());
    bytes.pop();
    assert!(write_report(&mut bytes.as_mut_slice(), &[2000]).is_err());
    Ok(())
}
