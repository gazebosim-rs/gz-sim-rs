// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const SECOND: Duration = Duration::from_secs(1);
const Z: f64 = 1.25;

fn scene(gap: f64, v: f64, e: f64, mu: f64) -> (RapierBackend, BodyId, BodyId) {
    let mut w = RapierBackend::new_multifidelity([0., 0., -10.]).unwrap();
    let ball = w
        .spawn(BodySpec {
            shape: Shape::Sphere { radius: 0.25 },
            position: [0., 0., Z + gap],
            velocity: [0., 0., v],
            mass: Some(2.),
        })
        .unwrap();
    w.set_initial_restitution(ball, Restitution::new(e).unwrap())
        .unwrap();
    let floor = w
        .spawn_material_plane(
            gz_physics::PlaneSpec {
                position: [0., 0., 1.],
                orientation: [0., 0., 0., 1.],
                size: [5.; 2],
            },
            IsotropicFriction::new(mu).unwrap(),
        )
        .unwrap();
    (w, ball, floor)
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-12, "{actual} vs {expected}");
}

#[test]
fn whole_flights_end_after_the_impulse_and_not_one_nanosecond_early() {
    // The elastic ball lands five more times. At e = 0.6 the first
    // three flights last 120, 72 and 43.2 ms.
    for (e, ns, incoming, outgoing) in [
        (1., 1_000_000_000, 1., 1.),
        (0.6, 235_200_000, 0.216, 0.1296),
    ] {
        for offset in [-1i64, 0, 1] {
            let dt = Duration::from_nanos((ns + offset) as u64);
            let (mut w, b, p) = scene(0., -1., e, 0.);
            let report = w.step_sphere_plane(b, p, dt).unwrap();
            assert_eq!(report.first_impact_s, Some(0.));
            let t = offset as f64 * 1e-9;
            let v = if offset < 0 { -incoming } else { outgoing };
            let state = w.state(b).unwrap();
            close(state.position[2], Z + t * (v - 5. * t));
            close(state.velocity[2], v - 10. * t);
            close(
                report.normal_impulse_ns,
                2. * (v + 1. + 10. * ns as f64 * 1e-9),
            );
        }
    }
}

#[test]
fn collapse_becomes_sustained_support_until_lift_off() {
    let (mut w, b, p) = scene(0., -1., 0.5, 0.);
    // 0.1 + 0.05 + ... = 0.2 s. The remaining 0.8 s has steady load.
    let report = w.step_sphere_plane(b, p, SECOND).unwrap();
    close(report.normal_impulse_ns, 22.);
    let reaction = w.normal_reaction_on(p, b).unwrap().unwrap();
    close(reaction.impulse[2], -22.);
    assert!(reaction.loaded_at_end);
    let rest = w.step_sphere_plane(b, p, SECOND).unwrap();
    assert_eq!(rest.first_impact_s, None);
    close(rest.normal_impulse_ns, 20.);
    w.add_world_wrench(b, [0., 0., 24.], [0.; 3]).unwrap();
    let flight = w.step_sphere_plane(b, p, SECOND).unwrap();
    assert_eq!(flight, PlaneImpactStep::default());
    close(w.state(b).unwrap().position[2], Z + 1.);
    assert!(w.rigid_contact_observations().is_empty());
    let landing = w.step_sphere_plane(b, p, SECOND).unwrap();
    close(landing.first_impact_s.unwrap(), (2. + 24f64.sqrt()) / 10.);
}

#[test]
fn no_force_is_lost_on_failure_or_pause_and_no_impulse_is_replayed() {
    let (mut w, b, p) = scene(0.5, -1., 0.5, 0.);
    w.add_world_wrench(b, [4., -2., 20.], [0.; 3]).unwrap();
    let start = w.state(b);
    assert_eq!(
        w.step_sphere_plane(BodyId::from_raw(42), p, SECOND),
        Err(PhysicsError::MissingBody)
    );
    for (a, c) in [(p, b), (b, b)] {
        assert_eq!(w.step_sphere_plane(a, c, SECOND), Err(unsupported()));
    }
    assert_eq!(
        w.step_sphere_plane(b, p, Duration::ZERO).unwrap(),
        PlaneImpactStep::default()
    );
    assert_eq!(start, w.state(b));
    let mut held = w.exchange_inputs(SECOND, 2).unwrap();
    for i in 0..2 {
        if i == 1 {
            w.repeat_exchange_inputs(&held).unwrap();
        }
        let step = w
            .step_sphere_plane(b, p, Duration::from_millis(500))
            .unwrap();
        assert_eq!(step.first_impact_s, (i == 0).then_some(0.5));
        w.observe_exchange(&mut held).unwrap();
    }
    w.finish_exchanges(held).unwrap();
    let state = w.state(b).unwrap();
    assert_eq!(state.position, [1., -0.5, Z + 0.25]);
    assert_eq!(state.velocity, [2., -1., 0.5]);
    w.step_sphere_plane(b, p, Duration::ZERO).unwrap();
    let r = w.normal_reaction_on(b, p).unwrap().unwrap();
    assert!(!r.loaded_at_end);
    close(r.impulse[2], 3.);
    close(w.rigid_contact_observations()[0].normal_impulse, 3.);
    w.step_sphere_plane(b, p, Duration::from_millis(10))
        .unwrap();
    assert_eq!(w.state(b).unwrap().velocity, [2., -1., 0.4]);
    assert!(w.rigid_contact_observations().is_empty());
}

#[test]
fn tangency_and_departure_do_not_create_closing_impacts() {
    let tangent = solve(0.5, -1., 1., 0.6, 2., 0.).unwrap();
    assert_eq!(tangent.hit, None);
    close(tangent.gap, 0.5);
    let early = solve(0.375, -1., 1., 0.6, 2., 0.).unwrap();
    close(early.hit.unwrap(), 0.5);
    close(early.speed, 1.8);
    let launch = solve(0., 1., -10., 1., 0.2, 0.).unwrap();
    close(launch.hit.unwrap(), 0.2);
    close(launch.speed, 1.);
    for (gap, v, a) in [
        (0., f64::MAX, 0.),
        (f64::NAN, 0., 0.),
        (0., 0., f64::INFINITY),
    ] {
        assert!(matches!(
            solve(gap, v, a, 1., 1., 0.),
            Err(PhysicsError::InvalidValue)
        ));
    }
}

#[test]
fn unsupported_dynamics_and_native_contacts_leave_the_live_scene_untouched() {
    for case in 0..11 {
        let (mut w, b, p) = scene(0., -1., 0., 0.4);
        let error = match case {
            0 => {
                w.set_world_velocity(b, [1., 0., -1.], [0.; 3]).unwrap();
                unsupported()
            }
            1 => {
                w.add_world_wrench(b, [0.; 3], [1.; 3]).unwrap();
                unsupported()
            }
            2 => {
                w.set_world_velocity(b, [0.; 3], [1.; 3]).unwrap();
                unsupported()
            }
            3 => {
                for id in [b, p] {
                    w.set_self_collision_group(id, Some(123)).unwrap();
                }
                unsupported()
            }
            4 => {
                w.step(Duration::from_millis(1)).unwrap();
                unsupported()
            }
            5 => {
                let mut s = w.state(b).unwrap();
                s.position[2] -= 0.01;
                w.set_body_state(b, s).unwrap();
                PhysicsError::InvalidValue
            }
            6 => {
                w.world.bodies[w.bodies[&b].0].set_enabled(false);
                unsupported()
            }
            7 => {
                w.remove(p);
                unsupported()
            }
            8 => {
                w.world.bodies[w.bodies[&b].0].set_linear_damping(1.);
                unsupported()
            }
            9 => {
                w.world.bodies[w.bodies[&b].0].lock_translations(true, true);
                unsupported()
            }
            _ => {
                w.world.gravity.z = -f64::MAX;
                PhysicsError::InvalidValue
            }
        };
        let before = (w.state(b), w.pending_wrenches.clone());
        assert_eq!(w.step_sphere_plane(b, p, SECOND), Err(error), "case {case}");
        assert_eq!(before, (w.state(b), w.pending_wrenches));
    }
}

#[test]
fn collapse_time_uses_the_same_boundary_convention_as_an_individual_bounce() {
    // Sum of the flights is 0.16 / (1 - 0.8) = 0.8 seconds.
    for ns in [799_999_999, 800_000_000, 800_000_001] {
        let (mut w, b, p) = scene(0., -1., 0.8, 0.);
        w.step_sphere_plane(b, p, Duration::from_nanos(ns)).unwrap();
        let r = w.normal_reaction_on(b, p).unwrap().unwrap();
        assert_eq!(r.loaded_at_end, ns >= 800_000_000, "at {ns} ns");
        if r.loaded_at_end {
            close(w.state(b).unwrap().velocity[2], 0.);
            close(r.magnitude, 2. * (1. + 10. * ns as f64 * 1e-9));
        }
    }
}
