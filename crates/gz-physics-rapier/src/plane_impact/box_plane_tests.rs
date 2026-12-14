// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const HALF: Vector = Vector::new(0.12, 0.06, 0.03);
const TOE: Vector = Vector::new(0.12, -0.06, -0.03);
const DT: Duration = Duration::from_millis(2);

fn tilt() -> Rotation {
    Rotation::from_rotation_y(0.32) * Rotation::from_rotation_x(0.25)
}

fn scene(
    q: Rotation,
    z: f64,
    v: f64,
    w: Vector,
    e: f64,
    mu: f64,
) -> (RapierBackend, BodyId, BodyId) {
    let mut world = RapierBackend::new_multifidelity([0.; 3]).unwrap();
    let material = IsotropicFriction::new(mu).unwrap();
    let floor = world
        .spawn_material_plane(
            gz_physics::PlaneSpec {
                position: [0.; 3],
                orientation: [0., 0., 0., 1.],
                size: [2.; 2],
            },
            material,
        )
        .unwrap();
    let foot = world
        .spawn_material_link(
            BodySpec {
                shape: Shape::Box {
                    half_extents: HALF.to_array(),
                },
                mass: Some(2.),
                position: [0., 0., z],
                velocity: [0., 0., v],
            },
            RotationSpec {
                orientation: q.to_array(),
                angular_velocity: w.to_array(),
            },
            None,
            MaterialLinkMotion::Ordinary,
            material,
        )
        .unwrap();
    world
        .set_initial_restitution(foot, Restitution::new(e).unwrap())
        .unwrap();
    (world, foot, floor)
}

#[test]
fn the_fixed_support_reading_retains_a_strike_that_rebounded_inside_one_tick() {
    let (mut world, foot, plane) = scene(Rotation::IDENTITY, 0.03, -1., Vector::ZERO, 1., 0.);
    world.step_landing_interval(DT, 4).unwrap();
    let strike = world.normal_reaction_on(foot, plane).unwrap().unwrap();
    assert!(!strike.loaded_at_end);
    assert!(strike.impulse[2] > 0.);
    assert_eq!(world.upward_fixed_impulse(foot).unwrap(), strike.impulse[2]);
    let (_, reaction) = world
        .exchange_reactions
        .as_mut()
        .unwrap()
        .get_mut(&(plane.min(foot), plane.max(foot)))
        .unwrap();
    reaction.impulse[2] = f64::NAN;
    assert!(matches!(
        world.upward_fixed_impulse(foot),
        Err(PhysicsError::InvalidValue)
    ));
}

fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-11, "{a} vs {b}");
}

#[test]
fn spinning_toe_strikes_once_even_at_the_last_nanosecond() {
    let q = tilt();
    for ns in [1_999_999, 2_000_000, 2_000_001] {
        let t = ns as f64 * 1e-9;
        let arm = (q * Rotation::from_rotation_y(5. * t)) * TOE;
        let spin = q * (5. * Vector::Y);
        let (mut world, b, p) = scene(q, 2.5 * t - arm.z, -2.5, spin, 0.6, 0.);
        let initial = world.state(b);
        assert_eq!(
            world.step_box_plane(b, p, Duration::ZERO).unwrap().impact,
            None
        );
        assert_eq!(world.state(b), initial);
        let first = world.step_box_plane(b, p, DT).unwrap().impact;
        assert_eq!(first.is_some(), ns <= 2_000_000);
        let second = world.step_box_plane(b, p, DT).unwrap().impact;
        assert_eq!(second.is_some(), ns > 2_000_000);
        let hit = first.or(second).unwrap();
        near(hit.time_s + if first.is_some() { 0. } else { 0.002 }, t);
        near(hit.point_m[0], arm.x);
        near(hit.point_m[1], arm.y);
        near(hit.point_m[2], 0.);
        near(hit.incoming_speed_m_s, -2.5 + spin.cross(arm).z);
        near(hit.outgoing_speed_m_s, -0.6 * hit.incoming_speed_m_s);
        let reaction = world.normal_reaction_on(p, b).unwrap().unwrap();
        near(
            reaction.impulse[2],
            -second.map_or(0., |h| h.normal_impulse_ns),
        );
        assert!(!reaction.loaded_at_end);
    }
}

#[test]
fn swept_vertex_can_land_with_both_free_flight_endpoints_above_the_plane() {
    // During pure principal-axis rotation the depth is a shifted cosine.
    // Its maximum is midway through the step. The first root is at 2 ms.
    let peak = HALF.x.atan2(HALF.z);
    let roll = Rotation::from_rotation_x(0.25);
    let at = |a| roll * Rotation::from_rotation_y(peak + a);
    let z = -(at(-0.02) * TOE).z;
    for a in [-0.04, 0.04] {
        assert!(z + (at(a) * TOE).z > 0.);
    }
    let (mut world, b, p) = scene(at(-0.04), z, 0., roll * (10. * Vector::Y), 0.6, 0.);
    let hit = world
        .step_box_plane(b, p, Duration::from_millis(8))
        .unwrap()
        .impact
        .unwrap();
    near(hit.time_s, 0.002);
    assert!(hit.incoming_speed_m_s < 0. && hit.outgoing_speed_m_s > 0.);
    assert!(world.state(b).unwrap().velocity[2] > 0.);
}

#[test]
fn angular_impulse_and_energy_match_a_solid_box_at_the_instant_of_contact() {
    let q = tilt();
    let r = q * TOE;
    let (mut world, b, p) = scene(q, 0.005 - r.z, -2.5, Vector::ZERO, 0.7, 0.);
    let hit = world.step_box_plane(b, p, DT).unwrap().impact.unwrap();
    let axes = q.inverse() * r.cross(Vector::Z);
    let sq = HALF * HALF;
    let inertia = 2. / 3. * Vector::new(sq.y + sq.z, sq.x + sq.z, sq.x + sq.y);
    let effective = (0.5 + axes.dot(axes / inertia)).recip();
    near(hit.effective_mass_kg, effective);
    assert!(effective < 2.);
    near(hit.normal_impulse_ns, 1.7 * 2.5 * effective);
    let end = world.state(b).unwrap();
    near(end.velocity[2], -2.5 + hit.normal_impulse_ns / 2.);
    let omega = q.inverse() * Vector::from(end.angular_velocity);
    near(
        (q * (inertia * omega) - Vector::from(hit.angular_impulse_nms)).length(),
        0.,
    );
    let energy = end.velocity[2].powi(2) + 0.5 * omega.dot(inertia * omega);
    near(
        6.25 - energy,
        0.5 * effective * (1. - 0.7f64.powi(2)) * 6.25,
    );
}

#[test]
fn ambiguous_or_repeated_contact_preserves_the_previous_state_commands_and_clock() {
    for (q, gap, v, e, mu, ms) in [
        (Rotation::IDENTITY, 0.001, -1., 0.5, 0., 2),
        (Rotation::from_rotation_y(0.3), 0.001, -1., 0.5, 0., 2),
        (tilt(), 0., 0., 0., 0., 2),
        (tilt(), 0., -1., 0., 0., 2),
        (tilt(), 0., -1., 0.5, 0.2, 2),
        (tilt(), -0.001, -1., 0.5, 0., 2),
        (tilt(), 0., -2.5, 0.6, 0., 30),
    ] {
        let (mut world, b, p) = scene(q, gap - (q * TOE).z, v, Vector::ZERO, e, mu);
        world.add_world_wrench(b, [1., 0., 0.], [0.; 3]).unwrap();
        let before = world.state(b);
        let result = world.step_box_plane(b, p, Duration::from_millis(ms));
        assert!(
            result.is_err(),
            "expected refusal: {q:?} {gap} {ms} {result:?}"
        );
        assert_eq!(before, world.state(b));
        assert!(world.pending_wrenches.contains(&b));
        assert!(world.rigid_contact_observations().is_empty());
    }
}

#[test]
fn a_failed_large_step_can_be_retried_with_the_same_force() {
    let q = tilt();
    let (mut w, b, p) = scene(q, -(q * TOE).z, -2.5, Vector::ZERO, 0.6, 0.);
    w.add_world_wrench(b, [4., 0., 0.], [0.; 3]).unwrap();
    assert_eq!(
        w.step_box_plane(b, p, Duration::from_millis(30)),
        Err(unresolved())
    );
    let hit = w.step_box_plane(b, p, DT).unwrap().impact.unwrap();
    near(hit.time_s, 0.);
    let s = w.state(b).unwrap();
    near(s.position[0], 0.000004);
    near(s.velocity[0], 0.004);
    let reaction = w.normal_reaction_on(b, p).unwrap().unwrap();
    near(reaction.impulse[2], hit.normal_impulse_ns);
    assert!(w.step_box_plane(b, p, Duration::from_millis(30)).is_err());
    assert_eq!(w.state(b).unwrap(), s);
    near(
        w.normal_reaction_on(b, p).unwrap().unwrap().impulse[2],
        hit.normal_impulse_ns,
    );
    assert!(w.step_box_plane(b, p, DT).unwrap().impact.is_none());
    near(w.state(b).unwrap().velocity[0], 0.004);
}

#[test]
fn extreme_spin_and_invalid_free_flight_are_rejected_before_commit() {
    for (v, spin) in [(0., 1e8), (0., f64::MAX), (f64::MAX, 0.)] {
        let (mut w, b, p) = scene(tilt(), 2., v, Vector::X * spin, 0.6, 0.);
        let before = w.state(b);
        assert_eq!(
            w.step_box_plane(b, p, Duration::from_secs(2)),
            Err(PhysicsError::InvalidValue)
        );
        assert_eq!(before, w.state(b));
    }
}
