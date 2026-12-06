// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn drop_edge(gap: f64, mu: f64, offset: f64) -> Rig {
    let mut rig = Rig::with_offset(
        gap,
        0.65,
        Rotation::from_rotation_y(0.6),
        0.2,
        OFFSET.with_y(offset),
    );
    rig.materials(mu, mu);
    rig
}

// In the symmetry plane use the absolute pitch of each body as coordinates.
// There is no 3-D contact matrix or iteration in this reference.
fn planar(mu: f64) -> Vector {
    let q = Rotation::from_rotation_y(0.6);
    let leg = Vector::Y.cross(0.2 * Vector::Z);
    let foot = Vector::Y.cross(-(q * OFFSET));
    let inertia = |i: usize| MASS[i] * (HALF[i].x.powi(2) + HALF[i].z.powi(2)) / 3.;
    let a = inertia(0) + 1.2 * leg.length_squared();
    let b = -1.2 * leg.dot(foot);
    let d = inertia(1) + 1.2 * foot.length_squared();
    let det = a * d - b * b;
    let s = -0.6 * leg;
    let f = 0.6 * foot + Vector::Y.cross(q * TOE);
    let response = |i: usize, k: usize| {
        (if i == k { 0.2 } else { 0. })
            + (d * s[i] * s[k] + a * f[i] * f[k] - b * (s[i] * f[k] + s[k] * f[i])) / det
    };
    let xx = response(0, 0);
    let xz = response(0, 2);
    let zz = response(2, 2);
    let bounce = 1.8 * 1.65;
    let arrest = (0.4 * zz + bounce * xz) / (bounce * xx + 0.4 * xz);
    let ratio = mu.min(arrest);
    (Vector::Z - ratio * Vector::X) * (bounce / (zz - ratio * xz))
}

fn impulse(c: EdgeContact) -> Vector {
    Vector::from(c.tangential_impulse_ns).with_z(c.impact.normal_impulse_ns)
}

#[test]
fn symmetric_edge_matches_independent_planar_dynamics_on_both_sides_of_grip() {
    for mu in [0., 0.22, 0.5, 0.61, 0.75, 1.] {
        let mut rig = drop_edge(0.0036, mu, 0.);
        let report = rig.landing();
        let expected = planar(mu);
        let hit = report.strike.impact.unwrap();
        near(hit.point_m[1], 0.);
        near(hit.normal_impulse_ns, expected.z);
        for end in report.edge.unwrap() {
            small(impulse(end) - 0.5 * expected);
            near(end.impact.outgoing_speed_m_s, 1.17);
            assert_eq!(end.sticking, mu > 0.7);
        }
        assert_eq!(report.sticking, mu > 0.7);
        rig.anchors();
        assert!(rig.landing().edge.is_none());
    }
}

fn audit(rig: &mut Rig) -> [EdgeContact; 2] {
    let before = rig.states();
    let report = rig.landing();
    let after = rig.states();
    let ends = report.edge.unwrap();
    let hit = report.strike.impact.unwrap();
    let mut ground = Vector::ZERO;
    let mut moment = Vector::ZERO;
    let mut work = 0.;
    for end in ends {
        let r = Vector::from(end.impact.point_m) - after[1].x;
        let incoming = before[1].v + before[1].w.cross(r);
        let outgoing = after[1].v + after[1].w.cross(r);
        let j = impulse(end);
        near(end.impact.incoming_speed_m_s, incoming.z);
        near(end.impact.outgoing_speed_m_s, outgoing.z);
        small(Vector::from(end.outgoing_tangent_m_s) - outgoing.with_z(0.));
        small(Vector::from(end.impact.angular_impulse_nms) - r.cross(j));
        assert!(j.z >= 0. && outgoing.z + 0.65 * incoming.z >= -1e-10);
        near(j.z * (outgoing.z + 0.65 * incoming.z), 0.);
        ground += j;
        moment += r.cross(j);
        work += 0.5 * j.dot(incoming + outgoing);
    }
    let (p, l, k) = totals(before);
    let (p1, l1, k1) = totals(after);
    small(ground - Vector::from(report.tangential_impulse_ns).with_z(hit.normal_impulse_ns));
    small(moment - Vector::from(hit.angular_impulse_nms));
    small(p1 - p - ground);
    small(l1 - l - moment - after[1].x.cross(ground));
    near(k1 - k, work);
    assert!(work <= 0.);
    let h = Vector::from(report.strike.hinge_impulse_ns);
    small(h + MASS[0] * (after[0].v - before[0].v));
    small(h - DT.as_secs_f64() * Vector::from(report.mean_hinge_force_n));
    ends
}

#[test]
fn reversing_local_corner_order_preserves_each_world_load_and_the_resulting_motion() {
    // A half-turn of the local frame exchanges the two vertex IDs while
    // keeping exactly the same physical box, hinge, and incoming motion.
    let q = Rotation::from_rotation_y(0.6);
    let flip = Rotation::from_xyzw(1., 0., 0., 0.);
    let gap = 0.0036 + (q * flip * TOE).z - (q * TOE).z;
    for mu in [0., 0.22, 0.5, 0.61, 0.75, 1.] {
        let mut a = drop_edge(0.0036, mu, 0.025);
        let mut b = Rig::with_offset(gap, 0.65, q * flip, 0.2, flip * OFFSET.with_y(0.025));
        b.materials(mu, mu);
        let ends = audit(&mut a);
        let reverse = audit(&mut b);
        for (i, c) in ends.into_iter().enumerate() {
            let other = reverse[1 - i];
            small(Vector::from(c.impact.point_m) - Vector::from(other.impact.point_m));
            small(impulse(c) - impulse(other));
            let slip = Vector::from(c.outgoing_tangent_m_s);
            let friction = Vector::from(c.tangential_impulse_ns);
            let radius = mu * c.impact.normal_impulse_ns;
            assert_eq!(c.sticking, mu == 1. || (mu == 0.75 && i == 0));
            if c.sticking {
                small(slip);
                assert!(friction.length() <= radius + 1e-10);
            } else {
                assert!(slip.length() > 1e-6);
                small(friction + radius * slip.normalize());
            }
        }
        for (x, y) in a.states().into_iter().zip(b.states()) {
            small(x.v - y.v);
            small(x.w - y.w);
        }
    }
}

#[test]
fn spinning_edge_applies_only_compressive_loads_and_refuses_a_departing_end() {
    for spin in [-24., 24.] {
        for mu in [0., 0.02] {
            let mut rig = drop_edge(0., mu, 0.);
            rig.spin(spin * Vector::X, 0.);
            let report = rig.landing();
            let ends = report.edge.unwrap();
            let idle = usize::from(spin > 0.);
            assert_eq!(impulse(ends[idle]), Vector::ZERO);
            assert!(
                ends[idle].impact.outgoing_speed_m_s > -0.65 * ends[idle].impact.incoming_speed_m_s
            );
            let hit = report.strike.impact.unwrap();
            assert_eq!(
                hit.normal_impulse_ns,
                ends[1 - idle].impact.normal_impulse_ns
            );
            small(Vector::from(hit.point_m) - Vector::from(ends[1 - idle].impact.point_m));
        }
    }
    let mut away = drop_edge(0., 0.2, 0.);
    away.spin(35. * Vector::X, 0.);
    away.unchanged_after_rejection(DT);
}

#[test]
fn near_edge_is_not_merged_and_full_face_fails_without_mutation() {
    let q = Rotation::from_rotation_y(0.6) * Rotation::from_rotation_x(1e-6);
    let mut single = Rig::with_pose(0.0036, 0.65, q, 0.2);
    let step = single.landing();
    assert!(step.strike.impact.is_some() && step.edge.is_none());
    let mut face = Rig::with_pose(0.0036, 0.65, Rotation::IDENTITY, 0.2);
    face.unchanged_after_rejection(DT);
}

#[test]
fn exact_edge_arrest_is_sticking_and_the_lower_neighbor_still_slides() {
    let full = planar(1.);
    let threshold = -full.x / full.z;
    for delta in [-1e-8, 0., 1e-8] {
        let mut rig = drop_edge(0.0036, threshold + delta, 0.);
        for end in audit(&mut rig) {
            assert_eq!(end.sticking, delta >= 0.);
            small(impulse(end) - 0.5 * planar(threshold + delta));
        }
    }
}

#[test]
fn sticking_uses_the_smallest_feasible_along_edge_impulses() {
    let mut rig = drop_edge(0.0036, 1.2, 0.);
    for id in rig.ids {
        rig.w
            .set_world_velocity(id, [0.4, 0.02, -1.8], [0.; 3])
            .unwrap();
    }
    let [a, b] = audit(&mut rig);
    assert!(a.sticking && b.sticking);
    assert!(a.tangential_impulse_ns[1].abs() > 1e-4);
    near(a.tangential_impulse_ns[1], b.tangential_impulse_ns[1]);
}

#[test]
fn elastic_edge_cannot_gain_energy_from_grip() {
    let setup = || Rig::with_pose(0.0036, 1., Rotation::from_rotation_y(0.6), 0.2);
    let mut frictionless = setup();
    let hit = frictionless.landing();
    let drift = Vector::from(hit.outgoing_tangent_m_s) - Vector::from(hit.incoming_tangent_m_s);
    let mut rig = setup();
    for id in rig.ids {
        rig.w
            .set_world_velocity(id, (-0.5 * drift).with_z(-1.8).into(), [0.; 3])
            .unwrap();
    }
    rig.materials(5., 5.);
    rig.unchanged_after_rejection(DT);
    rig.materials(0., 0.);
    assert!(rig.landing().edge.is_some());
}

#[test]
fn yawing_edge_retains_the_friction_couple_about_the_pressure_center() {
    let mut rig = drop_edge(0., 0.05, 0.);
    rig.spin(70. * Vector::Z, 0.);
    let initial = rig.states()[1];
    let report = rig.landing();
    let [a, b] = report.edge.unwrap();
    assert!(!report.sticking && !a.sticking && !b.sticking);
    assert!(impulse(a).x < 0. && impulse(b).x > 0.);
    let hit = report.strike.impact.unwrap();
    let torque = Vector::from(hit.angular_impulse_nms);
    let sum = |c: EdgeContact| Vector::from(c.impact.angular_impulse_nms);
    small(torque - sum(a) - sum(b));
    let lumped = (Vector::from(hit.point_m) - initial.x).cross(impulse(a) + impulse(b));
    assert!(torque.z < lumped.z - 0.001);
}

#[test]
fn edge_bounce_and_second_impact_rejection_are_atomic() {
    let mut rig = drop_edge(0., 0.22, 0.);
    rig.w.world.gravity.z = -2000.;
    rig.unchanged_after_rejection(DT);
    let short = rig
        .w
        .step_moving_ankle_plane(rig.j, rig.plane, DT / 20)
        .unwrap();
    assert!(short.edge.is_some());
    assert_eq!(short.strike.impact.unwrap().time_s, 0.);
    rig.anchors();
}
