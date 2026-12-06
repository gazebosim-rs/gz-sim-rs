// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn flat(pivot: Vector, mu: f64) -> Rig {
    let mut rig = Rig::with_offset(0.0036, 0.65, Rotation::IDENTITY, 0.2, pivot);
    rig.materials(mu, mu);
    rig
}

#[test]
fn centered_landing_matches_the_planar_solution_through_incipient_slip() {
    // All normal targets coincide, so foot pitch is fixed at impact.
    // The only rotation left in this symmetry plane is the shank pitch.
    let inertia = MASS[0] * (HALF[0].x.powi(2) + HALF[0].z.powi(2)) / 3.;
    let pitch_mass = inertia + 1.2 * 0.2_f64.powi(2);
    let compliance = 0.2 + 0.12_f64.powi(2) / pitch_mass;
    let normal = 5. * 1.65 * 1.8;
    let arrest = 0.4 / compliance;
    let threshold = arrest / normal;
    for mu in [0., 0.03, threshold - 1e-7, threshold, threshold + 1e-7, 0.5] {
        let mut rig = flat(0.045 * Vector::Z, mu);
        let result = rig.landing();
        let jx = -arrest.min(mu * normal);
        let hx = (2. * compliance - 1.) * jx;
        let center = (-0.03 * jx + 0.045 * hx) / normal;
        let hit = result.strike.impact.unwrap();
        near(hit.normal_impulse_ns, normal);
        near(hit.point_m[0] - rig.states()[1].x.x, center);
        near(result.tangential_impulse_ns[0], jx);
        near(result.strike.hinge_impulse_ns[0], hx);
        near(rig.states()[0].w.y, -0.12 * jx / pitch_mass);
        near(rig.states()[1].v.x, 0.4 + compliance * jx);
        small(rig.states()[1].w);
        assert_eq!(result.sticking, mu >= threshold);
        for (i, c) in result.sole.unwrap().into_iter().enumerate() {
            let sign = if i % 2 == 0 { -1. } else { 1. };
            near(impulse(c).z, normal * (1. + sign * center / 0.12) / 4.);
            near(c.impact.outgoing_speed_m_s, 1.17);
            assert_eq!(c.sticking, result.sticking);
        }
        let rebound = rig.landing();
        assert!(rebound.sole.is_none() && rebound.strike.impact.is_none());
    }
}

#[test]
fn redundant_loads_and_lift_off_are_invariant_to_local_frame_flips() {
    for (pivot, count) in [
        (OFFSET, 4),
        (OFFSET.with_y(0.045), 4),
        (Vector::new(-0.1, 0.055, 0.045), 3),
        (OFFSET.with_x(-0.2), 2),
        (OFFSET.with_x(-0.25), 2),
        (Vector::new(-0.25, 0.16, 0.045), 1),
    ] {
        for mu in [0., 0.03, 0.1, 0.5] {
            let mut a = flat(pivot, mu);
            let contacts = audit_patch(&mut a, |r| r.sole.unwrap());
            if mu == 0. {
                assert_eq!(
                    contacts.iter().filter(|c| impulse(**c).z > 0.).count(),
                    count
                );
            }
            for c in contacts {
                let j = impulse(c);
                let slip = Vector::from(c.outgoing_tangent_m_s);
                if c.sticking {
                    assert!(j.z > 0. && j.with_z(0.).length() <= mu * j.z + 1e-10);
                    small(slip);
                } else if j.z == 0. {
                    assert_eq!(j, Vector::ZERO);
                } else {
                    assert!(slip.length() > 1e-9);
                    small(j.with_z(0.) + mu * j.z * slip.normalize());
                }
            }
            for (flip, swap) in [
                (Rotation::from_xyzw(1., 0., 0., 0.), 2),
                (Rotation::from_xyzw(0., 1., 0., 0.), 1),
                (Rotation::from_xyzw(0., 0., 1., 0.), 3),
            ] {
                let gap = 0.0036 + (flip * TOE).z - TOE.z;
                let mut b = Rig::with_offset(gap, 0.65, flip, 0.2, flip * pivot);
                b.materials(mu, mu);
                let other = audit_patch(&mut b, |r| r.sole.unwrap());
                for (i, c) in contacts.into_iter().enumerate() {
                    let d = other[i ^ swap];
                    small(Vector::from(c.impact.point_m) - Vector::from(d.impact.point_m));
                    small(impulse(c) - impulse(d));
                    assert_eq!(c.sticking, d.sticking);
                }
                for (x, y) in a.states().into_iter().zip(b.states()) {
                    small(x.v - y.v);
                    small(x.w - y.w);
                }
            }
        }
    }
}

#[test]
fn spinning_sole_retains_twist_and_rejects_a_second_hit_atomically() {
    let mut rig = Rig::with_pose(0., 0.65, Rotation::IDENTITY, 0.2);
    rig.materials(0.03, 0.03);
    rig.spin(12. * Vector::Z, 0.);
    let initial = rig.states()[1];
    rig.w.world.gravity.z = -2000.;
    rig.unchanged_after_rejection(DT);
    rig.w.world.gravity.z = 0.;
    let result = rig.landing();
    let points = result.sole.unwrap();
    let hit = result.strike.impact.unwrap();
    let moment: Vector = points
        .iter()
        .map(|c| Vector::from(c.impact.angular_impulse_nms))
        .sum();
    small(moment - Vector::from(hit.angular_impulse_nms));
    let force: Vector = points.map(impulse).into_iter().sum();
    let lumped = (Vector::from(hit.point_m) - initial.x).cross(force);
    assert!(moment.z < lumped.z - 0.001);
    rig.anchors();
}
