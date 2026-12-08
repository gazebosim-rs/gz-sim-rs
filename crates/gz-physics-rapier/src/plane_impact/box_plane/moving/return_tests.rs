// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const G: f64 = 9.81;
const L: f64 = 0.12;
const A: f64 = 0.045;
const B: f64 = 0.2;
const K: f64 = 0.024925 + 1.2 * B * B;
const M: f64 = 5.;

// At zero pitch the old edge is stationary, v_z = edge * L * omega.
// The shank is upright and has zero spin. Use the anchor velocity for
// both bodies to construct a compatible state without a previous step.
fn flat(edge: f64, omega: f64, a: f64) -> Rig {
    let mut r = Rig::with_offset(0., 0., Rotation::IDENTITY, B, a * Vector::Z);
    r.w.world.gravity.z = -G;
    let vz = edge * L * omega;
    r.w.set_world_velocity(r.ids[0], [0., 0., vz], [0.; 3])
        .unwrap();
    r.w.set_world_velocity(r.ids[1], [-omega * a, 0., vz], [0., omega, 0.])
        .unwrap();
    r
}
fn energy(s: Links) -> f64 {
    totals(s).2 + G * (3. * s[0].x.z + 2. * s[1].x.z)
}
fn pitch_inertia(a: f64) -> f64 {
    2. / 3. * (L * L + 0.03 * 0.03) + 1.2 * a * a - (1.2 * a * B).powi(2) / K
}

#[test]
fn a_stationary_edge_transmits_impulse_at_the_opposite_edges_return() {
    for edge in [-1., 1.] {
        let rate = -edge * 1.25;
        let mut r = flat(edge, rate, A);
        let start = r.states();
        let step = r.landing();
        let hit = step.strike.impact.unwrap();
        let j = -M * L * edge * rate;
        let i = pitch_inertia(A);
        let cop = -edge * i / (M * L);
        assert_eq!(hit.time_s, 0.);
        near(hit.normal_impulse_ns, j);
        near(hit.point_m[0], cop);
        near(step.strike.outgoing_rate_rad_s, -1.2 * A * B * rate / K);
        for (k, c) in step.sole.unwrap().into_iter().enumerate() {
            let x = if k % 2 == 0 { -L } else { L };
            near(c.impact.incoming_speed_m_s, (edge * L - x) * rate);
            near(c.impact.outgoing_speed_m_s, 0.);
            near(c.impact.normal_impulse_ns, 0.25 * j * (1. + cop / x));
            assert!(c.impact.normal_impulse_ns > 0.);
        }
        near(
            energy(start) - energy(r.states()),
            0.5 * (M * L * L + i) * rate * rate,
        );
        assert!(r.landing().strike.impact.is_none());
    }
}

#[test]
fn a_large_pitch_inertia_releases_the_old_edge_instead_of_pulling_it_down() {
    let a = 0.55;
    let i = pitch_inertia(a);
    assert!(i > M * L * L);
    for edge in [-1., 1.] {
        let mut r = flat(edge, -edge * 0.25, a);
        let step = r.landing();
        let j = 2. * L * 0.25 / (1. / M + L * L / i);
        near(step.strike.impact.unwrap().normal_impulse_ns, j);
        for (k, c) in step.sole.unwrap().into_iter().enumerate() {
            if (k % 2 == 1) == (edge > 0.) {
                assert_eq!(c.impact.normal_impulse_ns, 0.);
                assert!(c.impact.outgoing_speed_m_s > 0.);
            } else {
                near(c.impact.normal_impulse_ns, j / 2.);
                near(c.impact.outgoing_speed_m_s, 0.);
            }
        }
    }
}

// Reverse a smooth, conservative lift to prescribe the return time
// independently of the event locator.
fn reversed(edge: f64, t: Duration) -> Rig {
    let mut r = flat(edge, edge, A);
    assert!(r.step(t).unwrap().impact.is_none());
    for (id, s) in r.ids.into_iter().zip(r.states()) {
        r.w.set_world_velocity(id, (-s.v).into(), (-s.w).into())
            .unwrap();
    }
    r
}

#[test]
fn each_return_belongs_to_one_interval_including_the_right_boundary() {
    for edge in [-1., 1.] {
        for ns in [1_999_999, 2_000_000, 2_000_001] {
            let mut r = reversed(edge, Duration::from_nanos(ns));
            let mut count = 0;
            for k in 0..3 {
                let report = r.landing();
                let support = report.support.unwrap();
                let mut total = support.normal_impulse_ns;
                near(support.duration_s, 0.002);
                if let Some(hit) = report.strike.impact {
                    count += 1;
                    assert_eq!(k, usize::from(ns > 2_000_000));
                    assert!((hit.time_s + 0.002 * k as f64 - ns as f64 * 1e-9).abs() < 1e-12);
                    near(hit.normal_impulse_ns, M * L);
                    total += hit.normal_impulse_ns;
                }
                let load = r.w.normal_reaction_on(r.ids[1], r.plane).unwrap().unwrap();
                assert!(load.loaded_at_end);
                near(load.impulse[2], total);
            }
            assert_eq!(count, 1);
        }
    }
}

#[test]
fn a_supported_return_preserves_both_force_integrals_and_hinge_work() {
    for edge in [-1., 1.] {
        let mut a = reversed(edge, DT);
        let mut b = reversed(edge, DT);
        let run = |r: &mut Rig, n: u32| {
            let mut impulses = [0.; 4];
            let mut work = 0.;
            let mut ground = 0.;
            let mut hinge = Vector::ZERO;
            let mut loss = 0.;
            let t = DT * 2 / n;
            let start = r.states();
            let mut hits = 0;
            for _ in 0..n {
                r.w.add_joint_effort(r.j, edge * 2.).unwrap();
                let h = r.w.step_moving_ankle_plane(r.j, r.plane, t).unwrap();
                let load = h.support.unwrap();
                for (v, z) in impulses.iter_mut().zip(load.corner_impulses_ns) {
                    *v += z;
                }
                work += load.motor_work_j;
                ground += load.normal_impulse_ns;
                hinge += t.as_secs_f64() * Vector::from(h.mean_hinge_force_n);
                if let Some(hit) = h.strike.impact {
                    hits += 1;
                    ground += hit.normal_impulse_ns;
                    for c in h.sole.unwrap() {
                        loss -= 0.5 * c.impact.incoming_speed_m_s * c.impact.normal_impulse_ns;
                    }
                }
            }
            let end = r.states();
            near(energy(end) - energy(start), work - loss);
            small(totals(end).0 - totals(start).0 - (ground - 0.004 * M * G) * Vector::Z);
            small(hinge + 3. * (end[0].v - start[0].v + 0.004 * G * Vector::Z));
            assert_eq!(hits, 1);
            assert!(impulses.iter().all(|&x| x > 0.));
            (impulses, ground, work)
        };
        let (p, j, w) = run(&mut a, 1);
        let (q, k, v) = run(&mut b, 16);
        near(j, k);
        near(w, v);
        for (x, y) in p.into_iter().zip(q) {
            near(x, y);
        }
        for (x, y) in a.states().into_iter().zip(b.states()) {
            small(x.x - y.x);
            small(x.v - y.v);
            small(x.w - y.w);
        }
    }
}

// At first the ankle is closing. A strong torque reverses its rotation.
// Both endpoints of the trial can have positive gaps with a strike in
// between. A slightly higher starting clearance instead gives a near miss.
#[test]
fn a_turning_point_can_hide_a_return_followed_by_an_immediate_lift() {
    for (launch_us, torque, strikes) in [(100, 25., true), (2000, 55., false)] {
        let mut r = reversed(1., Duration::from_micros(launch_us));
        let before = energy(r.states());
        r.w.add_joint_effort(r.j, torque).unwrap();
        let h = r.w.step_moving_ankle_plane(r.j, r.plane, DT * 8).unwrap();
        assert_eq!(h.strike.impact.is_some(), strikes);
        let [_, foot] = r.states();
        assert!(foot.w.y > 0. && (foot.x + foot.q * TOE.with_x(-L)).z > 0.);
        let support = h.support.unwrap();
        near(support.corner_forces_n[0], 0.);
        let loss = h
            .sole
            .into_iter()
            .flatten()
            .map(|c| -0.5 * c.impact.normal_impulse_ns * c.impact.incoming_speed_m_s)
            .sum::<f64>();
        near(energy(r.states()) - before, support.motor_work_j - loss);
    }
}

#[test]
fn a_second_return_is_rejected_without_consuming_commands_or_motion() {
    let mut r = flat(1., -0.25, 0.55);
    r.w.add_joint_effort(r.j, 0.).unwrap();
    r.unchanged_after_rejection(Duration::from_millis(20));
    assert_eq!(r.w.pending_joint_effort(r.j), Some(0.));
    let mut hits = 0;
    for _ in 0..20 {
        if r.step(Duration::from_millis(1)).unwrap().impact.is_some() {
            hits += 1;
            if hits == 2 {
                break;
            }
        }
    }
    assert_eq!(hits, 2);
}

#[test]
fn a_tiny_positive_gap_is_not_an_immediate_strike_at_low_speed() {
    let q = Rotation::from_rotation_y(1e-13);
    let mut r = Rig::with_offset(0., 0., q, B, A * Vector::Z);
    r.w.world.gravity.z = -G;
    let spin = -1e-5 * Vector::Y;
    let foot = -spin.cross(q * TOE).z * Vector::Z;
    let leg = foot + spin.cross(q * (A * Vector::Z));
    r.w.set_world_velocity(r.ids[0], leg.into(), [0.; 3])
        .unwrap();
    r.w.set_world_velocity(r.ids[1], foot.into(), spin.into())
        .unwrap();
    let first = r.step(Duration::from_nanos(5)).unwrap();
    assert!(first.impact.is_none());
    let hit = r.step(Duration::from_nanos(10)).unwrap().impact.unwrap();
    assert!(hit.time_s > 3e-9 && hit.time_s < 5e-9);
    assert!(r.landing().strike.impact.is_none());
}

#[test]
fn multi_strike_owns_boundary_once_and_sums_both_edges() {
    for ns in [1_999_999, 2_000_000, 2_000_001] {
        let mut r = reversed(-1., Duration::from_nanos(ns));
        let mut events = Vec::new();
        for n in 0..2 {
            let log = r.w.step_moving_ankle_sequence(r.j, r.plane, DT).unwrap();
            for strike in log.impacts {
                assert_eq!(n, usize::from(ns > 2_000_000));
                events.push(n as f64 * 0.002 + strike.strike.impact.unwrap().time_s);
            }
        }
        assert_eq!(events.len(), 1);
        assert!((events[0] - ns as f64 * 1e-9).abs() < 1e-12);
    }
    let mut coarse = flat(1., -0.25, 0.55);
    let mut fine = flat(1., -0.25, 0.55);
    let whole = coarse
        .w
        .step_moving_ankle_sequence(coarse.j, coarse.plane, Duration::from_millis(20))
        .unwrap();
    let mut count = 0;
    let mut ground = Vector::ZERO;
    let mut corners = [0.; 4];
    for tick in 0..20 {
        let log = fine
            .w
            .step_moving_ankle_sequence(fine.j, fine.plane, Duration::from_millis(1))
            .unwrap();
        for strike in log.impacts {
            let a = strike.strike.impact.unwrap();
            let b = whole.impacts[count].strike.impact.unwrap();
            near(a.time_s + tick as f64 * 0.001, b.time_s);
            near(a.normal_impulse_ns, b.normal_impulse_ns);
            count += 1;
        }
        ground += Vector::from(log.total_ground_impulse_ns);
        for (n, j) in corners.iter_mut().zip(log.corner_impulses_ns) {
            *n += j;
        }
    }
    assert!(count >= 2);
    assert_eq!(whole.impacts.len(), count);
    small(ground - Vector::from(whole.total_ground_impulse_ns));
    for (n, j) in corners.into_iter().zip(whole.corner_impulses_ns) {
        near(n, j);
    }
}
