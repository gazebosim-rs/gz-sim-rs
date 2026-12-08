// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const G: f64 = 9.81;
const M: f64 = 5.;
const W: f64 = HALF[1].y;
const H: f64 = HALF[1].z + 0.6 * 0.245;

fn slide(mu: f64, velocity: Vector) -> Rig {
    let mut rig = Rig::with_offset(0., 0., Rotation::IDENTITY, 0.2, 0.045 * Vector::Z);
    rig.w.world.gravity.z = -G;
    rig.materials(mu, mu);
    for id in rig.ids {
        rig.w
            .set_world_velocity(id, velocity.into(), [0.; 3])
            .unwrap();
    }
    rig
}

#[test]
fn sideways_arrest_integrates_each_corner_through_the_instant_of_stop() {
    for direction in [-1., 1.] {
        for mu in [0.16, W / H] {
            for ns in [1_999_999, 2_000_000, 2_000_001, 20_000_000] {
                let dt = Duration::from_nanos(ns);
                let t = dt.as_secs_f64();
                let stop = 0.002;
                let u = direction * mu * G * stop;
                let v = direction * mu * G * (stop - t).max(0.);
                let mut rig = slide(mu, u * Vector::Y);
                let step = rig.w.step_moving_ankle_plane(rig.j, rig.plane, dt).unwrap();
                let load = step.support.unwrap();
                let dy = (u * u - v * v) / (2. * direction * mu * G);
                assert_eq!(load.sticking, t >= stop);
                near(load.slip_distance_m, dy.abs());
                near(load.friction_loss_j, 0.5 * M * (u * u - v * v));
                near(load.tangential_impulse_ns[1], M * (v - u));
                near(step.mean_hinge_force_n[1], MASS[0] * (u - v) / t);
                let shift = direction * mu * H;
                near(
                    load.center_of_pressure_m[1],
                    dy + if t < stop { shift } else { 0. },
                );
                for k in 0..4 {
                    let fraction = if k < 2 { -shift / W } else { shift / W };
                    near(
                        load.corner_impulses_ns[k],
                        M * G / 4. * (t + fraction * t.min(stop)),
                    );
                    near(
                        load.corner_forces_n[k],
                        M * G / 4. * if t < stop { 1. + fraction } else { 1. },
                    );
                }
                for s in rig.states() {
                    near(s.x.y, dy);
                    small(s.v - v * Vector::Y);
                    small(s.w);
                }
                if t >= stop {
                    rig.step(DT).unwrap();
                    near(rig.states()[1].x.y, dy);
                }
            }
        }
    }
}

#[test]
fn side_return_preserves_angular_momentum_about_the_new_pivot() {
    // Incoming rigid rotation around the old edge. About the arriving
    // edge the impulse moment is zero. Solve for the outgoing roll rate.
    let i = roll_inertia();
    for dir in [-1., 1.] {
        let mut rig = slide(0.55, Vector::ZERO);
        let omega = 1.25 * dir;
        for (id, state) in rig.ids.into_iter().zip(rig.states()) {
            let v = [0., -state.x.z * omega, -W * omega.abs()];
            rig.w.set_world_velocity(id, v, [omega, 0., 0.]).unwrap();
        }
        let r = rig.w.step_moving_ankle_plane(rig.j, rig.plane, DT).unwrap();
        let out = omega * (i + M * (H * H - W * W)) / (i + M * (H * H + W * W));
        let j = M * W * (out.abs() + omega.abs());
        assert!(r.sticking);
        near(r.strike.impact.unwrap().normal_impulse_ns, j);
        near(r.tangential_impulse_ns[1], M * H * (omega - out));
        for (k, c) in r.sole.unwrap().into_iter().enumerate() {
            if (k < 2) == (dir > 0.) {
                near(c.impact.normal_impulse_ns, 0.5 * j);
                near(c.impact.outgoing_speed_m_s, 0.);
            } else {
                near(c.impact.normal_impulse_ns, 0.);
                near(c.impact.outgoing_speed_m_s, 2. * W * out.abs());
            }
        }
        near(rig.w.joint_state(rig.j).unwrap().velocity, 0.);
    }
}

#[test]
fn mixed_motion_and_unloading_the_last_side_fail_atomically() {
    slide(0.25, Vector::X + Vector::Y).unchanged_after_rejection(DT);
    let mut rig = slide(0., Vector::ZERO);
    // The required normal load is tensile even at the initial instant.
    for (id, s) in rig.ids.into_iter().zip(rig.states()) {
        rig.w
            .set_world_velocity(id, [0., -10. * s.x.z, 10. * W], [10., 0., 0.])
            .unwrap();
    }
    rig.unchanged_after_rejection(DT);
}

fn roll_inertia() -> f64 {
    MASS[0] * (HALF[0].y.powi(2) + HALF[0].z.powi(2)) / 3.
        + MASS[1] * (W * W + HALF[1].z.powi(2)) / 3.
        + 1.2 * 0.245_f64.powi(2)
}

#[test]
fn crossing_the_pressure_limit_starts_roll_and_changes_normal_load() {
    let mu = 1.001 * W / H;
    let i = roll_inertia();
    let denom = i + M * W * (W - mu * H);
    let normal = M * G * i / denom;
    let alpha = normal * (W - mu * H) / i;
    let mut rig = slide(mu, Vector::Y);
    let dt = Duration::from_micros(1);
    let step = rig.w.step_moving_ankle_plane(rig.j, rig.plane, dt).unwrap();
    let load = step.support.unwrap();
    assert!(normal > M * G && alpha < 0.);
    near(load.corner_forces_n[0], 0.);
    near(load.corner_forces_n[2], normal / 2.);
    near(load.tangential_force_n[1], -mu * normal);
    for state in rig.states() {
        near(state.w.x / dt.as_secs_f64(), alpha);
    }
    // No finite sliding solution when the friction moment cancels
    // the angular inertia term in the simultaneous force balance.
    let singular = (i + M * W * W) / (M * W * H);
    slide(singular, Vector::Y).unchanged_after_rejection(dt);
}

#[test]
fn a_whole_rocking_train_balances_the_same_load_on_fine_and_coarse_clocks() {
    for dir in [-1., 1.] {
        let mut reference = None;
        for ms in [2, 20, 200, 3000] {
            let mut r = slide(0.55, dir * 0.4 * Vector::Y);
            let mut corner = [0.; 4];
            let mut when = None;
            let mut loss = 0.;
            let mut count = 0;
            let mut ground = Vector::ZERO;
            let mut pin = Vector::ZERO;
            let dt = Duration::from_millis(ms);
            for tick in 0..3000 / ms {
                let log =
                    r.w.step_moving_ankle_sequence(r.j, r.plane, dt)
                        .unwrap_or_else(|err| {
                            panic!("{ms} ms tick {tick} {:?} {err:?}", r.states()[1].w)
                        });
                let support = log.support.unwrap();
                near(support.duration_s, dt.as_secs_f64());
                near(
                    log.total_ground_impulse_ns[2],
                    log.corner_impulses_ns.iter().sum(),
                );
                near(
                    log.impact_loss_j,
                    log.impact_losses_j.iter().sum::<f64>()
                        + log.tail.map_or(0., |t| t.energy_loss_j),
                );
                let mut last = -1.;
                for hit in &log.impacts {
                    let impact = hit.strike.impact.unwrap();
                    assert!(impact.time_s > last && impact.time_s <= dt.as_secs_f64());
                    last = impact.time_s;
                    let minus = (dir > 0.) == (count % 2 == 0);
                    for (k, c) in hit.sole.unwrap().iter().enumerate() {
                        near(
                            c.impact.normal_impulse_ns,
                            if (k < 2) == minus {
                                0.5 * impact.normal_impulse_ns
                            } else {
                                0.
                            },
                        );
                    }
                    count += 1;
                }
                if let Some(t) = log.settled_time_s {
                    near(last + log.tail.unwrap().duration_s, t);
                    assert!(when.replace((tick * ms) as f64 * 0.001 + t).is_none());
                }
                if when.is_some() {
                    for link in r.states() {
                        small(link.v);
                        small(link.w);
                    }
                    for n in support.corner_forces_n {
                        near(n, M * G / 4.);
                    }
                }
                for (s, n) in corner.iter_mut().zip(log.corner_impulses_ns) {
                    *s += n;
                }
                ground += Vector::from(log.total_ground_impulse_ns);
                pin += dt.as_secs_f64() * Vector::from(log.mean_hinge_force_n);
                loss += log.impact_loss_j + support.friction_loss_j;
            }

            assert!(count > 10);
            near(loss, 0.5 * M * 0.4 * 0.4);
            small(ground - M * Vector::new(0., -dir * 0.4, 3. * G));
            small(pin + MASS[0] / M * ground);
            let times = [when.unwrap(), r.states()[1].x.y, corner[0], corner[2]];
            for (x, y) in times.into_iter().zip(*reference.get_or_insert(times)) {
                near(x, y);
            }
        }
    }
}

#[test]
fn an_interval_ending_before_the_limit_does_not_put_the_links_to_sleep() {
    let mut reference = slide(0.55, 0.4 * Vector::Y);
    let limit = reference
        .w
        .step_moving_ankle_sequence(reference.j, reference.plane, Duration::from_secs(2))
        .unwrap()
        .settled_time_s
        .unwrap();
    let mut r = slide(0.55, 0.4 * Vector::Y);
    let before = Duration::from_secs_f64(limit) - Duration::from_nanos(1);
    let first =
        r.w.step_moving_ankle_sequence(r.j, r.plane, before)
            .unwrap();
    assert!(first.tail.is_none() && first.settled_time_s.is_none());
    assert!(r.states()[1].w.length() > 0.);
    let second =
        r.w.step_moving_ankle_sequence(r.j, r.plane, Duration::from_nanos(3))
            .unwrap();
    near(before.as_secs_f64() + second.settled_time_s.unwrap(), limit);
    assert!(second.tail.is_some());
    for s in r.states() {
        small(s.w);
        small(s.v);
    }
}
