// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const G: f64 = 9.81;
const V: Vector = Vector::new(1.2, 0.9, 0.);
const M: f64 = MASS[0] + MASS[1];

fn rig(arm: f64, mu: f64, v: Vector, axis: Vector) -> Rig {
    let height = if arm == 0. { 0.20 } else { 0.045 };
    let mut r = Rig::with_axis(0., 0., Rotation::IDENTITY, arm, height * Vector::Z, axis);
    r.w.world.gravity.z = -G;
    r.materials(mu, mu);
    for id in r.ids {
        r.w.set_world_velocity(id, v.into(), [0.; 3]).unwrap();
    }
    r
}
fn step(r: &mut Rig, dt: Duration) -> Result<FreeAnkleSlide, PhysicsError> {
    r.w.step_free_ankle_slide(r.j, r.plane, dt)
}

fn reject(r: &mut Rig, dt: Duration) {
    let before = r.ids.map(|id| r.w.state(id));
    let joint = r.w.joint_state(r.j);
    let last = r.w.normal_reaction_on(r.ids[1], r.plane).unwrap();
    assert!(step(r, dt).is_err());
    assert_eq!(before, r.ids.map(|id| r.w.state(id)));
    assert_eq!(joint, r.w.joint_state(r.j));
    assert_eq!(last, r.w.normal_reaction_on(r.ids[1], r.plane).unwrap());
}

#[test]
fn force_impulse_and_work_follow_each_sliding_corner() {
    let mut r = rig(0.2, 0.30, V, Vector::Y);
    let init = r.states();
    let dt = Duration::from_millis(200);
    let report = step(&mut r, dt).unwrap();
    assert!(!report.reached_edge);
    let a = report.support;
    let end = r.states();
    let [leg, foot] = end;
    let axis = foot.q * Vector::Y;
    assert!(leg.w.dot(axis) > 1. && foot.w.z > 0.5);
    small(leg.x - leg.q * (0.2 * Vector::Z) - foot.x - 0.045 * Vector::Z);
    near(r.w.joint_state(r.j).unwrap().velocity, -leg.w.dot(axis));
    let (p0, _, k0) = totals(init);
    let (p1, _, k1) = totals(end);
    let j = Vector::from(a.tangential_impulse_ns).with_z(a.normal_impulse_ns);
    small(p1 - p0 + M * G * 0.2 * Vector::Z - j);
    small(
        MASS[0] * (leg.v - init[0].v + 0.2 * G * Vector::Z)
            + 0.2 * Vector::from(report.mean_hinge_force_n),
    );
    near(
        k0 - k1 + MASS[0] * G * (init[0].x.z - leg.x.z),
        a.friction_loss_j,
    );
    let mut tangential = Vector::ZERO;
    let mut integrated = Vector::ZERO;
    let mut pressure = Vector::ZERO;
    for i in 0..4 {
        let corner = foot.q
            * Vector::new(
                if i & 1 == 0 { -HALF[1].x } else { HALF[1].x },
                if i & 2 == 0 { -HALF[1].y } else { HALF[1].y },
                -HALF[1].z,
            );
        let slip = foot.v + foot.w.cross(corner);
        let force = Vector::from(report.corner_tractions_n[i]);
        let impulse = Vector::from(report.corner_tangential_impulses_ns[i]);
        small(force + 0.30 * a.corner_forces_n[i] * slip.normalize());
        assert!(impulse.length() <= 0.30 * a.corner_impulses_ns[i] + 1e-13);
        tangential += force;
        integrated += impulse;
        pressure += a.corner_forces_n[i] * corner;
    }
    let center = pressure / a.corner_forces_n.iter().sum::<f64>();
    small(foot.x + center - Vector::from(a.center_of_pressure_m));
    small(foot.v + foot.w.cross(center) - Vector::from(a.slip_velocity_m_s));
    small(tangential - Vector::from(a.tangential_force_n));
    small(integrated - Vector::from(a.tangential_impulse_ns));
    near(a.normal_impulse_ns, a.corner_impulses_ns.iter().sum());
}

#[test]
fn an_edge_inside_a_nanosecond_keeps_only_the_elapsed_force_and_clock() {
    let make = || rig(0.2, 0.8, Vector::new(0.7, 0.3, 0.), Vector::Y);
    let mut coarse = make();
    let hit = step(&mut coarse, Duration::from_millis(100)).unwrap();
    assert!(hit.reached_edge);
    let t = hit.support.duration_s;
    assert!((0.003..0.004).contains(&t));
    let mut split = make();
    let before = Duration::from_nanos((t * 1e9).floor() as u64);
    let pre = step(&mut split, before).unwrap();
    assert!(!pre.reached_edge);
    let last = step(&mut split, Duration::from_nanos(1)).unwrap();
    assert!(last.reached_edge);
    let elapsed = last.support.duration_s;
    assert!(elapsed > 0. && elapsed < 0.5e-9);
    assert_eq!(split.w.world.integration_parameters.dt, elapsed);
    assert!((t - before.as_secs_f64() - elapsed).abs() < 1e-13);
    let [a, b, c, d] = last.support.corner_forces_n;
    near(a + b, 0.);
    assert!(c > 0. && d > 0.);
    near(
        hit.support.normal_impulse_ns,
        pre.support.normal_impulse_ns + last.support.normal_impulse_ns,
    );
    let force = Vector::from(last.mean_hinge_force_n);
    assert!((force - Vector::from(hit.mean_hinge_force_n)).length() < 2.);
    for (s, q) in coarse.states().into_iter().zip(split.states()) {
        small(s.x - q.x);
        small(s.v - q.v);
        small(s.w - q.w);
    }
    reject(&mut split, DT);
}

#[test]
fn zero_offset_recovers_straight_sliding_over_a_long_clock() {
    let v = Vector::new(4., 3., 0.);
    let mut r = rig(0., 0.16, v, Vector::Y);
    let h = step(&mut r, Duration::from_millis(2016)).unwrap();
    let t = 2.016;
    assert_eq!(h.support.duration_s, t);
    let speed = v.length() - 0.16 * G * t;
    let distance = 0.5 * (v.length() + speed) * t;
    near(h.support.slip_distance_m, distance);
    for body in r.states() {
        small(body.w);
        small(body.v - speed * v.normalize());
        small(body.x.with_z(0.) - distance * v.normalize());
    }
}

#[test]
fn reversing_the_axis_reverses_only_the_joint_reading() {
    let mut f = rig(0.2, 0.3, V, Vector::Y);
    let mut b = rig(0.2, 0.3, V, -Vector::Y);
    for _ in 0..100 {
        assert_eq!(step(&mut f, DT).unwrap(), step(&mut b, DT).unwrap());
    }
    let a = f.w.joint_state(f.j).unwrap();
    let z = b.w.joint_state(b.j).unwrap();
    assert!(a.position < -0.1);
    near(a.position, -z.position);
    near(a.velocity, -z.velocity);
}

#[test]
fn a_pending_motor_bad_axis_sticking_or_initial_tip_cannot_partially_advance() {
    let mut driven = rig(0.2, 0.3, V, Vector::Y);
    driven.w.add_joint_effort(driven.j, 2.).unwrap();
    assert_eq!(
        step(&mut driven, Duration::ZERO).unwrap(),
        FreeAnkleSlide::default()
    );
    reject(&mut driven, DT);
    assert_eq!(driven.w.pending_joint_effort(driven.j), Some(2.));
    reject(&mut rig(0.2, 0.3, V, Vector::X), DT);
    reject(&mut rig(0.2, 0., V, Vector::Y), DT);
    reject(&mut rig(0.2, 0.3, Vector::ZERO, Vector::Y), DT);
    reject(&mut rig(0.2, 0.9, Vector::new(0.7, 0.3, 0.), Vector::Y), DT);
    reject(
        &mut rig(0., 0.2, 0.01 * V, Vector::Y),
        Duration::from_millis(50),
    );
}

#[test]
fn even_a_slightly_tilted_sole_is_outside_the_flat_model() {
    let mut r = rig(0.2, 0.30, V, Vector::Y);
    let mut links = r.states();
    links[1].q = Rotation::from_rotation_y(1e-13);
    r.w.write_links(r.ids, links);
    reject(&mut r, DT);
}

// At upright launch all four points have the same slip direction. The
// vertical acceleration vanishes, so the coupled equations reduce to
// closed-form initial pitch and yaw accelerations.
#[test]
fn launch_accelerations_match_the_upright_solution() {
    let (a, b, mu) = (0.045, 0.2, 0.30);
    let lambda = MASS[0] / M;
    let n = M * G;
    let t = -mu * n * V.normalize();
    let iy = MASS[0] * (HALF[0].x.powi(2) + HALF[0].z.powi(2)) / 3.;
    let reduced = lambda * MASS[1];
    let pitch = -lambda * b * t.x / (iy + reduced * b * b);
    let leg_x = lambda * t.x + reduced * b * pitch;
    let cx = (-HALF[1].z * t.x - a * leg_x) / n;
    let cy = -(HALF[1].z + lambda * (a + b)) * t.y / n;
    let iz: f64 = HALF
        .iter()
        .zip(MASS)
        .map(|(h, m)| m * (h.x * h.x + h.y * h.y) / 3.)
        .sum();
    let yaw = (cx * t.y - cy * t.x) / iz;
    let mut r = rig(b, mu, V, Vector::Y);
    let dt = Duration::from_nanos(1);
    let a = step(&mut r, dt).unwrap().support;
    let [leg, foot] = r.states();
    assert!((leg.w.y / dt.as_secs_f64() - pitch).abs() < 1e-6);
    assert!((foot.w.z / dt.as_secs_f64() - yaw).abs() < 1e-5);
    small(Vector::from(a.center_of_pressure_m) - foot.x - Vector::new(cx, cy, -HALF[1].z));
}
