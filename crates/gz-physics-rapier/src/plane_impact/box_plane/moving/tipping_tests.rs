// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const G: f64 = 9.81;
const V: Vector = Vector::new(0.7, 0.3, 0.);
const M: f64 = MASS[0] + MASS[1];
fn rig(v: Vector, mu: f64, axis: Vector) -> Rig {
    let mut r = Rig::with_axis(0., 0., Rotation::IDENTITY, 0.2, 0.045 * Vector::Z, axis);
    r.w.world.gravity.z = -G;
    r.materials(mu, mu);
    for id in r.ids {
        r.w.set_world_velocity(id, v.into(), [0.; 3]).unwrap();
    }
    r
}
fn tip(r: &mut Rig, dt: Duration) -> Result<TippingAnkleStep, PhysicsError> {
    r.w.step_tipping_ankle(r.j, r.plane, dt)
}
fn gaps(foot: State) -> [f64; 4] {
    std::array::from_fn(|i| {
        let h = HALF[1];
        let c = Vector::new(
            if i & 1 == 0 { -h.x } else { h.x },
            if i & 2 == 0 { -h.y } else { h.y },
            -h.z,
        );
        foot.x.z + (foot.q * c).z
    })
}

fn same_links(a: Links, b: Links) {
    for (x, y) in a.into_iter().zip(b) {
        small(x.x - y.x);
        small(x.v - y.v);
        small(x.w - y.w);
        small((x.q * y.q.inverse()).xyz());
    }
}
fn reject(r: &mut Rig, dt: Duration) {
    let before = r.ids.map(|id| r.w.state(id));
    let joint = r.w.joint_state(r.j);
    let normal = r.w.normal_reaction_on(r.ids[1], r.plane).unwrap();
    assert!(tip(r, dt).is_err());
    assert_eq!(before, r.ids.map(|id| r.w.state(id)));
    assert_eq!(joint, r.w.joint_state(r.j));
    assert_eq!(normal, r.w.normal_reaction_on(r.ids[1], r.plane).unwrap());
}

#[test]
fn lifting_a_side_preserves_work_impulse_and_both_hinge_anchors() {
    let dt = Duration::from_millis(40);
    let mut r = rig(V, 0.8, Vector::Y);
    let initial = r.states();
    let h = tip(&mut r, dt).unwrap();
    let t = h.edge_time_s.unwrap();
    assert!((0.003..0.004).contains(&t));
    assert!(h.slide.reached_edge);
    assert_eq!(h.edge_corners, Some([2, 3]));
    let a = h.slide.support;
    assert_eq!(a.duration_s, dt.as_secs_f64());
    let end = r.states();
    let [leg, foot] = end;
    let ds = gaps(foot);
    near(ds[0], ds[1]);
    assert!(ds[0] > 0.00015);
    near(ds[2], 0.);
    near(ds[3], 0.);
    let anchor = foot.q * (0.045 * Vector::Z);
    let arm = leg.q * (0.2 * Vector::Z);
    small(leg.x - arm - foot.x - anchor);
    small(leg.v - leg.w.cross(arm) - foot.v - foot.w.cross(anchor));
    near(
        r.w.joint_state(r.j).unwrap().velocity,
        (foot.w - leg.w).dot(foot.q * Vector::Y),
    );
    let (p0, _, k0) = totals(initial);
    let (p1, _, k1) = totals(end);
    let potential: f64 = (0..2)
        .map(|i| G * MASS[i] * (end[i].x.z - initial[i].x.z))
        .sum();
    near(k0 - k1 - potential, a.friction_loss_j);
    let ground = Vector::from(a.tangential_impulse_ns).with_z(a.normal_impulse_ns);
    small(p1 - p0 + M * G * 0.04 * Vector::Z - ground);
    small(
        MASS[0] * (leg.v - V + G * 0.04 * Vector::Z)
            + 0.04 * Vector::from(h.slide.mean_hinge_force_n),
    );
    near(
        a.normal_impulse_ns,
        r.w.normal_reaction_on(r.ids[1], r.plane)
            .unwrap()
            .unwrap()
            .magnitude,
    );
    for i in 0..4 {
        let tr = Vector::from(h.slide.corner_tractions_n[i]);
        if i < 2 {
            assert_eq!(tr, Vector::ZERO);
            assert_eq!(a.corner_forces_n[i], 0.);
        } else {
            let offset = foot.q * Vector::new(if i == 2 { -0.12 } else { 0.12 }, 0.06, -0.03);
            let v = foot.v + foot.w.cross(offset);
            near(v.z, 0.);
            small(tr + 0.8 * a.corner_forces_n[i] * v.normalize());
        }
    }
    // Corner 1 carried load at the start of this step and none at its end.
    assert!(a.corner_impulses_ns[1] > 0.);
}

#[test]
fn clipped_handoff_and_a_single_command_agree_including_corner_impulses() {
    let dt = Duration::from_millis(40);
    let mut whole = rig(V, 0.8, Vector::Y);
    let mut split = rig(V, 0.8, Vector::Y);
    let h = tip(&mut whole, dt).unwrap();
    let pre = split
        .w
        .step_free_ankle_slide(split.j, split.plane, dt)
        .unwrap();
    let elapsed = pre.support.duration_s;
    near(elapsed, h.edge_time_s.unwrap());
    let (pair, boundary, _) = split.w.ankle_pair(split.j, split.plane, dt).unwrap();
    let (end, _, post) = pair.tip(boundary, dt.as_secs_f64() - elapsed).unwrap();
    assert_eq!(post.edge_time_s, Some(0.));
    same_links(whole.states(), end);
    let tail = post.slide;
    for i in 0..4 {
        near(
            pre.support.corner_impulses_ns[i] + tail.support.corner_impulses_ns[i],
            h.slide.support.corner_impulses_ns[i],
        );
        small(
            Vector::from(pre.corner_tangential_impulses_ns[i])
                + Vector::from(tail.corner_tangential_impulses_ns[i])
                - Vector::from(h.slide.corner_tangential_impulses_ns[i]),
        );
    }
    near(
        pre.support.friction_loss_j + tail.support.friction_loss_j,
        h.slide.support.friction_loss_j,
    );
    near(
        pre.support.slip_distance_m + tail.support.slip_distance_m,
        h.slide.support.slip_distance_m,
    );
    small(
        elapsed * Vector::from(pre.mean_hinge_force_n)
            + tail.support.duration_s * Vector::from(tail.mean_hinge_force_n)
            - 0.04 * Vector::from(h.slide.mean_hinge_force_n),
    );
    let resumed = tip(&mut split, DT).unwrap();
    assert_eq!(resumed.edge_time_s, Some(0.));
    assert_eq!(tip(&mut split, DT).unwrap().edge_time_s, None);
}

#[test]
fn boundary_is_counted_once_even_when_the_step_ends_at_the_switch() {
    let r = rig(V, 0.8, Vector::Y);
    let (pair, start, _) = r.w.ankle_pair(r.j, r.plane, DT).unwrap();
    let (_, _, long) = pair.tip(start, 0.04).unwrap();
    let t = long.edge_time_s.unwrap();
    let (end, _, at) = pair.tip(start, t).unwrap();
    assert_eq!(at.edge_time_s, None);
    assert_eq!(pair.tip(end, 0.001).unwrap().2.edge_time_s, Some(0.));
    let (before, _, pre) = pair.tip(start, t - 1e-9).unwrap();
    assert_eq!(pre.edge_time_s, None);
    let (after, _, post) = pair.tip(before, 2e-9).unwrap();
    assert!((post.edge_time_s.unwrap() - 1e-9).abs() < 1e-13);
    let (again, _, h) = pair.tip(after, 0.001).unwrap();
    assert_eq!(h.edge_time_s, None);
    assert!(gaps(again[1])[0] > 0.);
}

#[test]
fn flat_opening_motion_selects_the_stationary_edge_by_velocity() {
    for (axis, indices, center) in [
        (Vector::X, [0, 1], Vector::new(0., -0.06, 0.)),
        (-Vector::X, [2, 3], Vector::new(0., 0.06, 0.)),
        (-Vector::Y, [0, 2], Vector::new(-0.12, 0., 0.)),
        (Vector::Y, [1, 3], Vector::new(0.12, 0., 0.)),
    ] {
        let mut r = rig(V, 0.1, Vector::Y);
        let mut links = r.states();
        for link in &mut links {
            link.w = axis;
            link.v = V + axis.cross(link.x - center);
        }
        r.w.write_links(r.ids, links);
        let h = tip(&mut r, DT).unwrap();
        assert_eq!(h.edge_time_s, None);
        assert_eq!(h.edge_corners, Some(indices));
        assert_eq!(tip(&mut r, DT).unwrap().edge_corners, Some(indices));
        for (k, g) in gaps(r.states()[1]).into_iter().enumerate() {
            if indices.contains(&k) {
                near(g, 0.)
            } else {
                assert!(g > 0.)
            }
        }
    }
}

#[test]
fn mirrored_coarse_and_fine_clocks_keep_the_same_impulses_and_axis_sign() {
    let mut coarse = rig(V, 0.8, Vector::Y);
    let mut fine = rig(V, 0.8, -Vector::Y);
    let mut mirror = rig(V.with_y(-V.y), 0.8, Vector::Y);
    let h = tip(&mut coarse, Duration::from_millis(40)).unwrap();
    let mut sum = [0.; 4];
    let mut transitions = 0;
    for _ in 0..20 {
        let x = tip(&mut fine, DT).unwrap();
        let y = tip(&mut mirror, DT).unwrap();
        if let Some(t) = x.edge_time_s {
            near(t, y.edge_time_s.unwrap());
            transitions += 1;
            assert_eq!(y.edge_corners, Some([0, 1]));
        }
        for (i, f) in sum.iter_mut().enumerate() {
            let j = x.slide.support.corner_impulses_ns[i];
            near(j, y.slide.support.corner_impulses_ns[i ^ 2]);
            *f += j;
        }
    }
    assert_eq!(transitions, 1);
    same_links(coarse.states(), fine.states());
    near(
        coarse.w.joint_state(coarse.j).unwrap().position,
        -fine.w.joint_state(fine.j).unwrap().position,
    );
    for (x, y) in sum.into_iter().zip(h.slide.support.corner_impulses_ns) {
        near(x, y);
    }
}

#[test]
fn failures_after_lift_leave_both_bodies_and_previous_load_unchanged() {
    let mut r = rig(V, 0.8, Vector::Y);
    reject(&mut r, Duration::from_millis(100));
    let a = tip(&mut r, Duration::from_millis(40)).unwrap();
    assert!(a.slide.reached_edge);
    reject(&mut r, Duration::from_millis(60));
    r.w.add_joint_effort(r.j, 1.).unwrap();
    assert_eq!(
        tip(&mut r, Duration::ZERO).unwrap(),
        TippingAnkleStep::default()
    );
    reject(&mut r, DT);
    assert_eq!(r.w.pending_joint_effort(r.j), Some(1.));
}

#[test]
fn sliding_speed_cannot_hide_an_incoming_strike() {
    let mut r = rig(1e8 * Vector::X, 0.1, Vector::Y);
    let mut links = r.states();
    for link in &mut links {
        link.w = Vector::X;
        link.v = 1e8 * Vector::X + link.w.cross(link.x + 0.06 * Vector::Y) - 0.0001 * Vector::Z;
    }
    r.w.write_links(r.ids, links);
    reject(&mut r, DT);
}

#[test]
fn a_returning_sole_cannot_advance_through_the_floor() {
    let mut r = rig(V, 0.1, Vector::Y);
    // The left side is still clear, but approaching a return strike.
    let mut links = r.states();
    let pivot = Vector::new(0., -0.06, 0.);
    let q = Rotation::from_rotation_x(0.001);
    for link in &mut links {
        link.q = q;
        link.x = pivot + q * (link.x - pivot);
        link.w = -Vector::X;
        link.v = V + link.w.cross(link.x - pivot);
    }
    r.w.write_links(r.ids, links);
    reject(&mut r, DT);
    let h = tip(&mut r, Duration::from_micros(500)).unwrap();
    assert_eq!(h.edge_corners, Some([0, 1]));
    assert!((0.0..0.00012).contains(&gaps(r.states()[1])[2]));
    reject(&mut r, DT);
}

#[test]
fn the_raised_side_opens_cubically_without_a_velocity_or_acceleration_jump() {
    let mut r = rig(V, 0.8, Vector::Y);
    let stop =
        r.w.step_free_ankle_slide(r.j, r.plane, Duration::from_millis(10))
            .unwrap();
    assert!(stop.reached_edge);
    let (pair, start, _) = r.w.ankle_pair(r.j, r.plane, DT).unwrap();
    let axis = start[1].q * Vector::X;
    near(start[1].w.dot(axis), 0.);
    // At unloading the removed reactions are zero. Acceleration is
    // continuous, so the first nonzero term in the clearance is cubic.
    // Use the sole direction to avoid subtracting nearly equal heights.
    let sample = |dt| {
        let (end, _, h) = pair.tip(start, dt).unwrap();
        let f = end[1];
        let lift = -2. * HALF[1].y * (f.q * Vector::Y).z;
        let roll = f.w.dot(f.q * Vector::X);
        (lift, roll, h.slide.support.corner_forces_n)
    };
    let (x, v, n) = sample(1e-6);
    let (y, w, m) = sample(2e-6);
    assert!(x > 0. && v < 0.);
    assert!((y / x - 8.).abs() < 0.01);
    assert!((w / v - 4.).abs() < 0.01);
    for i in 0..4 {
        assert!((2. * n[i] - m[i] - stop.support.corner_forces_n[i]).abs() < 1e-5);
    }
}

#[test]
fn a_single_loaded_corner_cannot_define_a_sliding_edge() {
    let diagonal = HALF[1].with_z(0.);
    let height = HALF[1].z + 0.2 * MASS[0] / M;
    let mu = diagonal.length() / height;
    let mut r = Rig::with_offset(0., 0., Rotation::IDENTITY, 0., 0.2 * Vector::Z);
    r.w.world.gravity.z = -G;
    r.materials(mu, mu);
    for id in r.ids {
        r.w.set_world_velocity(id, diagonal.normalize().into(), [0.; 3])
            .unwrap();
    }
    reject(&mut r, DT);
    let supported = r.w.step_braked_ankle_plane(r.j, r.plane, DT).unwrap();
    near(supported.support.corner_forces_n[3], M * G);
    reject(&mut rig(V, 0., Vector::Y), DT);
    reject(&mut rig(Vector::ZERO, 0.3, Vector::Y), DT);
}
