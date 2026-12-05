// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const HALF: [Vector; 2] = [
    Vector::new(0.03, 0.028, 0.155),
    Vector::new(0.12, 0.06, 0.03),
];
const MASS: [f64; 2] = [3., 2.];
const TOE: Vector = Vector::new(0.12, -0.06, -0.03);
const OFFSET: Vector = Vector::new(-0.085, 0., 0.045);
const DT: Duration = Duration::from_millis(2);

struct Rig {
    w: RapierBackend,
    ids: [BodyId; 2],
    plane: BodyId,
    j: JointId,
}

impl Rig {
    fn new(gap: f64, e: f64) -> Self {
        Self::with_pose(
            gap,
            e,
            Rotation::from_rotation_y(0.6) * Rotation::from_rotation_x(0.5),
            0.2,
        )
    }
    fn with_pose(gap: f64, e: f64, q: Rotation, height: f64) -> Self {
        Self::with_offset(gap, e, q, height, OFFSET)
    }
    fn with_offset(gap: f64, e: f64, q: Rotation, height: f64, offset: Vector) -> Self {
        let mut w = RapierBackend::new_multifidelity([0.; 3]).unwrap();
        let mat = IsotropicFriction::new(0.).unwrap();
        let plane = w
            .spawn_material_plane(
                gz_physics::PlaneSpec {
                    position: [0.; 3],
                    orientation: Rotation::IDENTITY.to_array(),
                    size: [10.; 2],
                },
                mat,
            )
            .unwrap();
        let x = Vector::Z * (gap - (q * TOE).z);
        let anchor = x + q * offset;
        let ids = std::array::from_fn(|i| {
            w.spawn_material_link(
                BodySpec {
                    shape: Shape::Box {
                        half_extents: HALF[i].to_array(),
                    },
                    position: [anchor + height * Vector::Z, x][i].to_array(),
                    velocity: [0.4, 0., -1.8],
                    mass: Some(MASS[i]),
                },
                RotationSpec {
                    orientation: [Rotation::IDENTITY, q][i].to_array(),
                    angular_velocity: [0.; 3],
                },
                None,
                MaterialLinkMotion::Ordinary,
                mat,
            )
            .unwrap()
        });
        w.set_initial_restitution(ids[1], Restitution::new(e).unwrap())
            .unwrap();
        let j = w
            .add_revolute(ids[0], ids[1], anchor.to_array(), Vector::Y.to_array())
            .unwrap();
        Self { w, ids, plane, j }
    }
    fn step(&mut self, dt: Duration) -> Result<HingedBoxStep, PhysicsError> {
        self.w
            .step_moving_ankle_plane(self.j, self.plane, dt)
            .map(|r| r.strike)
    }
    fn states(&self) -> Links {
        self.ids.map(|id| {
            let s = self.w.state(id).unwrap();
            State {
                x: s.position.into(),
                v: s.velocity.into(),
                q: Rotation::from_array(s.orientation),
                w: s.angular_velocity.into(),
            }
        })
    }
    fn spin(&mut self, base: Vector, relative: f64) {
        let [s, f] = self.states();
        let w = base + relative * Vector::Y;
        let v = s.v + base.cross(-0.2 * Vector::Z) - w.cross(f.q * OFFSET);
        self.w
            .set_world_velocity(self.ids[0], s.v.to_array(), base.to_array())
            .unwrap();
        self.w
            .set_world_velocity(self.ids[1], v.to_array(), w.to_array())
            .unwrap();
    }
    fn anchors(&self) {
        let [s, f] = self.states();
        let r = s.q * (-0.2 * Vector::Z);
        let p = f.q * OFFSET;
        small((s.x + r) - (f.x + p));
        small((s.v + s.w.cross(r)) - (f.v + f.w.cross(p)));
        small((s.w - f.w).cross(s.q * Vector::Y));
        near(
            self.w.joint_state(self.j).unwrap().velocity,
            (f.w - s.w).dot(s.q * Vector::Y),
        );
    }
    fn unchanged_after_rejection(&mut self, dt: Duration) {
        let before = self.ids.map(|id| self.w.state(id));
        let angle = self.w.joint_state(self.j).unwrap().position;
        assert!(self.step(dt).is_err());
        assert_eq!(before, self.ids.map(|id| self.w.state(id)));
        assert_eq!(angle, self.w.joint_state(self.j).unwrap().position);
    }
}

fn near(x: f64, y: f64) {
    assert!((x - y).abs() < 2e-10, "{x} versus {y}");
}
fn small(x: Vector) {
    near(x.length(), 0.);
}
fn spin_momentum(s: State, i: usize) -> Vector {
    let sq = HALF[i] * HALF[i];
    let diagonal = MASS[i] / 3. * (Vector::splat(sq.element_sum()) - sq);
    s.q * (diagonal * (s.q.inverse() * s.w))
}
fn totals(links: Links) -> (Vector, Vector, f64) {
    let (mut p, mut l, mut e) = (Vector::ZERO, Vector::ZERO, 0.);
    for (i, s) in links.into_iter().enumerate() {
        let angular = spin_momentum(s, i);
        p += MASS[i] * s.v;
        l += angular + MASS[i] * s.x.cross(s.v);
        e += 0.5 * (s.w.dot(angular) + MASS[i] * s.v.length_squared());
    }
    (p, l, e)
}

#[test]
fn moving_ankle_closes_both_momentum_balances_at_the_tick_boundary() {
    let mut rig = Rig::new(0.0036, 0.65);
    let before = rig.states();
    let load = rig.w.step_moving_ankle_plane(rig.j, rig.plane, DT).unwrap();
    let receipt = load.strike;
    small(
        Vector::from(receipt.hinge_impulse_ns)
            - Vector::from(load.mean_hinge_force_n) * DT.as_secs_f64(),
    );
    let hit = receipt.impact.unwrap();
    near(hit.time_s, 0.002);
    near(hit.outgoing_speed_m_s, 1.17);
    let ground = hit.normal_impulse_ns * Vector::Z;
    let joint = Vector::from(receipt.hinge_impulse_ns);
    let couple = Vector::from(receipt.hinge_angular_impulse_nms);
    near(couple.y, 0.);
    assert!(joint.length() > 0.1 && couple.length() > 0.01);
    let after = rig.states();
    let [leg, foot] = after;
    let anchor = foot.x + foot.q * OFFSET;
    small(MASS[0] * (leg.v - before[0].v) + joint);
    small(MASS[1] * (foot.v - before[1].v) - joint - ground);
    small(spin_momentum(leg, 0) + (anchor - leg.x).cross(joint) + couple);
    small(
        spin_momentum(foot, 1)
            - (anchor - foot.x).cross(joint)
            - couple
            - (foot.q * TOE).cross(ground),
    );
    let (p, l, e) = totals(before);
    let (p1, l1, e1) = totals(after);
    small(p1 - p - ground);
    small(l1 - l - Vector::from(hit.point_m).cross(ground));
    near(
        e - e1,
        0.5 * hit.effective_mass_kg * (1. - 0.65_f64.powi(2)) * 1.8_f64.powi(2),
    );
    rig.anchors();
    rig.w.add_joint_effort(rig.j, 1.).unwrap();
    assert_eq!(rig.step(Duration::ZERO).unwrap(), HingedBoxStep::default());
    rig.unchanged_after_rejection(DT);
    assert_eq!(rig.w.pending_joint_effort(rig.j), Some(1.));
    near(
        rig.w
            .normal_reaction_on(rig.ids[1], rig.plane)
            .unwrap()
            .unwrap()
            .impulse[2],
        ground.z,
    );
}

#[test]
fn moving_ankle_free_swing_preserves_energy_momentum_and_joint_velocity() {
    let mut rig = Rig::new(1., 0.6);
    rig.spin(Vector::new(1.3, -2.1, 0.9), 4.5);
    let (p, l, e) = totals(rig.states());
    for _ in 0..100 {
        assert_eq!(rig.step(DT).unwrap(), HingedBoxStep::default());
        let (pp, ll, ee) = totals(rig.states());
        small(pp - p);
        small(ll - l);
        near(ee, e);
        rig.anchors();
    }
    let coarse = rig.states();
    let mut fine = Rig::new(1., 0.6);
    fine.spin(Vector::new(1.3, -2.1, 0.9), 4.5);
    for _ in 0..200 {
        fine.step(DT / 2).unwrap();
    }
    for (s, f) in coarse.into_iter().zip(fine.states()) {
        small(s.x - f.x);
        small(s.w - f.w);
        small(s.v - f.v);
    }
    let position = rig.w.joint_state(rig.j).unwrap().position;
    rig.w.step(Duration::from_micros(1)).unwrap();
    assert!((rig.w.joint_state(rig.j).unwrap().position - position).abs() < 1e-4);
}

#[test]
fn moving_ankle_distinguishes_early_and_late_landings() {
    for ns in [1_999_999, 2_000_000, 2_000_001] {
        let t = ns as f64 * 1e-9;
        let mut rig = Rig::new(t * (1.8 + 4.905 * t), 0.65);
        rig.w.world.gravity.z = -9.81;
        let a = rig.step(DT).unwrap();
        let b = rig.step(DT).unwrap();
        assert_eq!(a.impact.is_some(), ns <= 2_000_000);
        assert_ne!(a.impact.is_some(), b.impact.is_some());
        let impact = a.impact.or(b.impact).unwrap();
        near(
            impact.time_s + if a.impact.is_some() { 0. } else { 0.002 },
            t,
        );
        near(impact.incoming_speed_m_s, -1.8 - 9.81 * t);
        rig.anchors();
    }
}

#[test]
fn moving_ankle_refuses_incompatible_motion_and_preserves_pending_load() {
    let mut rig = Rig::new(0., 0.65);
    assert!(rig.w.step_hinged_box_plane(rig.j, rig.plane, DT).is_err());
    rig.w
        .set_world_velocity(rig.ids[0], [0.; 3], [0.; 3])
        .unwrap();
    assert_eq!(rig.step(DT), Err(PhysicsError::InvalidJoint));
    let mut rig = Rig::new(0., 0.65);
    rig.w
        .add_world_wrench(rig.ids[0], [0., 0., 1.], [0.; 3])
        .unwrap();
    rig.unchanged_after_rejection(DT);
    assert!(rig.w.pending_wrenches.contains(&rig.ids[0]));
    let mut fast = Rig::new(1., 0.65);
    fast.spin(100. * Vector::Y, 0.);
    fast.unchanged_after_rejection(Duration::from_millis(50));
    let mut scaled = Rig::new(1., 0.65);
    scaled.w.world.gravity.z = -9.81;
    scaled.w.world.bodies[scaled.w.bodies[&scaled.ids[1]].0].set_gravity_scale(0.5, true);
    scaled.unchanged_after_rejection(DT);
}

#[test]
fn moving_ankle_rejects_shank_edge_and_repeated_ground_impacts() {
    let mut low = Rig::with_pose(0.01, 0.65, Rotation::IDENTITY, 0.072);
    low.unchanged_after_rejection(DT);
    Rig::with_pose(0., 0.65, Rotation::IDENTITY, 0.2).unchanged_after_rejection(DT);
    Rig::new(0., 0.).unchanged_after_rejection(DT);
    let mut bounce = Rig::new(0., 0.01);
    bounce.w.world.gravity.z = -100.;
    bounce.unchanged_after_rejection(DT);
    assert!(
        bounce
            .step(Duration::from_micros(20))
            .unwrap()
            .impact
            .is_some()
    );
    bounce.anchors();
}

#[test]
fn moving_ankle_refuses_a_shank_already_on_the_plane_even_on_departure() {
    let mut rig = Rig::with_pose(0.01, 0.65, Rotation::IDENTITY, 0.070);
    for id in rig.ids {
        rig.w
            .set_world_velocity(id, Vector::Z.to_array(), [0.; 3])
            .unwrap();
    }
    assert_eq!(rig.step(DT), Err(unresolved()));
}

#[test]
fn moving_ankle_oblique_swing_hits_inside_step_and_matches_a_split_trajectory() {
    let run = |step, n| {
        let mut rig = Rig::new(0.002, 0.65);
        rig.spin(Vector::new(-1.2, 2.1, 0.7), 3.);
        let mut event = None;
        for i in 0..n {
            if let Some(hit) = rig.step(step).unwrap().impact {
                assert!(event.is_none());
                event = Some((
                    f64::from(i) * step.as_secs_f64() + hit.time_s,
                    hit.normal_impulse_ns,
                ));
            }
            rig.anchors();
        }
        (rig.states(), event.unwrap())
    };
    let (one, (t, j)) = run(DT, 1);
    let (many, (time, impulse)) = run(DT / 16, 16);
    assert!(t > 0. && t < 0.001 && j > 0.);
    near(t, time);
    near(j, impulse);
    for (a, b) in one.into_iter().zip(many) {
        small(a.x - b.x);
        small(a.v - b.v);
        small(a.w - b.w);
        near((a.q - b.q).length(), 0.);
    }
}

// A straight, co-rotating pair needs only axial tension. In free fall its
// rotating separation is known exactly, including the average over a tick.
#[test]
fn moving_ankle_measures_centripetal_force_with_no_ground_impulse() {
    let length = 0.245;
    let rate = 4.;
    let mut rig = Rig::with_offset(3., 0.65, Rotation::IDENTITY, 0.2, 0.045 * Vector::Z);
    rig.w.world.gravity.z = -9.81;
    let spin = rate * Vector::Y;
    for (i, arm) in [0.4 * length, -0.6 * length].into_iter().enumerate() {
        rig.w
            .set_world_velocity(
                rig.ids[i],
                spin.cross(arm * Vector::Z).to_array(),
                spin.to_array(),
            )
            .unwrap();
    }
    let dt = DT.as_secs_f64();
    for n in 0..100 {
        let load = rig.w.step_moving_ankle_plane(rig.j, rig.plane, DT).unwrap();
        assert_eq!(load.strike, HingedBoxStep::default());
        let mid = rate * dt * (f64::from(n) + 0.5);
        let scale = (0.5 * rate * dt).sin() / (0.5 * rate * dt);
        let exact =
            1.2 * length * rate * rate * scale * (Rotation::from_rotation_y(mid) * Vector::Z);
        small(Vector::from(load.mean_hinge_force_n) - exact);
        near(rig.w.joint_state(rig.j).unwrap().position, 0.);
    }
}

#[test]
fn moving_ankle_boundary_roundoff_cannot_invalidate_the_rebound() {
    // Nearer to the endpoint than the angular uncertainty at the toe.
    let mut rig = Rig::new(0.0036 - 1e-13, 0.65);
    near(rig.step(DT).unwrap().impact.unwrap().time_s, 0.002);
    assert!(rig.step(DT).unwrap().impact.is_none());
    rig.anchors();
}
