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
        Self::with_axis(gap, e, q, height, offset, Vector::Y)
    }
    fn with_axis(gap: f64, e: f64, q: Rotation, height: f64, offset: Vector, axis: Vector) -> Self {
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
            .add_revolute(ids[0], ids[1], anchor.to_array(), axis.to_array())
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
fn moving_ankle_separates_face_arrival_from_shank_and_repeated_impacts() {
    let mut low = Rig::with_pose(0.01, 0.65, Rotation::IDENTITY, 0.072);
    low.unchanged_after_rejection(DT);
    let mut face = Rig::with_pose(0., 0.65, Rotation::IDENTITY, 0.2);
    assert!(face.landing().sole.is_some());
    let mut departing = Rig::with_pose(0., 0.65, Rotation::IDENTITY, 0.2);
    departing.spin(35. * Vector::X, 0.);
    departing.unchanged_after_rejection(DT);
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

impl Rig {
    fn materials(&mut self, foot: f64, floor: f64) {
        for (id, mu) in [(self.ids[1], foot), (self.plane, floor)] {
            let shape = self.w.world.bodies[self.w.bodies[&id].0].colliders()[0];
            self.w.world.colliders[shape].set_friction(mu);
        }
    }

    fn landing(&mut self) -> MovingAnkleStep {
        self.w
            .step_moving_ankle_plane(self.j, self.plane, DT)
            .unwrap()
    }
}

#[test]
fn toe_friction_closes_both_momentum_balances_and_the_energy_budget() {
    for mu in [0., 1e-9, 0.05, 0.25, 1., 10.] {
        let mut rig = Rig::new(0.0036, 0.65);
        rig.materials(mu, 10.);
        let before = rig.states();
        let report = rig.landing();
        let hit = report.strike.impact.unwrap();
        let t = Vector::from(report.tangential_impulse_ns);
        let j = t.with_z(hit.normal_impulse_ns);
        let h = Vector::from(report.strike.hinge_impulse_ns);
        let after = rig.states();
        let [s, f] = after;
        let a = f.q * TOE;
        let v = f.v + f.w.cross(a);
        let slip = v.with_z(0.);
        near(v.z, 1.17);
        near(t.z, 0.);
        small(Vector::from(report.incoming_tangent_m_s) - 0.4 * Vector::X);
        small(Vector::from(report.outgoing_tangent_m_s) - slip);
        small(Vector::from(hit.angular_impulse_nms) - a.cross(j));
        small(Vector::from(report.mean_hinge_force_n) * DT.as_secs_f64() - h);
        small(MASS[0] * (s.v - before[0].v) + h);
        small(MASS[1] * (f.v - before[1].v) - j - h);
        let (p, l, k) = totals(before);
        let (p1, l1, k1) = totals(after);
        small(p1 - p - j);
        small(l1 - l - Vector::from(hit.point_m).cross(j));
        near(k1 - k, 0.5 * (v + before[1].v).dot(j));
        assert!(k1 < k);
        if report.sticking {
            small(slip);
            assert!(t.length() <= mu * j.z);
        } else {
            assert!(slip.length() > 1e-6);
            small(t + mu * j.z * slip.normalize());
        }
        rig.anchors();
        let mut reversed = Rig::new(0.0036, 0.65);
        reversed.materials(10., mu);
        assert_eq!(report, reversed.landing());
        let lift = rig.landing();
        assert_eq!(lift.strike.impact, None);
        assert_eq!(lift.tangential_impulse_ns, [0.; 3]);
        assert!(!lift.sticking);
    }
}

#[test]
fn toe_sticking_threshold_includes_normal_tangent_coupling() {
    let run = |mu| {
        let mut rig = Rig::new(0.0036, 0.65);
        rig.materials(mu, mu);
        rig.landing()
    };
    let grip = run(10.);
    let load = |r: MovingAnkleStep| r.strike.impact.unwrap().normal_impulse_ns;
    assert!(grip.sticking);
    assert!((load(grip) - load(run(0.))).abs() > 0.01);
    let threshold = Vector::from(grip.tangential_impulse_ns).length() / load(grip);
    assert_eq!(grip, run(threshold * (1. + 1e-9)));
    let slide = run(threshold * (1. - 1e-9));
    assert!(!slide.sticking);
    assert!(Vector::from(slide.outgoing_tangent_m_s).length() > 1e-11);
    assert!((load(grip) - load(slide)).abs() < 1e-7);
}

#[test]
fn energy_creating_elastic_stick_is_refused_before_either_link_moves() {
    // Choose tangential entry opposite the drift induced solely by the
    // normal impulse. Full restitution and sticking would do positive work.
    let mut free = Rig::new(0.0036, 1.);
    let r = free.landing();
    let drift = Vector::from(r.outgoing_tangent_m_s) - Vector::from(r.incoming_tangent_m_s);
    let v = (-0.5 * drift).with_z(-1.8);
    let mut rig = Rig::new(0.0036, 1.);
    for id in rig.ids {
        rig.w.set_world_velocity(id, v.to_array(), [0.; 3]).unwrap();
    }
    rig.materials(10., 10.);
    rig.unchanged_after_rejection(DT);
    rig.materials(0., 1.);
    assert_eq!(
        rig.landing().strike.impact.unwrap().normal_impulse_ns,
        r.strike.impact.unwrap().normal_impulse_ns
    );
}

#[test]
fn coulomb_solver_recovers_prescribed_oblique_sliding_in_any_horizontal_direction() {
    let w = Matrix::from_cols(
        Vector::new(1., 0.3, -0.15),
        Vector::new(0.3, 2., 0.2),
        Vector::new(-0.15, 0.2, 0.8),
    );
    for k in 0..64 {
        let a = f64::from(k) * std::f64::consts::TAU / 64.;
        let d = Vector::new(a.cos(), a.sin(), 0.);
        for mu in [1e-10, 0.01, 0.3, 1.2] {
            let j = 2. * (Vector::Z - mu * d);
            let dv = w * j;
            let before = (0.8 * d - dv).with_z(-dv.z / 1.5);
            let (actual, stuck) = coulomb::solve(w, before, 0.5, mu).unwrap();
            assert!(!stuck);
            small(actual - j);
            coulomb::check(before, before + w * actual, actual, 0.5, false).unwrap();
        }
    }
}

#[test]
fn coulomb_solver_refuses_singular_and_unrepresentable_contact() {
    let v = Vector::new(0.4, 0.1, -1.);
    assert!(coulomb::solve(Matrix::ZERO, v, 0.5, 0.1).is_err());
    assert!(coulomb::solve(Matrix::IDENTITY, v, 0.5, f64::from_bits(1)).is_err());
    assert!(coulomb::check(v, v, Vector::Z, 0.5, true).is_err());
    assert!(
        coulomb::check(
            -Vector::Z,
            Vector::ZERO.with_z(f64::NAN),
            Vector::Z,
            0.,
            true
        )
        .is_err()
    );
    assert!(coulomb::check(-Vector::Z, Vector::ZERO, Vector::Z * f64::MAX, 0., true).is_err());
    assert!(coulomb::check(v, v.with_z(0.2), Vector::Z, 0.5, false).is_err());
    assert!(coulomb::check(v, 0.2 * Vector::Z, Vector::Z, 0.5, true).is_err());
}

#[test]
fn cone_boundary_sticks_and_tiny_unresolved_slip_is_never_reported_as_grip() {
    let v = Vector::new(0.3, 0.4, -1.);
    let (j, sticking) = coulomb::solve(Matrix::IDENTITY, v, 0., 0.5).unwrap();
    assert!(sticking);
    small(j + v);
    let tiny = Vector::new(1e-165, 0., -1.);
    assert!(coulomb::solve(Matrix::IDENTITY, tiny, 0., 1e-170).is_err());
}

#[test]
fn a_frictional_strike_inside_a_spinning_step_matches_subdivision() {
    let run = |n| {
        let mut rig = Rig::new(0.002, 0.65);
        rig.materials(0.15, 0.8);
        rig.spin(Vector::new(-1.2, 2.1, 0.7), 3.);
        let mut strike = None;
        let mut integral = Vector::ZERO;
        for i in 0..n {
            let dt = DT / n;
            let r = rig.w.step_moving_ankle_plane(rig.j, rig.plane, dt).unwrap();
            integral += dt.as_secs_f64() * Vector::from(r.mean_hinge_force_n);
            if let Some(hit) = r.strike.impact {
                assert!(strike.is_none());
                strike = Some((
                    f64::from(i) * dt.as_secs_f64() + hit.time_s,
                    Vector::from(r.tangential_impulse_ns).with_z(hit.normal_impulse_ns),
                ));
            }
            rig.anchors();
        }
        (rig.states(), strike.unwrap(), integral)
    };
    let (one, (time, j), force) = run(1);
    let (many, (t, reference), integrated) = run(16);
    assert!(0. < time && time < DT.as_secs_f64() && j.with_z(0.).length() > 0.1);
    near(time, t);
    small(j - reference);
    small(force - integrated);
    for (a, b) in one.into_iter().zip(many) {
        small(a.x - b.x);
        small(a.v - b.v);
        small(a.w - b.w);
        near((a.q - b.q).length(), 0.);
    }
}

#[path = "moving/edge_tests.rs"]
mod edge_tests;

#[path = "moving/sole_tests.rs"]
mod sole_tests;

fn impulse(c: EdgeContact) -> Vector {
    Vector::from(c.tangential_impulse_ns).with_z(c.impact.normal_impulse_ns)
}

fn audit_patch<const N: usize>(
    rig: &mut Rig,
    contacts: impl FnOnce(MovingAnkleStep) -> [EdgeContact; N],
) -> [EdgeContact; N] {
    let before = rig.states();
    let report = rig.landing();
    let after = rig.states();
    let ends = contacts(report);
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

#[path = "moving/support_tests.rs"]
mod support_tests;

#[path = "moving/return_tests.rs"]
mod return_tests;

#[path = "moving/traction_tests.rs"]
mod traction_tests;

#[path = "moving/airborne_tests.rs"]
mod airborne_tests;

#[path = "moving/lateral_tests.rs"]
mod lateral_tests;

#[test]
fn sequence_keeps_the_vertex_index_and_oblique_jump_work() {
    let mut rig = Rig::new(0.0036, 0.65);
    rig.materials(0.2, 0.2);
    let before = totals(rig.states()).2;
    let log = rig
        .w
        .step_moving_ankle_sequence(rig.j, rig.plane, DT)
        .unwrap();
    assert_eq!(log.impacts.len(), 1);
    assert_eq!(
        log.corner_impulses_ns,
        [0., log.total_ground_impulse_ns[2], 0., 0.]
    );
    near(log.impact_loss_j, before - totals(rig.states()).2);
    assert!(log.support.is_none() && log.tail.is_none());
    let next = rig
        .w
        .step_moving_ankle_sequence(rig.j, rig.plane, DT)
        .unwrap();
    assert!(next.impacts.is_empty());
}

#[test]
fn rejected_sequence_retains_the_command_and_both_links() {
    let mut rig = Rig::new(0., 0.65);
    rig.w.add_joint_effort(rig.j, 1.).unwrap();
    let before = rig.ids.map(|id| rig.w.state(id));
    assert_eq!(
        rig.w
            .step_moving_ankle_sequence(rig.j, rig.plane, Duration::ZERO)
            .unwrap(),
        MovingAnkleSequence::default()
    );
    assert!(
        rig.w
            .step_moving_ankle_sequence(rig.j, rig.plane, DT)
            .is_err()
    );
    assert_eq!(rig.w.pending_joint_effort(rig.j), Some(1.));
    assert_eq!(rig.ids.map(|id| rig.w.state(id)), before);
}

#[path = "moving/diagonal_tests.rs"]
mod diagonal_tests;

#[path = "moving/free_slide_tests.rs"]
mod free_slide_tests;

#[path = "moving/tipping_tests.rs"]
mod tipping_tests;

#[path = "moving/gripping_tests.rs"]
mod gripping_tests;
