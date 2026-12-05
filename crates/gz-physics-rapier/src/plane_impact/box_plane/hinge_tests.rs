// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
const HALF: Vector = Vector::new(0.12, 0.06, 0.03);
const TOE: Vector = Vector::new(0.12, -0.06, -0.03);
const LOCAL: Vector = Vector::new(-0.05, 0., 0.04);
const DT: Duration = Duration::from_millis(2);
const RATE: f64 = 10.;

fn pose() -> Rotation {
    Rotation::from_rotation_y(0.32) * Rotation::from_rotation_x(0.25)
}

struct Rig {
    w: RapierBackend,
    b: BodyId,
    p: BodyId,
    j: JointId,
    anchor: Vector,
}
impl Rig {
    fn new(t: f64, raise: f64, e: f64, axis: Vector) -> Self {
        let mut w = RapierBackend::new_multifidelity([0.; 3]).unwrap();
        let material = IsotropicFriction::new(0.).unwrap();
        let p = w
            .spawn_material_plane(
                gz_physics::PlaneSpec {
                    position: [0.; 3],
                    orientation: [0., 0., 0., 1.],
                    size: [10.; 2],
                },
                material,
            )
            .unwrap();
        let anchor = Vector::Z * (raise - (pose() * TOE).z) + pose() * LOCAL;
        let q = Rotation::from_rotation_y(-RATE * t) * pose();
        let r = -(q * LOCAL);
        let spin = Vector::Y * RATE;
        let b = w
            .spawn_material_link(
                BodySpec {
                    shape: Shape::Box {
                        half_extents: HALF.to_array(),
                    },
                    position: (anchor + r).to_array(),
                    velocity: spin.cross(r).to_array(),
                    mass: Some(2.),
                },
                RotationSpec {
                    orientation: q.to_array(),
                    angular_velocity: spin.to_array(),
                },
                None,
                MaterialLinkMotion::Ordinary,
                material,
            )
            .unwrap();
        w.set_initial_restitution(b, Restitution::new(e).unwrap())
            .unwrap();
        let j = w
            .add_world_revolute(b, anchor.to_array(), axis.to_array())
            .unwrap();
        Self { w, b, p, j, anchor }
    }

    fn step(&mut self, dt: Duration) -> Result<HingedBoxStep, PhysicsError> {
        self.w.step_hinged_box_plane(self.j, self.p, dt)
    }

    fn check_anchor(&self) {
        let s = self.w.state(self.b).unwrap();
        let r = Rotation::from_array(s.orientation) * LOCAL;
        near((Vector::from(s.position) + r - self.anchor).length(), 0.);
        near(
            (Vector::from(s.velocity) + Vector::from(s.angular_velocity).cross(r)).length(),
            0.,
        );
    }
}
fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 2e-11, "{a} vs {b}");
}

fn inertia() -> f64 {
    let sq = HALF * HALF;
    let moments = 2. / 3. * Vector::new(sq.y + sq.z, sq.x + sq.z, sq.x + sq.y);
    let axis = pose().inverse() * Vector::Y;
    axis.dot(moments * axis) + 2. * LOCAL.cross(axis).length_squared()
}

#[test]
fn endpoint_ownership_signed_rates_and_pivot_momentum() {
    for sign in [-1., 1.] {
        for ns in [1_999_999, 2_000_000, 2_000_001] {
            let t = ns as f64 * 1e-9;
            let mut rig = Rig::new(t, 0., 0.6, sign * Vector::Y);
            let a = rig.step(DT).unwrap();
            let b = rig.step(DT).unwrap();
            assert_eq!(a.impact.is_some(), ns <= 2_000_000);
            assert_eq!(b.impact.is_some(), ns > 2_000_000);
            let (r, base) = if a.impact.is_some() {
                (a, 0.)
            } else {
                (b, 0.002)
            };
            let hit = r.impact.unwrap();
            near(hit.time_s + base, t);
            near(r.incoming_rate_rad_s, sign * RATE);
            near(r.outgoing_rate_rad_s, -sign * 0.6 * RATE);
            let lever = (pose() * (TOE - LOCAL)).x;
            near(hit.effective_mass_kg, inertia() / (lever * lever));
            near(hit.incoming_speed_m_s, -lever * RATE);
            near(hit.outgoing_speed_m_s, 0.6 * lever * RATE);
            near(lever * hit.normal_impulse_ns, 1.6 * RATE * inertia());
            let dv = (-1.6 * RATE * Vector::Y).cross(-(pose() * LOCAL));
            let reaction = Vector::from(r.hinge_impulse_ns);
            near(
                (reaction + hit.normal_impulse_ns * Vector::Z - 2. * dv).length(),
                0.,
            );
            let torque = Vector::from(r.hinge_angular_impulse_nms);
            near(torque.y, 0.);
            assert!(torque.length() > 0.01);
            rig.check_anchor();
            let joint = rig.w.joint_state(rig.j).unwrap();
            near(joint.position, sign * RATE * (t - 0.6 * (0.004 - t)));
            near(joint.velocity, r.outgoing_rate_rad_s);
        }
    }
}

#[test]
fn held_effort_survives_pause_and_refusal_and_is_consumed_once() {
    let mut rig = Rig::new(0., 1., 0.4, Vector::Y);
    let initial = rig.w.state(rig.b);
    let torque = 3. * inertia();
    rig.w.add_joint_effort(rig.j, torque).unwrap();
    assert_eq!(rig.step(Duration::ZERO).unwrap(), HingedBoxStep::default());
    assert!(rig.step(Duration::from_secs(1)).is_err());
    assert_eq!(initial, rig.w.state(rig.b));
    assert_eq!(Some(torque), rig.w.pending_joint_effort(rig.j));
    let dt = Duration::from_millis(10);
    assert_eq!(rig.step(dt).unwrap(), HingedBoxStep::default());
    assert_eq!(rig.w.pending_joint_effort(rig.j), None);
    for _ in 0..100 {
        rig.step(dt).unwrap();
        rig.check_anchor();
    }
    let joint = rig.w.joint_state(rig.j).unwrap();
    near(joint.position, 0.10015 + 10.03);
    near(joint.velocity, 10.03);
}

#[test]
fn rejected_second_impact_keeps_joint_state_body_load_and_inputs() {
    let mut rig = Rig::new(0., 0., 0.1, Vector::Y);
    rig.w.world.gravity.z = -9.81;
    let first = rig.step(DT).unwrap().impact.unwrap();
    let before = rig.w.state(rig.b);
    let hinge = rig.w.joint_state(rig.j).unwrap();
    rig.w
        .add_world_wrench(rig.b, [0., 0., -25.], [0.; 3])
        .unwrap();
    let failed = rig.step(Duration::from_millis(40));
    assert_eq!(failed, Err(unresolved()));
    assert_eq!(before, rig.w.state(rig.b));
    near(hinge.position, rig.w.joint_state(rig.j).unwrap().position);
    assert!(rig.w.pending_wrenches.contains(&rig.b));
    near(
        rig.w
            .normal_reaction_on(rig.b, rig.p)
            .unwrap()
            .unwrap()
            .impulse[2],
        first.normal_impulse_ns,
    );
    rig.step(Duration::from_micros(100)).unwrap();
    assert!(rig.w.pending_wrenches.is_empty());
    rig.check_anchor();
}

#[test]
fn incompatible_hinges_or_velocities_cannot_silently_project_the_foot() {
    let mut rig = Rig::new(0., 1., 0.6, Vector::Y);
    assert_eq!(
        rig.w
            .step_hinged_box_plane(JointId::from_raw(75), rig.p, DT),
        Err(PhysicsError::MissingJoint)
    );
    assert!(rig.w.step_box_plane(rig.b, rig.p, DT).is_err());
    rig.w
        .set_joint_velocity_motor(
            rig.j,
            Some(JointVelocityMotor {
                target_velocity: 1.,
                max_force: 10.,
            }),
        )
        .unwrap();
    assert!(matches!(
        rig.step(DT),
        Err(PhysicsError::Unsupported { .. })
    ));
    rig.w.set_joint_velocity_motor(rig.j, None).unwrap();
    rig.w
        .set_world_velocity(rig.b, [0.; 3], [0., RATE, 0.])
        .unwrap();
    let before = rig.w.state(rig.b);
    assert_eq!(rig.step(DT), Err(PhysicsError::InvalidJoint));
    assert_eq!(before, rig.w.state(rig.b));
    let mut wrong_axis = Rig::new(0., 1., 0.6, Vector::X);
    assert_eq!(wrong_axis.step(DT), Err(PhysicsError::InvalidJoint));
    let mut sticking = Rig::new(0., 0., 0., Vector::Y);
    assert!(matches!(
        sticking.step(DT),
        Err(PhysicsError::Unsupported { .. })
    ));
}

#[test]
fn gravity_driven_flight_conserves_pivot_energy_and_the_anchor() {
    let mut rig = Rig::new(0., 1., 0.6, Vector::Y);
    rig.w.world.gravity.z = -9.81;
    let energy = |r: &Rig| {
        let z = r.w.state(r.b).unwrap().position[2];
        2. * 9.81 * z + 0.5 * inertia() * r.w.joint_state(r.j).unwrap().velocity.powi(2)
    };
    let initial = energy(&rig);
    for _ in 0..200 {
        rig.step(DT).unwrap();
        rig.check_anchor();
        near(energy(&rig), initial);
    }
}

#[test]
fn near_half_turn_and_native_handoff_keep_the_signed_joint_position() {
    for direction in [-1., 1.] {
        let mut rig = Rig::new(0., 1., 0.4, Vector::Y);
        let rate = direction * (std::f64::consts::PI - 1e-8);
        let spin = Vector::Y * rate;
        let r = -(pose() * LOCAL);
        rig.w
            .set_world_velocity(rig.b, spin.cross(r).to_array(), spin.to_array())
            .unwrap();
        rig.step(Duration::from_secs(1)).unwrap();
        near(rig.w.joint_state(rig.j).unwrap().position, rate);
        rig.check_anchor();
        rig.w.step(Duration::from_micros(10)).unwrap();
        let q = rig.w.joint_state(rig.j).unwrap().position;
        assert!((q - rate - 1e-5 * rate).abs() < 1e-6, "{q} vs {rate}");
    }
}

#[test]
fn reduced_coordinates_and_native_warm_starts_keep_their_own_solver() {
    let mut reduced = Rig::new(0., 1., 0.8, Vector::Y);
    assert!(reduced.w.remove_joint(reduced.j));
    reduced.j = reduced
        .w
        .add_reduced_revolute(
            None,
            reduced.b,
            reduced.anchor.to_array(),
            Vector::Y.to_array(),
        )
        .unwrap();
    let start = reduced.w.state(reduced.b);
    assert!(matches!(
        reduced.step(DT),
        Err(PhysicsError::Unsupported { .. })
    ));
    assert_eq!(reduced.w.state(reduced.b), start);
    let mut ordinary = Rig::new(0., 1., 0.8, Vector::Y);
    ordinary.w.step(DT).unwrap();
    let before = ordinary.w.state(ordinary.b);
    assert!(matches!(
        ordinary.step(DT),
        Err(PhysicsError::Unsupported { .. })
    ));
    assert_eq!(ordinary.w.state(ordinary.b), before);
}

#[test]
fn external_force_drives_only_one_interval_and_overflow_cannot_publish() {
    let mut rig = Rig::new(0., 1., 0.4, Vector::Y);
    rig.w
        .add_world_wrench(rig.b, [0., 0., -19.62], [0.; 3])
        .unwrap();
    let mut gravity = Rig::new(0., 1., 0.4, Vector::Y);
    gravity.w.world.gravity.z = -9.81;
    for _ in 0..2 {
        assert_eq!(rig.step(DT).unwrap(), gravity.step(DT).unwrap());
        assert_eq!(rig.w.state(rig.b), gravity.w.state(gravity.b));
        gravity.w.world.gravity = Vector::ZERO;
    }
    let before = rig.w.state(rig.b);
    rig.w.world.gravity = Vector::Z * f64::MAX;
    assert_eq!(rig.step(DT), Err(PhysicsError::InvalidValue));
    assert_eq!(before, rig.w.state(rig.b));
}
