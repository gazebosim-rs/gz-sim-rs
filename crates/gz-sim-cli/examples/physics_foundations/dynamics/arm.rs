// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Planar two-link acceleration from rest and in motion, using relative joint coordinates.
use super::*;
use gz_physics::{BodyId, JointId};

#[path = "moving.rs"]
mod moving;

const M1: f64 = 2.;
const M2: f64 = 1.3;
const L1: f64 = 0.8;
const L2: f64 = 0.6;
const C1: f64 = L1 * 0.5;
const C2: f64 = L2 * 0.5;
const WIDTH: f64 = 0.06;
fn moment(m: f64, l: f64) -> f64 {
    m * (l * l + WIDTH * WIDTH) / 12.
}

fn velocity_bias(q2: f64, [w1, w2]: [f64; 2]) -> [f64; 2] {
    // Lagrange equations in shoulder angle and relative elbow angle. The
    // mixed product is Coriolis, the two squared-rate terms are centrifugal.
    let h = M2 * L1 * C2 * q2.sin();
    [-h * (2. * w1 * w2 + w2 * w2), h * w1 * w1]
}

fn expected([q1, q2]: [f64; 2], rates: [f64; 2], gravity: f64, effort: [f64; 2]) -> [f64; 2] {
    // M from the two centers' translational and rotational kinetic energies.
    // Solve M q̈ = τ − ∇V − C(q, q̇)q̇ with the full off-diagonal coupling.
    let c = moment(M2, L2) + M2 * C2 * C2;
    let coupling = M2 * L1 * C2 * q2.cos();
    let b = c + coupling;
    let a = moment(M1, L1) + M1 * C1 * C1 + M2 * L1 * L1 + c + 2. * coupling;
    let g2 = gravity * M2 * C2 * (q1 + q2).cos();
    let g1 = gravity * (M1 * C1 + M2 * L1) * q1.cos() + g2;
    let [v1, v2] = velocity_bias(q2, rates);
    let x = effort[0] - g1 - v1;
    let y = effort[1] - g2 - v2;
    let det = a * c - b * b;
    [(c * x - b * y) / det, (a * y - b * x) / det]
}

// Public link rates are absolute. Joint rates are relative. Check the
// complete link vector so spurious out-of-plane motion cannot pass.
pub(super) fn response_errors(
    reference: [f64; 2],
    joints: [f64; 2],
    links: [DVec3; 2],
) -> Result<([f64; 2], [f64; 2])> {
    let joint_errors = [0, 1].map(|i| (joints[i] - reference[i]).abs());
    let link_errors = [0, 1].map(|i| {
        let expected = DVec3::Z * reference[..=i].iter().sum::<f64>();
        links[i].distance(expected)
    });
    for error in joint_errors {
        bound("coupled joint acceleration error (rad/s²)", error, 1e-6)?;
    }
    for error in link_errors {
        bound("coupled link acceleration error (rad/s²)", error, 1e-6)?;
    }
    Ok((joint_errors, link_errors))
}

struct Arm {
    world: MultiFidelityBackend,
    links: [BodyId; 2],
    joints: [JointId; 2],
}

impl Arm {
    fn new([q1, q2]: [f64; 2], gravity: f64) -> Result<Self> {
        let mut world = MultiFidelityBackend::new([0., -gravity, 0.])?;
        let mut link = |start: DVec3, angle: f64, m: f64, length: f64| {
            let q = DQuat::from_rotation_z(angle);
            let center = start + q * DVec3::X * (0.5 * length);
            world.spawn_articulation_link(
                BodySpec {
                    shape: Shape::Box {
                        half_extents: [length * 0.5, WIDTH * 0.5, WIDTH * 0.5],
                    },
                    mass: Some(m),
                    position: center.to_array(),
                    velocity: [0.; 3],
                },
                RotationSpec {
                    orientation: q.to_array(),
                    ..Default::default()
                },
                // Let the engine derive mass properties from the box. Only the
                // independent reference uses the closed-form inertia above.
                None,
            )
        };
        let elbow = DQuat::from_rotation_z(q1) * DVec3::X * L1;
        let a = link(DVec3::ZERO, q1, M1, L1)?;
        let b = link(elbow, q1 + q2, M2, L2)?;
        let axis = DVec3::Z.to_array();
        let j1 = world.add_reduced_revolute(None, a, [0.; 3], axis)?;
        let j2 = world.add_reduced_revolute(Some(a), b, elbow.to_array(), axis)?;
        Ok(Self {
            world,
            links: [a, b],
            joints: [j1, j2],
        })
    }

    fn advance(&mut self, effort: [f64; 2], dt: Duration) -> Result<()> {
        self.world.add_joint_effort(self.joints[0], effort[0])?;
        self.world.add_joint_effort(self.joints[1], effort[1])?;
        Ok(self.world.step(dt)?)
    }

    fn joints(&self) -> Result<[gz_physics::JointState; 2]> {
        let [a, b] = self.joints.map(|id| self.world.joint_state(id));
        a.zip(b)
            .map(|(a, b)| [a, b])
            .ok_or_else(|| "missing arm joint".into())
    }
}

pub(super) fn trial(q1: f64, q2: f64, gravity: f64, effort: [f64; 2]) -> Result<Value> {
    let mut arm = Arm::new([q1, q2], gravity)?;
    let dt = Duration::from_micros(10);
    arm.advance(effort, dt)?;
    let actual = arm.joints()?.map(|j| j.velocity / dt.as_secs_f64());
    let reference = expected([q1, q2], [0.; 2], gravity, effort);
    let link_acceleration = |id| {
        arm.world
            .state(id)
            .map(|s| DVec3::from(s.angular_velocity) / dt.as_secs_f64())
            .ok_or("missing moving link")
    };
    let links = [
        link_acceleration(arm.links[0])?,
        link_acceleration(arm.links[1])?,
    ];
    let (errors, link_errors) = response_errors(reference, actual, links)?;
    Ok(json!({
        "initial_angles_rad": [q1, q2],
        "gravity_m_s2": gravity,
        "effort_nm": effort,
        "expected_rad_s2": reference,
        "observed_rad_s2": actual,
        "absolute_error_rad_s2": errors,
        "link_error_rad_s2": link_errors
    }))
}

pub(super) fn check() -> Result<Value> {
    Ok(json!({
        "step_us": 10,
        "moving": moving::check()?,
        "trials": [
            trial(0.35, -0.8, 0., [2., 0.])?,
            trial(0.35, -0.8, 0., [0., 1.])?,
            trial(-0.2, 1.1, 9.81, [3., -0.4])?
        ]
    }))
}
