// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Shared geometry, public observations and receipts for stance and return trials.
use super::*;
pub(super) const G: f64 = 9.81;
pub(super) const HX: f64 = 0.12;
pub(super) const HZ: f64 = 0.03;
pub(super) const LX: f64 = 0.03;
pub(super) const LZ: f64 = 0.155;
pub(super) const A: f64 = 0.045;
pub(super) const B: f64 = 0.20;
pub(super) const FOOT: [f64; 3] = [HX, 0.06, HZ];
pub(super) const LEG: [f64; 3] = [LX, 0.028, LZ];
pub(super) const SOLE: [[f64; 3]; 4] = [
    [-HX, -0.06, -HZ],
    [HX, -0.06, -HZ],
    [-HX, 0.06, -HZ],
    [HX, 0.06, -HZ],
];
pub(super) struct Scene {
    pub(super) world: MultiFidelityBackend,
    pub(super) body: BodyId,
    pub(super) leg: BodyId,
    pub(super) plane: BodyId,
    pub(super) joint: JointId,
}
impl Scene {
    pub(super) fn with_motion(
        c: Case,
        foot_z: f64,
        leg_z: f64,
        velocity: [f64; 3],
        rotation: DQuat,
    ) -> Result<Self> {
        Self::with_anchor(c, foot_z, leg_z, velocity, rotation, foot_z + A)
    }
    pub(super) fn with_anchor(
        c: Case,
        foot_z: f64,
        leg_z: f64,
        velocity: [f64; 3],
        rotation: DQuat,
        anchor_z: f64,
    ) -> Result<Self> {
        let mut world = MultiFidelityBackend::new([0., 0., -G])?;
        let mu = IsotropicFriction::new(c.friction())?;
        let plane = world.spawn_material_plane(
            PlaneSpec {
                position: [0.; 3],
                orientation: DQuat::IDENTITY.to_array(),
                size: [10.; 2],
            },
            mu,
        )?;
        let mut spawn = |half_extents, mass, z| {
            world.spawn_material_link(
                BodySpec {
                    shape: Shape::Box { half_extents },
                    mass: Some(mass),
                    position: [0., 0., z],
                    velocity,
                },
                RotationSpec {
                    orientation: rotation.to_array(),
                    angular_velocity: [0.; 3],
                },
                None,
                MaterialLinkMotion::Ordinary,
                mu,
            )
        };
        let body = spawn(FOOT, 2., foot_z)?;
        let leg = spawn(LEG, ML, leg_z)?;
        world.set_initial_restitution(body, Restitution::new(0.)?)?;
        let joint =
            world.add_revolute(leg, body, [0., 0., anchor_z], (rotation * DVec3::Y).into())?;
        Ok(Self {
            world,
            body,
            leg,
            plane,
            joint,
        })
    }
    pub(super) fn advance(&mut self, c: Case, ns: u64) -> Result<MovingAnkleStep> {
        if ns == 0 {
            return Ok(MovingAnkleStep::default());
        }
        if c.effort(ns) != 0. {
            self.world.add_joint_effort(self.joint, c.effort(ns))?;
        }
        Ok(self.world.step_moving_ankle_plane(
            self.joint,
            self.plane,
            Duration::from_micros(c.step_us),
        )?)
    }
    pub(super) fn read(&self) -> Result<Observation> {
        observe(&self.world, self.body, self.leg, self.plane, self.joint)
    }
}

pub(super) fn observe(
    world: &MultiFidelityBackend,
    body: BodyId,
    leg: BodyId,
    plane: BodyId,
    joint: JointId,
) -> Result<Observation> {
    let reaction = |a, b| -> Result<DVec3> {
        Ok(world
            .normal_reaction_on(a, b)?
            .ok_or("missing measured load")?
            .impulse
            .into())
    };
    let up = reaction(body, plane)?;
    check(
        "shank ground load (N s)",
        reaction(leg, plane)?.length(),
        1e-10,
    )?;
    check(
        "horizontal sliding reaction (N s)",
        up.truncate().length(),
        1e-10,
    )?;
    check(
        "opposite reaction (N s)",
        (up + reaction(plane, body)?).length(),
        1e-9,
    )?;
    Ok(Observation {
        foot: world.state(body).ok_or("missing foot")?,
        leg: world.state(leg).ok_or("missing shank")?,
        joint: world.joint_state(joint).ok_or("missing ankle")?,
        normal: up.z,
    })
}
#[derive(Clone, Copy)]
pub(super) struct Observation {
    pub(super) foot: BodyState,
    pub(super) leg: BodyState,
    pub(super) joint: JointState,
    pub(super) normal: f64,
}
#[derive(Serialize)]
pub(super) struct Sample {
    pub(super) position_m: [f64; 3],
    pub(super) orientation_xyzw: [f64; 4],
    pub(super) velocity_m_s: [f64; 3],
    pub(super) angular_velocity_rad_s: [f64; 3],
    pub(super) normal_impulse_ns: f64,
}
impl Sample {
    pub(super) fn new(s: BodyState, j: f64) -> Self {
        Self {
            position_m: s.position,
            orientation_xyzw: s.orientation,
            velocity_m_s: s.velocity,
            angular_velocity_rad_s: s.angular_velocity,
            normal_impulse_ns: j,
        }
    }
}
#[derive(Clone, Copy, Serialize)]
pub(super) struct Impact {
    pub(super) time_s: f64,
    pub(super) point_m: [f64; 3],
    pub(super) normal_impulse_ns: f64,
    pub(super) angular_impulse_nms: [f64; 3],
    pub(super) effective_mass_kg: f64,
    pub(super) incoming_speed_m_s: f64,
    pub(super) outgoing_speed_m_s: f64,
}
impl Impact {
    pub(super) fn new(h: BoxPlaneImpact, start: u64) -> Self {
        Self {
            time_s: start as f64 * 1e-9 + h.time_s,
            point_m: h.point_m,
            normal_impulse_ns: h.normal_impulse_ns,
            angular_impulse_nms: h.angular_impulse_nms,
            effective_mass_kg: h.effective_mass_kg,
            incoming_speed_m_s: h.incoming_speed_m_s,
            outgoing_speed_m_s: h.outgoing_speed_m_s,
        }
    }
}
#[derive(Serialize)]
pub(super) struct Support {
    pub(super) duration_s: f64,
    pub(super) normal_impulse_ns: f64,
    pub(super) corner_impulses_ns: [f64; 4],
    pub(super) corner_forces_n: [f64; 4],
    pub(super) center_of_pressure_m: [f64; 3],
    pub(super) motor_work_j: f64,
}
impl From<AnkleSupport> for Support {
    fn from(a: AnkleSupport) -> Self {
        Self {
            duration_s: a.duration_s,
            normal_impulse_ns: a.normal_impulse_ns,
            corner_impulses_ns: a.corner_impulses_ns,
            corner_forces_n: a.corner_forces_n,
            center_of_pressure_m: a.center_of_pressure_m,
            motor_work_j: a.motor_work_j,
        }
    }
}
#[derive(Serialize)]
pub(super) struct Frame<T = Support> {
    pub(super) time_ns: u64,
    pub(super) foot: Sample,
    pub(super) shank: Sample,
    pub(super) angle_rad: f64,
    pub(super) rate_rad_s: f64,
    pub(super) axis: [f64; 3],
    pub(super) anchor_m: [f64; 3],
    pub(super) torque_nm: f64,
    pub(super) gaps_m: [f64; 4],
    pub(super) strike_impulse_ns: f64,
    pub(super) support: Option<T>,
    pub(super) mean_hinge_force_n: [f64; 3],
    pub(super) cumulative_work_j: f64,
}

impl<T> Frame<T> {
    pub(super) fn new(
        ns: u64,
        s: Observation,
        h: MovingAnkleStep,
        support: Option<T>,
        torque: f64,
        work: f64,
    ) -> Self {
        let anchor =
            DVec3::from(s.leg.position) + DQuat::from_array(s.leg.orientation) * (-B * DVec3::Z);
        let gaps_m = SOLE.map(|x| {
            s.foot.position[2] + (DQuat::from_array(s.foot.orientation) * DVec3::from(x)).z
        });
        Self {
            time_ns: ns,
            foot: Sample::new(s.foot, s.normal),
            shank: Sample::new(s.leg, 0.),
            angle_rad: s.joint.position,
            rate_rad_s: s.joint.velocity,
            axis: DVec3::Y.into(),
            anchor_m: anchor.into(),
            torque_nm: torque,
            gaps_m,
            strike_impulse_ns: h.strike.impact.map_or(0., |i| i.normal_impulse_ns),
            support,
            mean_hinge_force_n: h.mean_hinge_force_n,
            cumulative_work_j: work,
        }
    }
}
