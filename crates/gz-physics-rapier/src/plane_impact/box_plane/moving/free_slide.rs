// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Flat, fully sliding sole with an unpowered pitch hinge and free yaw.
use super::*;

/// Reactions during a free ankle slide, including any supported tipping.
/// Corner order is (--, +-, -+, ++) in the foot frame. The force and
/// impulse vectors are in the world frame.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct FreeAnkleSlide {
    /// Slip velocity is measured at the pressure center. Slip distance
    /// integrates the normal-load-weighted mean corner speed.
    pub support: AnkleSupport,
    /// Mean force on the foot from the shank over the completed interval.
    pub mean_hinge_force_n: [f64; 3],
    /// End friction force at each corner, in newtons.
    pub corner_tractions_n: [[f64; 3]; 4],
    /// Integrated friction at each corner, in newton seconds.
    pub corner_tangential_impulses_ns: [[f64; 3]; 4],
    /// The pressure center reached an edge. `step_free_ankle_slide`
    /// stops there. In [`TippingAnkleStep`] the interval also includes
    /// the subsequent sliding motion on that edge.
    pub reached_edge: bool,
}

impl RapierBackend {
    /// Advance an isolated pair on a horizontal plane under vertical gravity.
    /// Requires a flat, sliding foot, a hinge along its local Y axis, positive
    /// friction, zero restitution and no pending drive. An initial support
    /// boundary, sticking or a shank collision rejects the step atomically.
    /// A pause returns an empty report.
    pub fn step_free_ankle_slide(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<FreeAnkleSlide, PhysicsError> {
        if dt.is_zero() {
            return Ok(FreeAnkleSlide::default());
        }
        let (pair, start, ids) = self.ankle_pair(joint, plane, dt)?;
        if self.pending_joint_effort(joint).is_some() {
            return Err(unsupported());
        }
        let (end, sweep, report) = pair.slide_free(start, dt.as_secs_f64())?;
        self.write_links(ids, end);
        self.publish_plane_hinge(joint, sweep);
        self.finish_plane_seconds(
            ids[1],
            plane,
            report.support.duration_s,
            report.support.normal_impulse_ns,
            true,
        );
        Ok(report)
    }
}

mod balance;
mod integrate;
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Limit {
    Sliding,
    One,
    Both,
    Return,
}
impl Limit {
    fn allows_anchor(self) -> bool {
        matches!(self, Self::Both | Self::Return)
    }
}
mod tip;
pub use tip::{
    AnchoredAnkleStep, GrippingAnkleStep, ReturningAnkleStep, RockingAnkleSequence,
    TippingAnkleStep,
};

// Angular components are expressed about the yaw frame Y and world Z.
// World translation follows the foot center on the flat and the edge
// midpoint when tipping. X stores rotation about the edge in that phase.
// Integrate the corner forces alongside motion, on the same time grid.
#[derive(Default, Clone, Copy)]
struct Path {
    travel: Vector,
    velocity: Vector,
    turn: Vector,
    rate: Vector,
    impulse: [Vector; 4],
    hinge: Vector,
    loss: f64,
    distance: f64,
}

struct Slide<'a> {
    pair: &'a Ankle,
    start: Links,
    relative: Rotation,
    half: Vector,
    sign: f64,
}

#[derive(Clone, Copy)]
struct Sample {
    slope: Path,
    // Minimum side load on the flat sole, or shared axial reserve on a fixed edge.
    edge: f64,
    sides: [f64; 4],
    clearance: f64,
    min_speed: f64,
}

impl Slide<'_> {
    fn frames(&self, p: Path) -> (Rotation, Rotation) {
        (
            (Rotation::from_rotation_z(p.turn.z) * self.start[1].q).normalize(),
            (Rotation::from_rotation_y(p.turn.y) * self.relative).normalize(),
        )
    }

    fn links(&self, p: Path) -> Links {
        let (yaw, relative) = self.frames(p);
        let foot = State {
            x: self.start[1].x + p.travel,
            v: p.velocity,
            q: yaw,
            w: Vector::Z * p.rate.z,
        };
        let r = relative * self.pair.arms[0];
        let d = r - self.pair.arms[1];
        let leg = State {
            x: foot.x + yaw * d,
            v: foot.v + yaw * (p.rate.z * Vector::Z.cross(d) + p.rate.y * Vector::Y.cross(r)),
            q: (yaw * relative).normalize(),
            w: yaw * p.rate,
        };
        [leg, foot]
    }
}

impl Ankle {
    fn slide_free(
        &self,
        start: Links,
        duration: f64,
    ) -> Result<(Links, f64, FreeAnkleSlide), PhysicsError> {
        let slide = self.slide_frame(start)?;
        let p = slide.flat_path()?;
        let (path, end, elapsed, edge) = slide.advance(p, duration, false)?;
        slide.finish(slide.links(path), path, end, elapsed, edge)
    }

    fn slide_frame(&self, start: Links) -> Result<Slide<'_>, PhysicsError> {
        let [leg, foot] = start;
        let m = &self.model[1];
        let y = foot.q * Vector::Y;
        let axis = leg.q * self.axis;
        let sign = axis.dot(y).signum();

        if m.acceleration.z >= 0.
            || m.acceleration.with_z(0.) != Vector::ZERO
            || m.restitution != 0.
            || self.mu <= 0.
            || (axis - sign * y).length() > 1e-11
        {
            return Err(unsupported());
        }
        Ok(Slide {
            pair: self,
            start,
            relative: (foot.q.inverse() * leg.q).normalize(),
            half: m.corners[7],
            sign,
        })
    }
}

impl Slide<'_> {
    fn flat_path(&self) -> Result<Path, PhysicsError> {
        let [leg, foot] = self.start;
        let m = &self.pair.model[1];
        let w = foot.q.inverse() * leg.w;
        if foot.q.x != 0.
            || foot.q.y != 0.
            || foot.w.with_z(0.) != Vector::ZERO
            || foot.v.z != 0.
            || m.corners[..4]
                .iter()
                .any(|&r| m.gap(foot, r).abs() > m.tolerance)
        {
            return Err(unsupported());
        }
        Ok(Path {
            velocity: foot.v,
            rate: Vector::new(0., w.y, foot.w.z),
            ..Path::default()
        })
    }

    fn finish(
        &self,
        links: Links,
        p: Path,
        end: Sample,
        dt: f64,
        edge: bool,
    ) -> Result<(Links, f64, FreeAnkleSlide), PhysicsError> {
        let foot = links[1];
        let force = end.slope.impulse;
        let total: Vector = force.into_iter().sum();
        let j: Vector = p.impulse.into_iter().sum();
        let f = &self.pair.model[1];
        let cop: Vector = (0..4).map(|i| force[i].z * f.corners[i]).sum::<Vector>() / total.z;
        let point = foot.q * cop;
        let hinge = p.hinge / dt;
        let tangential = |v: Vector| v.with_z(0.).to_array();
        if dt <= 0.
            || p.turn.y.abs() >= std::f64::consts::PI
            || !hinge.is_finite()
            || !j.is_finite()
            || !p.loss.is_finite()
            || !p.distance.is_finite()
            || links.iter().any(|s| !s.x.is_finite() || !s.v.is_finite())
            || force.iter().any(|v| v.z < -1e-10)
        {
            return Err(unresolved());
        }
        Ok((
            links,
            -self.sign * p.turn.y,
            FreeAnkleSlide {
                reached_edge: edge,
                mean_hinge_force_n: hinge.into(),
                corner_tractions_n: force.map(tangential),
                corner_tangential_impulses_ns: p.impulse.map(tangential),
                support: AnkleSupport {
                    duration_s: dt,
                    normal_impulse_ns: j.z,
                    corner_forces_n: force.map(|v| v.z),
                    corner_impulses_ns: p.impulse.map(|v| v.z),
                    center_of_pressure_m: (foot.x + point).with_z(f.floor).into(),
                    tangential_impulse_ns: tangential(j),
                    tangential_force_n: tangential(total),
                    slip_velocity_m_s: (foot.v + foot.w.cross(point)).into(),
                    slip_distance_m: p.distance,
                    friction_loss_j: p.loss,
                    ..AnkleSupport::default()
                },
            },
        ))
    }
}
