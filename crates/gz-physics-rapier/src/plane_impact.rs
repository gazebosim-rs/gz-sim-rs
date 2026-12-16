// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Isolated rigid-body impacts against a fixed horizontal halfspace.
use super::*;
mod terrain;
pub use terrain::TerrainContact;
mod box_plane;
mod friction;
pub use box_plane::{
    AnchoredAnkleStep, AnkleSupport, AnkleTail, BoxPlaneImpact, BoxPlaneStep, BrakedAnkleStep,
    EdgeContact, FreeAnkleSlide, GrippingAnkleStep, HingedBoxStep, MovingAnkleSequence,
    MovingAnkleStep, ReturningAnkleStep, RockingAnkleSequence, TippingAnkleStep,
};

/// Reaction integrated over one advancing interval. An impact at the exact
/// right boundary belongs to this interval. Static support has no impact time.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlaneImpactStep {
    /// Time from the start of this step to the first closing contact, in seconds.
    pub first_impact_s: Option<f64>,
    /// Upward impulse including any subsequent bounces and sustained support.
    pub normal_impulse_ns: f64,
    /// World-frame friction impulse on the sphere, summed over the step (N·s).
    pub tangential_impulse_ns: [f64; 3],
}

struct Motion {
    gap: f64,
    speed: f64,
    hit: Option<f64>,
    supported: bool,
}

fn unsupported() -> PhysicsError {
    PhysicsError::Unsupported {
        engine: "rapier",
        capability: "isolated rigid body with supported motion and material on a fixed horizontal plane",
    }
}

// Solve gap + v*t + a*t²/2 = 0 for the closing root. Rationalize for
// incoming motion so a very small initial gap survives cancellation.
fn arrival(gap: f64, v: f64, a: f64, disc: f64) -> Option<f64> {
    if v >= 0. && a >= 0. {
        return None;
    }
    if gap == 0. && v < 0. {
        return Some(0.);
    }
    if disc <= 0. {
        return None;
    }
    let s = disc.sqrt();
    Some(if v < 0. {
        2. * gap / (s - v)
    } else {
        (v + s) / -a
    })
}

// After a rebound the flight times form a geometric progression with
// ratio e. Sum the completed flights, including the finite accumulation
// time at which an inelastic ball settles under inward acceleration.
fn rebound(mut up: f64, a: f64, e: f64, mut t: f64) -> (f64, f64, bool) {
    if a < 0. {
        let period = 2. * up / -a;
        // Both the final landing time and each flight boundary can round
        // a few ulps past the end of this interval.
        let roundoff = 16. * f64::EPSILON * t;
        if up == 0. || (e < 1. && t + roundoff >= period / (1. - e)) {
            return (0., 0., true);
        }
        // Remainder and logarithm can round a whole flight down, placing
        // the ball just before the last collision. Use elapsed-time precision,
        // independent of the public step length and contact slop.
        if t >= period {
            if e == 1. {
                t %= period;
            } else {
                let total = period / (1. - e);
                let log_e = e.ln();
                let n = ((-t / total).ln_1p() / log_e).floor();
                let exponent = n * log_e;
                t = (t + total * exponent.exp_m1()).max(0.);
                up *= exponent.exp();
            }
        }
        if (2. * up / -a - t).abs() <= roundoff {
            return (0., up * e, false);
        }
    }
    (t * (up + 0.5 * a * t), up + a * t, false)
}

fn solve(
    gap: f64,
    v: f64,
    a: f64,
    e: f64,
    dt: f64,
    resolution: f64,
) -> Result<Motion, PhysicsError> {
    if gap < -resolution || !gap.is_finite() || !a.is_finite() || !v.is_finite() {
        return Err(PhysicsError::InvalidValue);
    }
    let gap = gap.max(0.);
    let disc = v.mul_add(v, -2. * a * gap);
    if !disc.is_finite() {
        return Err(PhysicsError::InvalidValue);
    }
    if gap == 0. && v == 0. && a <= 0. {
        return Ok(Motion {
            gap: 0.,
            speed: 0.,
            hit: None,
            supported: a < 0.,
        });
    }
    let end = gap + dt * (v + 0.5 * a * dt);
    let speed = v + a * dt;
    let Some(time) =
        arrival(gap, v, a, disc).filter(|&t| t <= dt || (speed < 0. && end.abs() <= resolution))
    else {
        return Ok(Motion {
            gap: end,
            speed,
            hit: None,
            supported: false,
        });
    };
    let time = time.min(dt);
    let (gap, speed, supported) = rebound(-e * (v + a * time), a, e, dt - time);
    Ok(Motion {
        gap,
        speed,
        hit: Some(time),
        supported,
    })
}

struct PlanePair<'a> {
    body: &'a RigidBody,
    shape: &'a Collider,
    floor_z: f64,
    acceleration: Vector,
    mu: f64,
    restitution: f64,
}

impl RapierBackend {
    fn single_shape(
        &self,
        id: BodyId,
        isolated: Option<bool>,
    ) -> Result<(&RigidBody, &Collider), PhysicsError> {
        let (h, spec, _, inertia, _) = self.bodies.get(&id).ok_or(PhysicsError::MissingBody)?;
        let b = &self.world.bodies[*h];
        let [c] = b.colliders() else {
            return Err(unsupported());
        };
        let shape = &self.world.colliders[*c];
        if !b.is_enabled()
            || (isolated.is_some() && spec.articulation.is_some())
            || inertia.is_some_and(|i| i.center != [0.; 3])
            || shape.position_wrt_parent() != Some(&Pose::IDENTITY)
            || shape.contact_skin() != 0.
            || isolated.is_some_and(|jointed| self.has_joint(id) != Some(jointed))
        {
            return Err(unsupported());
        }
        Ok((b, shape))
    }

    fn plane_pair(
        &self,
        id: BodyId,
        plane: BodyId,
        dt: Duration,
        jointed: bool,
    ) -> Result<PlanePair<'_>, PhysicsError> {
        self.validate_contact_interval(dt, 1, 1)?;
        if self.bodies.len() != 2 || self.world.narrow_phase.contact_pairs().next().is_some() {
            return Err(unsupported());
        }
        self.plane_link(id, plane, jointed)
    }

    fn plane_link(
        &self,
        id: BodyId,
        plane: BodyId,
        jointed: bool,
    ) -> Result<PlanePair<'_>, PhysicsError> {
        let (b, c) = self.single_shape(id, Some(jointed))?;
        let (floor, p) = self.single_shape(plane, Some(false))?;
        let n = p.shape().as_halfspace().ok_or_else(unsupported)?.normal;
        if !b.is_dynamic()
            || !b.locked_axes().is_empty()
            || b.linear_damping() != 0.
            || !floor.is_fixed()
            || *floor.rotation() * n != Vector::Z
            || b.angular_damping() != 0.
            || b.user_torque() != Vector::ZERO
            || !collision::can_exchange_impulses(c, p, RigidBodyType::Fixed)
        {
            return Err(unsupported());
        }
        let mass = b.mass();
        let acceleration = self.world.gravity * b.gravity_scale() + b.user_force() / mass;
        let mu = CoefficientCombineRule::combine(
            c.friction(),
            p.friction(),
            c.friction_combine_rule(),
            p.friction_combine_rule(),
        );
        if mu != 0. && (acceleration.x != 0. || acceleration.y != 0.) {
            return Err(unsupported());
        }
        let e = CoefficientCombineRule::combine(
            c.restitution(),
            p.restitution(),
            c.restitution_combine_rule(),
            p.restitution_combine_rule(),
        );
        Ok(PlanePair {
            body: b,
            shape: c,
            floor_z: floor.translation().z,
            acceleration,
            mu,
            restitution: e,
        })
    }

    fn commit_plane_step(
        &mut self,
        id: BodyId,
        plane: BodyId,
        dt: Duration,
        state: BodyState,
        impulse: f64,
        supported: bool,
    ) -> Result<(), PhysicsError> {
        self.set_body_state(id, state)?;
        self.finish_plane_step(id, plane, dt, impulse, supported);
        Ok(())
    }

    fn finish_plane_step(
        &mut self,
        id: BodyId,
        plane: BodyId,
        dt: Duration,
        impulse: f64,
        supported: bool,
    ) {
        self.finish_plane_seconds(id, plane, dt.as_secs_f64(), impulse, supported);
    }

    // An edge event may split a command inside a single nanosecond.
    fn finish_plane_seconds(
        &mut self,
        id: BodyId,
        plane: BodyId,
        elapsed: f64,
        impulse: f64,
        supported: bool,
    ) {
        for id in std::mem::take(&mut self.pending_wrenches) {
            let rb = &mut self.world.bodies[self.bodies[&id].0];
            rb.reset_forces(false);
            rb.reset_torques(false);
        }
        self.joints.close();
        self.world.integration_parameters.dt = elapsed;
        self.world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut self.world.colliders);
        let mut rows = BTreeMap::new();
        if impulse > 0. {
            let (a, b) = (id.min(plane), id.max(plane));
            let load = RigidContactObservation {
                a,
                b,
                active: true,
                normal_impulse: impulse,
            };
            let reaction = NormalReaction {
                impulse: [0., 0., if id == a { impulse } else { -impulse }],
                magnitude: impulse,
                loaded_at_end: supported,
            };
            rows.insert((a, b), (load, reaction));
        }
        self.exchange_reactions = Some(rows);
    }

    /// Opt-in event integration of one centered dynamic sphere
    /// and one fixed horizontal halfspace. Both bodies must be isolated from
    /// joints and native contact manifolds. Spin and frictional sliding require
    /// isotropic inertia. Lateral acceleration requires zero friction. External
    /// torque and rotational damping are unsupported. Returns before mutation
    /// on unsupported layouts, initial penetration or invalid numerical data.
    /// Publishes integrated pair reactions without manufacturing a manifold.
    pub fn step_sphere_plane(
        &mut self,
        sphere: BodyId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<PlaneImpactStep, PhysicsError> {
        if dt.is_zero() {
            return Ok(PlaneImpactStep::default());
        }
        let pair = self.plane_pair(sphere, plane, dt, false)?;
        let b = pair.body;
        let radius = pair.shape.shape().as_ball().ok_or_else(unsupported)?.radius;
        let mass = b.mass();
        let acceleration = pair.acceleration;
        let mu = pair.mu;
        let e = pair.restitution;
        let u = b.linvel();
        let t = dt.as_secs_f64();
        let z = pair.floor_z + radius;
        let gap = b.translation().z - z;
        // Rounding of absolute coordinates at the plane, independent of the
        // contact slop used by Rapier's ordinary iterative constraints.
        let resolution =
            8. * f64::EPSILON * (pair.floor_z.abs() + radius + b.translation().z.abs());
        let motion = solve(gap, u.z, acceleration.z, e, t, resolution)?;
        let mut position = b.translation() + t * (u + 0.5 * t * acceleration);
        let mut velocity = u + t * acceleration;
        position.z = z + motion.gap.max(0.);
        velocity.z = motion.speed;
        let impulse = mass * (motion.speed - (u.z + acceleration.z * t));
        if !impulse.is_finite()
            || impulse < 0.
            || !motion.gap.is_finite()
            || motion.gap < -resolution
        {
            return Err(PhysicsError::InvalidValue);
        }
        let slide = friction::Contact {
            radius,
            mu,
            restitution: e,
            acceleration: acceleration.z,
            dt: t,
            normal: impulse,
        }
        .advance(b, &motion)?;
        position += slide.displacement;
        velocity += slide.impulse / mass;
        let state = BodyState {
            position: position.to_array(),
            velocity: velocity.to_array(),
            orientation: slide.attitude.to_array(),
            angular_velocity: slide.omega.to_array(),
        };
        self.commit_plane_step(sphere, plane, dt, state, impulse, motion.supported)?;
        Ok(PlaneImpactStep {
            first_impact_s: motion.hit,
            normal_impulse_ns: impulse,
            tangential_impulse_ns: slide.impulse.to_array(),
        })
    }
}

#[cfg(test)]
#[path = "plane_impact_tests.rs"]
mod tests;

impl RapierBackend {
    /// Refine a normal robot tick and expose interval impulses through the
    /// same queries as an ordinary solve. Only the final solve determines
    /// whether the pair is still carrying load at the tick boundary.
    pub fn step_landing_interval(&mut self, dt: Duration, calls: u32) -> Result<(), PhysicsError> {
        let receipt = self.step_contact_interval(dt, calls, self.ordinary_contact_iterations())?;
        if !dt.is_zero() {
            self.publish_landing_contacts(&receipt.pairs)?;
        }
        Ok(())
    }

    pub(super) fn publish_landing_contacts(
        &mut self,
        pairs: &[ContactIntervalPair],
    ) -> Result<(), PhysicsError> {
        let mut rows = BTreeMap::new();
        for pair in pairs {
            let (a, b) = (pair.a, pair.b);
            let loaded_at_end = self
                .normal_reaction_on(a, b)?
                .is_some_and(|n| n.loaded_at_end);
            let scalar = RigidContactObservation {
                a,
                b,
                active: pair.active_at_end || pair.first_positive_end.is_some(),
                normal_impulse: pair.normal_impulse,
            };
            let vector = NormalReaction {
                impulse: pair.normal_impulse_on_a,
                magnitude: pair.normal_impulse,
                loaded_at_end,
            };
            rows.insert((a, b), (scalar, vector));
        }
        self.exchange_reactions = Some(rows);
        Ok(())
    }

    /// Estimate whether a descending box can enter the plane's contact
    /// margin during this tick. This only selects a finer native time grid.
    /// The coupled solver still decides contact, loading and separation.
    pub fn approaching_plane(
        &self,
        foot: BodyId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<bool, PhysicsError> {
        let (b, c) = self.single_shape(foot, None)?;
        let (floor, p) = self.single_shape(plane, Some(false))?;
        let h = c.shape().as_cuboid().ok_or_else(unsupported)?.half_extents;
        let n = p.shape().as_halfspace().ok_or_else(unsupported)?.normal;
        if !b.is_dynamic()
            || !floor.is_fixed()
            || *floor.rotation() * n != Vector::Z
            || !collision::can_exchange_impulses(c, p, RigidBodyType::Fixed)
        {
            return Err(unsupported());
        }
        if self
            .normal_reaction_on(foot, plane)?
            .is_some_and(|r| r.loaded_at_end)
        {
            return Ok(false);
        }
        let t = dt.as_secs_f64();
        let a = self.world.gravity.z * b.gravity_scale() + b.user_force().z / b.mass();
        // Use the solver's linear tolerance. A slow swing can spend a
        // long time in the much wider speculative broad-phase margin.
        // Joint accelerations are unknown until the coupled solve.
        let margin = self.world.integration_parameters.allowed_linear_error();
        // Check all vertices. A rotating foot may be descending at just
        // one toe while its centre is moving upwards.
        Ok((0..8).any(|i| {
            let sign = |bit| if i & bit == 0 { -1. } else { 1. };
            let r = *b.rotation() * (h * Vector::new(sign(1), sign(2), sign(4)));
            let gap = b.translation().z + r.z - floor.translation().z;
            let dz = (b.linvel().z + b.angvel().cross(r).z + a * t) * t;
            dz < 0. && gap + dz <= margin
        }))
    }
}
