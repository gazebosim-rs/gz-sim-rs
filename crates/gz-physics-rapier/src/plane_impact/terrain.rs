// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Witnesses between a moving foot and a finite, oriented support.
use super::*;

/// A nearest or penetrating feature pair in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TerrainContact {
    /// Negative for overlap. At contact the witness on the foot equals
    /// the support witness plus this distance times the outward normal.
    pub gap_m: f64,
    pub foot_point_m: [f64; 3],
    pub support_point_m: [f64; 3],
    pub normal: [f64; 3],
    /// Velocity of the foot witness along the normal, positive on separation.
    pub normal_speed_m_s: f64,
    /// Tangential velocity including the rotation of the foot.
    pub slip_m_s: [f64; 3],
    /// Combined coefficient used by the Coulomb solver.
    pub friction: f64,
}

impl RapierBackend {
    /// Set the natural frequency in cycles per second of contacts against
    /// fixed bodies without modifying joint or dynamic contact compliance.
    pub fn set_static_contact_frequency_hz(&mut self, hz: f64) -> Result<(), PhysicsError> {
        let omega = std::f64::consts::TAU * hz;
        let spring = SpringCoefficients::new(
            hz,
            self.world
                .integration_parameters
                .static_contact_softness
                .damping_ratio,
        );
        // The native iteration count can subdivide even a single nanosecond.
        let shortest = 1e-9 / usize::MAX as f64;
        if hz <= 0. || !(omega * omega).is_normal() || !spring.cfm_coeff(shortest).is_finite() {
            return Err(PhysicsError::InvalidValue);
        }
        self.world
            .integration_parameters
            .static_contact_softness
            .natural_frequency = hz;
        Ok(())
    }

    /// Query a centered box foot against one fixed box. Positive separation
    /// beyond the supplied distance returns no witness. A negative distance
    /// report is the penetration depth along the separating axis.
    pub fn terrain_contact(
        &self,
        foot: BodyId,
        support: BodyId,
        distance_m: f64,
    ) -> Result<Option<TerrainContact>, PhysicsError> {
        if !(distance_m.is_finite() && distance_m >= 0.) {
            return Err(PhysicsError::InvalidValue);
        }
        let (body, foot_shape) = self.single_shape(foot, None)?;
        let (deck, deck_shape) = self.single_shape(support, Some(false))?;
        if !body.is_dynamic()
            || !deck.is_fixed()
            || foot_shape.shape().as_cuboid().is_none()
            || deck_shape.shape().as_cuboid().is_none()
            || !collision::can_exchange_impulses(foot_shape, deck_shape, RigidBodyType::Fixed)
        {
            return Err(unsupported());
        }
        use rapier3d_f64::parry::query::{self, ContactManifold};
        // The generic support-map penetration estimate can stop on a shallow
        // edge before finding the deepest corner. Clip the box faces using
        // the separating axes used by the solver. For a positive separation
        // retain the Euclidean distance, including vertex and edge pairs.
        let relative = deck.position().inv_mul(body.position());
        let mut manifold = ContactManifold::<(), ()>::default();
        query::details::contact_manifold_cuboid_cuboid(
            &relative,
            deck_shape.shape().as_cuboid().unwrap(),
            foot_shape.shape().as_cuboid().unwrap(),
            0.,
            &mut manifold,
        );
        let hit = if let Some(p) = manifold.find_deepest_contact().filter(|p| p.dist <= 0.) {
            Some(query::Contact::new(
                *deck.position() * p.local_p1,
                *body.position() * p.local_p2,
                *deck.rotation() * manifold.local_n1,
                *body.rotation() * manifold.local_n2,
                p.dist,
            ))
        } else {
            query::contact(
                deck.position(),
                deck_shape.shape(),
                body.position(),
                foot_shape.shape(),
                distance_m,
            )
            .map_err(|_| unsupported())?
            .filter(|c| c.dist <= distance_m)
        };
        Ok(hit.map(|c| {
            let velocity = body.velocity_at_point(c.point2);
            let speed = velocity.dot(c.normal1);
            TerrainContact {
                gap_m: c.dist,
                foot_point_m: c.point2.into(),
                support_point_m: c.point1.into(),
                normal: c.normal1.into(),
                normal_speed_m_s: speed,
                slip_m_s: (velocity - speed * c.normal1).into(),
                friction: CoefficientCombineRule::combine(
                    foot_shape.friction(),
                    deck_shape.friction(),
                    foot_shape.friction_combine_rule(),
                    deck_shape.friction_combine_rule(),
                ),
            }
        }))
    }

    /// Select the coupled time grid for an unloaded foot near a fixed box.
    /// A witness alone can miss a closing corner on a spinning face, so use
    /// the support of the angular velocity field over the entire cuboid.
    /// Include known external forces and torques at both endpoints. Joint
    /// and contact accelerations from the coming solve remain unknown.
    pub fn approaching_terrain(
        &self,
        foot: BodyId,
        support: BodyId,
        dt: Duration,
    ) -> Result<bool, PhysicsError> {
        let (body, shape) = self.single_shape(foot, None)?;
        let half = shape
            .shape()
            .as_cuboid()
            .ok_or_else(unsupported)?
            .half_extents;
        let t = dt.as_secs_f64();
        let v = body.linvel()
            + t * (self.world.gravity * body.gravity_scale() + body.user_force() / body.mass());
        let omega = body.angvel()
            + t * (body.mass_properties().effective_world_inv_inertia * body.user_torque());
        let sweep = t
            * (v.length().max(body.linvel().length())
                + omega.length().max(body.angvel().length()) * half.length());
        let margin = self.world.integration_parameters.allowed_linear_error();
        let Some(hit) = self.terrain_contact(foot, support, sweep + margin)? else {
            return Ok(false);
        };
        if self
            .normal_reaction_on(foot, support)?
            .is_some_and(|r| r.loaded_at_end)
        {
            return Ok(false);
        }
        let n = Vector::from(hit.normal);
        let angular = |rate| half.dot((body.rotation().inverse() * n.cross(rate)).abs());
        let closing =
            angular(omega).max(angular(body.angvel())) - n.dot(v).min(n.dot(body.linvel()));
        Ok(closing > 0. && hit.gap_m <= margin + t * closing)
    }
}
