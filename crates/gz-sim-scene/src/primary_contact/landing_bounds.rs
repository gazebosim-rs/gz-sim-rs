// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Broad-phase nomination for a free cuboid near a fixed finite support.
use glam::{DQuat, DVec3};
use gz_physics::BodyState;
use std::time::Duration;

/// Link-relative collision shape. Both the collision center and center of
/// mass are measured from the rigid body's link origin.
#[derive(Clone, Copy)]
pub struct LandingBox {
    half: DVec3,
    center: DVec3,
    rotation: DQuat,
    radius_about_com: f64,
}

impl LandingBox {
    /// Resolve an authored cuboid once, including a rotated or translated
    /// collision and a displaced center of mass.
    pub fn from_link(
        half: [f64; 3],
        collision: sdformat::Transform,
        center_of_mass: [f64; 3],
    ) -> Option<Self> {
        let half = DVec3::from(half);
        let center = DVec3::from(collision.translation);
        let rotation = DQuat::from_array(collision.rotation);
        let com = DVec3::from(center_of_mass);
        if !(half.is_finite()
            && half.min_element() > 0.
            && center.is_finite()
            && com.is_finite()
            && rotation.is_normalized())
        {
            return None;
        }
        Some(Self {
            half,
            center,
            rotation,
            radius_about_com: half.length() + center.distance(com),
        })
    }
    /// Axis-aligned world bounds of the actual oriented collision.
    pub fn bounds(self, state: &BodyState) -> LandingBounds {
        let q = DQuat::from_array(state.orientation);
        let center = DVec3::from(state.position) + q * self.center;
        let q = q * self.rotation;
        let half = (q * DVec3::X).abs() * self.half.x
            + (q * DVec3::Y).abs() * self.half.y
            + (q * DVec3::Z).abs() * self.half.z;
        LandingBounds { center, half }
    }
    /// Expand by the observed COM velocity, angular speed around the COM,
    /// gravity and a caller-supplied contact margin for one public step.
    /// This is a work-selection heuristic. The native collision solver still
    /// determines contact, feature geometry and reaction.
    pub fn swept(
        self,
        state: &BodyState,
        gravity: [f64; 3],
        step: Duration,
        margin: f64,
    ) -> LandingBounds {
        let dt = step.as_secs_f64();
        let swing = self.radius_about_com * DVec3::from(state.angular_velocity).length() * dt;
        let drift = DVec3::from(state.velocity).abs() * dt
            + DVec3::splat(swing + margin.max(0.))
            + DVec3::from(gravity).abs() * (dt * dt);
        let mut b = self.bounds(state);
        b.half += drift;
        b
    }
}
/// Finite world-space bounds used for candidate nomination.
#[derive(Clone, Copy)]
pub struct LandingBounds {
    center: DVec3,
    half: DVec3,
}
impl LandingBounds {
    pub fn overlaps(self, other: Self) -> bool {
        (self.center - other.center)
            .abs()
            .cmple(self.half + other.half)
            .all()
    }
}

/// Require continuous support and quiet linear and angular motion before
/// demotion. A later loss of support or renewed motion rearms refinement.
#[derive(Default)]
pub struct LandingRest {
    quiet: Duration,
}
impl LandingRest {
    pub fn settled(
        &mut self,
        supported: bool,
        state: &BodyState,
        dt: Duration,
        hold: Duration,
        max_linear: f64,
        max_spin: f64,
    ) -> bool {
        let quiet = supported
            && DVec3::from(state.velocity).length() < max_linear
            && DVec3::from(state.angular_velocity).length() < max_spin;
        self.quiet = if quiet {
            self.quiet.saturating_add(dt)
        } else {
            Duration::ZERO
        };
        quiet && self.quiet >= hold
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn body() -> BodyState {
        BodyState {
            position: [0.; 3],
            velocity: [0.; 3],
            orientation: [0., 0., 0., 1.],
            angular_velocity: [0.; 3],
        }
    }
    #[test]
    fn transformed_bounds_near_miss_and_swept_spin_use_collision_and_com() {
        let pose = sdformat::Transform {
            translation: [0.2, 0., 0.],
            rotation: DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2).to_array(),
        };
        let shape = LandingBox::from_link([0.15, 0.02, 0.05], pose, [0.05, 0., 0.]).unwrap();
        let mut s = body();
        let bounds = shape.bounds(&s);
        assert!((bounds.center.x - 0.2).abs() < 1e-12 && (bounds.half.y - 0.15).abs() < 1e-12);
        s.orientation = DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2).to_array();
        let moved = shape.bounds(&s);
        assert!((moved.center.y - 0.2).abs() < 1e-12);
        assert!(!bounds.overlaps(moved));
        s.angular_velocity = [0., 0., 10.];
        assert!(
            shape
                .swept(&s, [0., 0., -9.81], Duration::from_millis(100), 0.)
                .overlaps(bounds)
        );
        for (half, c, q, mass) in [
            ([0.; 3], [0.; 3], [0., 0., 0., 1.], [0.; 3]),
            ([f64::NAN; 3], [0.; 3], [0., 0., 0., 1.], [0.; 3]),
            ([1.; 3], [f64::NAN; 3], [0., 0., 0., 1.], [0.; 3]),
            ([1.; 3], [0.; 3], [0.; 4], [0.; 3]),
            ([1.; 3], [0.; 3], [0., 0., 0., 1.], [f64::NAN; 3]),
        ] {
            assert!(
                LandingBox::from_link(
                    half,
                    sdformat::Transform {
                        translation: c,
                        rotation: q
                    },
                    mass
                )
                .is_none()
            );
        }
    }
    #[test]
    fn quiet_for_physical_time_and_rearms_after_unload_slide_or_spin() {
        let mut rest = LandingRest::default();
        let step = Duration::from_millis(5);
        let mut s = body();
        let mut check = |state: &BodyState, supported| {
            rest.settled(supported, state, step, step * 2, 0.01, 0.1)
        };
        assert!(!check(&s, true));
        assert!(check(&s, true));
        assert!(!check(&s, false));
        s.angular_velocity = [0., 0., 1.];
        assert!(!check(&s, true));
        s.angular_velocity = [0.; 3];
        s.velocity = [0.02, 0., 0.];
        assert!(!check(&s, true));
        s.velocity = [0.; 3];
        assert!(!check(&s, true));
        assert!(check(&s, true));
        assert!(!rest.settled(false, &s, step, Duration::ZERO, 1., 1.));
        assert!(rest.settled(true, &s, step, Duration::ZERO, 1., 1.));
    }
}
