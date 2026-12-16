// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

/// Linear ground impulse delivered to a registered foot over one public tick.
/// Both components use world axes and SI units (N·s). Twist friction causes
/// an angular impulse and does not contribute to this linear resultant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FootGroundImpulse {
    pub foot: BodyId,
    pub support: BodyId,
    pub normal_ns: [f64; 3],
    pub friction_ns: [f64; 3],
}

impl RapierBackend {
    /// Advance a local landing tick with the same input/servo clock as the
    /// ordinary landing policy. For each requested pair, overwrite its normal
    /// and friction resultants. A zero-duration step retains the previous sample.
    pub fn step_recording_foot_reactions(
        &mut self,
        dt: Duration,
        calls: u32,
        reactions: &mut [FootGroundImpulse],
    ) -> Result<(), PhysicsError> {
        self.validate_contact_interval(dt, calls, self.ordinary_contact_iterations())?;
        for r in reactions.iter() {
            if r.foot == r.support {
                return Err(PhysicsError::InvalidValue);
            }
            if !self.bodies.contains_key(&r.foot) || !self.bodies.contains_key(&r.support) {
                return Err(PhysicsError::MissingBody);
            }
        }
        if dt.is_zero() {
            return Ok(());
        }
        let mut next = reactions.to_vec();
        for row in &mut next {
            row.normal_ns = [0.; 3];
            row.friction_ns = [0.; 3];
        }
        let previous = self.world.integration_parameters.record_grouped_friction;
        self.world.integration_parameters.record_grouped_friction = true;
        let result = self.record_foot_step(dt, calls, &mut next);
        self.world.integration_parameters.record_grouped_friction = previous;
        result?;
        reactions.copy_from_slice(&next);
        Ok(())
    }

    fn record_foot_step(
        &mut self,
        dt: Duration,
        calls: u32,
        reactions: &mut [FootGroundImpulse],
    ) -> Result<(), PhysicsError> {
        if calls == 1 {
            self.step(dt)?;
            self.add_native_ground_reactions(reactions);
        } else {
            let receipt = self.observe_contact_interval(
                dt,
                calls,
                self.ordinary_contact_iterations(),
                |step| step.record_ground_reactions(reactions),
            )?;
            // Publish exactly the same ordinary normal receipt as an unobserved landing.
            self.publish_landing_contacts(&receipt.pairs)?;
        }
        Ok(())
    }

    pub(super) fn add_native_ground_reactions(&self, reactions: &mut [FootGroundImpulse]) {
        for r in reactions {
            let foot = &self.world.bodies[self.bodies[&r.foot].0];
            let ground = &self.world.bodies[self.bodies[&r.support].0];
            let mut normal = Vector::from_array(r.normal_ns);
            let mut friction = Vector::from_array(r.friction_ns);
            for &a in foot.colliders() {
                for &b in ground.colliders() {
                    let Some(pair) = self.world.narrow_phase.contact_pair(a, b) else {
                        continue;
                    };
                    let sign = if pair.collider1 == a { 1. } else { -1. };
                    for m in pair
                        .solver_manifolds()
                        .iter()
                        .filter(|m| m.data.participates_in_solver())
                    {
                        let (u, v) = Self::tangent_axes(m);
                        let mut j = 0.;
                        let mut tangent = Vector::ZERO;
                        for i in partition::solved_point_indices(m) {
                            let d = &m.points[i].data;
                            j += d.impulse;
                            tangent += u * d.tangent_impulse.x + v * d.tangent_impulse.y;
                        }
                        normal -= sign * (m.data.normal * j);
                        friction += sign * tangent;
                    }
                }
            }
            r.normal_ns = normal.to_array();
            r.friction_ns = friction.to_array();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grouped_and_per_point_reactions_follow_the_requested_side_and_ignore_sleeping_history() {
        let dt = Duration::from_millis(1);
        for model in [NativeFrictionModel::Grouped, NativeFrictionModel::PerPoint] {
            let mut w =
                RapierBackend::new_multifidelity_with_friction([0., 0., -9.81], model).unwrap();
            let spawn = |w: &mut RapierBackend, z, mass, velocity| {
                w.spawn_link(
                    BodySpec {
                        shape: Shape::Box {
                            half_extents: [0.2, 0.15, 0.05],
                        },
                        position: [0., 0., z],
                        velocity,
                        mass,
                    },
                    RotationSpec::default(),
                    None,
                )
                .unwrap()
            };
            let ground = spawn(&mut w, -0.05, None, [0.; 3]);
            let foot = spawn(&mut w, 0.0501, Some(1.), [0.7, 0.3, -0.65]);
            let row = FootGroundImpulse {
                foot,
                support: ground,
                normal_ns: [0.; 3],
                friction_ns: [0.; 3],
            };
            let mut both = [
                row,
                FootGroundImpulse {
                    foot: ground,
                    support: foot,
                    ..row
                },
            ];
            for calls in [4, 1] {
                let before = Vector::from_array(w.state(foot).unwrap().velocity);
                w.step_recording_foot_reactions(dt, calls, &mut both)
                    .unwrap();
                let motion = Vector::from_array(w.state(foot).unwrap().velocity) - before
                    + Vector::Z * 0.00981;
                let n = Vector::from_array(both[0].normal_ns);
                let t = Vector::from_array(both[0].friction_ns);
                assert!((n + t - motion).length() < 1e-9 && n.z > 0. && t.x < 0.);
                assert_eq!(both[1].normal_ns, (-n).to_array());
                assert_eq!(both[1].friction_ns, (-t).to_array());
            }
            let last = both;
            w.step_recording_foot_reactions(Duration::ZERO, 4, &mut both)
                .unwrap();
            assert_eq!(both, last);
            let h = w.bodies[&foot].0;
            w.world.bodies[h].sleep();
            w.step_recording_foot_reactions(dt, 1, &mut both).unwrap();
            assert!(w.world.bodies[h].is_sleeping());
            assert!(
                both.iter()
                    .all(|r| r.normal_ns == [0.; 3] && r.friction_ns == [0.; 3])
            );
            for ids in [(foot, foot), (BodyId::from_raw(87), ground)] {
                both[0].foot = ids.0;
                both[0].support = ids.1;
                assert!(w.step_recording_foot_reactions(dt, 1, &mut both).is_err());
            }
        }
    }
}
