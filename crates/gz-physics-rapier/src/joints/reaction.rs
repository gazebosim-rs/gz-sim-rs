// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Demand-selected native reactions for one ideal world hinge or fixed joint.
use super::*;

/// World-frame parent-to-child constraint reaction, averaged over one completed
/// public physics interval. Torque is about the fixed authored world joint origin.
/// It includes the actual solver constraint impulses, including stabilization,
/// and is not an applied-effort command or a static gravity estimate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointReactionSample {
    pub force_n: [f64; 3],
    pub torque_nm: [f64; 3],
    pub anchor_world: [f64; 3],
    pub interval: Duration,
}

pub(crate) struct ReactionSensor {
    joint: JointId,
    handle: ImpulseJointHandle,
    sample: Option<JointReactionSample>,
}

impl RapierBackend {
    /// Admission is deliberately limited to one dynamic body's world-mounted
    /// impulse fixed joint or unactuated, unlimited revolute. Other colliders, constraints,
    /// kinematic/analytic paths, applied loads, springs and motors are refused.
    pub fn validate_joint_reaction_sensor(&self, id: JointId) -> Result<(), PhysicsError> {
        let invalid = || PhysicsError::Unsupported {
            engine: "rapier",
            capability: "one ideal world-mounted impulse fixed or hinge reaction sensor",
        };
        let joint = self
            .joints
            .records
            .get(&id)
            .ok_or(PhysicsError::InvalidJoint)?;
        let c = joint.initial;
        let Handle::Impulse(handle) = joint.handle else {
            return Err(invalid());
        };
        let native = self
            .world
            .impulse_joints
            .get(handle)
            .ok_or(PhysicsError::InvalidJoint)?;
        let (body, spec, ..) = self.bodies.get(&c.child).ok_or(PhysicsError::MissingBody)?;
        let rb = &self.world.bodies[*body];
        let locked_axes = if c.authored_weld() {
            JointAxesMask::LOCKED_FIXED_AXES
        } else {
            JointAxesMask::LOCKED_REVOLUTE_AXES
        };
        if self.allow_isolation
            || self.bodies.len() != 1
            || self.joints.records.len() != 1
            || self.world.colliders.len() != 1
            || self.world.impulse_joints.len() != 1
            || self.world.multibody_joints.iter().next().is_some()
            || c.parent.is_some()
            || !matches!(c.motion, JointMotion::Angular)
            || c.limits.is_some()
            || c.robot
            || c.spring.is_some()
            || c.additional_pgs_iterations != 0
            || c.mounted_guide_hz.is_some()
            || c.pad_stiffness_n_m.is_some()
            || !native.data.is_enabled()
            || native.data.locked_axes != locked_axes
            || !native.data.motor_axes.is_empty()
            || !native.data.limit_axes.is_empty()
            || !rb.is_dynamic()
            || !rb.is_enabled()
            || rb.linear_damping() != 0.
            || rb.angular_damping() != 0.
            || rb.gravity_scale() != 1.
            || self.world.integration_parameters.num_solver_iterations == 0
            || self
                .world
                .integration_parameters
                .num_internal_pgs_iterations
                == 0
            || spec.kinematic
            || spec.continuous_collision
            || spec.articulation.is_some()
            || !self.joints.efforts.is_empty()
            || !self.joints.angular_efforts.is_empty()
            || !self.joints.speed_caps.is_empty()
            || !self.parked_robots.is_empty()
            || !self.parked_speed.is_empty()
            || !self.held_supports.is_empty()
            || !self.spinning_assemblies.is_empty()
            || self.conserved_rotor.is_some()
            || !self.pending_wrenches.is_empty()
            || !self.held_wrenches.is_empty()
            || rb.user_force() != Vector::ZERO
            || rb.user_torque() != Vector::ZERO
            || self.curves.authored()
            || self.free_coast.is_some()
            || self.fleet_clock != FleetClock::Disabled
            || self.axial_caps.is_some()
            || self.welded_projection.is_some()
        {
            return Err(invalid());
        }
        Ok(())
    }

    /// Toggle observation without changing the solver's physical inputs. Existing
    /// joint construction already keeps articulated bodies awake. Disabling
    /// releases the observer and all prior samples; it does not force sleep.
    pub fn set_joint_reaction_demand(
        &mut self,
        id: JointId,
        enabled: bool,
    ) -> Result<(), PhysicsError> {
        if self.reaction_sensor.as_ref().is_some_and(|s| s.joint != id) {
            return Err(PhysicsError::InvalidJoint);
        }
        if !enabled {
            if self.reaction_sensor.is_none() && !self.joints.records.contains_key(&id) {
                return Err(PhysicsError::InvalidJoint);
            }
            self.clear_joint_reaction_demand();
            return Ok(());
        }
        self.validate_joint_reaction_sensor(id)?;
        if self.reaction_sensor.is_none() {
            let Handle::Impulse(handle) = self.joints.records[&id].handle else {
                unreachable!()
            };
            self.reaction_sensor = Some(ReactionSensor {
                joint: id,
                handle,
                sample: None,
            });
        }
        Ok(())
    }

    /// No sample exists before a completed demanded interval or after retirement,
    /// a failed/zero step, removal, or either native/loaded reset path.
    pub fn joint_reaction_sample(
        &self,
        id: JointId,
    ) -> Result<Option<JointReactionSample>, PhysicsError> {
        self.validate_joint_reaction_sensor(id)?;
        Ok(self
            .reaction_sensor
            .as_ref()
            .filter(|s| s.joint == id)
            .and_then(|s| s.sample))
    }

    pub(crate) fn clear_joint_reaction_tick(&mut self) {
        self.world.integration_parameters.record_joint_reactions = false;
        if let Some(sensor) = &mut self.reaction_sensor {
            sensor.sample = None;
            self.world
                .impulse_joints
                .set_reaction_observer(sensor.handle, None);
        }
    }

    /// Retire the selected observer unconditionally, including after topology or
    /// ECS ownership changed. This cannot change any physical input or body state.
    pub fn clear_joint_reaction_demand(&mut self) {
        self.clear_joint_reaction_tick();
        self.reaction_sensor = None;
    }

    pub(crate) fn retire_removed_joint_reaction(&mut self, id: JointId) {
        if self.reaction_sensor.as_ref().is_some_and(|s| s.joint == id) {
            self.clear_joint_reaction_demand();
        }
    }

    pub(crate) fn prepare_joint_reaction_tick(&mut self, dt: Duration) -> Result<(), PhysicsError> {
        let Some(id) = self.reaction_sensor.as_ref().map(|s| s.joint) else {
            return Ok(());
        };
        self.clear_joint_reaction_tick();
        self.validate_joint_reaction_sensor(id)?;
        if dt.is_zero() {
            return Ok(());
        }
        let Handle::Impulse(handle) = self.joints.records[&id].handle else {
            unreachable!()
        };
        let anchor = self.joints.records[&id].initial.frame1.translation;
        if !self.world.impulse_joints.set_reaction_observer(
            handle,
            Some(rapier3d_f64::dynamics::JointReaction::new(anchor)),
        ) {
            return Err(PhysicsError::InvalidJoint);
        }
        self.world.integration_parameters.record_joint_reactions = true;
        Ok(())
    }

    pub(crate) fn finish_joint_reaction_tick(&mut self, dt: Duration) -> Result<(), PhysicsError> {
        self.world.integration_parameters.record_joint_reactions = false;
        let Some(sensor) = &self.reaction_sensor else {
            return Ok(());
        };
        if dt.is_zero() {
            return Ok(());
        }
        let raw = self
            .world
            .impulse_joints
            .get(sensor.handle)
            .and_then(|j| j.reaction);
        let valid = raw.filter(|r| {
            r.substeps > 0
                && r.duration.is_finite()
                && (r.duration - dt.as_secs_f64()).abs()
                    <= 16. * f64::EPSILON * dt.as_secs_f64() * r.substeps as f64
                && r.linear_impulse.is_finite()
                && r.angular_impulse.is_finite()
                && r.reference.is_finite()
        });
        let Some(raw) = valid.filter(|_| !self.last_step_quarantined()) else {
            self.clear_joint_reaction_tick();
            return Err(PhysicsError::InvalidValue);
        };
        let force = raw.linear_impulse / dt.as_secs_f64();
        let torque = raw.angular_impulse / dt.as_secs_f64();
        if !force.is_finite() || !torque.is_finite() {
            self.clear_joint_reaction_tick();
            return Err(PhysicsError::InvalidValue);
        }
        self.reaction_sensor
            .as_mut()
            .expect("selected observer")
            .sample = Some(JointReactionSample {
            force_n: force.to_array(),
            torque_nm: torque.to_array(),
            anchor_world: raw.reference.to_array(),
            interval: dt,
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const DT: Duration = Duration::from_millis(1);

    fn rig(
        gravity: [f64; 3],
        position: [f64; 3],
        anchor: [f64; 3],
        axis: [f64; 3],
    ) -> (RapierBackend, BodyId, JointId) {
        let mut r = RapierBackend::new(gravity).unwrap();
        let body = r
            .spawn(BodySpec {
                shape: Shape::Sphere { radius: 0.1 },
                position,
                velocity: [0.; 3],
                mass: Some(2.),
            })
            .unwrap();
        let joint = r.add_world_revolute(body, anchor, axis).unwrap();
        (r, body, joint)
    }

    fn close(actual: [f64; 3], expected: Vector, tolerance: f64) {
        assert!(
            (Vector::from(actual) - expected).length() < tolerance,
            "actual={actual:?}, expected={expected:?}"
        );
    }

    #[test]
    fn tilted_gravity_offset_moment_integrates_all_native_substeps_and_warm_starts() {
        let gravity = Vector::new(3., -4., -9.81);
        let anchor = Vector::new(0.2, -0.3, 1.);
        let arm = Vector::new(0.4, 0.3, -0.2);
        // Gravity's moment is perpendicular to this hinge's free axis, so the
        // fixture is stationary and analytically supplies all constrained loads.
        for iterations in [1, 4, 8] {
            for warm in [false, true] {
                let (mut r, _, id) = rig(
                    gravity.to_array(),
                    (anchor + arm).to_array(),
                    anchor.to_array(),
                    arm.normalize().to_array(),
                );
                r.world.integration_parameters.num_solver_iterations = iterations;
                r.world.integration_parameters.warmstart_joints = warm;
                r.set_joint_reaction_demand(id, true).unwrap();
                for _ in 0..400 {
                    r.step(DT).unwrap();
                }
                let sample = r.joint_reaction_sample(id).unwrap().unwrap();
                close(sample.force_n, -2. * gravity, 1e-4);
                close(sample.torque_nm, -arm.cross(2. * gravity), 2e-3);
                assert_eq!(sample.interval, DT);
                close(sample.anchor_world, anchor, 1e-14);
                let native = r
                    .world
                    .impulse_joints
                    .get(r.reaction_sensor.as_ref().unwrap().handle)
                    .unwrap()
                    .reaction
                    .unwrap();
                assert_eq!(native.substeps, iterations);
                assert!((native.duration - DT.as_secs_f64()).abs() < 1e-15);
            }
        }
    }

    fn fixed_rig(
        gravity: [f64; 3],
        position: [f64; 3],
        anchor: [f64; 3],
        spin: [f64; 3],
    ) -> (RapierBackend, BodyId, JointId) {
        let mut r = RapierBackend::new(gravity).unwrap();
        let body = r
            .spawn_link(
                BodySpec {
                    shape: Shape::Sphere { radius: 0.1 },
                    position,
                    velocity: [0.; 3],
                    mass: Some(2.),
                },
                RotationSpec {
                    angular_velocity: spin,
                    ..RotationSpec::default()
                },
                None,
            )
            .unwrap();
        let joint = r.add_world_fixed_impulse(body, anchor).unwrap();
        (r, body, joint)
    }

    #[test]
    fn fixed_joint_supports_tilted_gravity_and_all_offset_moment_components() {
        let gravity = Vector::new(3., -4., -9.81);
        let anchor = Vector::new(0.2, -0.3, 1.);
        let arm = Vector::new(0.4, 0.3, -0.2);
        let expected_force = -2. * gravity;
        let expected_torque = -arm.cross(2. * gravity);
        assert!(expected_torque.to_array().into_iter().all(|v| v.abs() > 1.));
        for dt in [Duration::from_micros(500), DT] {
            for iterations in [1, 4, 8] {
                for warm in [false, true] {
                    let (mut r, _, id) = fixed_rig(
                        gravity.to_array(),
                        (anchor + arm).to_array(),
                        anchor.to_array(),
                        [0.; 3],
                    );
                    r.world.integration_parameters.num_solver_iterations = iterations;
                    r.world.integration_parameters.warmstart_joints = warm;
                    r.set_joint_reaction_demand(id, true).unwrap();
                    for _ in 0..400 {
                        r.step(dt).unwrap();
                    }
                    let sample = r.joint_reaction_sample(id).unwrap().unwrap();
                    close(sample.force_n, expected_force, 1e-4);
                    close(sample.torque_nm, expected_torque, 2e-3);
                    close(sample.anchor_world, anchor, 1e-14);
                    assert_eq!(sample.interval, dt);
                    let native = r
                        .world
                        .impulse_joints
                        .get(r.reaction_sensor.as_ref().unwrap().handle)
                        .unwrap();
                    assert_eq!(native.data.locked_axes, JointAxesMask::LOCKED_FIXED_AXES);
                    let raw = native.reaction.unwrap();
                    assert_eq!(raw.substeps, iterations);
                    assert!((raw.duration - dt.as_secs_f64()).abs() < 1e-15);
                    assert!(r.welded_projection.is_none());
                    assert!(r.world.multibody_joints.iter().next().is_none());
                }
            }
        }
    }

    #[test]
    fn fixed_joint_angular_transient_closes_momentum_without_a_gravity_estimate() {
        let anchor = [0.2, -0.3, 1.];
        let spin = [0.4, -0.7, 0.9];
        // A centered sphere has orientation-independent I = 2 m r² / 5.
        // With no gravity, all measured torque is the actual arrest impulse,
        // including X, which an unactuated impulse hinge leaves unconstrained.
        let inertia = 2. * 2. * 0.1_f64.powi(2) / 5.;
        let (mut measured, body, id) = fixed_rig([0.; 3], anchor, anchor, spin);
        let (mut unobserved, other_body, _) = fixed_rig([0.; 3], anchor, anchor, spin);
        measured.set_joint_reaction_demand(id, true).unwrap();
        let initial = measured.state(body).unwrap();
        let mut angular_impulse = Vector::ZERO;
        for _ in 0..20 {
            let before = measured.state(body).unwrap();
            measured.step(DT).unwrap();
            unobserved.step(DT).unwrap();
            let after = measured.state(body).unwrap();
            assert_eq!(after, unobserved.state(other_body).unwrap());
            let sample = measured.joint_reaction_sample(id).unwrap().unwrap();
            let impulse = Vector::from(sample.torque_nm) * DT.as_secs_f64();
            let delta =
                Vector::from(after.angular_velocity) - Vector::from(before.angular_velocity);
            close(impulse.to_array(), inertia * delta, 1e-10);
            close(sample.force_n, Vector::ZERO, 1e-10);
            angular_impulse += impulse;
        }
        let after = measured.state(body).unwrap();
        close(
            angular_impulse.to_array(),
            inertia
                * (Vector::from(after.angular_velocity) - Vector::from(initial.angular_velocity)),
            1e-10,
        );
        assert!(angular_impulse.x.abs() > inertia * spin[0].abs() * 0.9);
        assert!(Vector::from(after.angular_velocity).length() < 1e-4);
        assert!(
            unobserved
                .world
                .impulse_joints
                .iter()
                .all(|(_, joint)| joint.reaction.is_none())
        );
    }

    #[test]
    fn fixed_demand_reset_fault_and_removal_preserve_native_ownership() {
        let (mut r, body, id) = fixed_rig([0., 0., -9.81], [0.3, 0.2, -1.], [0.; 3], [0.; 3]);
        r.step(DT).unwrap();
        assert!(r.joint_reaction_sample(id).unwrap().is_none());
        r.set_joint_reaction_demand(id, true).unwrap();
        r.step(DT).unwrap();
        assert!(r.joint_reaction_sample(id).unwrap().is_some());
        assert!(r.add_joint_effort(id, 1.).is_err());
        r.step(Duration::ZERO).unwrap();
        assert!(r.joint_reaction_sample(id).unwrap().is_none());
        r.step(DT).unwrap();
        r.set_joint_reaction_demand(id, false).unwrap();
        assert!(r.reaction_sensor.is_none());
        assert!(
            r.world
                .impulse_joints
                .iter()
                .all(|(_, joint)| joint.reaction.is_none())
        );
        r.set_joint_reaction_demand(id, true).unwrap();
        r.add_world_wrench(body, [1., 0., 0.], [0.; 3]).unwrap();
        assert!(r.step(DT).is_err());
        assert!(r.reaction_sensor.as_ref().unwrap().sample.is_none());
        r.clear_joint_reaction_demand();
        r.reset().unwrap();
        assert!(r.reaction_sensor.is_none());
        r.set_joint_reaction_demand(id, true).unwrap();
        r.step(DT).unwrap();
        let initial = r.capture_initial();
        let restored = r.build_initial(&initial).unwrap();
        r.commit_initial(restored).unwrap();
        assert!(r.reaction_sensor.is_none());
        r.set_joint_reaction_demand(id, true).unwrap();
        r.step(DT).unwrap();
        assert!(r.remove_joint(id));
        assert!(r.reaction_sensor.is_none());
        assert!(r.state(body).is_some());
        assert!(r.joint_reaction_sample(id).is_err());
        let (mut r, body, id) = fixed_rig([0.; 3], [0.; 3], [0.; 3], [0.; 3]);
        r.set_joint_reaction_demand(id, true).unwrap();
        r.step(DT).unwrap();
        assert!(r.remove(body));
        assert!(r.reaction_sensor.is_none());
        assert!(r.joint_reaction_sample(id).is_err());
    }

    #[test]
    fn fixed_admission_refuses_reduced_welds_locked_hinges_and_changed_rows() {
        let (mut r, body, id) = fixed_rig([0.; 3], [0.; 3], [0.; 3], [0.; 3]);
        let Handle::Impulse(handle) = r.joints.records[&id].handle else {
            unreachable!()
        };
        r.world
            .impulse_joints
            .get_mut(handle, false)
            .unwrap()
            .data
            .locked_axes = JointAxesMask::LOCKED_REVOLUTE_AXES;
        assert!(r.set_joint_reaction_demand(id, true).is_err());
        r.world
            .impulse_joints
            .get_mut(handle, false)
            .unwrap()
            .data
            .locked_axes = JointAxesMask::LOCKED_FIXED_AXES;
        // A zero-width revolute limit is not an authored fixed-joint sensor.
        r.joints.records.get_mut(&id).unwrap().initial.limits = Some([0., 0.]);
        assert!(r.set_joint_reaction_demand(id, true).is_err());
        assert!(r.remove_joint(id));
        let reduced = r.add_fixed_joint(None, body, [0.; 3]).unwrap();
        assert!(matches!(
            r.joints.records[&reduced].handle,
            Handle::Reduced(_)
        ));
        assert!(r.set_joint_reaction_demand(reduced, true).is_err());
        assert!(r.reaction_sensor.is_none());
    }

    #[test]
    fn moving_pendulum_reaction_closes_linear_momentum_and_observation_preserves_trajectory() {
        let gravity = Vector::new(0., 0., -9.81);
        let (mut measured, body, id) =
            rig(gravity.to_array(), [0.6, 0., -0.8], [0.; 3], [0., 1., 0.]);
        let (mut unobserved, other_body, _) =
            rig(gravity.to_array(), [0.6, 0., -0.8], [0.; 3], [0., 1., 0.]);
        measured.set_joint_reaction_demand(id, true).unwrap();
        let mut changed_load = false;
        for _ in 0..500 {
            let before = measured.state(body).unwrap();
            measured.step(DT).unwrap();
            unobserved.step(DT).unwrap();
            let after = measured.state(body).unwrap();
            let other = unobserved.state(other_body).unwrap();
            assert_eq!(after.position, other.position);
            assert_eq!(after.orientation, other.orientation);
            assert_eq!(after.velocity, other.velocity);
            assert_eq!(after.angular_velocity, other.angular_velocity);
            let sample = measured.joint_reaction_sample(id).unwrap().unwrap();
            let dv = Vector::from(after.velocity) - Vector::from(before.velocity);
            close(sample.force_n, 2. * (dv / DT.as_secs_f64() - gravity), 1e-9);
            changed_load |= (Vector::from(sample.force_n) + 2. * gravity).length() > 1.;
            // The reporting origin is the fixed authored anchor; solver anchor
            // residuals can produce a small moment even along the free axis.
            assert!(sample.torque_nm.into_iter().all(f64::is_finite));
        }
        assert!(
            changed_load,
            "moving fixture must distinguish reaction from mg"
        );
        assert!(
            !unobserved
                .world
                .integration_parameters
                .record_joint_reactions
        );
        assert!(
            unobserved
                .world
                .impulse_joints
                .iter()
                .all(|(_, j)| j.reaction.is_none())
        );
    }

    #[test]
    fn demand_zero_failure_reset_and_removal_never_return_stale_reactions() {
        let (mut r, body, id) = rig([0., 0., -9.81], [0., 0., -1.], [0.; 3], [0., 1., 0.]);
        assert!(r.joint_reaction_sample(id).unwrap().is_none());
        r.step(DT).unwrap();
        assert!(r.joint_reaction_sample(id).unwrap().is_none());
        r.set_joint_reaction_demand(id, true).unwrap();
        assert!(r.joint_reaction_sample(id).unwrap().is_none());
        r.step(DT).unwrap();
        assert!(r.joint_reaction_sample(id).unwrap().is_some());
        r.step(Duration::ZERO).unwrap();
        assert!(r.joint_reaction_sample(id).unwrap().is_none());
        r.step(DT).unwrap();
        r.set_joint_reaction_demand(id, false).unwrap();
        assert!(r.reaction_sensor.is_none());
        assert!(
            r.world
                .impulse_joints
                .iter()
                .all(|(_, j)| j.reaction.is_none())
        );
        r.set_joint_reaction_demand(id, true).unwrap();
        r.step(DT).unwrap();
        r.add_joint_effort(id, 1.).unwrap();
        r.set_joint_reaction_demand(id, false).unwrap();
        assert!(r.reaction_sensor.is_none());
        assert!(
            r.world
                .impulse_joints
                .iter()
                .all(|(_, j)| j.reaction.is_none())
        );
        r.reset().unwrap();
        r.set_joint_reaction_demand(id, true).unwrap();
        r.step(DT).unwrap();
        r.add_joint_effort(id, 1.).unwrap();
        assert!(r.step(DT).is_err());
        assert!(r.reaction_sensor.as_ref().unwrap().sample.is_none());
        assert!(!r.world.integration_parameters.record_joint_reactions);
        r.reset().unwrap();
        assert!(r.reaction_sensor.is_none());
        r.set_joint_reaction_demand(id, true).unwrap();
        r.step(DT).unwrap();
        let initial = r.capture_initial();
        let restored = r.build_initial(&initial).unwrap();
        r.commit_initial(restored).unwrap();
        assert!(r.reaction_sensor.is_none());
        r.set_joint_reaction_demand(id, true).unwrap();
        r.step(DT).unwrap();
        assert!(r.remove(body));
        assert!(r.reaction_sensor.is_none());
        assert!(r.joint_reaction_sample(id).is_err());
    }

    #[test]
    fn removing_only_the_selected_joint_retires_its_observer_and_keeps_the_body() {
        let (mut r, body, id) = rig([0., 0., -9.81], [0., 0., -1.], [0.; 3], [0., 1., 0.]);
        r.set_joint_reaction_demand(id, true).unwrap();
        r.step(DT).unwrap();
        assert!(!r.remove_joint(JointId::from_raw(u64::MAX)));
        assert!(r.joint_reaction_sample(id).unwrap().is_some());
        assert!(r.remove_joint(id));
        assert!(r.reaction_sensor.is_none());
        assert!(r.state(body).is_some());
        assert!(r.joint_reaction_sample(id).is_err());
        r.clear_joint_reaction_demand();
        assert!(r.set_joint_reaction_demand(id, false).is_err());
    }

    #[test]
    fn incomplete_and_corrupt_native_observations_fail_closed_without_old_sample() {
        let (mut r, _, id) = rig([0., 0., -9.81], [0., 0., -1.], [0.; 3], [0., 1., 0.]);
        r.set_joint_reaction_demand(id, true).unwrap();
        assert!(
            r.set_joint_reaction_demand(JointId::from_raw(u64::MAX), false)
                .is_err()
        );
        r.step(DT).unwrap();
        // Admission is not completion: no solver substep executed in this tick.
        r.prepare_joint_reaction_tick(DT).unwrap();
        assert!(r.finish_joint_reaction_tick(DT).is_err());
        assert!(r.joint_reaction_sample(id).unwrap().is_none());
        for fault in 0..5 {
            r.step(DT).unwrap();
            let handle = r.reaction_sensor.as_ref().unwrap().handle;
            let mut raw = r
                .world
                .impulse_joints
                .get(handle)
                .unwrap()
                .reaction
                .unwrap();
            match fault {
                0 => raw.duration *= 0.5,
                1 => raw.duration = f64::NAN,
                2 => raw.linear_impulse.x = f64::INFINITY,
                3 => raw.angular_impulse.y = f64::NAN,
                _ => raw.linear_impulse.z = f64::MAX,
            }
            // Fault injection is confined to telemetry, never solver state.
            assert!(
                r.world
                    .impulse_joints
                    .set_reaction_observer(handle, Some(raw))
            );
            assert!(r.finish_joint_reaction_tick(DT).is_err());
            assert!(r.joint_reaction_sample(id).unwrap().is_none());
            assert!(!r.world.integration_parameters.record_joint_reactions);
        }
    }

    #[test]
    fn reduced_joint_cannot_masquerade_as_recorded_native_row_impulses() {
        let (mut r, body, id) = rig([0.; 3], [0., 0., -1.], [0.; 3], [0., 1., 0.]);
        assert!(r.remove_joint(id));
        let reduced = r
            .add_reduced_revolute(None, body, [0.; 3], [0., 1., 0.])
            .unwrap();
        assert!(r.set_joint_reaction_demand(reduced, true).is_err());
        assert!(r.reaction_sensor.is_none());
    }

    #[test]
    fn invalid_topology_and_physical_owners_are_refused_before_recording() {
        let (mut r, body, id) = rig([0.; 3], [0., 0., -1.], [0.; 3], [0., 1., 0.]);
        assert!(
            r.set_joint_reaction_demand(JointId::from_raw(u64::MAX), true)
                .is_err()
        );
        let Handle::Impulse(handle) = r.joints.records[&id].handle else {
            unreachable!()
        };
        let original = r.world.impulse_joints.get(handle).unwrap().data;
        r.world
            .impulse_joints
            .get_mut(handle, false)
            .unwrap()
            .data
            .motor_axes = JointAxesMask::ANG_X;
        assert!(r.set_joint_reaction_demand(id, true).is_err());
        r.world.impulse_joints.get_mut(handle, false).unwrap().data = original;
        r.world
            .impulse_joints
            .get_mut(handle, false)
            .unwrap()
            .data
            .limit_axes = JointAxesMask::ANG_X;
        assert!(r.set_joint_reaction_demand(id, true).is_err());
        r.world.impulse_joints.get_mut(handle, false).unwrap().data = original;
        r.add_world_wrench(body, [1., 0., 0.], [0.; 3]).unwrap();
        assert!(r.set_joint_reaction_demand(id, true).is_err());
        r.reset().unwrap();
        r.spawn(BodySpec {
            shape: Shape::Sphere { radius: 0.1 },
            position: [10.; 3],
            velocity: [0.; 3],
            mass: None,
        })
        .unwrap();
        assert!(r.set_joint_reaction_demand(id, true).is_err());
        assert!(r.reaction_sensor.is_none());
        assert!(!r.world.integration_parameters.record_joint_reactions);
    }
}
