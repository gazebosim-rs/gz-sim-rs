// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::Shape;

#[test]
fn default_body_state_edits_refuse_before_id_or_numeric_validation() {
    let mut backend = Recorder::default();
    let error = PhysicsError::Unsupported {
        engine: "recorder",
        capability: "body-state replacement",
    };
    for position in [[0.0; 3], [f64::NAN; 3]] {
        let state = BodyState {
            position,
            velocity: [f64::INFINITY; 3],
            orientation: [0.0; 4],
            angular_velocity: [f64::NEG_INFINITY; 3],
        };
        assert_eq!(
            backend.validate_body_state(BodyId::from_raw(u64::MAX), state),
            Err(error.clone())
        );
        assert_eq!(
            backend.set_body_state(BodyId::from_raw(u64::MAX), state),
            Err(error.clone())
        );
    }
    assert!(backend.steps.is_empty());
    assert_eq!(backend.resets, 0);
    assert!(!backend.fail);
}

/// Records schedule calls and fails on request; it simulates no physics.
#[derive(Default)]
struct Recorder {
    owner: Arc<()>,
    steps: Vec<Duration>,
    sample: Option<(BodyId, BodyState)>,
    resets: u32,
    fail: bool,
}

impl DynamicBackend for Recorder {
    fn engine(&self) -> &'static str {
        "recorder"
    }
    fn spawn_link(
        &mut self,
        _: BodySpec,
        _: RotationSpec,
        _: Option<Inertia>,
    ) -> Result<BodyId, PhysicsError> {
        Err(PhysicsError::Unsupported {
            engine: self.engine(),
            capability: "bodies",
        })
    }
    fn is_dynamic(&self, id: BodyId) -> Option<bool> {
        self.state(id).map(|_| true)
    }
    fn state(&self, id: BodyId) -> Option<BodyState> {
        self.sample
            .filter(|(key, _)| *key == id)
            .map(|(_, state)| state)
    }
    fn remove(&mut self, _: BodyId) -> bool {
        false
    }
    fn set_world_velocity(
        &mut self,
        _: BodyId,
        _: [f64; 3],
        _: [f64; 3],
    ) -> Result<(), PhysicsError> {
        Err(PhysicsError::MissingBody)
    }
    fn add_world_wrench(
        &mut self,
        _: BodyId,
        _: [f64; 3],
        _: [f64; 3],
    ) -> Result<(), PhysicsError> {
        Err(PhysicsError::MissingBody)
    }
    fn apply_impulse(&mut self, _: BodyId, _: [f64; 3], _: [f64; 3]) -> Result<(), PhysicsError> {
        Err(PhysicsError::MissingBody)
    }
    fn add_world_revolute(
        &mut self,
        _: BodyId,
        _: [f64; 3],
        _: [f64; 3],
    ) -> Result<JointId, PhysicsError> {
        Err(PhysicsError::MissingBody)
    }
    fn add_revolute(
        &mut self,
        _parent: BodyId,
        _child: BodyId,
        _anchor: [f64; 3],
        _axis: [f64; 3],
    ) -> Result<JointId, PhysicsError> {
        Err(PhysicsError::Unsupported {
            engine: self.engine(),
            capability: "body-to-body revolute joint",
        })
    }

    fn add_reduced_revolute(
        &mut self,
        _parent: Option<BodyId>,
        _child: BodyId,
        _anchor: [f64; 3],
        _axis: [f64; 3],
    ) -> Result<JointId, PhysicsError> {
        Err(PhysicsError::Unsupported {
            engine: self.engine(),
            capability: "reduced-coordinate revolute joint",
        })
    }

    fn set_self_collision_group(
        &mut self,
        _body: BodyId,
        _group: Option<u64>,
    ) -> Result<(), PhysicsError> {
        Err(PhysicsError::Unsupported {
            engine: self.engine(),
            capability: "self-collision groups",
        })
    }

    fn add_joint_effort(&mut self, _id: JointId, _torque: f64) -> Result<(), PhysicsError> {
        Err(PhysicsError::Unsupported {
            engine: self.engine(),
            capability: "joint effort commands",
        })
    }
    fn joint_child(&self, _: JointId) -> Option<BodyId> {
        None
    }
    fn joint_state(&self, _: JointId) -> Option<JointState> {
        None
    }
    fn remove_joint(&mut self, _: JointId) -> bool {
        false
    }
    fn is_jointed(&self, _: BodyId) -> Option<bool> {
        None
    }
    fn step(&mut self, dt: Duration) -> Result<(), PhysicsError> {
        if self.fail {
            return Err(PhysicsError::Native {
                engine: self.engine(),
                message: "step".into(),
            });
        }
        self.steps.push(dt);
        Ok(())
    }
    fn reset(&mut self) -> Result<(), PhysicsError> {
        if self.fail {
            return Err(PhysicsError::Native {
                engine: self.engine(),
                message: "reset".into(),
            });
        }
        self.resets += 1;
        Ok(())
    }
    fn initial_state(&self) -> InitialPhysicsState {
        InitialPhysicsState::new(&self.owner, self.resets)
    }
    fn owns_initial_state(&self, initial: &InitialPhysicsState) -> bool {
        initial.is_owned_by(&self.owner)
    }
    fn prepare_initial(
        &self,
        initial: &InitialPhysicsState,
    ) -> Result<PreparedPhysicsReset, PhysicsError> {
        let resets = *initial.data::<u32>(&self.owner)?;
        Ok(PreparedPhysicsReset::new(&self.owner, resets))
    }
    fn apply_initial(&mut self, prepared: PreparedPhysicsReset) -> Result<(), PhysicsError> {
        self.resets = prepared.into_data(&self.owner)?;
        Ok(())
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

#[test]
fn default_scoped_reader_preserves_each_scalar_lookup() {
    let known = BodyId::from_raw(8);
    let unknown = BodyId::from_raw(7);
    let state = BodyState {
        position: [1.5, 2.0, 3.0],
        velocity: [-4.0, 5.0, 0.0],
        orientation: [0.0, 0.0, 0.0, 1.0],
        angular_velocity: [0.0, -1.25, 0.0],
    };
    let backend = Recorder {
        sample: Some((known, state)),
        ..Default::default()
    };
    let mut visits = 0;
    backend.read_states(&mut |states| {
        visits += 1;
        let samples = [unknown, known, unknown, known].map(|id| states.state(id));
        assert_eq!(samples, [None, Some(state), None, Some(state)]);
    });
    assert_eq!(visits, 1);
}

fn recorder(sim: &Simulation) -> &Recorder {
    sim.world()
        .resource::<PhysicsBackend>()
        .downcast_ref()
        .unwrap()
}

#[test]
fn installed_backend_steps_only_advancing_ticks_and_resets_unless_restored() {
    let mut sim = Simulation::new(Duration::from_millis(2)).unwrap();
    install(&mut sim, Recorder::default()).unwrap();
    assert_eq!(
        install(&mut sim, Recorder::default()),
        Err(PhysicsError::AlreadyInstalled)
    );
    sim.step_exact(2).unwrap();
    assert_eq!(recorder(&sim).steps, [Duration::from_millis(2); 2]);
    sim.reset().unwrap();
    assert_eq!(recorder(&sim).resets, 1);
    let epoch = sim.world().resource::<UpdateInfo>().epoch + 1;
    sim.world_mut().insert_resource(RestoredPhysics { epoch });
    sim.reset().unwrap();
    assert_eq!(
        recorder(&sim).resets,
        1,
        "a restored epoch skips rebuilding"
    );
    let backend = sim.world_mut().resource_mut::<PhysicsBackend>();
    assert_eq!(backend.engine(), "recorder");
    assert!(backend.into_inner().downcast_mut::<Recorder>().is_some());
}

#[test]
fn removed_backend_resource_cannot_be_installed_twice() {
    let mut sim = Simulation::new(Duration::from_millis(1)).unwrap();
    install(&mut sim, Recorder::default()).unwrap();
    sim.world_mut().remove_resource::<PhysicsBackend>();
    assert_eq!(
        install(&mut sim, Recorder::default()),
        Err(PhysicsError::AlreadyInstalled)
    );
}

#[test]
fn step_and_reset_failures_fault_the_simulation() {
    for reset in [false, true] {
        let mut sim = Simulation::new(Duration::from_millis(1)).unwrap();
        install(&mut sim, Recorder::default()).unwrap();
        sim.world_mut()
            .resource_mut::<PhysicsBackend>()
            .downcast_mut::<Recorder>()
            .unwrap()
            .fail = true;
        let result = if reset {
            sim.reset()
        } else {
            sim.step_exact(1)
        };
        assert!(result.is_err());
        let fault = sim.fault().unwrap().downcast_ref::<PhysicsError>().unwrap();
        let expected = if reset {
            "recorder failed: reset"
        } else {
            "recorder failed: step"
        };
        assert_eq!(fault.to_string(), expected);
    }
}

#[test]
fn initial_state_is_bound_to_its_owner_and_type() {
    let mut backend = Recorder {
        resets: 3,
        ..Default::default()
    };
    let other = Recorder::default();
    let initial = backend.initial_state();
    assert!(backend.owns_initial_state(&initial));
    assert!(!other.owns_initial_state(&initial));
    assert_eq!(
        other.prepare_initial(&initial).err(),
        Some(PhysicsError::ForeignInitialState)
    );
    assert_eq!(
        initial.data::<u64>(&backend.owner).err(),
        Some(PhysicsError::ForeignInitialState)
    );
    let prepared = backend.prepare_initial(&initial).unwrap();
    backend.resets = 0;
    let mut foreign = Recorder::default();
    let wrong = backend.prepare_initial(&initial).unwrap();
    assert_eq!(
        foreign.apply_initial(wrong),
        Err(PhysicsError::ForeignInitialState)
    );
    let mistyped = PreparedPhysicsReset::new(&backend.owner, "not a count");
    assert_eq!(
        backend.apply_initial(mistyped),
        Err(PhysicsError::ForeignInitialState)
    );
    backend.apply_initial(prepared).unwrap();
    assert_eq!(backend.resets, 3);
}

#[test]
fn identifiers_round_trip_and_errors_name_the_engine() {
    assert_eq!(BodyId::from_raw(7).raw(), 7);
    assert_eq!(JointId::from_raw(u64::MAX).raw(), u64::MAX);
    let mut backend = Recorder::default();
    let spec = BodySpec {
        shape: Shape::Sphere { radius: 1.0 },
        position: [0.0; 3],
        velocity: [0.0; 3],
        mass: Some(1.0),
    };
    assert_eq!(
        backend
            .spawn_link(spec, RotationSpec::default(), None)
            .unwrap_err()
            .to_string(),
        "recorder does not support bodies"
    );
}

#[test]
fn default_joint_effort_validation_is_an_explicit_capability_error() {
    let backend = Recorder::default();
    assert!(matches!(
        backend.validate_joint_effort(JointId::from_raw(0), 1.0),
        Err(PhysicsError::Unsupported {
            engine: "recorder",
            capability: "joint effort commands"
        })
    ));
}

#[test]
fn default_mesh_capability_refuses_before_numeric_or_geometry_validation() {
    let mut backend = Recorder::default();
    let before = (backend.steps.clone(), backend.resets, backend.fail);
    let error = backend
        .spawn_mesh_link(
            MeshBodySpec {
                vertices: &[[f64::NAN; 3]],
                triangles: &[[u32::MAX; 3]],
                collision_position: [f64::NAN; 3],
                collision_orientation: [0.0; 4],
                position: [f64::NAN; 3],
                velocity: [f64::NAN; 3],
                mass: Some(f64::NAN),
            },
            RotationSpec::default(),
            None,
        )
        .unwrap_err();
    assert_eq!(
        error,
        PhysicsError::Unsupported {
            engine: "recorder",
            capability: "mesh link collision"
        }
    );
    assert_eq!((backend.steps, backend.resets, backend.fail), before);
}

#[test]
fn default_ray_capability_refuses_without_validation_or_mutation() {
    let backend = Recorder::default();
    assert!(backend.ray_caster(usize::MAX).is_none());
    assert_eq!(
        backend.cast_ray(
            [f64::NAN; 3],
            [0.0; 3],
            f64::INFINITY,
            Some(BodyId::from_raw(u64::MAX))
        ),
        Err(PhysicsError::Unsupported {
            engine: "recorder",
            capability: "ray queries"
        })
    );
    assert_eq!(
        backend.cast_ray_hit([f64::NAN; 3], [0.0; 3], f64::INFINITY, None),
        Err(PhysicsError::Unsupported {
            engine: "recorder",
            capability: "ray hit queries"
        })
    );
    assert!(backend.steps.is_empty());
    assert_eq!(backend.resets, 0);
    assert!(!backend.fail);
}

#[test]
fn default_joint_velocity_motors_refuse_before_validation_or_mutation() {
    let mut backend = Recorder::default();
    let motor = Some(JointVelocityMotor {
        target_velocity: f64::NAN,
        max_force: f64::NEG_INFINITY,
    });
    let error = PhysicsError::Unsupported {
        engine: "recorder",
        capability: "joint velocity motors",
    };
    for value in [None, motor] {
        assert_eq!(
            backend.validate_joint_velocity_motor(JointId::from_raw(u64::MAX), value),
            Err(error.clone())
        );
        assert_eq!(
            backend.set_joint_velocity_motor(JointId::from_raw(u64::MAX), value),
            Err(error.clone())
        );
    }
    assert!(backend.steps.is_empty());
    assert_eq!(backend.resets, 0);
    assert!(!backend.fail);
}

#[test]
fn default_joint_velocity_servos_refuse_before_validation_or_mutation() {
    let mut backend = Recorder::default();
    let error = PhysicsError::Unsupported {
        engine: "recorder",
        capability: "joint velocity servos",
    };
    for motor in [
        None,
        Some(JointVelocityMotor {
            target_velocity: f64::NAN,
            max_force: -1.0,
        }),
    ] {
        assert_eq!(
            backend.validate_joint_velocity_servo(JointId::from_raw(u64::MAX), motor),
            Err(error.clone())
        );
        assert_eq!(
            backend.set_joint_velocity_servo(JointId::from_raw(u64::MAX), motor),
            Err(error.clone())
        );
    }
    assert!(backend.steps.is_empty());
    assert_eq!(backend.resets, 0);
    assert!(!backend.fail);
}

#[test]
fn default_joint_position_servos_refuse_before_id_numeric_or_duration_validation() {
    let mut backend = Recorder::default();
    let error = PhysicsError::Unsupported {
        engine: "recorder",
        capability: "joint position servos",
    };
    for servo in [
        None,
        Some(JointPositionServo {
            target_position: f64::NAN,
            max_velocity: -1.0,
            max_force: f64::NEG_INFINITY,
        }),
    ] {
        assert_eq!(
            backend.validate_joint_position_servo(
                JointId::from_raw(u64::MAX),
                servo,
                Duration::ZERO
            ),
            Err(error.clone())
        );
        assert_eq!(
            backend.set_joint_position_servo(JointId::from_raw(u64::MAX), servo, Duration::ZERO),
            Err(error.clone())
        );
    }
    assert!(backend.steps.is_empty());
    assert_eq!(backend.resets, 0);
    assert!(!backend.fail);
}

#[test]
fn an_engine_without_prescribed_boundaries_cannot_silently_create_dynamic_contacts() {
    let mut backend = Recorder::default();
    let state = BodyState {
        position: [0., 0., 0.2],
        velocity: [0.01, 0., 0.],
        orientation: RotationSpec::default().orientation,
        angular_velocity: [0.; 3],
    };
    let payload = BodyId::from_raw(7);
    backend.sample = Some((payload, state));
    let moving_table = BodySpec {
        shape: Shape::Sphere { radius: 0.2 },
        position: [0.; 3],
        velocity: [0.1, 0., 0.],
        mass: Some(1.),
    };
    let unavailable = |capability| PhysicsError::Unsupported {
        engine: "recorder",
        capability,
    };
    assert_eq!(
        backend.validate_kinematic_velocity(
            moving_table.velocity,
            [0.; 3],
            Duration::from_millis(1)
        ),
        Err(unavailable("kinematic link"))
    );
    assert_eq!(
        backend.spawn_kinematic_link(moving_table, RotationSpec::default(), None),
        Err(unavailable("kinematic link"))
    );
    assert_eq!(
        backend.spawn_static_plane(PlaneSpec {
            position: [0.; 3],
            orientation: state.orientation,
            size: [2.; 2]
        }),
        Err(unavailable("static plane collider"))
    );
    assert_eq!(backend.is_kinematic(payload), Some(false));
    assert_eq!(backend.is_kinematic(BodyId::from_raw(8)), None);
    assert_eq!(backend.state(payload), Some(state));
    assert!(backend.steps.is_empty());
}

#[test]
fn unsupported_trigger_queries_refuse_before_numeric_validation() {
    assert_eq!(
        Recorder::default().bodies_swept_by_aabb([f64::NAN; 3], [0.; 3], [0.; 3]),
        Err(PhysicsError::Unsupported {
            engine: "recorder",
            capability: "swept body AABB overlap"
        })
    );
    assert_eq!(
        Recorder::default().bodies_overlapping_aabb([f64::NAN; 3], [0.; 3]),
        Err(PhysicsError::Unsupported {
            engine: "recorder",
            capability: "body AABB overlap"
        })
    );
}
