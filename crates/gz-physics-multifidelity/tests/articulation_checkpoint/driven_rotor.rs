// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const AXIAL_INERTIA: f64 = 0.004; // kg·m², a 1 kg sphere of radius 0.1 m
const SAVE_STEP: Duration = Duration::from_millis(2);

struct Rotor {
    backend: MultiFidelityBackend,
    body: BodyId,
    joint: JointId,
}

impl Rotor {
    fn new(upper_stop: f64) -> Result<Self> {
        let mut backend = MultiFidelityBackend::new([0.; 3])?;
        let body = backend.spawn_articulation_link(
            BodySpec {
                shape: Shape::Sphere { radius: 0.1 },
                position: [0.; 3],
                velocity: [0.; 3],
                mass: Some(1.),
            },
            RotationSpec::default(),
            Some(Inertia {
                center: [0.; 3],
                orientation: [0., 0., 0., 1.],
                tensor: [AXIAL_INERTIA, AXIAL_INERTIA, AXIAL_INERTIA, 0., 0., 0.],
            }),
        )?;
        let joint =
            backend.add_limited_revolute(None, body, [0.; 3], [0., 0., 1.], [-8., upper_stop])?;
        Ok(Self {
            backend,
            body,
            joint,
        })
    }

    // A speed-controlled drive applies torque in N·m at the start of each solver tick.
    // Independently recover its applied torque from the measured angular momentum change.
    fn drive(&mut self, target_rad_s: f64, dt: Duration) -> Result<(f64, JointState, BodyState)> {
        let before = self.backend.joint_state(self.joint).unwrap();
        let torque = (0.02 * (target_rad_s - before.velocity)).clamp(-0.05, 0.05);
        self.backend.add_joint_effort(self.joint, torque)?;
        self.backend.step(dt)?;
        let after = self.backend.joint_state(self.joint).unwrap();
        let body = self.backend.state(self.body).unwrap();
        assert!((body.angular_velocity[2] - after.velocity).abs() < 1e-12);
        let measured = AXIAL_INERTIA * (after.velocity - before.velocity) / dt.as_secs_f64();
        assert!(
            (measured - torque).abs() < 1e-11,
            "applied {measured}, commanded {torque}"
        );
        Ok((measured, after, body))
    }
}

#[test]
fn mid_drive_rotor_resumes_and_replays_the_changed_motor_command() -> Result<()> {
    let mut continuous = Rotor::new(8.)?;
    for _ in 0..80 {
        continuous.drive(2., SAVE_STEP)?;
    }
    let saved_state = continuous.backend.joint_state(continuous.joint).unwrap();
    assert!(saved_state.position > 0.05 && saved_state.velocity > 1.);
    let image = continuous
        .backend
        .checkpoint_timed_world_revolute(SAVE_STEP)?;
    assert!(
        continuous
            .backend
            .checkpoint_timed_world_revolute(DT)
            .is_err()
    );

    // Reverse the speed command immediately after saving, then brake to rest.
    let commands: Vec<_> = (0..200)
        .map(|tick| {
            let target = if tick < 150 { -1.5 } else { 0. };
            let dt = if tick % 3 == 0 { SAVE_STEP } else { DT };
            (target, dt)
        })
        .collect();
    let expected = commands
        .iter()
        .map(|&(target, dt)| continuous.drive(target, dt))
        .collect::<Result<Vec<_>>>()?;
    assert!(expected[0].0 < 0. && expected[0].1.velocity < saved_state.velocity);
    let (braking_torque, reversed, _) = expected[150];
    assert!(reversed.velocity < 0. && braking_torque > 0.);
    assert!(expected.last().unwrap().1.velocity.abs() < reversed.velocity.abs());

    let mut resumed = Rotor::new(8.)?;
    for _ in 0..2 {
        assert_eq!(
            resumed.backend.restore_timed_world_revolute(&image)?,
            SAVE_STEP
        );
        assert_eq!(
            resumed.backend.joint_state(resumed.joint),
            Some(saved_state)
        );
        assert_eq!(
            resumed.backend.checkpoint_timed_world_revolute(SAVE_STEP)?,
            image
        );
        for (&(target, dt), sample) in commands.iter().zip(&expected) {
            assert_eq!(resumed.drive(target, dt)?, *sample);
        }
    }
    Ok(())
}

#[test]
fn mismatched_rotor_recipe_or_corrupt_image_preserves_the_running_drive() -> Result<()> {
    let mut source = Rotor::new(8.)?;
    let mut other = Rotor::new(4.)?;
    for _ in 0..16 {
        source.drive(1., SAVE_STEP)?;
        other.drive(-0.5, SAVE_STEP)?;
    }
    let source_image = source.backend.checkpoint_timed_world_revolute(SAVE_STEP)?;
    let before = other.backend.checkpoint_timed_world_revolute(SAVE_STEP)?;
    assert!(
        other
            .backend
            .restore_timed_world_revolute(&source_image)
            .is_err()
    );
    let mut damaged = before.clone();
    *damaged.last_mut().unwrap() ^= 1;
    assert!(
        other
            .backend
            .restore_timed_world_revolute(&damaged)
            .is_err()
    );
    assert_eq!(
        other.backend.checkpoint_timed_world_revolute(SAVE_STEP)?,
        before
    );
    Ok(())
}

#[test]
fn rotor_holding_a_joint_stop_resumes_the_stop_reaction_and_releases_on_reverse_torque()
-> Result<()> {
    let limit = 0.06;
    let mut reference = Rotor::new(limit)?;
    let torque = 0.05;
    let dt = SAVE_STEP.as_secs_f64();
    for _ in 0..120 {
        reference
            .backend
            .add_joint_effort(reference.joint, torque)?;
        reference.backend.step(SAVE_STEP)?;
    }
    let held = reference.backend.joint_state(reference.joint).unwrap();
    assert!(
        (held.position - limit).abs() < 0.003 && held.velocity.abs() < 0.01,
        "{held:?}"
    );
    let save = reference
        .backend
        .checkpoint_timed_world_revolute(SAVE_STEP)?;
    let mut copy = Rotor::new(limit)?;
    assert_eq!(copy.backend.restore_timed_world_revolute(&save)?, SAVE_STEP);
    assert_eq!(copy.backend.joint_state(copy.joint), Some(held));
    for tick in 0..32 {
        let commanded = if tick < 2 { torque } else { -torque };
        let prior = reference.backend.joint_state(reference.joint).unwrap();
        for rotor in [&mut reference, &mut copy] {
            rotor.backend.add_joint_effort(rotor.joint, commanded)?;
            // This passive snapshot cannot carry a pending torque. Refusal
            // must leave the command available to the next physical solve.
            assert!(
                rotor
                    .backend
                    .checkpoint_timed_world_revolute(SAVE_STEP)
                    .is_err()
            );
            rotor.backend.step(SAVE_STEP)?;
        }
        let after = reference.backend.joint_state(reference.joint).unwrap();
        let restored = copy.backend.joint_state(copy.joint).unwrap();
        assert_eq!(after, restored, "tick {tick}");
        assert_eq!(
            reference.backend.state(reference.body),
            copy.backend.state(copy.body)
        );
        let stop_impulse = AXIAL_INERTIA * (after.velocity - prior.velocity) - commanded * dt;
        if tick == 0 {
            assert!(
                (stop_impulse + torque * dt).abs() < 1e-7,
                "first stop impulse {stop_impulse}"
            );
        } else if tick >= 3 {
            assert!(
                stop_impulse.abs() < 1e-10,
                "residual stop impulse {stop_impulse}"
            );
        }
    }
    let released = copy.backend.joint_state(copy.joint).unwrap();
    assert!(
        released.position < limit - 0.01 && released.velocity < -0.5,
        "{released:?}"
    );
    Ok(())
}
