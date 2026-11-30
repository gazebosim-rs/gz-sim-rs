// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics::{BodyId, BodySpec, DynamicBackend, PhysicsError, RotationSpec, Shape};
use gz_physics_multifidelity::{ArticulatedContactSite, ArticulatedSweep, MultiFidelityBackend};
use std::time::Duration;

const DT: Duration = Duration::from_millis(2);
type Result<T> = std::result::Result<T, PhysicsError>;

fn sphere(x: f64, velocity: [f64; 3]) -> BodySpec {
    BodySpec {
        shape: Shape::Sphere { radius: 0.1 },
        mass: Some(1.),
        position: [x, 0., 0.],
        velocity,
    }
}

#[test]
fn translating_fingertips_match_the_native_step_until_the_hinge_is_driven() -> Result<()> {
    let mut world = MultiFidelityBackend::new([0.; 3])?;
    let velocity = [0.42, -0.17, 0.08];
    let palm = world.spawn_articulation_link(sphere(0., velocity), Default::default(), None)?;
    let tip = world.spawn_articulation_link(sphere(0.3, velocity), Default::default(), None)?;
    let joint = world.add_reduced_revolute(Some(palm), tip, [0.15, 0., 0.], [0., 0., 1.])?;
    let sites = [palm, tip];
    let motion = world.articulated_translation(&sites, DT)?;
    assert_eq!(motion, velocity);
    let initial = sites.map(|id| world.articulated_sphere_geometry(id).unwrap());
    world.step(DT)?;
    for (id, (center, radius)) in sites.into_iter().zip(initial) {
        let (actual, measured_radius) = world.articulated_sphere_geometry(id)?;
        assert_eq!(radius, measured_radius);
        assert_eq!(measured_radius, 0.1);
        for i in 0..3 {
            assert!((actual[i] - center[i] - motion[i] * DT.as_secs_f64()).abs() < 1e-12);
        }
    }
    let before = world.state(tip).unwrap();
    world.add_joint_effort(joint, 0.3)?;
    assert!(matches!(
        world.articulated_translation(&sites, DT),
        Err(PhysicsError::Unsupported { .. })
    ));
    assert_eq!(world.state(tip), Some(before));
    world.step(DT)?;
    let after = world.state(tip).unwrap();
    assert!(after.angular_velocity[2] > 0.01);
    assert!(world.joint_state(joint).unwrap().velocity > 0.01);
    assert!(matches!(
        world.articulated_translation(&sites, DT),
        Err(PhysicsError::Unsupported { .. })
    ));
    Ok(())
}

#[test]
fn revolving_finger_follows_a_circle_until_the_native_stop() -> Result<()> {
    let mut world = MultiFidelityBackend::new([0.; 3])?;
    let radius = 0.25;
    let omega = 2.;
    let tip = world.spawn_articulation_link(
        sphere(radius, [0., radius * omega, 0.]),
        RotationSpec {
            angular_velocity: [0., 0., omega],
            ..Default::default()
        },
        None,
    )?;
    let hinge = world.add_limited_revolute(None, tip, [0.; 3], [0., 0., 1.], [-0.1, 0.1])?;
    assert!(matches!(
        world.articulated_translation(&[tip], DT),
        Err(PhysicsError::Unsupported { .. })
    ));
    let ArticulatedSweep::Revolution {
        pivot,
        axis,
        angular_speed,
    } = world.articulated_sweep(&[tip], DT)?
    else {
        panic!("rotating fingertip needs a circular path");
    };
    assert!(axis[2] > 1. - 1e-12);
    assert!((angular_speed - omega).abs() < 1e-12);
    assert!(pivot.into_iter().all(|v| v.abs() < 1e-12));
    assert!(matches!(
        world.articulated_sweep(&[tip], Duration::from_millis(70)),
        Err(PhysicsError::Unsupported { .. })
    ));
    world.step(DT)?;
    let (center, _) = world.articulated_sphere_geometry(tip)?;
    let angle = omega * DT.as_secs_f64();
    assert!((center[0] - radius * angle.cos()).abs() < 1e-8);
    assert!((center[1] - radius * angle.sin()).abs() < 1e-8);
    for _ in 0..75 {
        world.step(DT)?;
    }
    let at_stop = world.joint_state(hinge).unwrap();
    assert!((at_stop.position - 0.1).abs() < 5e-4, "{at_stop:?}");
    assert!(at_stop.velocity.abs() < 1e-2);
    Ok(())
}

#[test]
fn a_hinge_at_its_lower_stop_needs_the_native_reaction_before_it_can_swing_free() -> Result<()> {
    let mut world = MultiFidelityBackend::new([0.; 3])?;
    let tip = world.spawn_articulation_link(sphere(0.25, [0.; 3]), Default::default(), None)?;
    let joint = world.add_limited_revolute(None, tip, [0.; 3], [0., 0., 1.], [0., 0.2])?;
    let site = ArticulatedContactSite {
        body: tip,
        local_point: [0.; 3],
    };
    let initial = world.state(tip);
    assert!(matches!(
        world.articulated_sweep(&[tip], DT),
        Err(PhysicsError::Unsupported { .. })
    ));
    assert!(matches!(
        world.prepare_articulated_contacts(&[site]),
        Err(PhysicsError::Unsupported { .. })
    ));
    assert_eq!(world.state(tip), initial);
    for _ in 0..10 {
        world.add_joint_effort(joint, -1.)?;
        world.step(DT)?;
    }
    assert!(world.joint_state(joint).unwrap().position.abs() < 1e-5);
    for _ in 0..10 {
        world.add_joint_effort(joint, 1.)?;
        world.step(DT)?;
    }
    assert!(world.joint_state(joint).unwrap().position > 0.001);
    let prepared = world.prepare_articulated_contacts(&[site])?;
    let before = prepared.sample().velocities[0][1];
    let impact = prepared.commit(&[[0., -0.02, 0.]])?;
    assert!(impact.after_velocities[0][1] < before);
    assert!((impact.after_velocities[0][1] - world.state(tip).unwrap().velocity[1]).abs() < 1e-12);
    Ok(())
}

#[test]
fn two_independent_fingers_can_exchange_equal_impulses_without_sharing_a_tree() -> Result<()> {
    let mut world = MultiFidelityBackend::new([0.; 3])?;
    let mut pair = |x: f64| -> Result<BodyId> {
        let body = world.spawn_articulation_link(sphere(x, [0.; 3]), Default::default(), None)?;
        world.add_reduced_revolute(None, body, [x + 0.2, 0., 0.], [0., 0., 1.])?;
        Ok(body)
    };
    let fingers = [pair(-0.4)?, pair(0.4)?];
    let sites = fingers.map(|body| ArticulatedContactSite {
        body,
        local_point: [0.; 3],
    });
    assert!(matches!(
        world.prepare_articulated_contacts(&sites),
        Err(PhysicsError::Unsupported { .. })
    ));
    assert!(matches!(
        world.articulated_sweep(&fingers, DT),
        Err(PhysicsError::Unsupported { .. })
    ));
    for (site, j) in sites.into_iter().zip([0.02, -0.02]) {
        let response = world
            .prepare_articulated_contacts(&[site])?
            .commit(&[[0., j, 0.]])?;
        assert!(response.kinetic_energy_change > 0.);
        assert!(
            (response.after_velocities[0][1] - world.state(site.body).unwrap().velocity[1]).abs()
                < 1e-12
        );
    }
    world.step(DT)?;
    let [left, right] = fingers.map(|f| world.state(f).unwrap());
    assert!(left.velocity[1] > 0. && (left.velocity[1] + right.velocity[1]).abs() < 1e-12);
    Ok(())
}

#[cfg(feature = "landing-audit")]
mod flat_sole {
    use super::*;
    use gz_physics_multifidelity::BoxContactActions;

    fn cuboid(x: f64, z: f64, half: [f64; 3], velocity: [f64; 3]) -> BodySpec {
        BodySpec {
            shape: Shape::Box { half_extents: half },
            mass: Some(1.),
            position: [x, 0., z],
            velocity,
        }
    }

    struct Sole {
        world: MultiFidelityBackend,
        foot: BodyId,
        upper: BodyId,
        pad: BodyId,
    }
    impl Sole {
        fn new(x: f64, z: f64, tilt: f64, velocity: [f64; 3], ideal: bool) -> Result<Self> {
            let mut world = MultiFidelityBackend::new([0., 0., -9.81])?;
            let q = RotationSpec {
                orientation: [0., (0.5 * tilt).sin(), 0., (0.5 * tilt).cos()],
                ..Default::default()
            };
            let foot = world.spawn_articulation_link(
                cuboid(x, z, [0.12, 0.08, 0.1], velocity),
                q,
                None,
            )?;
            let upper =
                world.spawn_articulation_link(cuboid(x, z + 0.32, [0.08; 3], velocity), q, None)?;
            let lock = world.add_limited_revolute(
                Some(foot),
                upper,
                [x, 0., z + 0.16],
                [0., 1., 0.],
                [0.; 2],
            )?;
            world.enable_exact_revolute_locks(foot)?;
            assert!(world.is_exact_revolute_lock(lock)?);
            let deck = cuboid(0., -0.1, [0.4, 0.4, 0.1], [-0.1, 0., 0.]);
            let pad = if ideal {
                world.spawn_ideal_landing_pad(deck)?
            } else {
                world.spawn_kinematic_link(deck, Default::default(), None)?
            };
            Ok(Self {
                world,
                foot,
                upper,
                pad,
            })
        }
        fn advance(&mut self) -> Result<gz_physics_multifidelity::BoxContactOutcome> {
            self.world.advance_box_contacts(
                DT,
                1,
                self.world.ordinary_contact_iterations(),
                BoxContactActions {
                    face_bearings: &[(self.foot, self.pad)],
                    ..Default::default()
                },
                None,
            )
        }
    }

    #[test]
    fn sliding_flat_sole_carries_weight_only_while_the_pressure_center_is_supported() -> Result<()>
    {
        let speed = 0.3;
        let mut s = Sole::new(0., 0.1, 0., [speed, 0., 0.], true)?;
        assert!(s.world.frictionless_face_now(s.foot, s.pad)?);
        assert!(s.world.frictionless_bearing_now(s.foot, s.pad, true)?);
        assert!(!s.world.frictionless_bearing_now(s.foot, s.pad, false)?);
        let receipt = s.advance()?;
        assert_eq!(receipt.interval.face_bearings.len(), 1);
        let span = receipt.interval.face_bearings[0];
        assert_eq!(span.duration, DT);
        assert!((span.normal_impulse - 2. * 9.81 * DT.as_secs_f64()).abs() < 1e-12);
        assert!((span.end_overlap.area - 4. * 0.12 * 0.08).abs() < 1e-12);
        for id in [s.foot, s.upper] {
            let state = s.world.state(id).unwrap();
            assert!((state.position[0] - speed * DT.as_secs_f64()).abs() < 1e-12);
            assert!(state.velocity[2].abs() < 1e-12);
        }

        let mut beyond = Sole::new(0.55, 0.1, 0., [speed, 0., 0.], true)?;
        assert!(
            beyond
                .world
                .frictionless_face_now(beyond.foot, beyond.pad)?
        );
        assert!(
            !beyond
                .world
                .frictionless_bearing_now(beyond.foot, beyond.pad, true)?
        );
        assert!(beyond.advance()?.interval.face_bearings.is_empty());
        assert!(
            (beyond.world.state(beyond.foot).unwrap().velocity[2] + 9.81 * DT.as_secs_f64()).abs()
                < 1e-10
        );
        Ok(())
    }

    #[test]
    fn touching_then_loaded_floor_owns_the_foot_impulse_until_liftoff() -> Result<()> {
        let mut s = Sole::new(0., 0.1, 0., [0.; 3], true)?;
        let site = ArticulatedContactSite {
            body: s.foot,
            local_point: [0., 0., -0.1],
        };
        assert!(matches!(
            s.world.articulated_sphere_geometry(s.foot),
            Err(PhysicsError::Unsupported { .. })
        ));
        assert!(matches!(
            s.world.articulated_sphere_geometry(s.pad),
            Err(PhysicsError::Unsupported { .. })
        ));
        assert!(matches!(
            s.world.prepare_articulated_contacts(&[site]),
            Err(PhysicsError::Unsupported { .. })
        ));
        assert!(matches!(
            s.world
                .prepare_articulated_contacts(&[ArticulatedContactSite {
                    body: s.pad,
                    ..site
                }]),
            Err(PhysicsError::Unsupported { .. })
        ));
        for _ in 0..4 {
            s.world.step(DT)?;
        }
        let before = s.world.state(s.foot);
        let incoming = s.world.rigid_contact_observations();
        let load: f64 = incoming
            .iter()
            .filter(|c| [c.a, c.b].contains(&s.foot) && [c.a, c.b].contains(&s.pad))
            .map(|c| c.normal_impulse)
            .sum();
        assert!((load - 2. * 9.81 * DT.as_secs_f64()).abs() < 1e-3);
        assert!(matches!(
            s.world.prepare_articulated_contacts(&[site]),
            Err(PhysicsError::Unsupported { .. })
        ));
        assert_eq!(s.world.state(s.foot), before);
        // Once the physical deck is removed, the same sole can receive an independent material impulse.
        assert!(s.world.remove(s.pad));
        s.world.step(DT)?;
        let momentum = |s: &Sole| {
            [s.foot, s.upper]
                .map(|id| s.world.state(id).unwrap().velocity[2])
                .into_iter()
                .sum::<f64>()
        };
        let before = momentum(&s);
        let pulse = 0.08;
        let op = s.world.prepare_articulated_contacts(&[site])?;
        let predicted =
            op.sample().velocities[0][2] + op.sample().mobility(0, 0).unwrap()[2][2] * pulse;
        let applied = op.commit(&[[0., 0., pulse]])?;
        assert!((applied.after_velocities[0][2] - predicted).abs() < 1e-12);
        assert!((momentum(&s) - before - pulse).abs() < 1e-10);
        Ok(())
    }

    #[test]
    fn tilting_lifting_and_surface_friction_change_which_contact_can_bear_load() -> Result<()> {
        let tilt: f64 = 0.12;
        let edge_z = 0.1 * tilt.cos() + 0.12 * tilt.sin();
        let mut edge = Sole::new(0., edge_z, tilt, [0.; 3], true)?;
        assert!(!edge.world.frictionless_face_now(edge.foot, edge.pad)?);
        assert!(
            edge.world
                .frictionless_bearing_now(edge.foot, edge.pad, false)?
        );
        assert!(edge.advance()?.interval.face_bearings.is_empty());
        assert!(edge.world.state(edge.foot).unwrap().angular_velocity[1].abs() > 1e-5);

        let mut lifting = Sole::new(0., 0.1, 0., [0., 0., 0.4], true)?;
        assert!(
            !lifting
                .world
                .frictionless_face_now(lifting.foot, lifting.pad)?
        );
        assert!(lifting.advance()?.interval.face_bearings.is_empty());
        assert!(lifting.world.state(lifting.foot).unwrap().position[2] > 0.1005);
        assert!(
            !lifting
                .world
                .frictionless_face_now(lifting.foot, lifting.pad)?
        );

        let mut rough = Sole::new(0., 0.1, 0., [0.3, 0., 0.], false)?;
        assert!(!rough.world.frictionless_face_now(rough.foot, rough.pad)?);
        assert!(rough.world.coplanar_face_now(rough.foot, rough.pad, true)?);
        assert!(
            !rough
                .world
                .frictionless_bearing_now(rough.foot, rough.pad, true)?
        );
        assert!(rough.advance()?.interval.face_bearings.is_empty());
        for _ in 0..5 {
            rough.world.step(DT)?;
        }
        assert!(rough.world.state(rough.foot).unwrap().velocity[0] < 0.29);
        Ok(())
    }
    #[test]
    fn rigid_flight_guard_falls_back_to_the_ordinary_loaded_multibody_solve() -> Result<()> {
        use gz_physics_multifidelity::{BoxTimingDecline, ReturnFeatureMode};
        let mut observed = Sole::new(0., 0.1, 0., [0.12, 0., 0.], true)?;
        let mut reference = Sole::new(0., 0.1, 0., [0.12, 0., 0.], true)?;
        for _ in 0..4 {
            observed.world.step(DT)?;
            reference.world.step(DT)?;
        }
        let pair = [(observed.foot, observed.pad)];
        let it = observed.world.ordinary_contact_iterations();
        let before = observed.world.state(observed.foot);
        let (paused, counts) = observed.world.step_returning_box_features(
            pair[0],
            Duration::ZERO,
            2,
            it,
            ReturnFeatureMode::FirstTravel,
            None,
        )?;
        assert_eq!(paused.native_steps, 0);
        assert_eq!(counts.requery, 0);
        assert_eq!(observed.world.state(observed.foot), before);
        let load = observed.world.advance_box_contacts(
            DT,
            2,
            it,
            BoxContactActions {
                guard_separated_flight: &pair,
                integrate_free_rotation: &pair,
                integrate_ballistic_translation: &pair,
                integrate_released_rotation: &pair,
                ..Default::default()
            },
            None,
        )?;
        let unguarded =
            reference
                .world
                .advance_box_contacts(DT, 2, it, Default::default(), None)?;
        assert_eq!(load.interval, unguarded.interval);
        let flight = load.flight.unwrap();
        assert_eq!(flight.decline, Some(BoxTimingDecline::GeneralizedContact));
        assert_eq!(flight.guarded, [false; 2]);
        assert_eq!(flight.ballistic_steps.unwrap(), [false; 2]);
        assert_eq!(flight.rotation_slices.unwrap(), [0; 2]);
        assert!(flight.released.unwrap().iter().all(|s| !s.integrated));
        assert_eq!(
            observed.world.state(observed.foot),
            reference.world.state(reference.foot)
        );
        assert_eq!(
            observed.world.state(observed.upper),
            reference.world.state(reference.upper)
        );

        // A controller retaining the original pair after a physical pad removal must not advance on its stale request.
        assert!(observed.world.remove(observed.pad));
        let saved = observed.world.state(observed.foot);
        assert!(matches!(
            observed.world.advance_box_contacts(
                DT,
                2,
                it,
                BoxContactActions {
                    guard_separated_flight: &pair,
                    ..Default::default()
                },
                None
            ),
            Err(PhysicsError::MissingBody)
        ));
        assert_eq!(observed.world.state(observed.foot), saved);
        observed.world.step(DT)?;
        assert!(observed.world.state(observed.foot).unwrap().velocity[2] < -0.01);
        Ok(())
    }

    #[test]
    fn an_external_lift_and_a_spinning_deck_each_require_the_full_ground_solve() -> Result<()> {
        for spinning_deck in [false, true] {
            let mut probed = Sole::new(0., 0.1, 0., [0.; 3], true)?;
            let mut ordinary = Sole::new(0., 0.1, 0., [0.; 3], true)?;
            for s in [&mut probed, &mut ordinary] {
                if spinning_deck {
                    let mut state = s.world.state(s.pad).unwrap();
                    state.angular_velocity = [0., 1., 0.];
                    s.world.set_body_state(s.pad, state)?;
                    assert!(!s.world.frictionless_face_now(s.foot, s.pad)?);
                    assert!(!s.world.frictionless_bearing_now(s.foot, s.pad, true)?);
                } else {
                    s.world.add_world_wrench(s.upper, [0., 0., 40.], [0.; 3])?;
                    assert!(s.world.frictionless_face_now(s.foot, s.pad)?);
                }
            }
            let receipt = probed.advance()?;
            assert!(receipt.interval.face_bearings.is_empty());
            ordinary.world.step(DT)?;
            for (a, b) in [
                (probed.foot, ordinary.foot),
                (probed.upper, ordinary.upper),
                (probed.pad, ordinary.pad),
            ] {
                assert_eq!(probed.world.state(a), ordinary.world.state(b));
            }
            if spinning_deck {
                assert!(probed.world.state(probed.foot).unwrap().angular_velocity[1].abs() > 1e-3);
            } else {
                let net = (40. - 2. * 9.81) * DT.as_secs_f64();
                let gained: f64 = [probed.foot, probed.upper]
                    .map(|id| probed.world.state(id).unwrap().velocity[2])
                    .iter()
                    .sum();
                assert!((gained - net).abs() < 1e-10);
            }
        }
        Ok(())
    }
}

#[test]
fn stationary_arm_prediction_requires_gravity_to_exert_no_hinge_torque() -> Result<()> {
    for (axis, balanced) in [([0., 0., 1.], true), ([0., 1., 0.], false)] {
        let mut world = MultiFidelityBackend::new([0., 0., -9.81])?;
        let link =
            world.spawn_articulation_link(sphere(0.25, [0.; 3]), Default::default(), None)?;
        let joint = world.add_reduced_revolute(None, link, [0.; 3], axis)?;
        let start = world.state(link).unwrap();
        if balanced {
            assert_eq!(world.articulated_translation(&[link], DT)?, [0.; 3]);
        } else {
            assert!(matches!(
                world.articulated_translation(&[link], DT),
                Err(PhysicsError::Unsupported { .. })
            ));
        }
        for _ in 0..10 {
            world.step(DT)?;
        }
        let end = world.state(link).unwrap();
        if balanced {
            assert!(
                end.position
                    .iter()
                    .zip(start.position)
                    .all(|(a, b)| (a - b).abs() < 1e-12)
            );
            assert!(world.joint_state(joint).unwrap().velocity.abs() < 1e-10);
        } else {
            assert!(end.position[2] < -0.001 && world.joint_state(joint).unwrap().velocity > 0.1);
        }
    }
    Ok(())
}

#[test]
fn rejected_fingertip_crossing_keeps_accepted_time_before_the_material_impulse() -> Result<()> {
    use std::ops::ControlFlow;
    let mut world = MultiFidelityBackend::new([0.; 3])?;
    let velocity = [0.5, 0., 0.];
    let palm = world.spawn_articulation_link(sphere(0., velocity), Default::default(), None)?;
    let tip = world.spawn_articulation_link(sphere(0.3, velocity), Default::default(), None)?;
    world.add_reduced_revolute(Some(palm), tip, [0.15, 0., 0.], [0., 0., 1.])?;
    let mut material = world.begin_articulated_material_interval(&[tip])?;
    let boundary = 0.30075 + 0.1;
    let mut inspect = |sites: &[([f64; 3], f64)]| -> Result<ControlFlow<(), ()>> {
        let (center, radius) = sites[0];
        Ok(if center[0] + radius >= boundary {
            ControlFlow::Break(())
        } else {
            ControlFlow::Continue(())
        })
    };
    assert!(material.inspect_step(DT / 2, &mut inspect)?.is_continue());
    let accepted = material.state(tip).unwrap();
    assert!((accepted.position[0] - 0.3005).abs() < 1e-12);
    assert!(material.inspect_step(DT / 2, &mut inspect)?.is_break());
    assert_eq!(material.state(tip), Some(accepted));
    {
        let mut trial = material.branch()?;
        // A material transaction for just the fingertip cannot deliver this impulse to its palm.
        let palm_site = ArticulatedContactSite {
            body: palm,
            local_point: [0.; 3],
        };
        assert!(matches!(
            trial.prepare(&[palm_site]),
            Err(PhysicsError::InvalidValue)
        ));
        let (crossing, radius) = trial.geometry_after(DT / 4)?[0];
        assert!((crossing[0] + radius - boundary).abs() < 1e-12);
        trial.step(DT / 4)?;
        let tip_site = ArticulatedContactSite {
            body: tip,
            local_point: [radius, 0., 0.],
        };
        let impulse = trial.prepare(&[tip_site])?.commit(&[[-1., 0., 0.]])?;
        // Two 1 kg links at 0.5 m/s lose all of their initial linear momentum.
        assert!(impulse.after_velocities[0][0].abs() < 1e-12);
        trial.commit();
    }
    material.commit();
    assert!(world.state(palm).unwrap().velocity[0].abs() < 1e-12);
    assert!((world.state(tip).unwrap().position[0] + 0.1 - boundary).abs() < 1e-12);
    Ok(())
}
