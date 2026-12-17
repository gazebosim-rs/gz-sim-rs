// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_physics::BodyId;
use gz_physics_multifidelity::{ArticulationTier, MultiFidelityBackend};
use gz_sim_scene::{BodyHandle, joint_posture::PostureController, set_model_fidelity};

fn world() -> String {
    deck_walk().replace(
        r#"count="1""#,
        r#"count="2" sense_terrain="true" track_touchdown="true" soft_touchdown="true" planted_transfer="true""#,
    )
}

fn controller(sim: &Simulation, id: u64) -> &PostureController {
    sim.world().resource::<JointPostures>().get(id).unwrap()
}

fn body(sim: &Simulation, name: &str) -> BodyId {
    let entity = entity_by_id(sim.world(), public_id(sim, name)).unwrap();
    sim.world().get::<BodyHandle>(entity).unwrap().id()
}

#[test]
fn weight_acceptance_requires_a_current_soft_approach() -> Result<()> {
    let xml = world();
    for bad in [
        xml.replace(r#"planted_transfer="true""#, r#"planted_transfer="yes""#),
        xml.replace(r#"soft_touchdown="true""#, ""),
    ] {
        assert!(matches!(load(&bad), Err(LoadError::JointPosture { .. })));
    }
    let mut sim = load(&xml)?;
    let id = public_id(&sim, "default::humanoid");
    sim.step_exact(1)?;
    let mut states = sim.world_mut().resource_mut::<JointPostures>();
    let posture = states.get_mut(id).unwrap();
    assert!(posture.set_planted_transfer_for_step(1, true).is_err());
    posture.set_soft_touchdown_for_step(0, false)?;
    assert!(posture.set_planted_transfer_for_step(0, true).is_err());
    posture.set_touchdown_tracking_for_step(0, false)?;
    assert!(posture.set_planted_transfer_for_step(0, true).is_err());
    posture.set_touchdown_tracking_for_step(0, true)?;
    posture.set_soft_touchdown_for_step(0, true)?;
    posture.set_planted_transfer_for_step(0, false)?;
    set_model_fidelity(&mut sim, id, ArticulationTier::Dynamic)?;
    sim.step_exact(2400)?;
    // The ordinary handoff has already happened. A late override must not
    // treat a standing load as a new landing.
    let mut states = sim.world_mut().resource_mut::<JointPostures>();
    let posture = states.get_mut(id).unwrap();
    assert!(posture.planted_transfer().is_none());
    assert!(posture.set_planted_transfer_for_step(0, true).is_err());
    Ok(())
}

#[test]
fn a_recovery_landing_takes_priority_over_planted_transfer() -> Result<()> {
    let push = r#"<plugin filename="gz-sim-scheduled-link-force-system" name="gz::sim::systems::ScheduledLinkForce"><force link="default::humanoid::chest" begin_tick="1470" end_tick="1570" xyz="0 -150 0"/></plugin>"#;
    let xml = world().replacen("<plugin ", &format!("{push}<plugin "), 1);
    let mut sim = load(&xml)?;
    let id = public_id(&sim, "default::humanoid");
    let foot = body(&sim, "default::humanoid::right_foot");
    set_model_fidelity(&mut sim, id, ArticulationTier::Dynamic)?;
    sim.step_exact(1630)?;
    let mut recovered = false;
    for _ in 0..455 {
        let prior = sim
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<MultiFidelityBackend>()
            .unwrap()
            .upward_fixed_impulse(foot)?;
        sim.step_exact(1)?;
        let post = controller(&sim, id);
        if post.soft_touchdown().is_none() {
            assert!(post.planted_transfer().is_none());
            recovered |= prior > 0.001;
        }
    }
    assert!(recovered);
    Ok(())
}

#[test]
fn both_legs_accept_weight_only_after_touchdown_and_reproduce_after_reset() -> Result<()> {
    let mut sim = load(&world())?;
    let id = public_id(&sim, "default::humanoid");
    let mut history = vec![];
    for matched in [false, true] {
        let floor = body(&sim, "default::floor::ground");
        set_model_fidelity(&mut sim, id, ArticulationTier::Dynamic)?;
        sim.set_paused(true);
        let mut run = vec![];
        for (step, name) in [(0, "right"), (1, "left")] {
            let foot = body(&sim, &format!("default::humanoid::{name}_foot"));
            let start = u64::from(step) * 3000 + 1700;
            sim.step_exact(start - sim.elapsed().as_millis() as u64)?;
            let post = controller(&sim, id);
            assert!(post.planted_transfer().is_none());
            assert!(post.touchdown_tracking().is_some());
            // Disable only the first placement in the matched replay.
            let matched_step = matched && step == 0;
            if matched_step {
                sim.world_mut()
                    .resource_mut::<JointPostures>()
                    .get_mut(id)
                    .unwrap()
                    .set_planted_transfer_for_step(step, false)?;
            }
            let reaction = |sim: &Simulation| {
                sim.world()
                    .resource::<PhysicsBackend>()
                    .downcast_ref::<MultiFidelityBackend>()
                    .unwrap()
                    .normal_reaction_on(foot, floor)
                    .unwrap()
                    .unwrap()
                    .impulse[2]
            };
            let mut last_reach = None;
            while reaction(&sim) <= 0.001 {
                assert!((sim.elapsed().as_millis() as u64) < start + 650);
                sim.step_exact(1)?;
                let post = controller(&sim, id);
                if let Some(q) = post.touchdown_tracking() {
                    last_reach = Some(q.correction_m);
                }
                assert!(post.planted_transfer().is_none());
            }
            let touch = sim.elapsed().as_millis() as u64;
            let reach = last_reach.ok_or("missing airborne tracking")?;
            if matched_step {
                sim.world_mut()
                    .resource_mut::<JointPostures>()
                    .get_mut(id)
                    .unwrap()
                    .set_planted_transfer_for_step(step, true)?;
            }
            for age in 1..750 {
                let impulse = reaction(&sim);
                let incoming = sim
                    .world()
                    .resource::<PhysicsBackend>()
                    .state(foot)
                    .unwrap();
                sim.step_exact(1)?;
                let post = controller(&sim, id);
                let command = *post.planted_transfer().ok_or("missing landing command")?;
                assert!(post.touchdown_tracking().is_none());
                assert_eq!(command.touchdown_tick, touch);
                assert_eq!(
                    (command.step_index, command.swing_foot),
                    (step, 1 - usize::from(step))
                );
                assert_eq!(command.previous_impulse_ns, impulse);
                let ease = |t: f64| {
                    (t.clamp(0., 1.) * std::f64::consts::FRAC_PI_2)
                        .sin()
                        .powi(2)
                };
                let t = f64::from(age);
                let rise = ease(t / 75.);
                let fade = ease((750. - t) / 250.);
                assert!((command.extension_m - 0.00125 * rise * fade).abs() < 1e-14);
                assert!((command.minimum_share - 0.22 * rise * fade).abs() < 1e-14);
                let error = post.foothold_decision().unwrap().chosen_x_m - incoming.position[0];
                let axis = DQuat::from_array(incoming.orientation) * DVec3::X;
                let carry = 0.25 * reach * ease((20. - t) / 20.);
                let dx = carry + 5. * rise * error * axis.x / axis.x.hypot(axis.y);
                assert!(
                    (command.horizontal_adjustment_m - dx.clamp(-0.016, 0.016) * fade).abs()
                        < 1e-14
                );
                run.push((command, incoming));
                if age == 1 {
                    sim.tick()?;
                    assert_eq!(controller(&sim, id).planted_transfer(), Some(&command));
                }
            }
            sim.step_exact(1)?;
            assert!(controller(&sim, id).planted_transfer().is_none());
        }
        if matched {
            assert_eq!(run, history);
        } else {
            history = run;
        }
        reset_loaded_world(&mut sim, |_| ())?;
        assert!(controller(&sim, id).planted_transfer().is_none());
    }
    Ok(())
}

#[test]
fn return_cushion_requires_active_weight_acceptance_and_resets() -> Result<()> {
    let xml = world().replace(
        "planted_transfer=\"true\"",
        "planted_transfer=\"true\" cushion_recontact=\"true\"",
    );
    for bad in [
        xml.replace("cushion_recontact=\"true\"", "cushion_recontact=\"yes\""),
        xml.replace("planted_transfer=\"true\"", ""),
    ] {
        assert!(matches!(load(&bad), Err(LoadError::JointPosture { .. })));
    }
    let mut sim = load(&xml)?;
    let id = public_id(&sim, "default::humanoid");
    set_model_fidelity(&mut sim, id, ArticulationTier::Dynamic)?;
    sim.set_paused(true);
    sim.step_exact(1700)?;
    {
        let mut states = sim.world_mut().resource_mut::<JointPostures>();
        let walk = states.get_mut(id).unwrap();
        assert!(walk.set_recontact_cushion_for_step(1, true).is_err());
        assert!(walk.set_recontact_cushion_for_step(0, true).is_err());
        assert!(walk.recontact_cushion().is_none());
        assert!(walk.repeated_reaction_filter_adjustment_m().is_none());
        assert!(walk.settling_support_adjustment().is_none());
    }
    while controller(&sim, id).planted_transfer().is_none() {
        assert!(sim.elapsed().as_millis() < 2400);
        sim.step_exact(1)?;
    }
    let first = *controller(&sim, id).planted_transfer().unwrap();
    assert!(controller(&sim, id).recontact_cushion().is_none());
    {
        let mut states = sim.world_mut().resource_mut::<JointPostures>();
        let walk = states.get_mut(id).unwrap();
        walk.set_recontact_cushion_for_step(0, false)?;
        walk.set_planted_transfer_for_step(0, false)?;
        assert!(walk.set_recontact_cushion_for_step(0, true).is_err());
        walk.set_planted_transfer_for_step(0, true)?;
        walk.set_recontact_cushion_for_step(0, true)?;
    }
    sim.tick()?;
    assert_eq!(controller(&sim, id).planted_transfer(), Some(&first));
    assert!(controller(&sim, id).recontact_cushion().is_none());
    sim.step_exact(750)?;
    assert!(controller(&sim, id).recontact_cushion().is_none());
    assert!(
        sim.world_mut()
            .resource_mut::<JointPostures>()
            .get_mut(id)
            .unwrap()
            .set_recontact_cushion_for_step(0, true)
            .is_err()
    );
    reset_loaded_world(&mut sim, |_| ())?;
    assert!(
        controller(&sim, id)
            .repeated_reaction_filter_adjustment_m()
            .is_none()
    );
    assert!(controller(&sim, id).settling_support_adjustment().is_none());
    assert!(controller(&sim, id).planted_transfer().is_none());
    assert!(controller(&sim, id).recontact_cushion().is_none());
    Ok(())
}

#[test]
fn lowering_the_support_triggers_a_causal_motor_command_on_a_descending_foot() -> Result<()> {
    let xml = world().replace(r#"recovery_landing="true""#, r#"recovery_landing="false""#);
    let mut sim = load(&xml)?;
    let id = public_id(&sim, "default::humanoid");
    let mut first = None;
    for _ in 0..2 {
        let floor = public_id(&sim, "default::floor");
        let link = public_id(&sim, "default::humanoid::right_foot");
        let foot = body(&sim, "default::humanoid::right_foot");
        set_model_fidelity(&mut sim, id, ArticulationTier::Dynamic)?;
        sim.set_paused(true);
        sim.step_exact(1700)?;
        while controller(&sim, id).planted_transfer().is_none() {
            assert!(sim.elapsed().as_millis() < 2400);
            sim.step_exact(1)?;
        }
        // Drop the supporting surface and apply one downward force pulse to
        // make a reproducible closing velocity while the sole is in free space.
        let mut terrain = gz_sim_scene::model_state(&sim, floor)?;
        terrain.translation[2] -= 0.06;
        gz_sim_scene::set_model_state(&mut sim, floor, terrain)?;
        queue_link_world_wrench(&mut sim, link, [0., 0., -3500.], [0.; 3])?;
        sim.step_exact(1)?;
        let tick = sim.elapsed().as_millis() as u64;
        let native = sim
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<MultiFidelityBackend>()
            .unwrap();
        let impulse = native.upward_fixed_impulse(foot)?;
        let vz = sim
            .world()
            .resource::<PhysicsBackend>()
            .state(foot)
            .unwrap()
            .velocity[2];
        assert!(
            impulse <= 0.001 && vz < -0.115,
            "gap {impulse} Ns at {vz} m/s"
        );
        assert!(controller(&sim, id).recontact_cushion().is_none());
        sim.world_mut()
            .resource_mut::<JointPostures>()
            .get_mut(id)
            .unwrap()
            .set_recontact_cushion_for_step(0, true)?;
        sim.tick()?;
        assert!(controller(&sim, id).recontact_cushion().is_none());
        sim.step_exact(1)?;
        let command = *controller(&sim, id)
            .recontact_cushion()
            .ok_or("missing return command")?;
        assert_eq!(
            (
                command.step_index,
                command.swing_foot,
                command.unloaded_tick
            ),
            (0, 1, tick)
        );
        assert_eq!(command.previous_impulse_ns, impulse);
        assert!(command.height_adjustment_m < 0.);
        if let Some(previous) = first {
            assert_eq!(command, previous);
        }
        if first.is_some() {
            // The swing leg is still present; if its partner disappears the
            // return controller cannot estimate the total supporting impulse.
            let opposite = body(&sim, "default::humanoid::left_foot");
            assert!(
                sim.world_mut()
                    .resource_mut::<PhysicsBackend>()
                    .remove(opposite)
            );
            assert!(sim.step_exact(1).is_err());
            break;
        }
        first = Some(command);
        reset_loaded_world(&mut sim, |_| ())?;
        assert!(controller(&sim, id).recontact_cushion().is_none());
    }
    Ok(())
}
