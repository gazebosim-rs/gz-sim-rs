// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn independent(row: usize) -> Result<(MultiFidelityBackend, Gripper)> {
    let mut engine = MultiFidelityBackend::new([0.; 3])?;
    let hand = Gripper::install(&mut engine, row)?;
    Ok((engine, hand))
}

#[test]
fn one_loaded_one_released_continue_after_wrong_member_is_rejected_in_either_lane() -> Result<()> {
    for loose in [0usize, 1] {
        let held = 1 - loose;
        let mut members = [independent(0)?, independent(1)?];
        for (world, hand) in &mut members {
            hand.drive(world, -6.)?;
            for _ in 0..300 {
                world.step(DT)?;
            }
        }
        for (i, (world, hand)) in members.iter_mut().enumerate() {
            if i == loose {
                hand.drive(world, 6.)?;
            }
            for _ in 0..200 {
                world.step(DT)?;
            }
        }
        let mut packets: [Vec<u8>; 2] = Default::default();
        for (i, (world, hand)) in members.iter().enumerate() {
            let warm = world.checkpoint_warm_grasp_member(hand.palm, hand.payload)?;
            let clear = world.checkpoint_clear_grasp_member(hand.palm, hand.payload)?;
            assert_eq!(warm.is_some(), i == held);
            assert_eq!(clear.is_some(), i == loose);
            packets[i] = warm.or(clear).unwrap();
            for &finger in &hand.fingers {
                let contact = world.payload_tree_reaction(finger, hand.payload)?;
                assert_eq!(contact.normal_impulse > 0., i == held);
            }
            // An attached workpiece cannot be stripped from a motorized tree.
            let detached = world.detached_grasp_tree_image(hand.payload);
            if i == loose {
                let mut bare = MultiFidelityBackend::new([0.; 3])?;
                let (palm, fingers, jaws) = articulated_links(&mut bare, i)?;
                bare.restore_motor_revolute_tree(&detached?)?;
                for (a, b) in [palm, fingers[0], fingers[1]].into_iter().zip([
                    hand.palm,
                    hand.fingers[0],
                    hand.fingers[1],
                ]) {
                    assert_eq!(bare.state(a).unwrap(), world.state(b).unwrap());
                }
                for (a, b) in jaws.into_iter().zip(hand.jaws) {
                    assert_eq!(bare.joint_state(a), world.joint_state(b));
                    assert_eq!(
                        bare.motor_revolute_velocity(a)?,
                        world.motor_revolute_velocity(b)?
                    );
                }
            } else {
                assert!(detached.is_err());
            }
        }
        let (mut recovered, hands) = fleet()?;
        let (mut reference, other) = fleet()?;
        let groups = hands.map(|h| (h.palm, h.payload));
        let valid = [packets[0].as_slice(), packets[1].as_slice()];
        assert!(
            recovered
                .prepare_warm_grasp_fleet(&groups, [valid[1], valid[0]])
                .is_err()
        );
        // A repeated member has a valid first slot. Reject the second slot without
        // committing the first member's cached contact or motor state.
        assert!(
            recovered
                .prepare_warm_grasp_fleet(&groups, [valid[0], valid[0]])
                .is_err()
        );
        // The valid single-robot save has the wrong construction for a two-robot world.
        let single = members[held].0.checkpoint_grasp_revolute_tree()?;
        assert!(recovered.restore_grasp_fleet(&groups, &single).is_err());
        for i in 0..2 {
            hands[i].assert_same(&recovered, other[i], &reference)?;
        }
        reference.prepare_warm_grasp_fleet(&other.map(|h| (h.palm, h.payload)), valid)?;
        let whole = reference.checkpoint_grasp_fleet(&other.map(|h| (h.palm, h.payload)))?;
        let wrong_payloads = [
            (hands[0].palm, hands[1].payload),
            (hands[1].palm, hands[0].payload),
        ];
        assert!(
            recovered
                .restore_grasp_fleet(&wrong_payloads, &whole)
                .is_err()
        );
        recovered.prepare_warm_grasp_fleet(&groups, valid)?;
        for i in 0..2 {
            hands[i].assert_same(&recovered, members[i].1, &members[i].0)?;
        }
        for world in [&mut recovered, &mut reference] {
            world.add_joint_effort(hands[held].jaws[0], 0.21)?;
        }
        let mut payload_peak = 0.0_f64;
        let mut shear_peak = 0.0_f64;
        let mut observed_shear = false;
        let mut impact_restart: Option<(MultiFidelityBackend, [Gripper; 2])> = None;
        let mut resumed_steps = 0;
        // Move the free payload above the fingers, then deliver an offset impact
        // to the held payload. Each change of velocity comes from a finite impulse.
        for tick in 0..700 {
            if matches!(tick, 0 | 150 | 350) {
                let flying = reference.state(other[loose].payload).unwrap();
                let target = reference.state(other[held].payload).unwrap().position;
                let (goal, seconds) = match tick {
                    0 => (
                        [
                            flying.position[0],
                            flying.position[1],
                            flying.position[2] + 0.60,
                        ],
                        0.15,
                    ),
                    150 => ([target[0] + 0.04, target[1], target[2] + 0.60], 0.20),
                    _ => (target, 0.10),
                };
                let impulse = std::array::from_fn(|k| {
                    0.72 * ((goal[k] - flying.position[k]) / seconds - flying.velocity[k])
                });
                for world in [&mut recovered, &mut reference] {
                    world.apply_impulse(hands[loose].payload, impulse, [0.; 3])?;
                }
            }
            reference.step(DT)?;
            recovered.step(DT)?;
            if let Some((restarted, copy)) = &mut impact_restart {
                restarted.step(DT)?;
                resumed_steps += 1;
                for i in 0..2 {
                    copy[i].assert_same(restarted, other[i], &reference)?;
                }
                let reaction =
                    restarted.sphere_pair_reaction(copy[loose].payload, copy[held].payload)?;
                assert!(reaction.same_bits(
                    &reference.sphere_pair_reaction(other[loose].payload, other[held].payload)?
                ));
            }
            for i in 0..2 {
                hands[i].assert_same(&recovered, other[i], &reference)?;
            }
            for id in [
                hands[held].payload,
                hands[held].fingers[0],
                hands[held].fingers[1],
            ] {
                let impulse = recovered.sphere_pair_reaction(hands[loose].payload, id)?;
                assert!(
                    impulse.same_bits(&reference.sphere_pair_reaction(hands[loose].payload, id)?)
                );
                let legacy = recovered.sphere_pair_reaction_legacy(hands[loose].payload, id)?;
                assert!(
                    legacy.same_bits(
                        &reference.sphere_pair_reaction_legacy(hands[loose].payload, id)?
                    )
                );
                if id == hands[held].payload {
                    observed_shear |= impulse.tangent_impulse != legacy.tangent_impulse;
                    if impact_restart.is_none() && impulse.normal_impulse > 0. && observed_shear {
                        // Capture during the payload strike. The following motion is entirely free
                        // of new inputs, so a fresh pair can follow it through separation.
                        assert!(tick > 350);
                        let image = recovered.checkpoint_grasp_fleet(&groups)?;
                        let (mut restarted, copy) = unobserved_fleet()?;
                        let ids = copy.map(|h| (h.palm, h.payload));
                        let initial = restarted.state(copy[loose].payload);
                        assert!(restarted.restore_grasp_fleet(&ids, &image).is_err());
                        assert_eq!(restarted.state(copy[loose].payload), initial);
                        assert!(
                            restarted
                                .configure_grasp_payload_pair([
                                    copy[held].payload,
                                    copy[held].payload
                                ])
                                .is_err()
                        );
                        assert!(
                            restarted
                                .configure_grasp_payload_pair([
                                    copy[held].fingers[0],
                                    copy[loose].payload
                                ])
                                .is_err()
                        );
                        restarted
                            .configure_grasp_payload_pair([copy[1].payload, copy[0].payload])?;
                        restarted.restore_grasp_fleet(&ids, &image)?;
                        let restored = restarted
                            .sphere_pair_reaction(copy[loose].payload, copy[held].payload)?;
                        assert!(restored.same_bits(&impulse));
                        impact_restart = Some((restarted, copy));
                    }
                    payload_peak = payload_peak.max(impulse.normal_impulse);
                    shear_peak = shear_peak.max(
                        impulse
                            .tangent_impulse
                            .into_iter()
                            .map(|v| v * v)
                            .sum::<f64>()
                            .sqrt(),
                    );
                }
            }
        }
        println!(
            "released member {loose}, payload contact peaks {payload_peak} normal, {shear_peak} tangential N s"
        );
        assert!(payload_peak > 0. && shear_peak > 0. && observed_shear);
        assert!(resumed_steps >= 100);
    }
    Ok(())
}

#[test]
fn loaded_single_gripper_restores_the_motor_and_bounds_of_its_moving_workpiece() -> Result<()> {
    let (mut direct, hand) = independent(0)?;
    hand.drive(&mut direct, -6.)?;
    for _ in 0..300 {
        direct.step(DT)?;
    }
    direct.add_joint_effort(hand.jaws[1], 0.35)?;
    let saved = direct.checkpoint_grasp_revolute_tree()?;
    let member = direct
        .checkpoint_warm_grasp_member(hand.palm, hand.payload)?
        .unwrap();
    let (mut resumed, copy) = independent(0)?;
    assert!(resumed.restore_grasp_revolute_tree(&member).is_err());
    resumed.restore_grasp_revolute_tree(&saved)?;
    copy.assert_same(&resumed, hand, &direct)?;
    for _ in 0..25 {
        resumed.step(DT)?;
        direct.step(DT)?;
        copy.assert_same(&resumed, hand, &direct)?;
        let bounds = resumed.grasp_collision_bounds(copy.payload, DT)?;
        assert_eq!(bounds, direct.grasp_collision_bounds(hand.payload, DT)?);
        let state = resumed.state(copy.payload).unwrap();
        let padding =
            MultiFidelityBackend::minimum_grasp_sweep_padding([0.; 3], state.angular_velocity);
        assert!(padding > 0.);
        let p = state.position;
        for (i, x) in p.into_iter().enumerate() {
            assert!(bounds.0[i] <= x - 0.16 - padding && bounds.1[i] >= x + 0.16 + padding);
        }
    }
    Ok(())
}

#[test]
fn independently_saved_hands_cannot_hide_a_new_contact_between_their_payloads() -> Result<()> {
    let (mut held, grip) = independent(0)?;
    let (mut loose, open) = independent(1)?;
    grip.drive(&mut held, -6.)?;
    open.drive(&mut loose, 6.)?;
    for _ in 0..300 {
        held.step(DT)?;
        loose.step(DT)?;
    }
    let supported = held
        .checkpoint_warm_grasp_member(grip.palm, grip.payload)?
        .unwrap();
    let target = held.state(grip.payload).unwrap().position;
    let initial = loose.state(open.payload).unwrap().position;
    // Move the loose sphere clear of its own fingers before approaching the held
    // sphere from above. The two source worlds cannot observe each other's impact.
    let fly_to = |world: &mut MultiFidelityBackend, goal: [f64; 3], ticks: usize| -> Result<()> {
        let state = world.state(open.payload).unwrap();
        let seconds = DT.as_secs_f64() * ticks as f64;
        let impulse = std::array::from_fn(|i| {
            0.72 * ((goal[i] - state.position[i]) / seconds - state.velocity[i])
        });
        world.apply_impulse(open.payload, impulse, [0.; 3])?;
        for _ in 0..ticks {
            world.step(DT)?;
        }
        Ok(())
    };
    fly_to(&mut loose, [initial[0], initial[1], target[2] + 0.65], 150)?;
    fly_to(&mut loose, [target[0], target[1], target[2] + 0.65], 200)?;
    let before_contact = loose
        .checkpoint_clear_grasp_member(open.palm, open.payload)?
        .unwrap();
    fly_to(&mut loose, [target[0], target[1], target[2] + 0.28], 70)?;
    let separation = loose.state(open.payload).unwrap().position[2] - target[2];
    assert!(separation > 0. && separation < 0.32);
    let overlapping = loose
        .checkpoint_clear_grasp_member(open.palm, open.payload)?
        .unwrap();
    let (mut destination, hands) = fleet()?;
    let groups = hands.map(|h| (h.palm, h.payload));
    let initial_pose = destination.state(hands[0].payload);
    let rejected = destination
        .prepare_warm_grasp_fleet(&groups, [&supported, &overlapping])
        .unwrap_err();
    assert!(
        rejected
            .to_string()
            .contains("unrepresented destination contact"),
        "{rejected}"
    );
    assert_eq!(destination.state(hands[0].payload), initial_pose);
    destination.prepare_warm_grasp_fleet(&groups, [&supported, &before_contact])?;
    destination.step(DT)?;
    held.step(DT)?;
    hands[0].assert_same(&destination, grip, &held)?;
    Ok(())
}

#[test]
fn restoring_open_grippers_respects_the_destinations_pending_motor_and_effort() -> Result<()> {
    let mut members = [independent(0)?, independent(1)?];
    let mut packets = Vec::new();
    for (world, hand) in &mut members {
        hand.drive(world, 6.)?;
        for _ in 0..240 {
            world.step(DT)?;
        }
        packets.push(
            world
                .checkpoint_clear_grasp_member(hand.palm, hand.payload)?
                .unwrap(),
        );
    }
    let images = [&packets[0][..], &packets[1][..]];
    let (mut donor, donor_hands) = fleet()?;
    let donor_groups = donor_hands.map(|h| (h.palm, h.payload));
    donor.restore_clear_grasp_fleet(&donor_groups, images)?;
    let full = donor.checkpoint_grasp_fleet(&donor_groups)?;

    let (mut receiver, hands) = fleet()?;
    let groups = hands.map(|h| (h.palm, h.payload));
    hands[1].drive(&mut receiver, -1.5)?;
    let (mut reference, other) = fleet()?;
    other[1].drive(&mut reference, -1.5)?;
    assert!(receiver.restore_clear_grasp_fleet(&groups, images).is_err());
    for i in 0..2 {
        hands[i].assert_same(&receiver, other[i], &reference)?;
    }
    let effort = 0.37;
    receiver.add_joint_effort(hands[1].jaws[0], effort)?;
    reference.add_joint_effort(other[1].jaws[0], effort)?;
    assert!(receiver.restore_clear_grasp_fleet(&groups, images).is_err());
    assert!(receiver.restore_grasp_fleet(&groups, &full).is_err());
    assert_eq!(
        receiver.pending_joint_effort(hands[1].jaws[0]),
        Some(effort)
    );
    for _ in 0..20 {
        receiver.step(DT)?;
        reference.step(DT)?;
        for i in 0..2 {
            hands[i].assert_same(&receiver, other[i], &reference)?;
        }
    }
    assert_eq!(receiver.pending_joint_effort(hands[1].jaws[0]), None);

    let (mut replacement, spare) = fleet()?;
    let spare_groups = spare.map(|h| (h.palm, h.payload));
    let initial_payload = replacement.state(spare[0].payload);
    for groups in [
        [spare_groups[1], spare_groups[0]],
        [spare_groups[0], spare_groups[0]],
        [(spare[0].fingers[0], spare[0].payload), spare_groups[1]],
    ] {
        assert!(
            replacement
                .restore_clear_grasp_fleet(&groups, images)
                .is_err()
        );
        assert!(replacement.restore_grasp_fleet(&groups, &full).is_err());
        assert_eq!(replacement.state(spare[0].payload), initial_payload);
    }
    replacement.restore_grasp_fleet(&spare_groups, &full)?;
    for _ in 0..32 {
        donor.step(DT)?;
        replacement.step(DT)?;
        for i in 0..2 {
            spare[i].assert_same(&replacement, donor_hands[i], &donor)?;
        }
    }
    Ok(())
}
