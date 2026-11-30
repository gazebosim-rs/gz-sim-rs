// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
#[ignore = "requires GZ_MOVING_TEST_WORKER pointing to the native physics worker"]
fn both_hinge_lanes_reject_out_of_order_work_and_preserve_the_ground_reaction()
-> Result<(), Box<dyn std::error::Error>> {
    let exe = std::env::var_os("GZ_MOVING_TEST_WORKER").expect("qualified native worker");
    let exe = Path::new(&exe);
    let dir = tempfile::tempdir()?;
    let lease_path = dir.path().join("hinge.slot");
    assert!(lease(Path::new("relative.slot")).is_err());
    assert!(HingePeer::spawn(exe, 345, 8, &spec(), &lease_path).is_err());
    assert!(HingePeer::spawn(exe, 345, 2, &spec(), Path::new("relative")).is_err());
    for ground in [
        None,
        Some(crate::articulation::ArticulationGroundSpec {
            link_id: 1,
            size: [4., 6.],
            height: -0.1,
            gravity_z: -9.81,
        }),
    ] {
        let spec = ArticulationSpec { ground, ..spec() };
        let mut reference = NativeArticulation::new(&spec)?;
        let mut peer = HingePeer::spawn(exe, 345, 2, &spec, &lease_path)?;
        let cold = reference.capture()?;
        let stage = request(
            1,
            0,
            0,
            HingeCommand::Stage {
                image: cold.clone(),
            },
        );
        for unrelated in [
            HingeRequest {
                worker: 1,
                ..stage.clone()
            },
            HingeRequest {
                run: 346,
                ..stage.clone()
            },
            request(1, 0, u64::MAX, HingeCommand::Advance),
            request(1, 0, 0, HingeCommand::Observe),
        ] {
            assert!(peer.call(&unrelated).is_err());
        }
        let staged = peer.call(&stage)?;
        assert_eq!(staged.image, cold);
        let activated = peer.call(&request(
            2,
            0,
            0,
            HingeCommand::Activate {
                digest: Sha256::digest(&cold).into(),
            },
        ))?;
        assert_eq!(activated.state, Some(reference.observe()));
        assert!(
            peer.call(&request(
                3,
                0,
                0,
                HingeCommand::QueueEffort {
                    joint_id: spec.links[0].id,
                    effort: -0.5
                }
            ))
            .is_err()
        );
        let torque = request(
            3,
            0,
            0,
            HingeCommand::QueueEffort {
                joint_id: spec.joint_id,
                effort: -0.5,
            },
        );
        reference.effort(spec.joint_id, -0.5)?;
        let held = peer.call(&torque)?;
        assert_eq!(held.image, reference.capture()?);
        assert_eq!(held.image, peer.call(&torque)?.image);
        reference.advance()?;
        let step = request(4, 0, 0, HingeCommand::Advance);
        let landed = peer.call(&step)?;
        assert_eq!(landed.state, Some(reference.observe()));
        assert_eq!(landed.image, reference.capture()?);
        if ground.is_some() {
            assert!(
                landed
                    .state
                    .unwrap()
                    .ground_reactions
                    .unwrap()
                    .iter()
                    .any(|r| r.normal_impulse > 0.)
            );
        }
        let stale = request(
            5,
            0,
            1,
            HingeCommand::Fence {
                digest: Sha256::digest(&cold).into(),
            },
        );
        assert!(peer.call(&stale).is_err());
        let observed = peer.call(&request(5, 0, 1, HingeCommand::Observe))?;
        assert_eq!(observed.image, landed.image);
        let fenced = peer.call(&request(
            6,
            0,
            1,
            HingeCommand::Fence {
                digest: Sha256::digest(&landed.image).into(),
            },
        ))?;
        assert!(fenced.image.is_empty() && fenced.state.is_none());
        drop(peer);

        let mut successor = HingePeer::spawn(exe, 345, 2, &spec, &lease_path)?;
        let staged = successor.call(&request(
            1,
            1,
            1,
            HingeCommand::Stage {
                image: landed.image.clone(),
            },
        ))?;
        assert_eq!(staged.state, landed.state);
        successor.call(&request(
            2,
            1,
            1,
            HingeCommand::Activate {
                digest: Sha256::digest(&landed.image).into(),
            },
        ))?;
        reference.advance()?;
        let next = successor.call(&request(3, 1, 1, HingeCommand::Advance))?;
        assert_eq!(next.image, reference.capture()?);
        assert_eq!(next.state, Some(reference.observe()));
    }
    Ok(())
}

/// Keep the supervisor's input open until the refusal is observed. Dropping it
/// sooner would turn a bad launch into an ordinary owner-loss shutdown.
fn rejected_launch(
    exe: &Path,
    profile: Profile,
    slot: u8,
    seed: &[u8],
    lose_ready_pipe: bool,
) -> Result<String, Box<dyn std::error::Error + Send + Sync>> {
    let mut child = ChildGuard(
        Command::new(exe)
            .args([
                "--run",
                "345",
                "--worker",
                &slot.to_string(),
                profile.flag(),
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()?,
    );
    let mut output = child.0.stdout.take().unwrap();
    let mut input = child.0.stdin.take().unwrap();
    if slot < 8 {
        let mut offer = vec![0; profile.offer().len()];
        output.read_exact(&mut offer)?;
        assert_eq!(offer, profile.offer());
        if lose_ready_pipe {
            drop(output);
        }
        input.write_all(seed)?;
        input.write_all(b"\n")?;
        input.flush()?;
    }
    let limit = Instant::now() + START_TIMEOUT;
    loop {
        if let Some(status) = child.0.try_wait()? {
            assert!(!status.success());
            break;
        }
        assert!(Instant::now() < limit, "worker did not refuse the launch");
        thread::sleep(Duration::from_millis(2));
    }
    let mut reason = String::new();
    child.0.stderr.take().unwrap().read_to_string(&mut reason)?;
    Ok(reason)
}

#[test]
#[ignore = "requires GZ_MOVING_TEST_WORKER pointing to the native physics worker"]
fn failed_hinge_launches_and_stale_clients_leave_the_loaded_owner_recoverable()
-> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let path = std::env::var_os("GZ_MOVING_TEST_WORKER").expect("qualified native worker");
    let exe = Path::new(&path);
    let temp = tempfile::tempdir()?;
    let slot = temp.path().join("owner.slot");
    let candidate_slot = temp.path().join("candidate.slot");
    let spec = ArticulationSpec {
        ground: Some(crate::articulation::ArticulationGroundSpec {
            link_id: 1,
            size: [4., 6.],
            height: -0.1,
            gravity_z: -9.81,
        }),
        ..spec()
    };
    let mut native = NativeArticulation::new(&spec)?;
    let mut owner = HingePeer::spawn(exe, 345, 2, &spec, &slot)?;
    let image = native.capture()?;
    owner.call(&request(
        1,
        0,
        0,
        HingeCommand::Stage {
            image: image.clone(),
        },
    ))?;
    owner.call(&request(
        2,
        0,
        0,
        HingeCommand::Activate {
            digest: Sha256::digest(&image).into(),
        },
    ))?;
    native.effort(spec.joint_id, -0.5)?;
    owner.call(&request(
        3,
        0,
        0,
        HingeCommand::QueueEffort {
            joint_id: spec.joint_id,
            effort: -0.5,
        },
    ))?;
    native.advance()?;
    let landed = owner.call(&request(4, 0, 0, HingeCommand::Advance))?;
    assert_eq!(landed.image, native.capture()?);
    assert!(
        native
            .observe()
            .ground_reactions
            .unwrap()
            .iter()
            .any(|r| r.normal_impulse > 0.)
    );
    let seed = |spec, path: &Path| {
        serde_json::to_vec(&Seed {
            spec,
            slot_lock: path.to_owned(),
        })
    };
    let good = seed(spec, &candidate_slot)?;
    let mut wrong = spec;
    wrong.links[1].id = wrong.links[0].id;
    assert!(HingePeer::spawn(exe, 345, 2, &wrong, &candidate_slot).is_err());
    assert!(
        HingePeer::spawn(
            &temp.path().join("missing-worker"),
            345,
            2,
            &spec,
            &candidate_slot
        )
        .is_err()
    );
    assert!(
        rejected_launch(exe, Profile::Grounded, 8, &good, false)?
            .contains("invalid articulation worker ID")
    );
    let invalid_recipe = wrong.validate().unwrap_err().to_string();
    for (profile, bytes, close_output, expected) in [
        (Profile::Grounded, b"{".to_vec(), false, "EOF"),
        (Profile::Floating, good.clone(), false, "negotiated profile"),
        (
            Profile::Grounded,
            seed(wrong, &candidate_slot)?,
            false,
            invalid_recipe.as_str(),
        ),
        (
            Profile::Grounded,
            seed(spec, &temp.path().join("missing/slot"))?,
            false,
            "No such file",
        ),
        (
            Profile::Grounded,
            seed(spec, Path::new("/dev/null"))?,
            false,
            "regular file",
        ),
        (Profile::Grounded, good, true, "Broken pipe"),
    ] {
        let reason = rejected_launch(exe, profile, 2, &bytes, close_output)?;
        assert!(!reason.is_empty() && reason.contains(expected), "{reason}");
    }
    // A delayed caller still holding a previous owner's capability can reach
    // the current slot but cannot spend its next sequence or alter the solver.
    let observe = request(5, 0, 1, HingeCommand::Observe);
    owner.ready.capability[0] ^= 1;
    assert!(matches!(
        owner.call(&observe),
        Err(TransportError::Unavailable(_))
    ));
    owner.ready.capability[0] ^= 1;
    let malformed = owner
        .session
        .get(owner.key.as_str())
        .attachment(owner.ready.capability.to_vec())
        .payload(vec![255u8])
        .timeout(REQUEST_TIMEOUT)
        .wait()?
        .recv_timeout(REQUEST_TIMEOUT)?
        .expect("malformed hinge reply");
    assert_eq!(
        malformed.result().unwrap_err().payload().try_to_string()?,
        "invalid hinge operation"
    );
    assert_eq!(owner.call(&observe)?.image, landed.image);
    owner.kill()?;
    let mut replacement = HingePeer::spawn(exe, 345, 2, &spec, &slot)?;
    replacement.call(&request(
        1,
        1,
        1,
        HingeCommand::Stage {
            image: landed.image.clone(),
        },
    ))?;
    replacement.call(&request(
        2,
        1,
        1,
        HingeCommand::Activate {
            digest: Sha256::digest(&landed.image).into(),
        },
    ))?;
    native.advance()?;
    let resumed = replacement.call(&request(3, 1, 1, HingeCommand::Advance))?;
    assert_eq!(resumed.image, native.capture()?);
    assert_eq!(resumed.state, Some(native.observe()));
    Ok(())
}
