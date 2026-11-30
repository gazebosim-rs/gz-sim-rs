// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::moving::worker::stdio_relay::{self, Delivery};
use gz_physics::DynamicBackend;
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};
#[path = "../support/trajectory_carrier.rs"]
mod carrier;

fn worker() -> PathBuf {
    std::env::var_os("GZ_MULTI_TEST_WORKER")
        .expect("qualified native worker")
        .into()
}

#[derive(Clone, Copy, Debug)]
enum Fault {
    LostSolve,
    PreviousInterval,
    FutureInterval,
    WrongKind,
    ShortFirstPage,
    StaleDigest,
    DamagedGraph,
    UploadOffer,
    UploadPage,
    UploadFinish,
}

impl Fault {
    fn corrupt(self, command: &Operation, answer: Reply) -> (Delivery<Reply>, bool) {
        match (self, command, answer) {
            (Self::LostSolve, Operation::Step { .. }, Reply::Success { .. }) => {
                (Delivery::Close, true)
            }
            (Self::WrongKind, Operation::Step { .. }, Reply::Success { .. }) => {
                (Delivery::Reply(Reply::Ok), true)
            }
            (Self::UploadOffer, Operation::Start(Blob::State, ..), Reply::Ok)
            | (Self::UploadPage, Operation::Write(..), Reply::Ok)
            | (Self::UploadFinish, Operation::Finish, Reply::Ok) => {
                (Delivery::Reply(Reply::NeedState), true)
            }
            (
                fault,
                Operation::Step { .. },
                Reply::Success {
                    bytes,
                    mut digest,
                    mut first,
                },
            ) => {
                match fault {
                    Self::ShortFirstPage => {
                        first.pop().unwrap();
                    }
                    Self::StaleDigest => digest[0] ^= 1,
                    Self::DamagedGraph => {
                        first[0] ^= 1;
                        digest = hash(&first);
                    }
                    _ => {
                        return (
                            Delivery::Reply(Reply::Success {
                                bytes,
                                digest,
                                first,
                            }),
                            false,
                        );
                    }
                }
                (
                    Delivery::Reply(Reply::Success {
                        bytes,
                        digest,
                        first,
                    }),
                    true,
                )
            }
            (_, _, answer) => (Delivery::Reply(answer), false),
        }
    }
}

#[test]
#[ignore = "requires GZ_MULTI_TEST_WORKER pointing to a real native child"]
fn a_lost_or_inconsistent_curved_lane_receipt_replays_only_the_last_public_interval() -> Result<()>
{
    let exe = worker();
    let dt = Duration::from_millis(1);
    let (mut oracle, _) = carrier::carrier();
    oracle.step(dt)?;
    let warm = oracle.checkpoint_trajectory()?;
    oracle.step(dt)?;
    let expected = oracle.checkpoint_trajectory()?;
    assert_ne!(warm, expected);
    oracle.step(dt)?;
    let future = oracle.checkpoint_trajectory()?;

    for fault in [
        Fault::PreviousInterval,
        Fault::FutureInterval,
        Fault::LostSolve,
        Fault::WrongKind,
        Fault::ShortFirstPage,
        Fault::StaleDigest,
        Fault::DamagedGraph,
        Fault::UploadOffer,
        Fault::UploadPage,
        Fault::UploadFinish,
    ] {
        let (mut public, _) = carrier::carrier();
        let mut pool = TrajectoryWorkers::new(&exe, 1, &public)?;
        pool.advance(&mut public, 1, dt)?;
        assert_eq!(public.checkpoint_trajectory()?, warm);
        pool.workers[0].take();
        let armed = Arc::new(AtomicBool::new(false));
        let fired = Arc::new(AtomicBool::new(false));
        let (enabled, seen) = (Arc::clone(&armed), Arc::clone(&fired));
        let archived = match fault {
            Fault::PreviousInterval => Some(warm.clone()),
            Fault::FutureInterval => Some(future.clone()),
            _ => None,
        };
        let (mut peer, relay) = stdio_relay::launch(
            &exe,
            FLAG,
            MAGIC,
            0,
            &pool.dir.path().join("slot-0.lock"),
            &pool.identity,
            move |_, command, answer| {
                if enabled.load(Ordering::Acquire) && !seen.load(Ordering::Acquire) {
                    if let Some(image) = &archived
                        && matches!(command, Operation::Step { .. })
                        && matches!(answer, Reply::Success { .. })
                    {
                        assert!(image.len() <= PAGE);
                        seen.store(true, Ordering::Release);
                        return Delivery::Reply(Reply::Success {
                            bytes: image.len() as u32,
                            digest: hash(image),
                            first: image.clone(),
                        });
                    }
                    let (answer, changed) = fault.corrupt(command, answer);
                    seen.store(changed, Ordering::Release);
                    return answer;
                }
                Delivery::Reply(answer)
            },
        )?;
        send_blob(&mut peer, 1, Blob::Recipe, &pool.recipe, pool.identity)?;
        pool.workers[0] = Some(peer);
        armed.store(true, Ordering::Release);
        let result = pool.advance(&mut public, 2, dt);
        assert!(
            fired.load(Ordering::Acquire),
            "{fault:?} was never exercised"
        );
        if matches!(fault, Fault::LostSolve) {
            assert!(result?.restarted);
        } else {
            assert!(result.is_err(), "{fault:?} published a damaged interval");
            assert_eq!(public.checkpoint_trajectory()?, warm, "{fault:?}");
            pool.advance(&mut public, 2, dt)?;
        }
        assert_eq!(public.checkpoint_trajectory()?, expected, "{fault:?}");
        drop(pool);
        relay.join().expect("native relay panicked")?;
    }
    Ok(())
}

#[test]
fn the_curve_cut_reader_and_writer_preserve_an_existing_warm_generation() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("warm.cut");
    let (mut reference, _) = carrier::carrier();
    reference.step(Duration::from_millis(2))?;
    let state = reference.checkpoint_trajectory()?;
    let manifest = br#"{"tick":2,"name":"curved-carrier"}"#;
    save_scene_cut(&path, manifest, &state).unwrap();
    let committed = std::fs::read(&path)?;
    for (header, graph) in [(&[][..], state.as_slice()), (manifest.as_slice(), &[][..])] {
        assert!(save_scene_cut(&path, header, graph).is_err());
        assert_eq!(std::fs::read(&path)?, committed);
    }
    for (index, payload) in [
        vec![1, 2, 3],
        0u32.to_le_bytes().to_vec(),
        [1u32.to_le_bytes().as_slice(), b"x"].concat(),
        [u32::MAX.to_le_bytes().as_slice(), b"x123"].concat(),
    ]
    .iter()
    .enumerate()
    {
        let damaged = dir.path().join(format!("incomplete-{index}"));
        crate::coordinator::write_immutable(&damaged, b"GZTCSD01", |w| {
            w.write_all(payload).map_err(Into::into)
        })
        .unwrap();
        assert!(read_scene_cut(&damaged).is_err(), "{index}");
    }
    let oversized = dir.path().join("oversized");
    std::fs::File::create(&oversized)?.set_len(45 + (MAX + SCENE_MANIFEST_LIMIT) as u64)?;
    assert!(read_scene_cut(&oversized).is_err());
    let (header, state) = read_scene_cut(&path).unwrap();
    assert_eq!(header, manifest);
    let (mut restored, _) = carrier::carrier();
    restored.restore_trajectory(&state)?;
    for backend in [&mut restored, &mut reference] {
        backend.step(Duration::from_millis(1))?;
    }
    assert_eq!(
        restored.checkpoint_trajectory()?,
        reference.checkpoint_trajectory()?
    );
    Ok(())
}

#[test]
#[ignore = "requires GZ_MULTI_TEST_WORKER pointing to a real native child"]
fn rejected_curve_uploads_leave_the_last_complete_recipe_and_state_resumable() -> Result<()> {
    let exe = worker();
    let dir = tempfile::tempdir()?;
    let (mut reference, _) = carrier::carrier();
    let recipe = reference.trajectory_construction()?;
    let identity = hash(&recipe);
    let mut owner = Peer::new_profile(&exe, 0, &dir.path().join("role"), &identity, FLAG, MAGIC)?;
    fn refusal(owner: &mut Peer, command: Operation, expected: &str) {
        let Err(error) = owner.call_typed::<_, Reply>(0, command) else {
            panic!("accepted a transfer expected to fail with {expected}")
        };
        assert!(error.to_string().contains(expected), "{error}");
    }
    for (command, expected) in [
        (Operation::Read(0), "missing committed"),
        (Operation::SetMaterialThreadLimit(2), "thread budget"),
        (
            Operation::Start(Blob::State, 1, [0; 32]),
            "invalid curve image offer",
        ),
        (
            Operation::Start(Blob::Recipe, 0, identity),
            "invalid curve image offer",
        ),
        (
            Operation::Start(Blob::Recipe, recipe.len() as u32, [0; 32]),
            "invalid curve image offer",
        ),
        (Operation::Write(0, vec![1]), "missing curve image offer"),
        (Operation::Finish, "missing curve transfer"),
    ] {
        refusal(&mut owner, command, expected);
    }
    let _: Reply = owner.call_typed(
        0,
        Operation::Start(Blob::Recipe, recipe.len() as u32, identity),
    )?;
    refusal(
        &mut owner,
        Operation::Write(1, recipe.clone()),
        "incorrect curve transfer offset",
    );
    refusal(&mut owner, Operation::Finish, "curve transfer integrity");
    send_blob(&mut owner, 0, Blob::Recipe, &recipe, identity)?;
    refusal(
        &mut owner,
        Operation::Start(Blob::Recipe, recipe.len() as u32, identity),
        "invalid curve image offer",
    );
    refusal(&mut owner, Operation::Read(1), "invalid curve read offset");
    assert!(matches!(
        owner.call_typed(
            0,
            Operation::Step {
                source: [0; 32],
                dt_ns: 1_000_000
            }
        )?,
        Reply::NeedState
    ));
    assert_eq!(owner.steps, 0);
    let source = reference.checkpoint_trajectory()?;
    for request in [
        Operation::Step {
            source: hash(&source),
            dt_ns: 0,
        },
        Operation::ProfiledStep {
            source: hash(&source),
            dt_ns: 0,
        },
        Operation::PackedStep {
            source: hash(&source),
            dt_ns: 0,
            profile: true,
        },
    ] {
        refusal(&mut owner, request, "positive interval");
    }
    assert_eq!(owner.steps, 0);
    let mut damaged = source.clone();
    damaged[0] ^= 1;
    assert!(send_blob(&mut owner, 0, Blob::State, &damaged, hash(&damaged)).is_err());
    let mut ask = || {
        exchange(
            &mut owner,
            1,
            1_000_000,
            &source,
            hash(&source),
            ReplyMode {
                profile: false,
                packed: false,
            },
            None,
        )
    };
    let receipt = ask()?;
    reference.step(Duration::from_millis(1))?;
    assert_eq!(receipt.bytes, reference.checkpoint_trajectory()?);
    assert_eq!(owner.steps, 1);
    Ok(())
}

#[derive(Clone, Copy, Debug)]
enum PageFault {
    LostTail,
    MissingTail,
    ShortTail,
    PackedMode,
    PackedDigest,
    SinglePagePacked,
    PackedPreviousInterval,
    PackedFutureInterval,
}

#[test]
#[ignore = "requires GZ_MULTI_TEST_WORKER pointing to a real native child"]
fn paged_material_receipts_cannot_publish_a_partial_cable_or_advance_the_carrier_twice()
-> Result<()> {
    let exe = worker();
    let dt = Duration::from_millis(1);
    let make = || {
        let (backend, surface) = carrier::carrier();
        let cable = carrier::cable(2401, 4., -1.);
        let recipe = material::MaterialRecipe::new(
            vec![material::Surface::Sphere {
                body: surface,
                radius: 0.1,
            }],
            [("cable".to_owned(), cable.one_way_construction().unwrap())],
        )
        .unwrap();
        (backend, cable, recipe)
    };
    let (mut reference, mut expected_cable, recipe) = make();
    let mut uninterrupted = TrajectoryWorkers::with_material(&exe, 1, &reference, recipe)?;
    let first =
        uninterrupted.advance_with_material(&mut reference, &mut [&mut expected_cable], 1, dt)?;
    assert!(first.successor_bytes > PAGE);
    let warm = material::capture(&reference, [&expected_cable])?;
    uninterrupted.advance_with_material(&mut reference, &mut [&mut expected_cable], 2, dt)?;
    let expected = material::capture(&reference, [&expected_cable])?;
    uninterrupted.advance_with_material(&mut reference, &mut [&mut expected_cable], 3, dt)?;
    let future = material::capture(&reference, [&expected_cable])?;
    assert_ne!(warm, expected);

    for fault in [
        PageFault::LostTail,
        PageFault::MissingTail,
        PageFault::ShortTail,
        PageFault::PackedPreviousInterval,
        PageFault::PackedFutureInterval,
        PageFault::PackedMode,
        PageFault::PackedDigest,
        PageFault::SinglePagePacked,
    ] {
        let (mut public, mut cable, recipe) = make();
        let mut pool = TrajectoryWorkers::with_material(&exe, 1, &public, recipe)?;
        pool.advance_with_material(&mut public, &mut [&mut cable], 1, dt)?;
        assert_eq!(material::capture(&public, [&cable])?, warm);
        pool.workers[0].take();
        let packed = matches!(
            fault,
            PageFault::PackedMode
                | PageFault::PackedDigest
                | PageFault::SinglePagePacked
                | PageFault::PackedPreviousInterval
                | PageFault::PackedFutureInterval
        );
        pool.set_packed_replies(packed);
        let fired = Arc::new(AtomicBool::new(false));
        let seen = Arc::clone(&fired);
        let archived = match fault {
            PageFault::PackedPreviousInterval => Some(warm.clone()),
            PageFault::PackedFutureInterval => Some(future.clone()),
            _ => None,
        };
        let (mut peer, relay) = stdio_relay::launch(
            &exe,
            MATERIAL_FLAG,
            MATERIAL_MAGIC,
            0,
            &pool.dir.path().join("slot-0.lock"),
            &pool.identity,
            move |_, cmd, reply| {
                if seen.load(Ordering::Acquire) {
                    return Delivery::Reply(reply);
                }
                let altered = match (fault, cmd, reply) {
                    (
                        PageFault::PackedPreviousInterval | PageFault::PackedFutureInterval,
                        Operation::PackedStep { .. },
                        Reply::Packed { stages, .. },
                    ) => {
                        let image = archived.as_deref().unwrap();
                        Delivery::Reply(Reply::Packed {
                            block: crate::paged_native::PackedGraph::pack(image, hash(image))
                                .unwrap(),
                            stages,
                        })
                    }
                    (PageFault::LostTail, Operation::Read(_), Reply::Page(_)) => Delivery::Close,
                    (PageFault::MissingTail, Operation::Read(_), Reply::Page(_)) => {
                        Delivery::Reply(Reply::Ok)
                    }
                    (PageFault::ShortTail, Operation::Read(_), Reply::Page(mut page)) => {
                        page.pop().unwrap();
                        Delivery::Reply(Reply::Page(page))
                    }
                    (
                        PageFault::PackedMode,
                        Operation::PackedStep { .. },
                        Reply::Packed { block, .. },
                    ) => Delivery::Reply(Reply::Packed {
                        block,
                        stages: Some((1, 2, 1)),
                    }),
                    (
                        fault @ (PageFault::PackedDigest | PageFault::SinglePagePacked),
                        Operation::PackedStep { .. },
                        Reply::Packed { block, stages },
                    ) => {
                        let mut bytes = block.open(MAX).unwrap();
                        let digest = if matches!(fault, PageFault::SinglePagePacked) {
                            bytes.truncate(crate::paged_native::PAGE + 1);
                            hash(&bytes)
                        } else {
                            [0; 32]
                        };
                        Delivery::Reply(Reply::Packed {
                            block: crate::paged_native::PackedGraph::pack(&bytes, digest).unwrap(),
                            stages,
                        })
                    }
                    (_, _, reply) => return Delivery::Reply(reply),
                };
                seen.store(true, Ordering::Release);
                altered
            },
        )?;
        send_blob(&mut peer, 1, Blob::Recipe, &pool.recipe, pool.identity)?;
        pool.workers[0] = Some(peer);
        let result = pool.advance_with_material(&mut public, &mut [&mut cable], 2, dt);
        assert!(
            fired.load(Ordering::Acquire),
            "{fault:?} did not reach the physical receipt"
        );
        if matches!(fault, PageFault::LostTail) {
            assert!(result?.restarted);
        } else {
            assert!(result.is_err(), "{fault:?}");
            assert_eq!(material::capture(&public, [&cable])?, warm);
            pool.advance_with_material(&mut public, &mut [&mut cable], 2, dt)?;
        }
        assert_eq!(material::capture(&public, [&cable])?, expected);
        drop(pool);
        relay.join().expect("native material relay panicked")?;
    }
    Ok(())
}
