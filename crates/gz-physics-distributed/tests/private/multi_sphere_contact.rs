// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
#[ignore = "requires GZ_MULTI_TEST_WORKER pointing to the native physics worker"]
fn optimistic_separation_yields_to_verified_contacts_before_committing_the_step() -> Result<()> {
    let exe = std::env::var_os("GZ_MULTI_TEST_WORKER").expect("qualified native worker");
    let dir = tempfile::tempdir()?;
    let scene = gz_sim_scene::distributed_hinge::distributed_multi_sphere_spec(
        include_str!("../../../../examples/distributed_hinge_two_spheres.sdf"),
        "distributed_hinge_two_spheres.sdf",
        "default",
    )
    .unwrap();
    // The scene parser is linked against the non-test copy of this crate.
    let spec: MultiSphereSpec =
        serde_json::from_value(serde_json::to_value(scene).unwrap()).unwrap();
    let mut worker = Peer::new_profile(
        Path::new(&exe),
        0,
        &dir.path().join("hinge.lease"),
        &spec,
        WORKER_FLAG,
        MAGIC,
    )?;
    let Reply::Hinge(cold) = worker.call_typed(0, Command::Install(Seed::Hinge(None)))? else {
        panic!("expected a hinged graph");
    };
    assert_eq!(cold.sample.mask, 0);
    let origins = [
        spec.single(0).initial_sphere(),
        spec.single(1).initial_sphere(),
    ];
    let mut coupled = Hinge::with_members(&spec, &cold.image, 3, origins)?;
    let mut first_rejoin = None;
    let mut first_load = None;
    let mut consecutive = 0;
    for tick in 0..300 {
        let full = coupled.sample(&spec)?;
        let proposal = Command::Plan {
            mask: 0,
            spheres: full.spheres,
        };
        match worker.call_typed(tick, proposal)? {
            Reply::Empty => (),
            Reply::Hinge(h) => {
                assert_eq!(h.sample.links, full.links);
                if h.sample.mask != 0 {
                    first_rejoin.get_or_insert(tick);
                }
                let _: Reply = worker.call_typed(tick, Command::Fence)?;
                let Reply::Hinge(installed) = worker
                    .call_typed(tick, Command::Install(Seed::Hinge(Some(h.image.clone()))))?
                else {
                    panic!("missing proposed graph after handoff");
                };
                assert_eq!(worker::encode(&*h)?, worker::encode(&*installed)?);
            }
            _ => panic!("unexpected decision for a split proposal"),
        }
        let Reply::Hinge(committed) = worker.call_typed(tick, Command::Step)? else {
            panic!("expected committed hinge state");
        };
        coupled.step()?;
        let expected = coupled.sample(&spec)?;
        let actual = committed.sample;
        assert_eq!(worker.steps, tick + 1);
        assert_eq!(actual.links, expected.links, "link state at step {tick}");
        assert_eq!(actual.q.to_bits(), expected.q.to_bits());
        assert_eq!(actual.qdot.to_bits(), expected.qdot.to_bits());
        assert_eq!(actual.reactions, expected.reactions);
        assert_eq!(actual.sphere_reaction, expected.sphere_reaction);
        for (index, reactions) in expected.reactions.iter().enumerate() {
            if reactions.iter().any(|contact| contact.normal_impulse > 0.) {
                assert!(includes(actual.mask, index));
                assert_eq!(actual.spheres[index], expected.spheres[index]);
                first_load.get_or_insert(tick + 1);
            }
        }
        if first_load.is_some() {
            consecutive += 1;
            if consecutive == 12 {
                break;
            }
        }
    }
    let first_load = first_load.expect("the incoming companion must strike the hinge");
    assert!(first_rejoin.is_some_and(|t| t < first_load));
    assert_eq!(consecutive, 12);
    Ok(())
}
