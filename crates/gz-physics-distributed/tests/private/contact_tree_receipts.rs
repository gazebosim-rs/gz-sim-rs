// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0

use super::*;
use crate::moving::worker::stdio_relay::{self, Delivery};
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

fn cloth_contact_tree() -> std::result::Result<ContactTreeSpec, Box<dyn std::error::Error>> {
    let external =
        gz_sim_scene::deformable::articulated_impact::distributed_material_contact_tree_spec(
            include_str!("../../../../examples/articulated_material_cloth_impact.sdf"),
            "contact.sdf",
            "default",
        )?;
    Ok(ContactTreeSpec {
        tree: serde_json::from_value(serde_json::to_value(external.tree)?)?,
        limits: serde_json::from_value(serde_json::to_value(external.limits)?)?,
    })
}

#[test]
#[ignore = "requires GZ_FLOATING_TREE_TEST_WORKER pointing to the native worker"]
fn multi_site_commits_match_native_work_under_cancellation_and_recover_wrong_receipts()
-> std::result::Result<(), Box<dyn std::error::Error>> {
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let template = cloth_contact_tree()?;
    for (inertias, scale, advance) in [
        ([1e-4; 3], 1e-4, true),
        ([1.; 3], 1., false),
        ([1e4; 3], 1e4, true),
        ([1e-3, 1., 1e3], 1., true),
    ] {
        let mut spec = template.clone();
        assert_eq!(spec.tree.links.len(), inertias.len());
        for (link, inertia) in spec.tree.links.iter_mut().zip(inertias) {
            link.mass *= inertia;
            for moment in &mut link.inertia_tensor {
                *moment *= inertia;
            }
        }
        let dir = tempfile::tempdir()?;
        let mut p = ContactTreePool::create(&exe, dir.path(), 2, spec.clone())?;
        let mut direct = TreeWorld::new(&spec)?;
        p.advance()?;
        direct.advance()?;
        let joint = spec.tree.joints[0].joint_id;
        p.queue_effort(joint, 0.013 * scale)?;
        direct.effort(joint, 0.013 * scale)?;
        let a = ArticulatedPointSite {
            link: spec.tree.links[1].id,
            local_point: [0.027, -0.05, 0.083],
        };
        let b = ArticulatedPointSite {
            link: spec.tree.links[2].id,
            local_point: [-0.031, 0.035, 0.089],
        };
        // Equal-and-opposite loads at the same point cancel. The impulse on
        // the second link still drives both sites through off-diagonal mobility.
        let sites = [a, b, a];
        let load = [[1e7, -2e7, 3e7], [-0.021, 0.008, -0.017], [-1e7, 2e7, -3e7]];
        let impulses = load.map(|j| j.map(|x| x * scale));
        let archive = dir.path().join("barrier.gzcontacttree");
        let prior = std::fs::read(&archive)?;
        let cert = p.sample_contact_points_at(p.epoch(), p.observation().tick, &sites)?;
        let native_basis = direct.point_basis(&sites)?;
        assert_eq!(&native_basis, cert.basis());
        let cross = native_basis.mobility(0, 1).unwrap();
        assert!(cross.iter().flatten().any(|k| k.abs() * scale > 1e-3));
        let real = direct.commit_point_impulses(
            &sites,
            &impulses,
            cert.seal,
            cert.source,
            p.generation(),
            p.observation().tick,
        )?;
        assert_ne!(real.after_velocities[0], cert.basis().velocities[0]);
        if advance {
            direct.advance()?;
        }
        // A second native world can return exactly the same contact work and
        // body motion while carrying a different command for the next solve.
        let mut other = TreeWorld::restore(&spec, &direct.capture()?)?;
        other.effort(joint, -0.019 * scale)?;
        let uncommanded = other.capture()?;
        assert_ne!(uncommanded.state.joints, direct.capture()?.state.joints);
        for fault in ["work", "velocity", "effort"] {
            let uncommanded = uncommanded.clone();
            let owner = p.owner();
            p.slots[owner as usize].take();
            let fired = Arc::new(AtomicBool::new(false));
            let used = Arc::clone(&fired);
            let (peer, relay) = stdio_relay::launch(
                &exe,
                p.profile.flag(),
                p.profile.magic(),
                owner,
                &p.ledger.slot(owner),
                &spec,
                move |_, request: &Request, mut answer| {
                    if matches!(request.action, Action::CommitPoints { .. })
                        && let Answer::Applied(snapshot, report) = &mut answer
                    {
                        used.store(true, Ordering::Release);
                        if fault == "effort" {
                            **snapshot = uncommanded.clone();
                        } else if fault == "velocity" {
                            // The two equal-and-opposite impulses do zero combined
                            // work against this common velocity offset.
                            report.after_velocities[0][0] += 0.05;
                            report.after_velocities[2][0] += 0.05;
                        } else {
                            report.kinetic_energy_change += scale;
                        }
                    }
                    Delivery::Reply(answer)
                },
            )?;
            p.slots[owner as usize] = Some(peer);
            let cut = p.cut.clone();
            p.stage(owner, &cut, cut.generation)?;
            p.activate(owner, &cut, cut.generation)?;
            let result = p.accept_points(&cert, &impulses, advance);
            assert!(fired.load(Ordering::Acquire));
            let error = result.expect_err("published a false native impulse receipt");
            assert!(error.to_string().contains(fault), "{fault}: {error}");
            assert_eq!(std::fs::read(&archive)?, prior);
            relay.join().expect("contact receipt relay panicked")?;
        }
        let actual = p.accept_points(&cert, &impulses, advance)?;
        assert_eq!(actual.after_velocities, real.after_velocities);
        assert_eq!(
            actual.kinetic_energy_change.to_bits(),
            real.kinetic_energy_change.to_bits()
        );
        assert_eq!(encode(&p.cut.snapshot)?, encode(&direct.capture()?)?);
        p.transfer(1)?;
        p.replace_worker(1)?;
        let tick = p.observation().tick;
        let braking = p.sample_contact_points_at(p.epoch(), tick, &[b])?;
        let opposing = [braking.basis().velocities[0].map(|v| -1e-3 * scale * v)];
        let expected = direct.commit_point_impulses(
            &[b],
            &opposing,
            braking.seal,
            braking.source,
            p.generation(),
            tick,
        )?;
        let actual = p.advance_with_contact_impulses(&braking, &opposing)?;
        assert!(actual.kinetic_energy_change < 0.);
        assert_eq!(actual, expected);
        direct.advance()?;
        assert_eq!(encode(&p.cut.snapshot)?, encode(&direct.capture()?)?);
    }
    Ok(())
}

#[test]
#[ignore = "requires GZ_FLOATING_TREE_TEST_WORKER pointing to the native worker"]
fn receiver_geometry_matches_the_committed_link_after_transfer()
-> std::result::Result<(), Box<dyn std::error::Error>> {
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let spec = cloth_contact_tree()?;
    let dir = tempfile::tempdir()?;
    let mut pool = ContactTreePool::create(&exe, dir.path(), 2, spec.clone())?;
    let mut native = TreeWorld::new(&spec)?;
    let links = [spec.tree.links[2].id, spec.tree.links[1].id];
    let sites = links.map(|link| ArticulatedPointSite {
        link,
        local_point: [0.03, -0.07, 0.02],
    });
    let old = native.contact_spheres(&links)?;
    let bending_joint = spec.tree.joints[0].joint_id;
    pool.advance_with_effort(bending_joint, 0.17)?;
    native.effort(bending_joint, 0.17)?;
    native.advance()?;
    let expected = native.contact_spheres(&links)?;
    assert_ne!(old, expected);
    let basis = native.point_basis(&sites)?;
    let other = native.point_basis(&[sites[1], sites[0]])?;
    assert_ne!(basis.world_points, other.world_points);
    let snapshot = native.capture()?;
    let mut struck = TreeWorld::restore(&spec, &snapshot)?;
    let generation = pool.generation();
    let tick = snapshot.state.tick;
    let seal = basis.seal(snapshot.digest, generation, tick, &sites);
    struck.commit_point_impulses(
        &sites,
        &[[0.07, -0.02, 0.], [0.; 3]],
        seal,
        snapshot.digest,
        generation,
        tick,
    )?;
    let moving = struck.point_basis(&sites)?;
    assert_eq!(basis.world_points, moving.world_points);
    assert_ne!(basis.velocities, moving.velocities);
    let mut other_samples = [other, moving].into_iter();
    pool.transfer(1)?;
    let archive = dir.path().join("barrier.gzcontacttree");
    let prior = std::fs::read(&archive)?;
    let owner = pool.owner();
    pool.slots[owner as usize].take();
    let mut replies = 0;
    let (peer, relay) = stdio_relay::launch(
        &exe,
        pool.profile.flag(),
        pool.profile.magic(),
        owner,
        &pool.ledger.slot(owner),
        &spec,
        move |_, req: &Request, mut answer| {
            if matches!(req.action, Action::SphereGeometry(_))
                && let Answer::Geometry(ref mut rows) = answer
            {
                replies += 1;
                match replies - 1 {
                    0 => rows[0].1 *= 1.1,
                    1 => rows[0].0[1] += 0.002,
                    2 => rows.swap(0, 1),
                    3 => rows.clone_from(&old),
                    4 => {
                        rows.pop();
                    }
                    5 => return Delivery::Reply(Answer::Acknowledged),
                    _ => {}
                }
            }
            if matches!(req.action, Action::SamplePoints(_))
                && let Some(other) = other_samples.next()
            {
                return Delivery::Reply(Answer::Basis(other));
            }
            Delivery::Reply(answer)
        },
    )?;
    pool.slots[owner as usize] = Some(peer);
    let cut = pool.cut.clone();
    pool.stage(owner, &cut, cut.generation)?;
    pool.activate(owner, &cut, cut.generation)?;
    for change in [
        "radius",
        "center",
        "order",
        "stale center",
        "missing link",
        "wrong reply",
    ] {
        assert!(pool.geometry(&links).is_err(), "accepted {change}");
        assert_eq!(std::fs::read(&archive)?, prior);
    }
    assert_eq!(pool.geometry(&links)?, expected);
    let tick = pool.observation().tick;
    for mismatch in [
        "the other physical contact sites",
        "a different incoming velocity",
    ] {
        assert!(
            pool.sample_contact_points_at(pool.epoch(), tick, &sites)
                .is_err(),
            "certified mobility for {mismatch}"
        );
        assert_eq!(std::fs::read(&archive)?, prior);
    }
    assert_eq!(
        pool.sample_contact_points_at(pool.epoch(), tick, &sites)?
            .basis(),
        &basis
    );
    pool.slots[owner as usize].take();
    relay.join().expect("geometry relay panicked")?;
    pool.recover()?;
    pool.advance()?;
    native.advance()?;
    assert_eq!(encode(&pool.cut.snapshot)?, encode(&native.capture()?)?);
    Ok(())
}
