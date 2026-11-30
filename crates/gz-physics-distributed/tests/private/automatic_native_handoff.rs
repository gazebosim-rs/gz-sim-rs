// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::floating_tree::automatic::AutomaticMaterialSpec;
use glam::{DQuat, DVec3};
use gz_sim_scene::{PhysicsEngine, deformable, load_world_with_sdf_step};
use std::error::Error;

#[test]
fn a_short_cable_strike_fences_stale_impulses_and_finishes_the_physical_tail_once()
-> std::result::Result<(), Box<dyn Error>> {
    let xml = include_str!("../../../../examples/articulated_transient_cable.sdf");
    let authored =
        deformable::articulated_impact::distributed_automatic_material_contact_tree_spec(
            xml,
            "impact.sdf",
            "default",
        )?;
    // The scene loader is a separate consumer of this crate. Its public recipe
    // uses the same persisted representation as the worker's construction.
    let (tree, limits) =
        bincode::deserialize(&bincode::serialize(&(authored.tree, authored.limits))?)?;
    let spec = AutomaticMaterialSpec {
        tree: ContactTreeSpec { tree, limits },
        material_name: authored.material_name,
        step_ns: authored.step.as_nanos() as u64,
        links: authored.links,
        restitution: authored.restitution,
    };
    // Moving the whole gripper into the cable starts this scene in penetration.
    // The first-impact solver must reject it before acquiring a worker or publishing a cut.
    let mut embedded = spec.clone();
    let particles = authored.material.particles();
    let receiver = spec
        .tree
        .tree
        .links
        .iter()
        .find(|l| l.id == spec.links[0])
        .unwrap();
    let shift = [
        particles[0].position[0] - receiver.position[0],
        0.,
        particles[0].position[2] - receiver.position[2],
    ];
    for link in &mut embedded.tree.tree.links {
        link.position = (DVec3::from(link.position) + DVec3::from(shift)).to_array();
    }
    for joint in &mut embedded.tree.tree.joints {
        joint.anchor = (DVec3::from(joint.anchor) + DVec3::from(shift)).to_array();
    }
    let tmp = tempfile::tempdir()?;
    let unavailable = tmp.path().join("absent-worker");
    let rejected = automatic::AutomaticMaterialPool::create(
        &unavailable,
        tmp.path(),
        2,
        embedded,
        authored.material.clone(),
    );
    assert!(matches!(
        rejected,
        Err(crate::articulation::ArticulationError::Material(
            gz_physics_xpbd::XpbdError::PenetratingImpact
        ))
    ));
    assert!(!tmp.path().join("barrier.gzautmaterial").try_exists()?);
    let separated = |states: &[ArticulationLinkState], particles: &[gz_physics_xpbd::Particle]| {
        let a = DVec3::from(particles[0].position);
        let edge = DVec3::from(particles[1].position) - a;
        spec.links.iter().all(|id| {
            let center = DVec3::from(states.iter().find(|l| l.id == *id).unwrap().position);
            let radius = spec
                .tree
                .tree
                .links
                .iter()
                .find(|l| l.id == *id)
                .unwrap()
                .radius;
            let along = ((center - a).dot(edge) / edge.length_squared()).clamp(0., 1.);
            center.distance(a + along * edge) > radius + 0.001
        })
    };
    let mut sim = load_world_with_sdf_step(
        xml,
        "impact.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    sim.step_exact(1)?;
    let impact = deformable::bodies(&sim)
        .next()
        .unwrap()
        .1
        .latest_articulated_impact()
        .unwrap();
    let nanos = impact.time.as_nanos() as u64;
    assert_eq!(nanos, 2_371_250);
    assert_eq!(impact.material.loads.len(), 2);
    let mut native = TimedWorld::new(&spec)?;
    assert!(separated(
        &native.cut()?.state.links,
        authored.material.particles()
    ));
    let prior = native.capture_bytes(0)?;
    let parent = Sha256::digest(&prior).into();
    let generation = 3;
    let joint = spec.tree.tree.joints[0].joint_id;
    assert!(native.queue(joint, 0.1).is_err());
    assert!(native.advance(&[], &[]).is_err());
    assert_eq!(native.capture_bytes(0)?, prior);
    let Subreply::Head { state, stamp, .. } =
        native.req(parent, generation, Subrequest::Head { nanos })?
    else {
        panic!("missing event geometry")
    };
    assert!(native.capture_bytes(0).is_err());
    let finish = |proof: Option<[u8; 32]>| {
        automatic::encode(&proof, TimedWorld::<AutomaticMaterialSpec>::LIMIT)
    };
    assert!(native.finish_private(&finish(None)?).is_err());
    let sites: Vec<_> = impact
        .material
        .loads
        .iter()
        .map(|load| {
            let id = spec.links[load.site.sphere];
            let link = state.links.iter().find(|row| row.id == id).unwrap();
            ArticulatedPointSite {
                link: id,
                local_point: (DQuat::from_array(link.orientation).conjugate()
                    * (DVec3::from(load.site.point) - DVec3::from(link.position)))
                .to_array(),
            }
        })
        .collect();
    let impulses: Vec<_> = impact
        .material
        .loads
        .iter()
        .map(|load| load.on_rigid)
        .collect();
    assert!(impulses.iter().all(|impulse| *impulse != [0.; 3]));
    let mut stale = stamp;
    stale[0] ^= 1;
    assert!(
        native
            .req(
                parent,
                generation,
                Subrequest::Sample {
                    stamp: stale,
                    sites: sites.clone()
                }
            )
            .is_err()
    );
    let Subreply::Sample { seal, .. } = native.req(
        parent,
        generation,
        Subrequest::Sample {
            stamp,
            sites: sites.clone(),
        },
    )?
    else {
        panic!("missing mobility")
    };
    let apply = |seal, impulses| Subrequest::Apply {
        stamp,
        sites: sites.clone(),
        seal,
        impulses,
    };
    assert!(
        native
            .req(parent, generation, apply(seal, vec![[0.; 3]; sites.len()]))
            .is_err()
    );
    assert!(
        native
            .req(parent, generation + 1, apply(seal, impulses.clone()))
            .is_err()
    );
    assert!(matches!(
        native.req(parent, generation, apply(seal, impulses.clone()))?,
        Subreply::Applied(_)
    ));
    assert!(
        native
            .req(parent, generation, apply(seal, impulses))
            .is_err()
    );
    assert!(native.finish_private(&finish(Some(stale))?).is_err());
    native.finish_private(&finish(Some(stamp))?)?;
    assert!(native.finish_private(&finish(Some(stamp))?).is_err());
    let cut = native.cut()?;
    assert!(cut.consumed);
    assert!(separated(
        &cut.state.links,
        deformable::bodies(&sim).next().unwrap().1.particles()
    ));
    assert_eq!(cut.last_ns, spec.step_ns - nanos);
    let image = |sim: &gz_sim_core::Simulation, nanos| {
        sim.world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<MultiFidelityBackend>()
            .unwrap()
            .checkpoint_timed_revolute_tree(Duration::from_nanos(nanos))
    };
    assert_eq!(cut.image.as_ref().unwrap(), &image(&sim, cut.last_ns)?);
    let mut resumed = TimedWorld::restore_bytes(&spec, (), 1, &native.capture_bytes(1)?)?;
    for tick in 2..=4 {
        sim.step_exact(1)?;
        resumed.finish_private(&finish(None)?)?;
        assert_eq!(resumed.cut()?.state.tick, tick);
        assert_eq!(resumed.cut()?.image.unwrap(), image(&sim, spec.step_ns)?);
    }
    Ok(())
}
