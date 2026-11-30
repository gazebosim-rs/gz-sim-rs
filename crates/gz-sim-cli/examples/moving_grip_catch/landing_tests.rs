// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{PhysicsEngine, load_world_with_sdf_step};
use gz_sim_scene::{BodyHandle, Name};
const XML: &str = r#"<sdf version="1.12"><world name="default">
<model name="parcel"><link name="body"><collision name="c"><geometry><box><size>0.03 0.02 0.024</size></box></geometry></collision></link></model>
<model name="receiver"><static>true</static><link name="deck"><collision name="c"><geometry><box><size>0.02 0.04 0.01</size></box></geometry></collision></link></model>
<model name="catch_basin"><static>true</static><link name="floor"><collision name="c"><geometry><box><size>0.36 0.20 0.01</size></box></geometry></collision></link></model></world></sdf>"#;
#[test]
fn binding_rejects_absent_or_changed_geometry_and_retired_bodies() -> Result<()> {
    let mut sim = load_world_with_sdf_step(
        XML,
        "test.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    let parse = |xml| sdformat::load_str(xml, "test.sdf", &sdformat::NoResources);
    let mut sdf = parse(XML)?;
    let mut l = Landing::bind(&sim, &sdf)?;
    l.prepare(&mut sim, Phase::Caught, 0., 200)?;
    assert_eq!(l.counts.refined_ticks, 0);
    let mut q = sim.world_mut().query::<(&Name, &BodyHandle)>();
    let id = |name: &str,
              q: &mut bevy_ecs::query::QueryState<(&Name, &BodyHandle)>,
              sim: &Simulation| {
        q.iter(sim.world())
            .find(|(n, _)| n.0 == name)
            .unwrap()
            .1
            .id()
    };
    let deck = id("default::receiver::deck", &mut q, &sim);
    let box_id = id("default::parcel::body", &mut q, &sim);
    assert!(
        sim.world_mut()
            .resource_mut::<PhysicsBackend>()
            .remove(box_id)
    );
    assert!(l.prepare(&mut sim, Phase::Missed, 0., 200).is_err());
    assert!(
        sim.world_mut()
            .resource_mut::<PhysicsBackend>()
            .remove(deck)
    );
    assert!(Landing::bind(&sim, &sdf).is_err());
    let parcel = &mut sdf.worlds[0].models[0];
    let old = parcel.links[0].collisions[0].geometry.clone();
    parcel.links[0].collisions[0].geometry = sdformat::Geometry::Sphere { radius: 0.1 };
    assert!(Landing::bind(&sim, &sdf).is_err());
    sdf.worlds[0].models[0].links[0].collisions[0].geometry = old;
    sdf.worlds[0].models[0].links[0].collisions.clear();
    assert!(Landing::bind(&sim, &sdf).is_err());
    sdf.worlds[0].models[0].links.clear();
    assert!(Landing::bind(&sim, &sdf).is_err());
    sdf.worlds[0].models.clear();
    assert!(Landing::bind(&sim, &sdf).is_err());
    sdf.worlds.clear();
    assert!(Landing::bind(&sim, &sdf).is_err());
    Ok(())
}
