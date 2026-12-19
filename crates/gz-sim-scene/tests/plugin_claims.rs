// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_scene::{
    ClaimedPlugins, LoadError, PhysicsEngine, PluginClaims, PluginScope, ReservedPluginName,
    WorldLoadOptions, WorldRuntimeOptions, load_world_with_runtime,
};
use sdformat::NoResources;

const NAME: &str = "app::Fleet";
const FILE: &str = "app-fleet";

fn world(world: &str, model: &str, link: &str, visual: &str, sensor: &str) -> String {
    format!(
        r#"<sdf version="1.12">
  <world name="default">
    {world}
    <model name="robot">
      {model}
      <link name="body">
        {link}
        <inertial><mass>2</mass><inertia><ixx>0.2</ixx><iyy>0.2</iyy><izz>0.2</izz></inertia></inertial>
        <collision name="shape"><geometry><sphere><radius>0.5</radius></sphere></geometry></collision>
        <visual name="look"><geometry><sphere><radius>0.5</radius></sphere></geometry>{visual}</visual>
        <sensor name="imu" type="imu"><always_on>true</always_on><update_rate>100</update_rate>{sensor}</sensor>
      </link>
    </model>
  </world>
</sdf>"#
    )
}

fn plugin(body: &str) -> String {
    format!(r#"<plugin name="{NAME}" filename="{FILE}">{body}</plugin>"#)
}

fn load(xml: &str, claims: Option<&PluginClaims>) -> Result<gz_sim_core::Simulation, LoadError> {
    load_world_with_runtime(
        xml,
        "claims.sdf",
        "default",
        &NoResources,
        WorldLoadOptions {
            engine: PhysicsEngine::Rapier,
            step: None,
            noise_seed: [0; 32],
            gpu_worker: None,
        },
        WorldRuntimeOptions {
            plugin_claims: claims,
            ..Default::default()
        },
    )
}

fn claims() -> PluginClaims {
    let mut claims = PluginClaims::default();
    claims.claim(NAME, FILE).unwrap();
    claims
}

fn unsupported(result: Result<gz_sim_core::Simulation, LoadError>) -> (String, &'static str) {
    match result {
        Err(LoadError::Unsupported { entity, feature }) => (entity, feature),
        Err(other) => panic!("unexpected error {other}"),
        Ok(_) => panic!("unclaimed plugin loaded"),
    }
}

#[test]
fn claimed_plugins_load_at_every_scope_and_are_listed_with_their_owner() {
    let xml = world(
        &plugin("<robots>2</robots>"),
        &plugin("<id>r1</id>"),
        &plugin(""),
        &plugin(""),
        &plugin("<rate>5</rate>"),
    );
    let mut sim = load(&xml, Some(&claims())).unwrap();
    let listed: Vec<_> = sim
        .world()
        .resource::<ClaimedPlugins>()
        .0
        .iter()
        .map(|claimed| {
            (
                claimed.scope,
                claimed.owner.as_str(),
                claimed.plugin.name.as_str(),
            )
        })
        .collect();
    assert_eq!(
        listed,
        [
            (PluginScope::World, "default", NAME),
            (PluginScope::Model, "default::robot", NAME),
            (PluginScope::Link, "default::robot::body", NAME),
            (PluginScope::Visual, "default::robot::body::look", NAME),
            (PluginScope::Sensor, "default::robot::body::imu", NAME),
        ]
    );
    let first = &sim.world().resource::<ClaimedPlugins>().0[0].plugin;
    assert_eq!(first.filename, FILE);
    assert!(first.xml.contains("<robots>2</robots>"), "{}", first.xml);
    sim.step_exact(10).unwrap();
}

#[test]
fn unclaimed_or_differently_named_plugins_are_still_rejected() {
    let at_world = world(&plugin(""), "", "", "", "");
    assert_eq!(
        unsupported(load(&at_world, None)),
        ("default".into(), "world plugins")
    );
    let mut other_file = PluginClaims::default();
    other_file.claim(NAME, "app-other").unwrap();
    assert_eq!(
        unsupported(load(&at_world, Some(&other_file))),
        ("default".into(), "world plugins")
    );
    let at_link = world("", "", &plugin(""), "", "");
    assert_eq!(
        unsupported(load(&at_link, Some(&other_file))),
        ("default::robot::body".into(), "link plugins")
    );
}

#[test]
fn loading_without_claims_adds_no_resource() {
    let sim = load(&world("", "", "", "", ""), None).unwrap();
    assert!(sim.world().get_resource::<ClaimedPlugins>().is_none());
    let sim = load(&world("", "", "", "", ""), Some(&claims())).unwrap();
    assert!(sim.world().resource::<ClaimedPlugins>().0.is_empty());
}

#[test]
fn built_in_system_names_cannot_be_claimed() {
    let mut claims = PluginClaims::default();
    for (name, filename) in [
        ("gz::sim::systems::DiffDrive", "app-drive"),
        ("app::Drive", "gz-sim-diff-drive-system"),
    ] {
        assert_eq!(
            claims.claim(name, filename),
            Err(ReservedPluginName {
                name: name.into(),
                filename: filename.into()
            })
        );
    }
    assert_eq!(claims, PluginClaims::default());
    assert_eq!(
        claims
            .claim("gz::sim::systems::Physics", "x")
            .unwrap_err()
            .to_string(),
        "plugin gz::sim::systems::Physics (x) uses a reserved built-in system name"
    );
}
