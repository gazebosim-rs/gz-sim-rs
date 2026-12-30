// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_core::Simulation;
use gz_sim_scene::{LoadError, PhysicsEngine, load_world_with_sdf_step};
use sdformat::NoResources;

const FIRST: &str = "<collision name='first'><pose>0.5 0 0 0 0 0</pose><density>7</density><geometry><sphere><radius>0.1</radius></sphere></geometry></collision>";
const SECOND: &str = "<collision name='second'><pose>-0.5 0 0 0 0 1.5707963267948966</pose><density>11</density><geometry><box><size>0.2 0.4 0.6</size></box></geometry></collision>";

fn xml(collisions: &str) -> String {
    format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity><physics name='p' type='ode'><max_step_size>0.001</max_step_size></physics><model name='body'><link name='link'><pose>0 0 10 0 0 0</pose><inertial><mass>2</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>{collisions}</link></model></world></sdf>"
    )
}
fn load(source: &str, engine: PhysicsEngine) -> Result<Simulation, LoadError> {
    load_world_with_sdf_step(source, "compound.sdf", "default", &NoResources, engine)
}

#[test]
fn other_engines_keep_single_centered_collision_domain() {
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::Tpe] {
        for source in [xml(FIRST), xml(&format!("{FIRST}{SECOND}"))] {
            assert!(matches!(
                load(&source, engine),
                Err(LoadError::Unsupported { .. })
            ));
        }
    }
}

#[test]
fn collisions_of_one_link_keep_their_own_friction() {
    let castor = |x: f64, y: f64, mu: f64| {
        format!(
            "<collision name='c{x}{y}'><pose>{x} {y} 0 0 0 0</pose><geometry><sphere><radius>0.05\
             </radius></sphere></geometry><surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode>\
             </friction></surface></collision>"
        )
    };
    let world = |sides: [f64; 2]| {
        let castors = [(0.3, 0.2), (-0.3, 0.2), (0.3, -0.2), (-0.3, -0.2)]
            .map(|(x, y)| castor(x, y, sides[usize::from(y < 0.)]));
        xml(&castors.concat())
            .replace("0 0 0</gravity>", "8 0 -10</gravity>")
            .replace("0 0 10 0 0 0", "0 0 0.05 0 0 0")
            .replace(
                "<model name='body'>",
                "<model name='floor'><static>true</static><link name='l'><collision name='c'>\
                 <pose>0 0 -0.5 0 0 0</pose><geometry><box><size>20 20 1</size></box></geometry>\
                 <surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface>\
                 </collision></link></model><model name='body'>",
            )
    };
    // A pull along the floor of 0.8 of the weight, more than the castors of one side hold.
    let mast = "<link name='mast'><pose>0 0 0.1 0 0 0</pose><inertial><mass>0.01</mass><inertia>\
        <ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz></inertia></inertial><collision name='c'>\
        <geometry><sphere><radius>0.02</radius></sphere></geometry></collision></link>\
        <joint name='slide' type='prismatic'><parent>link</parent><child>mast</child><axis>\
        <xyz>0 0 1</xyz><limit><lower>0</lower><upper>0.1</upper></limit></axis></joint>";
    let robot = |sides| {
        let world = world(sides);
        let end = world.rfind("</model>").unwrap();
        format!("{}{mast}{}", &world[..end], &world[end..])
    };
    for (sides, robotic) in [
        ([0., 1.], false),
        ([1., 0.], false),
        ([1., 1.], false),
        ([0., 1.], true),
        ([1., 1.], true),
    ] {
        let source = if robotic { robot(sides) } else { world(sides) };
        let mut sim = load(&source, PhysicsEngine::MultiFidelity).unwrap();
        sim.step_exact(300).unwrap();
        let yaw = sim
            .world()
            .iter_entities()
            .find(|e| {
                e.get::<gz_sim_scene::Name>()
                    .is_some_and(|name| name.0 == "default::body")
            })
            .map(|e| 2. * e.get::<gz_sim_scene::WorldPose>().unwrap().rotation[2])
            .unwrap();
        // The side with more friction holds the body back.
        let turns: f64 = sides[0] - sides[1];
        assert!(
            yaw * turns > 1e-3 || turns == 0. && yaw.abs() < 1e-4,
            "{sides:?}: {yaw}"
        );
    }
    // Neither changes of fidelity nor reduced joints take such a link.
    let hinged = |plugin: &str, mount: &str| {
        let arm = mast
            .replace("prismatic", "revolute")
            .replace("<limit><lower>0</lower><upper>0.1</upper></limit>", "");
        let [uniform, mixed] = [[1., 1.], [0., 1.]].map(|sides| {
            let world = world(sides);
            let end = world.rfind("</model>").unwrap();
            format!("{}{arm}{mount}{plugin}{}", &world[..end], &world[end..])
        });
        load(&uniform, PhysicsEngine::MultiFidelity).unwrap();
        let error = load(&mixed, PhysicsEngine::MultiFidelity).err().unwrap();
        assert!(error.to_string().contains("mixed materials"), "{error}");
    };
    hinged(
        "<plugin filename='gz-sim-switchable-articulation-system' \
         name='gz::sim::systems::SwitchableArticulation'/>",
        "",
    );
    hinged(
        "<plugin filename='gz-sim-reduced-scalar-joints-system' \
         name='gz::sim::systems::ReducedScalarJoints'/>",
        "<joint name='mount' type='prismatic'><parent>world</parent><child>link</child><axis>\
         <xyz>1 0 0</xyz><limit><lower>0</lower><upper>1</upper></limit></axis></joint>",
    );
    let refused = load(&world([0., 1.]), PhysicsEngine::Rapier);
    assert!(matches!(refused, Err(LoadError::Unsupported { .. })));
}
