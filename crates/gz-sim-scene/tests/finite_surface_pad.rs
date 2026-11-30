// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_scene::{
    PhysicsEngine, deformable::bodies, load_world_with_sdf_step, reset_loaded_world,
};
use sdformat::NoResources;

const GARMENT: &str = include_str!("../../../examples/folded_surface_pad_transport.sdf");

#[test]
fn unsupported_surface_pad_scene_profiles_fail_at_load() {
    let cloth = &GARMENT[GARMENT.find("<cloth ").unwrap()..GARMENT.find("</cloth>").unwrap() + 8];
    let two_cloths = GARMENT.replace(
        cloth,
        &format!("{cloth}{}", cloth.replace("swatch", "copy")),
    );
    for xml in [
        GARMENT.replace("pad_contact=\"surface\"", "pad_contact=\"unknown\""),
        GARMENT.replace("self_contact=\"true\"", "self_contact=\"false\""),
        GARMENT.replacen("coupling=\"two_way\"", "coupling=\"one_way\"", 1),
        two_cloths,
    ] {
        assert!(
            load_world_with_sdf_step(
                &xml,
                "pad.sdf",
                "default",
                &NoResources,
                PhysicsEngine::MultiFidelity,
            )
            .is_err()
        );
    }
}

#[test]
fn loaded_skin_returns_to_its_seed_and_reproduces_committed_particles_on_reset() {
    let mut sim = load_world_with_sdf_step(
        GARMENT,
        "pad.sdf",
        "default",
        &NoResources,
        PhysicsEngine::MultiFidelity,
    )
    .unwrap();
    let snapshot = |s: &gz_sim_core::Simulation| {
        let (_, cloth) = bodies(s).next().unwrap();
        (
            cloth.particles().to_vec(),
            cloth.last_boundary_impulses().to_vec(),
        )
    };
    let seed = snapshot(&sim);
    sim.tick().unwrap();
    assert_eq!(snapshot(&sim), seed);
    sim.step_exact(30).unwrap();
    let moved = snapshot(&sim);
    assert_ne!(moved.0, seed.0);
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(snapshot(&sim), seed);
    sim.step_exact(30).unwrap();
    assert_eq!(snapshot(&sim), moved);
}

#[test]
fn a_four_pad_gripper_retains_its_two_loaded_reactions_and_rejects_a_fifth_pad() {
    let pad = &GARMENT[GARMENT.find("<model name=\"left\">").unwrap()
        ..GARMENT.find("</model>").unwrap() + "</model>".len()];
    let mut xml = GARMENT.to_owned();
    let mut four = None;
    for n in 3..=5 {
        let name = format!("pad{n}");
        let parked = pad
            .replace("name=\"left\"", &format!("name=\"{name}\""))
            .replace("-0.012 0.054", &format!("{n} 0.054"));
        xml = xml
            .replacen("<plugin ", &format!("{parked}<plugin "), 1)
            .replace(
                "<plane point=",
                &format!("<sphere link='default::{name}::tip' coupling='two_way'/><plane point="),
            );
        if n == 4 {
            four = Some(xml.clone());
        }
    }
    let load = |xml: &str| {
        load_world_with_sdf_step(
            xml,
            "pads.sdf",
            "default",
            &NoResources,
            PhysicsEngine::MultiFidelity,
        )
    };
    let bad = load(&xml)
        .err()
        .expect("a fifth finite pad exceeds the qualified contact budget");
    assert!(bad.to_string().contains("surface pad count"), "{bad}");
    let bounded = four.unwrap();
    for (tag, why) in [
        ("<plane point='0 0 0'/>", "missing normal"),
        ("<plane normal='0 0 1'/>", "missing point"),
        (
            "<plane point='0 0 0' normal='0 1'/>",
            "three finite coordinates",
        ),
        (
            "<plane point='0 0 0' normal='0 0 1' tangent='1 0 0'/>",
            "unexpected content",
        ),
    ] {
        let bad = load(&bounded.replace("<plane point=\"0 0 0\" normal=\"0 0 1\"/>", tag))
            .err()
            .expect("ambiguous supporting plane");
        assert!(bad.to_string().contains(why), "{bad}");
    }
    let mut fixture = load(&bounded).unwrap();
    let mut reference = load(GARMENT).unwrap();
    // Close the two working pads at the same speed in both scenes.
    for sim in [&mut reference, &mut fixture] {
        for (name, speed) in [("default::left::tip", -0.8), ("default::right::tip", 0.8)] {
            let id = sim
                .world()
                .iter_entities()
                .find_map(|e| {
                    (e.get::<gz_sim_scene::Name>()?.0 == name)
                        .then(|| e.get::<gz_sim_core::EntityId>().unwrap().get())
                })
                .unwrap();
            gz_sim_scene::queue_link_world_velocity(sim, id, [0., speed, 0.], [0.; 3]).unwrap();
        }
    }
    let mut touched = [false; 2];
    for _ in 0..30 {
        fixture.step_exact(1).unwrap();
        reference.step_exact(1).unwrap();
        let extended = bodies(&fixture).next().unwrap().1;
        let original = bodies(&reference).next().unwrap().1;
        assert_eq!(extended.particles(), original.particles());
        let loads = extended.last_boundary_impulses();
        for i in 0..2 {
            assert_eq!(loads[i], original.last_boundary_impulses()[i]);
            touched[i] |= loads[i].linear != [0.; 3];
        }
        assert_eq!([loads[2].linear, loads[3].linear], [[0.; 3]; 2]);
    }
    assert_eq!(touched, [true; 2]);
}
