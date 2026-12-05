// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const STOCK: &str = include_str!("../../../../examples/worlds/upstream_diff_drive.sdf");
pub(super) const TILES: [&str; 4] = ["approach_left", "approach_right", "exit_left", "exit_right"];

fn tile(name: &str, x: f64, y: f64, z: f64, size: &str, mu: f64) -> String {
    let color = if mu < 0.1 {
        "0.25 0.70 0.92 1"
    } else {
        "0.48 0.42 0.32 1"
    };
    format!(
        r#"<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="surface">
    <collision name="contact"><geometry><box><size>{size}</size></box></geometry>
    <surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>
    <visual name="deck"><geometry><box><size>{size}</size></box></geometry>
    <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual></link></model>"#
    )
}

pub(super) fn seam(surface: Surface) -> f64 {
    if surface == Surface::IceToDry {
        0.64
    } else {
        1.15
    }
}

pub(super) fn world(args: &Args) -> String {
    let mut decks = String::new();
    // Put the return to dry ground within reach of wheels accelerating on ice.
    let seam = match args.study {
        Some(braking::Study::TurnStop { seam_x }) => seam_x,
        _ => seam(args.surface),
    };
    for (i, name) in TILES.iter().enumerate() {
        let icy = match args.surface {
            Surface::Dry | Surface::Stand => false,
            Surface::Ice => true,
            Surface::LeftIce => i % 2 == 0,
            Surface::RightIce => i % 2 == 1,
            Surface::DryToIce => i >= 2,
            Surface::IceToDry => i < 2,
        };
        // The two 10 m tiles in each lane meet flush. Each wheel starts on its own lane.
        decks += &tile(
            name,
            if i < 2 { seam - 5.0 } else { seam + 5.0 },
            if i % 2 == 0 { 2. } else { -2. },
            -0.05,
            "10 4 0.1",
            if icy { 0.008 } else { 1. },
        );
    }
    if args.surface == Surface::Stand {
        decks += &tile("stand", -0.15, 0., 0.175, "1 0.6 0.35", 1.);
    }
    if let Some(braking::Study::StopAt { marker_x, .. }) = args.study.as_ref() {
        for (post, y) in [("stop_left", 1.65), ("stop_right", -1.65)] {
            decks += &tile(post, *marker_x, y, 0.22, "0.07 0.14 0.44", 1.);
        }
    }
    let (header, _) = STOCK.split_once("    <light ").unwrap();
    let (_, robot) = STOCK.split_once("    <model name='vehicle'>").unwrap();
    let mut xml = format!("{header}{decks}\n<model name='vehicle'>{robot}")
        .replace("<world name=\"diff_drive\">", "<world name=\"default\">");
    if args.surface == Surface::Stand {
        xml = xml.replace("0 0 0.325 0 -0 0", "0 0 0.525 0 -0 0");
    }
    if args.half_step {
        xml = xml.replace(">0.001</max_step_size>", ">0.0005</max_step_size>");
    }
    xml
}

pub(super) fn demand(motion: Motion, ms: u64) -> [f64; 2] {
    if !(500..3500).contains(&ms) {
        return [0., 0.];
    }
    match motion {
        Motion::Forward => [0.5, 0.],
        Motion::Reverse => [-0.5, 0.],
        Motion::Turn if ms >= 1700 => [0.35, 0.8],
        Motion::Turn => [0.5, 0.],
    }
}

/// Limit requested speed using the previous loaded contact point's measured sliding.
/// Preserve the requested turn radius and always allow an immediate zero-speed request.
pub(super) fn command(demand: [f64; 2], s: &Sample, governor: bool) -> [f64; 2] {
    if !governor
        || demand[0] == 0.
        || !s
            .wheels
            .iter()
            .any(|w| w.slip_m_s > 0.06 && w.normal_ns > 0.0001)
    {
        return demand;
    }
    let available = (s.forward_m_s * demand[0].signum()).max(0.) + 0.04;
    let scale = (available / demand[0].abs()).min(1.);
    [scale * demand[0], scale * demand[1]]
}
