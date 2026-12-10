// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Fixed oriented boxes placed from the two endpoints of each top face.
use super::*;
use clap::ValueEnum;

#[derive(Clone, Copy, Debug, Serialize, ValueEnum, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Course {
    Level,
    Ridge,
    Steps,
    Traction,
    Push,
    Drop,
}

pub const ALL: [Course; 6] = [
    Course::Level,
    Course::Ridge,
    Course::Steps,
    Course::Traction,
    Course::Push,
    Course::Drop,
];
pub const DROP_TICK: usize = 7500;
pub const DROP_M: f64 = 0.005;
pub const PUSH_N: f64 = -120.;
pub const PUSH_START: usize = 7500;
pub const PUSH_END: usize = 7580;
pub const GRIP: f64 = 0.8;
pub const SLICK: f64 = 0.18;

#[derive(Clone, Copy, Serialize)]
pub struct Deck {
    pub start_x: f64,
    pub end_x: f64,
    pub start_z: f64,
    pub end_z: f64,
    pub friction: f64,
}

impl Deck {
    fn xml(self, i: usize) -> String {
        let Self {
            start_x,
            end_x,
            start_z,
            end_z,
            friction: mu,
        } = self;
        let dx = end_x - start_x;
        let dz = end_z - start_z;
        let length = dx.hypot(dz);
        let pitch = -dz.atan2(dx);
        let x = (start_x + end_x) * 0.5 - 0.02 * pitch.sin();
        let z = (start_z + end_z) * 0.5 - 0.02 * pitch.cos();
        let color = if mu < GRIP {
            "0.20 0.61 0.82"
        } else if dz > 0. {
            "0.88 0.51 0.15"
        } else if dz < 0. {
            "0.19 0.62 0.46"
        } else if i % 2 == 1 {
            "0.67 0.48 0.23"
        } else {
            "0.33 0.38 0.43"
        };
        let name = if i == 0 {
            "floor".to_owned()
        } else {
            format!("tile{i}")
        };
        format!(
            r#"<model name="{name}"><static>true</static><pose>{x} 0 {z} 0 {pitch} 0</pose>
<link name="ground"><collision name="support"><geometry><box><size>{length} 2 0.04</size></box></geometry>
<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>
<visual name="deck"><geometry><box><size>{length} 2 0.04</size></box></geometry>
<material><diffuse>{color} 1</diffuse></material></visual></link></model>
"#
        )
    }
}

impl Course {
    pub fn name(self) -> &'static str {
        match self {
            Self::Level => "level",
            Self::Ridge => "ridge",
            Self::Steps => "steps",
            Self::Traction => "traction",
            Self::Push => "push",
            Self::Drop => "drop",
        }
    }
    pub fn decks(self) -> Vec<Deck> {
        let mut decks = Vec::new();
        let mut start_x = -1.;
        let mut add = |end_x, start_z, end_z, friction| {
            decks.push(Deck {
                start_x,
                end_x,
                start_z,
                end_z,
                friction,
            });
            start_x = end_x;
        };
        match self {
            Self::Level | Self::Push | Self::Drop => add(1.5, 0., 0., GRIP),
            Self::Ridge => {
                add(0.16, 0., 0., GRIP);
                add(0.34, 0., 0.008, GRIP);
                add(0.52, 0.008, 0., GRIP);
                add(1.5, 0., 0., GRIP);
            }
            Self::Steps => {
                add(0.16, 0., 0., GRIP);
                add(0.35, 0.005, 0.005, GRIP);
                add(0.50, 0.002, 0.002, GRIP);
                add(1.5, 0., 0., GRIP);
            }
            Self::Traction => {
                add(0.16, 0., 0., GRIP);
                add(0.45, 0., 0., SLICK);
                add(1.5, 0., 0., GRIP);
            }
        }
        decks
    }
    pub fn world(self) -> String {
        let (head, tail) = BASE
            .split_once(r#"<model name="floor">"#)
            .expect("standing floor");
        let (_, tail) = tail.split_once("</model>").expect("standing ground model");
        let ground: String = self
            .decks()
            .iter()
            .enumerate()
            .map(|(i, d)| d.xml(i))
            .collect();
        let push = if self == Self::Push {
            format!(
                r#"<plugin filename="gz-sim-scheduled-link-force-system" name="gz::sim::systems::ScheduledLinkForce"><force link="default::humanoid::chest" begin_tick="{PUSH_START}" end_tick="{PUSH_END}" xyz="0 {PUSH_N} 0"/></plugin>"#
            )
        } else {
            String::new()
        };
        let gait = format!(
            r#"<footsteps motion="walk" step_ms="{CYCLE}" support_link="default::floor::ground"
            lateral_m="0.100" length_m="{LENGTH}" count="{STEPS}" placement_feedback="true"
            support_relative="true" recovery_landing="true" heading_gain="0.15" lateral_correction_limit_m="0.014"/>
      <balance "#
        );
        format!("{head}{ground}{push}{tail}")
            .replace("<balance ", &gait)
            .replace(
                r#"ankle_roll" reference="0" stiffness="800" damping="16""#,
                r#"ankle_roll" reference="0" stiffness="800" damping="6""#,
            )
    }
}
