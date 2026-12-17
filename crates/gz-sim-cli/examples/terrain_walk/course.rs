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
    #[value(skip)]
    Unseen {
        seed: u64,
        sensed: bool,
    },
    #[value(skip)]
    Tracked {
        seed: u64,
    },
    #[value(skip)]
    Softened {
        seed: u64,
    },
    #[value(skip)]
    Planted {
        seed: u64,
    },
    #[value(skip)]
    Cushioned {
        seed: u64,
    },
    #[value(skip)]
    FollowThrough {
        seed: u64,
        cushioned: bool,
        #[serde(skip_serializing_if = "one_extra_step")]
        extra_steps: u8,
    },
    #[value(skip)]
    ChangingCushioned {
        change: TreadChange,
    },
    #[value(skip)]
    ChangingPlanted {
        change: TreadChange,
    },
    #[value(skip)]
    ChangingSoft {
        change: TreadChange,
    },
    #[value(skip)]
    Changing {
        change: TreadChange,
        refresh: bool,
    },
}

#[derive(Clone, Copy, Debug, Serialize, ValueEnum, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum TreadChange {
    Raise,
    Lower,
    Steady,
}
impl TreadChange {
    pub fn delta_m(self) -> f64 {
        match self {
            Self::Raise => 0.006,
            Self::Lower => -0.003,
            Self::Steady => 0.,
        }
    }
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

fn one_extra_step(steps: &u8) -> bool {
    *steps == 1
}

impl Course {
    pub fn senses_terrain(self) -> Option<bool> {
        match self {
            Self::Unseen { sensed, .. } => Some(sensed),
            Self::Tracked { .. }
            | Self::Softened { .. }
            | Self::ChangingSoft { .. }
            | Self::Cushioned { .. }
            | Self::FollowThrough { .. }
            | Self::ChangingCushioned { .. }
            | Self::Planted { .. }
            | Self::ChangingPlanted { .. }
            | Self::Changing { .. } => Some(true),
            _ => None,
        }
    }

    pub fn tread_change(self) -> Option<TreadChange> {
        match self {
            Self::Changing { change, .. }
            | Self::ChangingSoft { change }
            | Self::ChangingPlanted { change }
            | Self::ChangingCushioned { change } => Some(change),
            _ => None,
        }
    }

    pub fn planted(self) -> bool {
        self.cushioned()
            || matches!(
                self,
                Self::Planted { .. } | Self::ChangingPlanted { .. } | Self::FollowThrough { .. }
            )
    }

    pub fn cushioned(self) -> bool {
        matches!(
            self,
            Self::Cushioned { .. }
                | Self::ChangingCushioned { .. }
                | Self::FollowThrough {
                    cushioned: true,
                    ..
                }
        )
    }

    pub fn softened(self) -> bool {
        self.planted() || matches!(self, Self::Softened { .. } | Self::ChangingSoft { .. })
    }

    pub fn step_count(self) -> usize {
        if let Self::FollowThrough { extra_steps, .. } = self {
            8 + usize::from(extra_steps)
        } else if self.senses_terrain().is_some() {
            8
        } else {
            STEPS
        }
    }

    pub fn ticks(self) -> usize {
        self.step_count() * CYCLE + 2000
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Tracked { .. } => "tracked",
            Self::FollowThrough {
                cushioned: true, ..
            } => "cushioned",
            Self::FollowThrough {
                cushioned: false, ..
            } => "planted",
            Self::Cushioned { .. } | Self::ChangingCushioned { .. } => "cushioned",
            Self::Planted { .. } | Self::ChangingPlanted { .. } => "planted",
            Self::ChangingSoft { .. } | Self::Softened { .. } => "softened",
            Self::Changing { refresh: true, .. } => "refreshed",
            Self::Changing { refresh: false, .. } => "held",
            Self::Level => "level",
            Self::Ridge => "ridge",
            Self::Steps => "steps",
            Self::Traction => "traction",
            Self::Push => "push",
            Self::Drop => "drop",
            Self::Unseen { sensed, .. } => {
                if sensed {
                    "sensed"
                } else {
                    "fixed"
                }
            }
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
            Self::Changing { .. }
            | Self::ChangingSoft { .. }
            | Self::ChangingPlanted { .. }
            | Self::ChangingCushioned { .. } => {
                return Self::Tracked { seed: 73 }.decks();
            }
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
            Self::Unseen { seed, .. }
            | Self::FollowThrough { seed, .. }
            | Self::Tracked { seed }
            | Self::Softened { seed }
            | Self::Planted { seed }
            | Self::Cushioned { seed } => {
                // Generate only the SDF. The gait is given neither the seed
                // nor this deck list. Ranges are integer millimeters.
                let mut state = seed;
                let mut draw = |lo: u32, hi: u32| {
                    // SplitMix64, reduced to a small inclusive integer range.
                    state = state.wrapping_add(0x9e3779b97f4a7c15);
                    let mut value = state;
                    value = (value ^ (value >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
                    value = (value ^ (value >> 27)).wrapping_mul(0x94d049bb133111eb);
                    let mm = lo + ((value ^ (value >> 31)) % u64::from(hi - lo + 1)) as u32;
                    f64::from(mm) / 1000.
                };
                let edge = draw(160, 190);
                let second_edge = edge + draw(140, 220);
                let third_edge = second_edge + draw(130, 190);
                let first_height = draw(3, 8);
                let mut second_height = draw(1, 7);
                if first_height == second_height {
                    second_height = if first_height < 0.007 {
                        first_height + 0.001
                    } else {
                        0.001
                    };
                }
                add(edge, 0., 0., GRIP);
                add(second_edge, first_height, first_height, GRIP);
                add(third_edge, second_height, second_height, GRIP);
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
        let sensing = match self {
            Self::Softened { .. }
            | Self::Planted { .. }
            | Self::Cushioned { .. }
            | Self::FollowThrough { .. } => {
                r#" sense_terrain="true" track_touchdown="true" soft_touchdown="true""#
            }
            Self::ChangingSoft { .. }
            | Self::ChangingPlanted { .. }
            | Self::ChangingCushioned { .. } => {
                r#" sense_terrain="true" track_touchdown="true" refresh_touchdown_height="true" soft_touchdown="true""#
            }
            Self::Unseen { sensed: true, .. } => r#" sense_terrain="true""#,
            Self::Tracked { .. } | Self::Changing { refresh: false, .. } => {
                r#" sense_terrain="true" track_touchdown="true""#
            }
            Self::Changing { refresh: true, .. } => {
                r#" sense_terrain="true" track_touchdown="true" refresh_touchdown_height="true""#
            }
            _ => "",
        };
        let transfer = if self.cushioned() {
            r#" planted_transfer="true" cushion_recontact="true""#
        } else if self.planted() {
            r#" planted_transfer="true""#
        } else {
            ""
        };
        let count = self.step_count();
        let gait = format!(
            r#"<footsteps motion="walk"{sensing}{transfer} step_ms="{CYCLE}" support_link="default::floor::ground"
            lateral_m="0.100" length_m="{LENGTH}" count="{count}" placement_feedback="true"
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
