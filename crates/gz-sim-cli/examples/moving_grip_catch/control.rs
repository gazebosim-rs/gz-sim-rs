// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use clap::ValueEnum;
use serde::Serialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum Case {
    Rising,
    Early,
    Falling,
    Delayed,
    Heavy,
    Miss,
}
impl Case {
    pub fn mass(self) -> f64 {
        if self == Self::Heavy { 0.27 } else { 0.2 }
    }
    pub fn fault(self) -> u32 {
        match self {
            Self::Early => 1250,
            Self::Falling => 2650,
            _ => 1800,
        }
    }
    pub fn delay(self) -> u32 {
        match self {
            Self::Delayed => 110,
            Self::Miss => 750,
            _ => 30,
        }
    }
}
/// All state transitions use the 200 µs public observation clock.
pub const END: u32 = 7200;
/// Position and velocity commands track a rising and then descending carriage.
/// Once caught, the carriage continues its trip and lowers the parcel onto the deck.
pub fn lift_force(tick: u32, pad_z: f64, pad_v: f64, mass: f64, holding: bool) -> f64 {
    let t = tick as f64 * 0.0002;
    let (z, v) = if t < 0.08 {
        (0.30, 0.)
    } else if t < 0.46 {
        (0.30 + (t - 0.08) * 0.30, 0.30)
    } else {
        (
            (0.414 - (t - 0.46) * 0.18).max(0.30),
            if t < 1.0933 { -0.18 } else { 0. },
        )
    };
    let total = 0.56 + if holding { mass } else { 0. };
    total * (9.81 + 650. * (z - pad_z) + 42. * (v - pad_v))
}
