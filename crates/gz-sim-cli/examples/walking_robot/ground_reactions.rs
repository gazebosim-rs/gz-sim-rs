// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Serialize the same foot and terrain identities for course and matched landing recordings.
use super::*;
#[derive(Debug, Clone, PartialEq, Serialize)]
pub(super) struct ContactImpulse {
    pub(super) foot: usize,
    pub(super) deck: usize,
    pub(super) normal_ns: [f64; 3],
    pub(super) friction_ns: [f64; 3],
}

pub(super) fn read(
    reactions: &[gz_physics_multifidelity::FootGroundImpulse],
    robot: &Robot,
    loads: [f64; 2],
) -> Result<Vec<ContactImpulse>> {
    let mut measured = Vec::new();
    let mut vertical = [0.; 2];
    for reaction in reactions {
        let foot = robot
            .feet
            .iter()
            .position(|&id| id == reaction.foot)
            .ok_or("unexpected foot in reaction observations")?;
        let deck = robot
            .grounds
            .iter()
            .position(|&id| id == reaction.support)
            .ok_or("unexpected support in reaction observations")?;
        let normal = DVec3::from(reaction.normal_ns);
        let friction = DVec3::from(reaction.friction_ns);
        if !normal.is_finite() || !friction.is_finite() {
            return Err("nonfinite foot reaction".into());
        }
        vertical[foot] += normal.z;
        if normal != DVec3::ZERO || friction != DVec3::ZERO {
            measured.push(ContactImpulse {
                foot,
                deck,
                normal_ns: normal.to_array(),
                friction_ns: friction.to_array(),
            });
        }
    }
    if vertical
        .iter()
        .zip(loads)
        .any(|(j, measured)| (j - measured).abs() > 1e-12)
    {
        return Err("ground reaction vectors disagree with the normal load sensor".into());
    }
    Ok(measured)
}
