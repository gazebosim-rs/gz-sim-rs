// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! What a simulation holds at a step, as text, to find where two runs part.
use super::*;
use crate::linear_battery::Battery;
use gz_sim_core::EntityId;
use sha2::{Digest, Sha256};
use std::{
    fmt::Write as _,
    io::{self, BufRead, Write},
};

const STEP: &str = "step ";

/// Write what moves at the last completed step: a line
/// `step EPOCH TIME_NS HASH`, then `ENTITY_ID FIELD VALUES.. NAME` for every
/// link, joint and battery, and for every particle of a deformable. The values
/// read back to the same `f64`s.
pub fn write_state(sim: &Simulation, out: &mut impl Write) -> io::Result<()> {
    let rows = rows(sim);
    writeln!(
        out,
        "{STEP}{} {} {:016x}",
        sim.epoch(),
        sim.elapsed().as_nanos(),
        hash(&rows)
    )?;
    out.write_all(rows.as_bytes())
}

/// The hash [`write_state`] gives this step. Equal states hash equal.
pub fn state_hash(sim: &Simulation) -> u64 {
    hash(&rows(sim))
}

fn hash(rows: &str) -> u64 {
    let digest = Sha256::digest(rows);
    u64::from_be_bytes(digest[..8].try_into().expect("a digest is 32 bytes"))
}

fn rows(sim: &Simulation) -> String {
    let world = sim.world();
    let mut entities: Vec<_> = world
        .iter_entities()
        .filter_map(|entity| Some((entity.get::<EntityId>()?.get(), entity)))
        .collect();
    entities.sort_unstable_by_key(|(id, _)| *id);
    let mut rows = String::new();
    for (id, entity) in entities {
        let name = entity.get::<Name>().map_or("", |name| &name.0);
        let mut row = |field: &str, values: &[f64]| push(&mut rows, id, field, values, name);
        if entity.get::<EntityKind>() == Some(&EntityKind::Link) {
            if let Some(pose) = entity.get::<WorldPose>() {
                row("position", &pose.translation);
                row("orientation", &pose.rotation);
            }
            if let Some(velocity) = entity.get::<Velocity>() {
                row("linear_velocity", &velocity.linear);
                row("angular_velocity", &velocity.angular);
            }
        }
        if let Some(JointSample { state, .. }) = entity.get() {
            row("joint_position", &[state.position]);
            row("joint_velocity", &[state.velocity]);
        }
        if let Some(BallJointSample { state, .. }) = entity.get() {
            row("joint_orientation", &state.orientation);
            row("joint_velocity", &state.angular_velocity);
        }
        if let Some(UniversalJointSample { state, .. }) = entity.get() {
            row("joint_position", &state.position);
            row("joint_velocity", &state.velocity);
        }
        if let Some(battery) = entity.get::<Battery>() {
            row("battery_charge", &[battery.reading().charge]);
        }
    }
    for (name, body) in deformable::bodies(sim) {
        for (index, particle) in body.particles().iter().enumerate() {
            let index = index as u64;
            push(
                &mut rows,
                index,
                "particle_position",
                &particle.position,
                name,
            );
            push(
                &mut rows,
                index,
                "particle_velocity",
                &particle.velocity,
                name,
            );
        }
    }
    rows
}

fn push(rows: &mut String, id: u64, field: &str, values: &[f64], name: &str) {
    write!(rows, "{id} {field}").expect("a String takes any text");
    for value in values {
        write!(rows, " {value:?}").expect("a String takes any text");
    }
    writeln!(rows, " {name}").expect("a String takes any text");
}

/// Where two state logs first part.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StateDifference {
    /// The `step` line both share, without its hash. Empty when the logs
    /// already part at their first step.
    pub step: String,
    /// Each log's line there, or `None` where it ended.
    pub lines: [Option<String>; 2],
}

/// Walk two logs that [`write_state`] wrote to the first line that differs.
/// They have to be of the same steps.
pub fn first_state_difference(
    first: impl BufRead,
    second: impl BufRead,
) -> io::Result<Option<StateDifference>> {
    let (mut first, mut second) = (first.lines(), second.lines());
    let mut step = String::new();
    loop {
        let lines = [first.next().transpose()?, second.next().transpose()?];
        let steps = [0, 1].map(|i| lines[i].as_deref().and_then(step_of));
        match (&lines, steps) {
            ([None, None], _) => return Ok(None),
            // The rows below say what a differing hash is about.
            (_, [Some(a), Some(b)]) if a == b => a.clone_into(&mut step),
            ([a, b], _) if a == b => {}
            _ => return Ok(Some(StateDifference { step, lines })),
        }
    }
}

/// A `step` line without its hash.
fn step_of(line: &str) -> Option<&str> {
    let (step, _hash) = line.strip_prefix(STEP)?.rsplit_once(' ')?;
    Some(step)
}
