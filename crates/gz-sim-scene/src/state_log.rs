// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! What a simulation holds at a step, as text, to find where two runs part.
use super::*;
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
/// read back to the same `f64`s. A simulation that failed within a step is an
/// error: it has moved part of what the step moves.
pub fn write_state(sim: &Simulation, out: &mut impl Write) -> io::Result<()> {
    if sim.is_faulted() {
        return Err(io::Error::other("the simulation failed within a step"));
    }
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

/// The hash [`write_state`] gives this step. Equal states hash equal. It means
/// nothing once the simulation has failed.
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
        let name = &one_line(name);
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
        if let Ok(battery) = battery_state(sim, id) {
            row("battery_charge", &[battery.charge]);
            row("battery_percentage", &[battery.percentage]);
            row("battery_voltage", &[battery.voltage]);
            row("battery_current", &[battery.current]);
        }
    }
    for (name, body) in deformable::bodies(sim) {
        let name = &one_line(name);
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

/// A name without the line breaks that would end its row.
fn one_line(name: &str) -> String {
    let mut line = String::with_capacity(name.len());
    for c in name.chars() {
        if c.is_control() {
            line.extend(c.escape_default());
        } else {
            line.push(c);
        }
    }
    line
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
/// They have to be of the same steps. A hash that differs over equal lines is a
/// difference too, and text that is no state log is an error.
pub fn first_state_difference(
    first: impl BufRead,
    second: impl BufRead,
) -> io::Result<Option<StateDifference>> {
    let (mut first, mut second) = (first.lines(), second.lines());
    let mut step = String::new();
    let mut heads = [None, None];
    loop {
        let lines = [first.next().transpose()?, second.next().transpose()?];
        let steps = [0, 1].map(|i| lines[i].as_deref().and_then(step_of));
        if heads[0].is_none() && steps.contains(&None) {
            let error = "a state log starts with a step line";
            return Err(io::Error::new(io::ErrorKind::InvalidData, error));
        }
        let ended = |&i: &usize| lines[i].is_none() || steps[i].is_some();
        match (&lines, steps) {
            // The rows, had they differed, would have said what the hash is about.
            _ if heads[0] != heads[1] && [0, 1].iter().all(ended) => {
                return Ok(Some(StateDifference { step, lines: heads }));
            }
            ([None, None], _) => return Ok(None),
            (_, [Some(a), Some(b)]) if a == b => {
                a.clone_into(&mut step);
                heads = lines;
            }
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
