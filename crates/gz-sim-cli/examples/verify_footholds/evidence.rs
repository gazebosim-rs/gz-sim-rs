// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{CYCLE, Result, Step, TICKS};
use serde::Deserialize;
use std::{
    fs::File,
    io::{BufRead, BufReader},
    path::Path,
};

#[derive(Deserialize)]
pub(super) struct Touchdown {
    foot: usize,
    unloaded_since_ms: usize,
    touchdown_ms: usize,
    touchdown_x_m: f64,
    preceding_com_velocity_m_s: [f64; 3],
    normal_impulse_ns: f64,
    chosen_x_m: Option<f64>,
}
pub(super) struct Contacts([Vec<Touchdown>; 2]);
impl Contacts {
    pub fn read(path: &Path, steps: &[Step]) -> Result<Self> {
        let mut feet: [Vec<Touchdown>; 2] = Default::default();
        for line in BufReader::new(File::open(path)?).lines() {
            let e: Touchdown = serde_json::from_str(&line?)?;
            let events = feet.get_mut(e.foot).ok_or("invalid touchdown foot")?;
            if e.touchdown_ms > TICKS
                || e.unloaded_since_ms >= e.touchdown_ms
                || e.normal_impulse_ns <= 0.001
                || events
                    .last()
                    .is_some_and(|last| last.touchdown_ms >= e.unloaded_since_ms)
            {
                return Err("invalid or overlapping touchdown events".into());
            }
            events.push(e);
        }
        for (i, s) in steps.iter().enumerate() {
            let start = i * CYCLE;
            let end = start + CYCLE;
            // Last on tied lengths, matching the recorder's in-cycle swing definition.
            let e = feet[1 - i % 2]
                .iter()
                .filter(|e| e.touchdown_ms > start && e.unloaded_since_ms < end)
                .max_by_key(|e| e.touchdown_ms.min(end) - e.unloaded_since_ms.max(start));
            if !e.is_some_and(|e| {
                e.unloaded_since_ms == s.liftoff_ms
                    && e.touchdown_ms == s.first_impact_ms
                    && e.touchdown_x_m == s.landing.touchdown_x_m
                    && e.chosen_x_m == Some(s.landing.decision.chosen_x_m)
                    && e.normal_impulse_ns == s.impact_impulse_ns
                    && e.preceding_com_velocity_m_s == s.incoming_foot_com_velocity_m_s
            }) {
                return Err(format!("touchdown events disagree with placement {}", i + 1).into());
            }
        }
        Ok(Self(feet))
    }

    pub fn loaded(&self, tick: usize) -> [bool; 2] {
        self.0.each_ref().map(|events| {
            let next = events.partition_point(|e| e.touchdown_ms <= tick);
            events.get(next).is_none_or(|e| e.unloaded_since_ms > tick)
        })
    }
}
// Millimetre edge positions and top heights for the reserved SplitMix64 courses.
pub(crate) fn terrain(seed: u64) -> Result<([i32; 3], [i32; 2])> {
    let dimensions = match seed {
        73 => ([170, 389, 576], [4, 5]),
        127 => ([190, 344, 521], [8, 3]),
        701 => ([180, 343, 515], [5, 6]),
        2027 => ([182, 355, 544], [5, 4]),
        529 => ([171, 368, 520], [5, 3]),
        1601 => ([165, 383, 524], [6, 2]),
        907 => ([170, 310, 473], [7, 4]),
        2081 => ([178, 322, 462], [3, 7]),
        5927 => ([160, 321, 475], [4, 6]),
        4093 => ([189, 356, 489], [7, 4]),
        1373 => ([169, 372, 516], [7, 2]),
        3259 => ([164, 352, 508], [5, 4]),
        8087 => ([172, 346, 513], [6, 5]),
        1559 => ([185, 399, 573], [4, 6]),
        3167 => ([160, 371, 537], [6, 3]),
        6863 => ([185, 356, 496], [8, 3]),
        _ => return Err("unexpected terrain seed".into()),
    };
    Ok(dimensions)
}
/// Authenticate the clock and gravitational impulse used in the recontact calculation.
pub(crate) fn check_clock_and_gravity(doc: &roxmltree::Document<'_>) -> Result<()> {
    fn unique_child<'a, 'b>(
        node: roxmltree::Node<'a, 'b>,
        name: &str,
    ) -> Result<roxmltree::Node<'a, 'b>> {
        let mut matches = node.children().filter(|child| child.has_tag_name(name));
        let child = matches.next().ok_or_else(|| format!("missing {name}"))?;
        if matches.next().is_some() {
            return Err(format!("ambiguous {name}").into());
        }
        Ok(child)
    }
    let world = unique_child(doc.root_element(), "world")?;
    let gravity = unique_child(world, "gravity")?
        .text()
        .unwrap_or_default()
        .split_whitespace()
        .map(str::parse::<f64>)
        .collect::<std::result::Result<Vec<_>, _>>()?;
    let dt = unique_child(unique_child(world, "physics")?, "max_step_size")?
        .text()
        .unwrap_or_default()
        .trim()
        .parse::<f64>()?;
    if gravity != [0., 0., -9.81] || dt != 0.001 {
        return Err(
            "recontact evidence requires a 1 ms clock and 9.81 m/s² downward gravity".into(),
        );
    }
    Ok(())
}

pub(super) fn check_terrain(xml: &str, seed: u64) -> Result<()> {
    let doc = roxmltree::Document::parse(xml)?;
    let (edges, heights) = terrain(seed)?;
    let boundaries = [-1000, edges[0], edges[1], edges[2], 1500];
    for (i, (name, height)) in ["floor", "tile1", "tile2", "tile3"]
        .into_iter()
        .zip([0, heights[0], heights[1], 0])
        .enumerate()
    {
        let mut models = doc
            .descendants()
            .filter(|n| n.has_tag_name("model") && n.attribute("name") == Some(name));
        let model = models.next().ok_or("missing terrain model")?;
        let pose = model.children().find(|n| n.has_tag_name("pose"));
        let ground = model
            .children()
            .find(|n| n.has_tag_name("link") && n.attribute("name") == Some("ground"));
        let collision = ground.and_then(|g| {
            g.children()
                .find(|n| n.has_tag_name("collision") && n.attribute("name") == Some("support"))
        });
        let size = collision
            .and_then(|c| c.descendants().find(|n| n.has_tag_name("box")))
            .and_then(|b| b.children().find(|n| n.has_tag_name("size")));
        let values = |n: Option<roxmltree::Node<'_, '_>>| -> Result<Vec<f64>> {
            Ok(n.and_then(|n| n.text())
                .ok_or("missing terrain pose or box")?
                .split_whitespace()
                .map(str::parse)
                .collect::<std::result::Result<_, _>>()?)
        };
        let midpoint = f64::from(boundaries[i] + boundaries[i + 1]) / 2000.;
        let length = f64::from(boundaries[i + 1] - boundaries[i]) / 1000.;
        let near = |a: &[f64], b: &[f64]| {
            a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12)
        };
        if !model
            .parent_element()
            .is_some_and(|w| w.has_tag_name("world"))
            || pose.is_none_or(|p| p.attributes().len() != 0)
            || ground.is_none_or(|g| g.children().any(|c| c.has_tag_name("pose")))
            || collision.is_none_or(|c| c.children().any(|n| n.has_tag_name("pose")))
            || models.next().is_some()
            || !model
                .children()
                .any(|c| c.has_tag_name("static") && c.text() == Some("true"))
            || !near(
                &values(pose)?,
                &[midpoint, 0., f64::from(height) / 1000. - 0.02, 0., 0., 0.],
            )
            || !near(&values(size)?, &[length, 2., 0.04])
        {
            return Err(format!("terrain model {name} differs from seed {seed}").into());
        }
    }
    Ok(())
}
