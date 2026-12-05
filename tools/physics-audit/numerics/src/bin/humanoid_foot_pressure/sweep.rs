// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare crossings at the same heights, including every reversal in the observed outcomes.
use super::*;
use serde::Serialize;

const HEIGHTS: [f64; 9] = [5., 5.25, 5.5, 5.75, 6., 7., 8., 9., 10.];
const LANES: [(&str, &str, usize); 5] = [
    ("baseline", "auto_transfer", 4),
    ("pressure", "pressure_transfer", 4),
    ("fine", "continuous_fine", 4),
    ("finer", "continuous_fine", 8),
    ("finest", "continuous_fine", 16),
];

#[derive(Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
enum Verdict {
    Crossed,
    Fell,
    Incomplete,
}

#[derive(Clone, Copy, Serialize)]
struct Trial {
    outcome: Verdict,
    first_fall_ms: Option<usize>,
    native_solves: usize,
    placements: usize,
    terminal_balanced_ticks: usize,
}

impl From<&Lane> for Trial {
    fn from(lane: &Lane) -> Self {
        let result = &lane.outcome;
        Self {
            outcome: if result.fall.is_some() {
                Verdict::Fell
            } else if result.recovered {
                Verdict::Crossed
            } else {
                Verdict::Incomplete
            },
            first_fall_ms: result.fall,
            native_solves: lane.native_solves,
            placements: result.landings.iter().flatten().count(),
            terminal_balanced_ticks: result.terminal_balanced_ticks,
        }
    }
}

struct Row {
    height_mm: f64,
    trials: [Trial; 5],
    shared_tick: usize,
}

impl Row {
    fn references_agree(&self) -> bool {
        self.trials[2..]
            .windows(2)
            .all(|pair| pair[0].outcome == pair[1].outcome)
    }

    fn describe(&self) -> Value {
        let mut data = json!({
            "height_mm": height_json(self.height_mm),
            "baseline_pressure_last_matched_schedule_tick": self.shared_tick,
            "references_agree": self.references_agree(),
        });
        for ((name, _, _), trial) in LANES.iter().zip(self.trials) {
            data[*name] = json!(trial);
        }
        data
    }
}

// The only authored differences between course heights are the platform
// translation and its two box heights, one collision and one visual.
fn common_world(bytes: &[u8], height_mm: f64) -> Result<String> {
    let world = std::str::from_utf8(bytes)?;
    let height = height_mm * 0.001;
    let pose = format!("<pose>0.76 0 {} 0 0 0</pose>", height * 0.5);
    let size = format!("<size>1.2 1 {height}</size>");
    if world.matches(&pose).count() != 1 || world.matches(&size).count() != 2 {
        return Err("unexpected platform geometry in the height sweep".into());
    }
    Ok(world.replace(&pose, "<pose/>").replace(&size, "<size/>"))
}

fn transitions(rows: &[Row], index: usize) -> Vec<Value> {
    rows.windows(2)
        .filter(|pair| pair[0].trials[index].outcome != pair[1].trials[index].outcome)
        .map(|pair| {
            json!({
                "from_mm":height_json(pair[0].height_mm), "to_mm":height_json(pair[1].height_mm),
                "from":pair[0].trials[index].outcome, "to":pair[1].trials[index].outcome,
            })
        })
        .collect()
}

fn score(rows: &[Row], policy: usize, reference: usize, unanimous_only: bool) -> Value {
    let mut matched = Vec::new();
    let mut wrong = Vec::new();
    let mut unclassified = Vec::new();
    let mut delays = Vec::new();
    let mut absolute_ms = 0;
    for row in rows {
        let (actual, expected) = (row.trials[policy], row.trials[reference]);
        let height = height_json(row.height_mm);
        if expected.outcome == Verdict::Incomplete || (unanimous_only && !row.references_agree()) {
            unclassified.push(height);
            continue;
        }
        if actual.outcome == expected.outcome {
            matched.push(height.clone());
        } else {
            wrong.push(height.clone());
        }
        if let (Some(a), Some(b)) = (actual.first_fall_ms, expected.first_fall_ms) {
            absolute_ms += a.abs_diff(b);
            delays.push(json!({"height_mm":height,"delay_ms":a as i64 - b as i64}));
        }
    }
    json!({
        "classified":matched.len()+wrong.len(), "matches":matched.len(),
        "matched_mm":matched, "wrong_mm":wrong, "unclassified_mm":unclassified,
        "fall_delay_ms_by_height":delays,
        "mean_absolute_fall_error_ms":(!delays.is_empty()).then(||absolute_ms as f64 / delays.len() as f64),
    })
}

fn summarize(rows: &[Row]) -> Value {
    let mut changes = json!({});
    let mut scores = json!({});
    for (i, (name, _, _)) in LANES.iter().enumerate() {
        changes[*name] = json!(transitions(rows, i));
        if i < 2 {
            scores[*name] = json!({
                "fine":score(rows,i,2,false), "finer":score(rows,i,3,false),
                "finest":score(rows,i,4,false), "unanimous_vs_finest":score(rows,i,4,true)
            });
        }
    }
    let disagreements: Vec<_> = rows
        .iter()
        .filter(|row| !row.references_agree())
        .map(|row| height_json(row.height_mm))
        .collect();
    json!({
        "public_step_ms":1,"public_solves_per_lane":END,
        "reference_substeps":{"fine":4,"finer":8,"finest":16},
        "heights": rows.iter().map(Row::describe).collect::<Vec<_>>(),
        "transitions":changes,"reference_disagreements_mm":disagreements,"scores":scores,
    })
}

pub(super) fn read(root: &Path) -> Result<Value> {
    let mut rows = Vec::new();
    let mut common = None;
    for height_mm in HEIGHTS {
        let open = |(name, policy, cuts)| -> Result<Lane> {
            let path = root.join(format!("{height_mm}-{name}"));
            let lane =
                Lane::open(&path, policy, cuts).map_err(|e| format!("{}: {e}", path.display()))?;
            if lane.height_mm != height_mm {
                return Err(format!("wrong platform height in {}", path.display()).into());
            }
            Ok(lane)
        };
        let baseline = open(LANES[0])?;
        let world = common_world(&baseline.world, height_mm)?;
        if common.get_or_insert_with(|| world.clone()) != &world {
            return Err("course inputs other than platform height changed across the sweep".into());
        }
        let mut trials = [Trial::from(&baseline); 5];
        let mut shared_tick = 0;
        // Retain only the baseline while reading each additional 30-second journal.
        for (i, lane) in LANES.into_iter().enumerate().skip(1) {
            let other = open(lane)?;
            let shared = comparison::last_matched_tick(&baseline, &other)?;
            if i == 1 {
                shared_tick = shared;
            }
            trials[i] = Trial::from(&other);
        }
        rows.push(Row {
            height_mm,
            trials,
            shared_tick,
        });
    }
    Ok(summarize(&rows))
}

#[cfg(test)]
#[path = "sweep_tests.rs"]
mod tests;
