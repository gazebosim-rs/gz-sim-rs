// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use Verdict::*;

fn row(height_mm: f64, outcomes: [Verdict; 5]) -> Row {
    let mut trials = outcomes.map(|outcome| Trial {
        outcome,
        first_fall_ms: (outcome == Fell).then_some(5300),
        native_solves: END,
        placements: 1,
        terminal_balanced_ticks: 0,
    });
    if outcomes[1] == Fell {
        trials[1].first_fall_ms = Some(5290);
    }
    Row {
        height_mm,
        trials,
        shared_tick: 3700,
    }
}

#[test]
fn each_reversal_is_reported_and_disagreement_is_scored_separately() {
    let rows = [
        row(5., [Crossed; 5]),
        row(5.25, [Fell, Fell, Crossed, Fell, Fell]),
        row(5.5, [Crossed, Fell, Crossed, Crossed, Crossed]),
        row(5.75, [Fell; 5]),
        row(6., [Fell, Fell, Incomplete, Incomplete, Incomplete]),
    ];
    let result = summarize(&rows);
    let changes = result["transitions"]["baseline"].as_array().unwrap();
    assert_eq!(changes.len(), 3);
    assert_eq!(
        changes[1],
        json!({"from_mm":5.25,"to_mm":5.5,"from":"fell","to":"crossed"})
    );
    assert_eq!(result["reference_disagreements_mm"], json!([5.25]));
    let policy = &result["scores"]["pressure"];
    assert_eq!(policy["fine"]["wrong_mm"], json!([5.25, 5.5]));
    assert_eq!(policy["finest"]["wrong_mm"], json!([5.5]));
    let agreed = &policy["unanimous_vs_finest"];
    assert_eq!(agreed["matches"], 2);
    assert_eq!(agreed["classified"], 3);
    assert_eq!(agreed["unclassified_mm"], json!([5.25, 6]));
    assert_eq!(
        agreed["fall_delay_ms_by_height"],
        json!([{"height_mm":5.75,"delay_ms":-10}])
    );
    assert_eq!(agreed["mean_absolute_fall_error_ms"], 10.);
    assert!(score(&rows[..1], 0, 4, false)["mean_absolute_fall_error_ms"].is_null());
}

#[test]
fn a_walk_without_a_fall_can_still_be_incomplete() {
    let (_, mut lane) = crate::tests::crossing();
    lane.outcome.recovered = false;
    assert!(Trial::from(&lane).outcome == Incomplete);
    lane.outcome.fall = Some(28_004);
    let late = Trial::from(&lane);
    assert!(late.outcome == Fell);
    assert_eq!(late.first_fall_ms, Some(28_004));
}

#[test]
fn only_height_fields_are_removed_when_checking_the_common_course() {
    let xml = |z: &str, h: &str| {
        format!(
            "<pose>0.76 0 {z} 0 0 0</pose><size>1.2 1 {h}</size><size>1.2 1 {h}</size><mass>5</mass>"
        )
    };
    let a = xml("0.0025", "0.005");
    let b = xml("0.003", "0.006");
    let expected = common_world(a.as_bytes(), 5.).unwrap();
    assert_eq!(expected, common_world(b.as_bytes(), 6.).unwrap());
    assert_ne!(
        expected,
        common_world(b.replace(">5<", ">7<").as_bytes(), 6.).unwrap()
    );
    assert!(common_world(a.as_bytes(), 6.).is_err());
    assert!(common_world(a.replacen("0.005", "0.006", 1).as_bytes(), 5.).is_err());
    for n in [4, 8, 16] {
        assert_eq!(cuts("continuous_fine", None, 2, n).unwrap(), [0, n, n]);
    }
}
