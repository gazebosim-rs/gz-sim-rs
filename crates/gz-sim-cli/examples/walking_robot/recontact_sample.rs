// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_scene::joint_posture::{PostureController, footsteps::RecontactCushion};
use serde::Serialize;

/// Full-rate recording layout shared by the walking demo and the touchdown probe.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub(crate) struct RecontactSample {
    pub step_index: u16,
    pub swing_foot: usize,
    pub touchdown_tick: u64,
    pub unloaded_tick: u64,
    pub previous_impulse_ns: f64,
    pub horizontal_adjustment_m: f64,
    pub height_adjustment_m: f64,
    pub descent_braking_m: f64,
    pub withheld_seek_m: f64,
    pub reaction_filter_adjustment_m: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub repeated_reaction_filter_adjustment_m: Option<f64>,
    pub minimum_share_adjustment: f64,
}

impl RecontactSample {
    pub fn observe(controller: &PostureController) -> Option<Self> {
        let (command, reaction_filter_adjustment_m) = controller.recontact_cushion_with_filter()?;
        Some(Self::from_command(
            command,
            reaction_filter_adjustment_m,
            controller.repeated_reaction_filter_adjustment_m(),
        ))
    }

    fn from_command(
        command: &RecontactCushion,
        reaction_filter_adjustment_m: f64,
        repeated_reaction_filter_adjustment_m: Option<f64>,
    ) -> Self {
        Self {
            step_index: command.step_index,
            swing_foot: command.swing_foot,
            touchdown_tick: command.touchdown_tick,
            unloaded_tick: command.unloaded_tick,
            previous_impulse_ns: command.previous_impulse_ns,
            horizontal_adjustment_m: command.horizontal_adjustment_m,
            height_adjustment_m: command.height_adjustment_m,
            descent_braking_m: command.descent_braking_m,
            withheld_seek_m: command.withheld_seek_m,
            reaction_filter_adjustment_m,
            repeated_reaction_filter_adjustment_m,
            minimum_share_adjustment: command.minimum_share_adjustment,
        }
    }
}

#[cfg(test)]
#[test]
fn legacy_command_literals_and_qualified_recordings_keep_their_respective_wire_layouts() {
    let command = RecontactCushion {
        step_index: 6,
        swing_foot: 1,
        touchdown_tick: 19906,
        unloaded_tick: 19907,
        previous_impulse_ns: 0.25,
        horizontal_adjustment_m: 0.01,
        height_adjustment_m: -0.02,
        descent_braking_m: 0.003,
        withheld_seek_m: 0.004,
        minimum_share_adjustment: 0.125,
    };
    let prefix = concat!(
        r#"{"step_index":6,"swing_foot":1,"touchdown_tick":19906,"unloaded_tick":19907,"#,
        r#""previous_impulse_ns":0.25,"horizontal_adjustment_m":0.01,"height_adjustment_m":-0.02,"#,
        r#""descent_braking_m":0.003,"withheld_seek_m":0.004,"#,
    );
    let tail = r#""minimum_share_adjustment":0.125}"#;
    assert_eq!(
        serde_json::to_string(&command).unwrap(),
        format!("{prefix}{tail}")
    );
    let repeated = RecontactSample::from_command(&command, 0., Some(-0.0002));
    assert_eq!(
        serde_json::to_value(repeated).unwrap()["repeated_reaction_filter_adjustment_m"],
        -0.0002
    );
    let sample = RecontactSample::from_command(&command, -0.0003, None);
    assert_eq!(
        serde_json::to_string(&sample).unwrap(),
        format!(r#"{prefix}"reaction_filter_adjustment_m":-0.0003,{tail}"#)
    );
}
