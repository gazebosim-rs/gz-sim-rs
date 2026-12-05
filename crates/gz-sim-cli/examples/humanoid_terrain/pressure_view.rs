// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Draw the measured center of pressure above each loaded sole in the replay.
use super::Result;
use serde_json::{Value, json};

const STEM_HEIGHT_M: f64 = 0.140;
const HEAD_RADIUS_M: f64 = 0.014;

// The static terrain fixture has fewer than 256 native identities. Read-only
// overlays use a separate range, allocating a fresh model after each unloading.
pub(super) struct Markers {
    model_ids: [Option<u32>; 2],
    next_id: u32,
}

impl Default for Markers {
    fn default() -> Self {
        Self {
            model_ids: [None; 2],
            next_id: 1_000_000,
        }
    }
}

impl Markers {
    pub(super) fn annotate(
        &mut self,
        frame: &mut (String, String),
        centers: [Option<[f64; 3]>; 2],
    ) -> Result<()> {
        let mut scene: Value = serde_json::from_str(&frame.0)?;
        let mut catalog: Value = serde_json::from_str(&frame.1)?;
        let visuals = scene["visuals"].as_array_mut().ok_or("missing visuals")?;
        let models = catalog["models"].as_array_mut().ok_or("missing models")?;
        for (i, point) in centers.into_iter().enumerate() {
            let Some([x, y, z]) = point else {
                self.model_ids[i] = None;
                continue;
            };
            let id = *self.model_ids[i].get_or_insert_with(|| {
                let id = self.next_id;
                self.next_id += 3;
                id
            });
            let side = ["left", "right"][i];
            let color = [[0.0, 0.88, 0.92, 1.0], [1.0, 0.38, 0.02, 1.0]][i];
            let name = format!("default::{side}_foot_pressure");
            models.push(json!({"model_id":id,"name":name,"visual_ids":[id+1,id+2],
                "can_remove":false,"can_set_state":false}));
            let mut visual = |offset, suffix, height, shape| {
                visuals.push(json!({"id":id+offset,"name":format!("{name}::{suffix}"),
                    "translation":[x,y,z+height],"rotation":[0,0,0,1],
                    "shape":shape,"color":color}));
            };
            visual(
                1_u32,
                "stem",
                STEM_HEIGHT_M / 2.,
                json!({"kind":"box","size":[0.008,0.008,STEM_HEIGHT_M]}),
            );
            visual(
                2,
                "center",
                STEM_HEIGHT_M,
                json!({"kind":"sphere","radius":HEAD_RADIUS_M}),
            );
        }
        frame.0 = serde_json::to_string(&scene)?;
        frame.1 = serde_json::to_string(&catalog)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(sequence: u32) -> (String, String) {
        (json!({"version":1,"kind":"scene","world":"default","world_id":1,"epoch":0,
            "seconds":0,"nanoseconds":(sequence-1)*1_000_000,"sequence":sequence,"paused":false,
            "visuals":[{"id":3,"name":"default::terrain::visual","shape":{"kind":"box","size":[1,1,1]},
                "translation":[0,0,0],"rotation":[0,0,0,1],"color":[1,1,1,1]}]}).to_string(),
         json!({"version":1,"kind":"lifecycle_catalog","world_id":1,"epoch":0,
            "scene_sequence":sequence,"templates":[],"models":[{"model_id":2,"name":"default::terrain",
                "visual_ids":[3],"can_remove":false,"can_set_state":false}]}).to_string())
    }

    #[test]
    fn loaded_markers_follow_measured_points_and_unloading_retires_only_that_foot() {
        let mut markers = Markers::default();
        let left = Some([0.25, 0.1, 0.005]);
        let right = Some([-0.25, -0.1, 0.0]);
        let samples = [[None, None], [left, right], [None, right], [right, left]];
        let mut frames = Vec::new();
        let mut models = Vec::new();
        for (index, sample) in samples.into_iter().enumerate() {
            let mut frame = frame(index as u32 + 1);
            markers.annotate(&mut frame, sample).unwrap();
            let scene: Value = serde_json::from_str(&frame.0).unwrap();
            let catalog: Value = serde_json::from_str(&frame.1).unwrap();
            let visuals = scene["visuals"].as_array().unwrap();
            assert_eq!(visuals.len(), 1 + sample.iter().flatten().count() * 2);
            for (side, point) in ["left", "right"].into_iter().zip(sample) {
                let held = |suffix| {
                    visuals
                        .iter()
                        .find(|v| v["name"] == format!("default::{side}_foot_pressure::{suffix}"))
                };
                assert_eq!(held("center").is_some(), point.is_some());
                if let Some([x, y, z]) = point {
                    let stem = held("stem").unwrap();
                    let center = held("center").unwrap();
                    assert_eq!(stem["translation"], json!([x, y, z + STEM_HEIGHT_M / 2.]));
                    assert_eq!(stem["shape"]["size"][2], STEM_HEIGHT_M);
                    assert_eq!(center["translation"], json!([x, y, z + STEM_HEIGHT_M]));
                    assert_eq!(center["shape"]["radius"], HEAD_RADIUS_M);
                }
            }
            models.push(catalog["models"].as_array().unwrap().clone());
            frames.push(frame);
        }
        assert_eq!(models[1][2], models[2][1]);
        assert_eq!(models[2][1], models[3][2]);
        assert_ne!(models[1][1]["model_id"], models[3][1]["model_id"]);
        let temp = tempfile::tempdir().unwrap();
        gz_sim_cli::export_archive(&temp.path().join("replay"), Default::default(), frames)
            .unwrap();
    }

    #[test]
    fn malformed_native_frame_is_rejected() {
        let mut markers = Markers::default();
        for mut bad in [
            ("!".into(), "{}".into()),
            ("{}".into(), "!".into()),
            ("{}".into(), "{}".into()),
            (r#"{"visuals":[]}"#.into(), "{}".into()),
        ] {
            assert!(markers.annotate(&mut bad, [None, None]).is_err());
        }
    }
}
