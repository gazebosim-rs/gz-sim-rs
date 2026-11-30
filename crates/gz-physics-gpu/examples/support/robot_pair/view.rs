// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

type Piece<'a> = (&'a str, [f64; 3], f64, Value, [f64; 4]);

#[derive(Default)]
pub struct Capture {
    frames: Vec<(String, String)>,
    samples: Vec<Value>,
}
impl Capture {
    /// Row zero's arm and rows zero and two's grippers, in separate display frames.
    pub fn sample(&mut self, tick: usize, rows: &[RobotPairLane]) {
        let mut visuals = Vec::new();
        let mut models = Vec::new();
        let mut model = |name: &str, pieces: Vec<Piece<'_>>| {
            let id = 2 + visuals.len() + models.len();
            let mut ids = Vec::new();
            for (label, p, q, shape, color) in pieces {
                let visual = id + 1 + ids.len();
                ids.push(visual);
                visuals.push(json!({"id":visual,"name":format!("default::{name}::{label}"),"translation":p,"rotation":[0.,(-q*0.5).sin(),0.,(-q*0.5).cos()],"shape":shape,"color":color}));
            }
            models.push(json!({"model_id":id,"name":format!("default::{name}"),"visual_ids":ids,"can_remove":false,"can_set_state":false}));
        };
        let cuboid = |size: [f64; 3]| json!({"kind":"box","size":size});
        let ball = |r: f64| json!({"kind":"sphere","radius":r});
        let blue = [0.1, 0.54, 0.72, 1.];
        let cream = [0.87, 0.78, 0.58, 1.];
        let dark = [0.24, 0.31, 0.38, 1.];
        let orange = [0.98, 0.45, 0.12, 1.];
        let arm = &rows[0].arm;
        let base = [-0.30, 0.15, 0.24];
        let [elbow, tip] = arm
            .points()
            .map(|[x, z]| [base[0] + x, base[1], base[2] + z]);
        let mid = |a: [f64; 3], b: [f64; 3]| std::array::from_fn(|i| (a[i] + b[i]) * 0.5);
        let [a, b] = reference::angles(arm);
        model(
            "revolute_arm",
            vec![
                (
                    "post",
                    [-0.30, 0.15, 0.12],
                    0.,
                    cuboid([0.035, 0.06, 0.24]),
                    dark,
                ),
                (
                    "upper",
                    mid(base, elbow),
                    a,
                    cuboid([arm.length[0], 0.035, 0.035]),
                    blue,
                ),
                (
                    "forearm",
                    mid(elbow, tip),
                    a + b,
                    cuboid([arm.length[1], 0.03, 0.03]),
                    cream,
                ),
                ("tip", tip, 0., ball(0.025), orange),
            ],
        );
        for (i, name, x) in [(0, "friction_grip", -0.13), (2, "smooth_grip", 0.12)] {
            let l = &rows[i].gripper;
            let [z, left, right] = l.position;
            let half = l.half_size;
            let p = |px: f64, pz: f64| [px + x, -0.15, pz];
            model(
                name,
                vec![
                    (
                        "table",
                        p(0., -0.009),
                        0.,
                        cuboid([0.19, 0.13, 0.018]),
                        dark,
                    ),
                    (
                        "carriage",
                        p(0., z + 0.082),
                        0.,
                        cuboid([0.13, 0.026, 0.018]),
                        cream,
                    ),
                    (
                        "left",
                        p(left, z),
                        0.,
                        cuboid([half[0][0] * 2., 0.032, half[0][1] * 2.]),
                        blue,
                    ),
                    (
                        "right",
                        p(right, z),
                        0.,
                        cuboid([half[1][0] * 2., 0.032, half[1][1] * 2.]),
                        blue,
                    ),
                    (
                        "left_stem",
                        p(left, z + 0.047),
                        0.,
                        cuboid([0.008, 0.018, 0.070]),
                        cream,
                    ),
                    (
                        "right_stem",
                        p(right, z + 0.047),
                        0.,
                        cuboid([0.008, 0.018, 0.070]),
                        cream,
                    ),
                    (
                        "sphere",
                        p(l.ball[0], l.ball[1]),
                        l.angle,
                        ball(l.radius),
                        orange,
                    ),
                ],
            );
        }
        let seq = self.frames.len() + 1;
        self.frames.push((json!({"version":1,"kind":"scene","world":"default","world_id":1,"epoch":0,"sequence":seq,"seconds":tick/1000,"nanoseconds":tick%1000*1_000_000,"paused":false,"visuals":visuals}).to_string(),json!({"version":1,"kind":"lifecycle_catalog","world_id":1,"epoch":0,"scene_sequence":seq,"models":models,"templates":[]}).to_string()));
        self.samples.push(json!({"tick_ms":tick,"arm_elbow_tip_local_m":arm.points(),"gripper_centers_local_m":[rows[0].gripper.position,rows[2].gripper.position],"sphere_centers_local_m":[rows[0].gripper.ball,rows[2].gripper.ball]}));
    }
    pub fn write(self, dir: &Path) -> Result<()> {
        gz_sim_cli::export_archive(&dir.join("replay"), Default::default(), self.frames)?;
        fs::write(
            dir.join("samples.json"),
            serde_json::to_vec_pretty(&self.samples)?,
        )?;
        Ok(())
    }
}
