// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Center of the upward normal load from the course's two stationary supports.
use super::*;
use bevy_ecs::prelude::Resource;

pub(super) fn policy(args: &Args) -> &'static str {
    if args.auto_transfer {
        "auto_transfer"
    } else if args.auto_landing {
        "auto_landing"
    } else if args.landing_window.is_some() {
        "fixed_window"
    } else if args.reference_substeps > 1 {
        "continuous_fine"
    } else {
        "ordinary"
    }
}

#[derive(Clone, Copy, Serialize)]
#[serde(rename_all = "lowercase")]
enum Foot {
    Left,
    Right,
}

#[derive(Clone, Copy, Serialize)]
#[serde(rename_all = "lowercase")]
enum Surface {
    Floor,
    Sill,
}

#[derive(Serialize)]
struct Point {
    substep: u32,
    foot: Foot,
    surface: Surface,
    world_m: [f64; 3],
    normal_z_on_foot: f64,
    normal_impulse_ns: f64,
}

#[derive(Resource)]
pub(super) struct FootPressure {
    feet: [BodyId; 2],
    floor: BodyId,
    sill: Option<BodyId>,
    substeps: u32,
    points: Vec<Point>,
}

#[derive(Serialize)]
pub(super) struct PressureRecord<'a> {
    tick: u64,
    substeps: u32,
    foot_orientations_xyzw: [[f64; 4]; 2],
    pub(super) cop_world_m: [Option<[f64; 3]>; 2],
    points: &'a [Point],
}

impl FootPressure {
    pub(super) fn new(feet: [BodyId; 2], floor: BodyId, sill: Option<BodyId>) -> Self {
        Self {
            feet,
            floor,
            sill,
            substeps: 0,
            points: Vec::new(),
        }
    }

    pub(super) fn begin(&mut self) {
        self.points.clear();
        self.substeps = 0;
    }

    pub(super) fn sample_cut(&mut self, native: &MultiFidelityBackend) {
        for patch in native.rigid_contact_patches() {
            let (index, fixed, foot_is_a) =
                if let Some(i) = self.feet.iter().position(|&f| f == patch.a) {
                    (i, patch.b, true)
                } else if let Some(i) = self.feet.iter().position(|&f| f == patch.b) {
                    (i, patch.a, false)
                } else {
                    continue;
                };
            let surface = if fixed == self.floor {
                Surface::Floor
            } else if Some(fixed) == self.sill {
                Surface::Sill
            } else {
                continue;
            };
            let foot = [Foot::Left, Foot::Right][index];
            let normal_z_on_foot = if foot_is_a {
                patch.normal_on_a[2]
            } else {
                -patch.normal_on_a[2]
            };
            for point in patch.points {
                // The floor and sill are fixed. Their solver anchors are frozen absolute
                // world points; the opposite arm is relative to the responding body's COM.
                // Using either the final foot pose or the last slice alone shifts the moment.
                self.points.push(Point {
                    substep: self.substeps,
                    foot,
                    surface,
                    world_m: if foot_is_a {
                        point.lever_b
                    } else {
                        point.lever_a
                    },
                    normal_z_on_foot,
                    normal_impulse_ns: point.normal_impulse,
                });
            }
        }
        self.substeps += 1;
    }

    pub(super) fn record(&self, sample: &Sample) -> PressureRecord<'_> {
        let mut impulses = [0.; 2];
        let mut moments = [DVec3::ZERO; 2];
        for point in &self.points {
            let i = point.foot as usize;
            let vertical = (point.normal_impulse_ns * point.normal_z_on_foot).max(0.);
            impulses[i] += vertical;
            moments[i] += DVec3::from(point.world_m) * vertical;
        }
        PressureRecord {
            tick: sample.tick,
            substeps: self.substeps,
            foot_orientations_xyzw: sample.foot_orientations_xyzw,
            cop_world_m: std::array::from_fn(|i| {
                (impulses[i] > 0.).then(|| (moments[i] / impulses[i]).to_array())
            }),
            points: &self.points,
        }
    }
}

#[cfg(test)]
#[path = "pressure_tests.rs"]
mod tests;
