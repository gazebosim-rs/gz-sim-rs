// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Center of the upward normal load from the course's two stationary supports.
use super::*;
use bevy_ecs::prelude::Resource;

pub(super) fn policy(args: &Args) -> &'static str {
    if args.error_control.is_some() {
        "error_control"
    } else if args.pressure_transfer {
        "pressure_transfer"
    } else if args.auto_transfer {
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
    /// Policy-only runs need measurements only after the original capture-risk trigger fires.
    pub(super) record_points: bool,
    policy_loads: Option<Loads>,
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
    pub(super) fn new(
        feet: [BodyId; 2],
        floor: BodyId,
        sill: Option<BodyId>,
        record_points: bool,
        for_policy: bool,
    ) -> Self {
        Self {
            record_points,
            policy_loads: for_policy.then(Loads::default),
            feet,
            floor,
            sill,
            substeps: 0,
            points: Vec::new(),
        }
    }

    pub(super) fn begin(&mut self) {
        self.points.clear();
        if let Some(loads) = &mut self.policy_loads {
            *loads = Loads::default();
        }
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
                self.observe_point(Point {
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

    fn observe_point(&mut self, point: Point) {
        if let Some(loads) = &mut self.policy_loads {
            loads.add(&point);
        }
        if self.record_points {
            self.points.push(point);
        }
    }

    pub(super) fn centers(&self) -> [Option<[f64; 3]>; 2] {
        if let Some(loads) = &self.policy_loads {
            return loads.centers();
        }
        let mut loads = Loads::default();
        for point in &self.points {
            loads.add(point);
        }
        loads.centers()
    }

    pub(super) fn record(&self, sample: &Sample) -> PressureRecord<'_> {
        PressureRecord {
            tick: sample.tick,
            substeps: self.substeps,
            foot_orientations_xyzw: sample.foot_orientations_xyzw,
            cop_world_m: self.centers(),
            points: &self.points,
        }
    }
}

#[derive(Default)]
struct Loads {
    moments: [DVec3; 2],
    impulses: [f64; 2],
}

impl Loads {
    fn add(&mut self, point: &Point) {
        let i = point.foot as usize;
        let vertical = (point.normal_impulse_ns * point.normal_z_on_foot).max(0.);
        self.impulses[i] += vertical;
        self.moments[i] += DVec3::from(point.world_m) * vertical;
    }

    fn centers(&self) -> [Option<[f64; 3]>; 2] {
        std::array::from_fn(|i| {
            (self.impulses[i] > 0.).then(|| (self.moments[i] / self.impulses[i]).to_array())
        })
    }
}

#[cfg(test)]
#[path = "pressure_tests.rs"]
mod tests;
