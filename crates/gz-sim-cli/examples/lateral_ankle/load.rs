// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
#[derive(Serialize)]
pub(crate) struct Load {
    #[serde(flatten)]
    pub normal: Support,
    pub tangential_impulse_ns: [f64; 3],
    pub tangential_force_n: [f64; 3],
    pub slip_velocity_m_s: [f64; 3],
    pub sticking: bool,
    pub slip_distance_m: f64,
    pub friction_loss_j: f64,
    pub expected_corner_forces_n: [f64; 4],
    pub expected_corner_impulses_ns: [f64; 4],
    pub expected_center_of_pressure_m: [f64; 3],
    pub expected_tangential_impulse_ns: [f64; 3],
    pub expected_tangential_force_n: [f64; 3],
    pub expected_slip_velocity_m_s: [f64; 3],
    pub expected_sticking: bool,
}
