// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Runtime and recorded-scene export shared by the CLI and offline examples.
pub mod command_replay;
pub mod live;
pub mod navigation_run;
pub mod shift_run;
pub mod traffic_run;
pub mod warehouse;
pub mod warehouse_navigation;
pub mod warehouse_run;
pub mod warehouse_shift;
pub mod warehouse_traffic;
mod web;
pub mod wheel_course;

use std::error::Error;
pub use web::parked::ParkedFence;
pub use web::recording::{EXPORT_ASSET_PREFIX, archive_scenes, export_archive, export_archive_at};
pub use web::{ArchiveVisuals, primitive_frame};

/// Reports the failed system's own diagnostic, such as a physics engine error,
/// instead of the generic terminal step error that wraps it.
pub fn with_fault(
    simulation: &gz_sim_core::Simulation,
    error: impl Into<Box<dyn Error>>,
) -> Box<dyn Error> {
    match simulation.fault() {
        Some(fault) => fault.to_string().into(),
        None => error.into(),
    }
}
