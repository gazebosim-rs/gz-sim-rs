// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics_distributed::articulation::ArticulationError;
use std::{fs, io, os::unix::fs::PermissionsExt, path::Path};

/// Let a native solve finish while directory permissions prevent its durability
/// barrier. Return whether this account actually experienced the denial.
pub fn deny_directory_open(
    session: &Path,
    solve: impl FnOnce() -> Result<(), ArticulationError>,
) -> io::Result<bool> {
    let original = fs::metadata(session)?.permissions();
    fs::set_permissions(session, fs::Permissions::from_mode(0o300))?;
    let denied =
        fs::File::open(session).is_err_and(|e| e.kind() == io::ErrorKind::PermissionDenied);
    let result = denied.then(solve);
    fs::set_permissions(session, original)?;
    if let Some(result) = result {
        assert!(
            matches!(result, Err(ArticulationError::Publication(e)) if e.kind() == io::ErrorKind::PermissionDenied)
        );
    }
    Ok(denied)
}
