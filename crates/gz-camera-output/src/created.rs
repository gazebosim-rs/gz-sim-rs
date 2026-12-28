// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Refuses a created model that the cameras could not show, since that would end the run.
use gz_assets::mesh::{MeshError, load_painted, load_visible};
use gz_render_protocol::{Geometry, MAX_VISUALS, Request, ShapeVisual};
use gz_render_scene::{SnapshotError, extract_camera};
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::CameraSensor;
use gz_sim_server::Server;
use std::{
    cell::RefCell,
    collections::{BTreeMap, btree_map::Entry},
    path::Path,
    time::SystemTime,
};

#[derive(Debug, thiserror::Error)]
enum Hidden {
    #[error(transparent)]
    Snapshot(#[from] SnapshotError),
    #[error("mesh {0}: {1}")]
    Mesh(String, MeshError),
    #[error("mesh {0} glows, which cameras show only in a world with a light")]
    Glow(String),
    #[error("cameras show at most {MAX_VISUALS} visuals and further materials of meshes")]
    TooMany,
}

/// What a renderer makes of a mesh file.
#[derive(Clone, Copy)]
struct Parts {
    /// Of the file that was read.
    version: Option<Version>,
    count: usize,
    glow: bool,
}

/// When a file was last written, and its length.
type Version = (SystemTime, u64);

type Meshes = BTreeMap<(String, bool), Parts>;

pub(crate) fn checked(mut server: Server, origin: [f64; 3]) -> Server {
    let meshes = RefCell::new(Meshes::new());
    server.add_create_check(move |sim, model| {
        let mut meshes = meshes.borrow_mut();
        let cameras = sim.world().iter_entities();
        cameras
            .filter(|entity| entity.contains::<CameraSensor>())
            .filter_map(|camera| Some(camera.get::<EntityId>()?.get()))
            .try_for_each(|camera| check(sim, camera, model, origin, &mut meshes))
            .map_err(|error| error.to_string())
    });
    server
}

fn check(
    sim: &Simulation,
    camera: u64,
    model: u64,
    origin: [f64; 3],
    meshes: &mut Meshes,
) -> Result<(), Hidden> {
    let (visuals, lit) = match extract_camera(sim, camera, 1, origin)? {
        Request::CalibratedShapeSnapshot {
            visuals, lighting, ..
        }
        | Request::CalibratedRgbdShapeSnapshot {
            visuals, lighting, ..
        } => (visuals, lighting.is_some()),
        Request::CalibratedDepthShapeSnapshot { visuals, .. } => (visuals, false),
        _ => return Ok(()),
    };
    let mut count = visuals.len();
    for ShapeVisual { id, geometry, .. } in visuals {
        let Geometry::Mesh {
            path,
            own_materials,
            ..
        } = geometry
        else {
            continue;
        };
        // Identities count up, so those of the new model come after its own.
        let new = id > model;
        let parts = match meshes.entry((path.clone(), own_materials)) {
            Entry::Occupied(parts) if !new || parts.get().version == version(path.as_ref()) => {
                *parts.get()
            }
            entry if new => {
                let parts = load(path.as_ref(), own_materials);
                let parts = parts.map_err(|error| Hidden::Mesh(path.clone(), error))?;
                entry.insert_entry(parts);
                parts
            }
            _ => continue,
        };
        if new && parts.glow && !lit {
            return Err(Hidden::Glow(path));
        }
        count += parts.count - 1;
    }
    match count > MAX_VISUALS {
        true => Err(Hidden::TooMany),
        false => Ok(()),
    }
}

fn version(path: &Path) -> Option<Version> {
    let file = path.metadata().ok()?;
    Some((file.modified().ok()?, file.len()))
}

fn load(path: &Path, own_materials: bool) -> Result<Parts, MeshError> {
    let version = version(path);
    if !own_materials {
        load_visible(path)?;
        return Ok(Parts {
            version,
            count: 1,
            glow: false,
        });
    }
    let parts = load_painted(path)?.parts;
    Ok(Parts {
        version,
        count: parts.len(),
        glow: parts.iter().any(|part| part.material.emissive != [0.0; 3]),
    })
}
