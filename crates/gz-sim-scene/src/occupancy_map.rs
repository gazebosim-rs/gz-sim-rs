// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A loaded world cut at a height, as a grid of occupied and free cells.
use crate::{BodyHandle, CollisionGeometry, Name, WorldPose};
use bevy_ecs::hierarchy::ChildOf;
use glam::{DQuat, DVec2, DVec3};
use gz_physics::PhysicsBackend;
use gz_sim_core::Simulation;
use parry3d_f64::shape::{Ball, Capsule, Cuboid, Cylinder};
use sdformat::Geometry;

/// The most cells one map holds.
pub const MAX_MAP_CELLS: usize = 1 << 26;
/// Sides of the polygon that stands for a circle.
const CIRCLE_SIDES: u32 = 64;
/// Overlaps no deeper than this many cells are contact, not occupancy.
const TOUCH: f64 = 1e-6;

/// Where a map cuts the world, and how finely. Lengths are metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MapSlice {
    /// World height of the middle of the slab.
    pub height: f64,
    /// Half the slab's thickness. Whatever touches the slab is occupied.
    pub half_thickness: f64,
    /// Side of a cell.
    pub resolution: f64,
    /// Free margin around everything the slab cuts.
    pub padding: f64,
}

impl Default for MapSlice {
    fn default() -> Self {
        Self {
            height: 0.5,
            half_thickness: 0.1,
            resolution: 0.05,
            padding: 1.0,
        }
    }
}

#[derive(Debug, thiserror::Error)]
pub enum OccupancyMapError {
    #[error("map height must be finite, resolution positive, thickness and padding not negative")]
    Slice,
    #[error("the physics engine does not tell what can move")]
    Engine,
    #[error("nothing that stands still reaches the map's height")]
    Empty,
    #[error("map would exceed {MAX_MAP_CELLS} cells")]
    TooLarge,
    #[error("{0}: plane reaches the map's height")]
    Plane(String),
    #[error("{0}: collision geometry has no map outline")]
    Unsupported(String),
    #[error("{entity}: {source}")]
    Mesh {
        entity: String,
        source: gz_assets::mesh::MeshError,
    },
}

/// Which cells of a horizontal grid something fixed stands in.
#[derive(Debug, Clone, PartialEq)]
pub struct OccupancyMap {
    pub resolution: f64,
    /// World position of the low corner of the first cell.
    pub origin: [f64; 2],
    pub width: usize,
    pub height: usize,
    /// Rows along x, from the lowest y.
    pub occupied: Vec<bool>,
}

impl OccupancyMap {
    /// The image a ROS map server reads: binary PGM, the highest y first, black
    /// where occupied.
    pub fn pgm(&self) -> Vec<u8> {
        let mut image = format!("P5\n{} {}\n255\n", self.width, self.height).into_bytes();
        for row in self.occupied.chunks(self.width).rev() {
            image.extend(row.iter().map(|&occupied| if occupied { 0 } else { 254 }));
        }
        image
    }

    /// The metadata a ROS map server reads, for the image file `image`.
    pub fn yaml(&self, image: &str) -> String {
        let [x, y] = self.origin;
        format!(
            "image: {image}\nresolution: {}\norigin: [{x}, {y}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
            self.resolution
        )
    }
}

/// Cut every collision of a fixed body, where it stands now. Solids are filled;
/// a mesh is a surface, so its inside stays free. Bodies that can move are
/// left out, and so are level planes below the slab.
pub fn occupancy_map(
    sim: &Simulation,
    slice: &MapSlice,
) -> Result<OccupancyMap, OccupancyMapError> {
    let MapSlice {
        height,
        half_thickness,
        resolution,
        padding,
    } = *slice;
    if ![height, half_thickness, resolution, padding]
        .into_iter()
        .all(f64::is_finite)
        || half_thickness < 0.0
        || resolution <= 0.0
        || padding < 0.0
    {
        return Err(OccupancyMapError::Slice);
    }
    let slab = [height - half_thickness, height + half_thickness];
    let outlines = outlines(sim, slab)?;
    let points = || outlines.iter().flatten().copied();
    let low = points()
        .reduce(DVec2::min)
        .ok_or(OccupancyMapError::Empty)?
        - padding;
    let high = points().fold(low, DVec2::max) + padding;
    let size = ((high - low) / resolution).ceil().max(DVec2::ONE);
    if size.x * size.y > MAX_MAP_CELLS as f64 {
        return Err(OccupancyMapError::TooLarge);
    }
    let mut map = OccupancyMap {
        resolution,
        origin: low.to_array(),
        width: size.x as usize,
        height: size.y as usize,
        occupied: vec![false; size.x as usize * size.y as usize],
    };
    for mut outline in outlines {
        for point in &mut outline {
            *point = (*point - low) / resolution;
        }
        mark(&mut map, &outline);
    }
    Ok(map)
}

/// The convex outlines, seen from above, of what stands in the slab.
fn outlines(sim: &Simulation, slab: [f64; 2]) -> Result<Vec<Vec<DVec2>>, OccupancyMapError> {
    let world = sim.world();
    let backend = world
        .get_resource::<PhysicsBackend>()
        .ok_or(OccupancyMapError::Engine)?;
    let fixed = |link| {
        // A model on its way out of the world has no body.
        world.get::<BodyHandle>(link).is_some_and(|body| {
            backend.is_dynamic(body.id()) == Some(false)
                && backend.is_kinematic(body.id()) == Some(false)
        })
    };
    let mut outlines = Vec::new();
    for entity in world.iter_entities() {
        let (Some(shape), Some(pose), Some(link), Some(name)) = (
            entity.get::<CollisionGeometry>(),
            entity.get::<WorldPose>(),
            entity.get::<ChildOf>(),
            entity.get::<Name>(),
        ) else {
            continue;
        };
        if !fixed(link.parent()) {
            continue;
        }
        let name = || name.0.clone();
        // The loader admits only level planes, solid below.
        if let Geometry::Plane { .. } = &*shape.0 {
            if pose.translation[2] >= slab[0] {
                return Err(OccupancyMapError::Plane(name()));
            }
            continue;
        }
        let (vertices, triangles, solid) = surface(&shape.0, name)?;
        let rotation = DQuat::from_array(pose.rotation);
        let vertices: Vec<_> = vertices
            .into_iter()
            .map(|vertex| rotation * vertex + DVec3::from_array(pose.translation))
            .collect();
        let cuts = triangles
            .into_iter()
            .map(|corners| cut(corners.map(|corner| vertices[corner as usize]), slab))
            .filter(|cut| !cut.is_empty());
        if solid {
            let points: Vec<_> = cuts.flatten().collect();
            if !points.is_empty() {
                outlines.push(hull(points));
            }
        } else {
            outlines.extend(cuts);
        }
    }
    Ok(outlines)
}

type Surface = (Vec<DVec3>, Vec<[u32; 3]>, bool);

/// A shape's surface in its own axes, and whether it bounds a convex solid.
fn surface(shape: &Geometry, name: impl Fn() -> String) -> Result<Surface, OccupancyMapError> {
    // Parry's round shapes stand along y, and SDF's along z.
    let upright = |(vertices, triangles): (Vec<DVec3>, _)| {
        let vertices = vertices.into_iter().map(|v| DVec3::new(v.x, v.z, v.y));
        (vertices.collect(), triangles, true)
    };
    Ok(match shape {
        Geometry::Box { size } => {
            let (vertices, triangles) = Cuboid::new(DVec3::from_array(*size) * 0.5).to_trimesh();
            (vertices, triangles, true)
        }
        Geometry::Sphere { radius } => {
            upright(Ball::new(*radius).to_trimesh(CIRCLE_SIDES, CIRCLE_SIDES))
        }
        Geometry::Cylinder { radius, length } => {
            upright(Cylinder::new(length * 0.5, *radius).to_trimesh(CIRCLE_SIDES))
        }
        Geometry::Capsule { radius, length } => {
            upright(Capsule::new_y(length * 0.5, *radius).to_trimesh(CIRCLE_SIDES, CIRCLE_SIDES))
        }
        Geometry::Mesh(mesh) => {
            let mesh = gz_assets::mesh::load(mesh).map_err(|source| OccupancyMapError::Mesh {
                entity: name(),
                source,
            })?;
            let vertices = mesh.vertices.into_iter().map(DVec3::from_array).collect();
            (vertices, mesh.triangles, false)
        }
        _ => return Err(OccupancyMapError::Unsupported(name())),
    })
}

/// The part of a triangle inside the slab, seen from above.
fn cut(triangle: [DVec3; 3], slab: [f64; 2]) -> Vec<DVec2> {
    let mut polygon = triangle.to_vec();
    for (bound, side) in [(slab[0], 1.0), (slab[1], -1.0)] {
        let inside = |point: DVec3| (point.z - bound) * side;
        let mut kept = Vec::with_capacity(polygon.len() + 1);
        for (index, &to) in polygon.iter().enumerate() {
            let from = polygon[(index + polygon.len() - 1) % polygon.len()];
            let (before, after) = (inside(from), inside(to));
            if before * after < 0.0 {
                let mut crossing = from.lerp(to, before / (before - after));
                // A rounding error would put it outside a slab without thickness.
                crossing.z = bound;
                kept.push(crossing);
            }
            if after >= 0.0 {
                kept.push(to);
            }
        }
        polygon = kept;
    }
    polygon.into_iter().map(DVec3::truncate).collect()
}

/// The convex hull of `points`, by Andrew's monotone chain.
fn hull(mut points: Vec<DVec2>) -> Vec<DVec2> {
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    let mut hull: Vec<DVec2> = Vec::new();
    for _ in 0..2 {
        let start = hull.len();
        for &point in &points {
            while let [.., a, b] = hull[start..]
                && (b - a).perp_dot(point - a) <= 0.0
            {
                hull.pop();
            }
            hull.push(point);
        }
        // Each half ends where the other begins.
        hull.pop();
        points.reverse();
    }
    if hull.is_empty() {
        hull.extend(points.first());
    }
    hull
}

/// Occupy the cells a convex outline, in cell units, overlaps.
fn mark(map: &mut OccupancyMap, outline: &[DVec2]) {
    let Some(rows) = span(outline.iter().map(|point| point.y)) else {
        return;
    };
    for y in cells(rows, map.height) {
        // What the outline spans within a row is exactly the row's cells it meets.
        let band = [y as f64 - 2.0 * TOUCH, y as f64 + 1.0 + 2.0 * TOUCH];
        let within = outline.iter().enumerate().flat_map(|(index, &to)| {
            let from = outline[(index + outline.len() - 1) % outline.len()];
            let at = |bound: f64| {
                let (before, after) = (from.y - bound, to.y - bound);
                (before * after < 0.0).then(|| from.lerp(to, before / (before - after)).x)
            };
            let inside = (band[0]..=band[1]).contains(&to.y).then_some(to.x);
            [at(band[0]), at(band[1]), inside]
        });
        if let Some(columns) = span(within.flatten()) {
            let row = y * map.width;
            for x in cells(columns, map.width) {
                map.occupied[row + x] = true;
            }
        }
    }
}

fn span(values: impl Iterator<Item = f64>) -> Option<[f64; 2]> {
    values.fold(None, |span, value| {
        let [low, high] = span.unwrap_or([value; 2]);
        Some([low.min(value), high.max(value)])
    })
}

/// Which of `count` cells `low..high` overlaps. A sheet along the line between
/// two cells is in the higher one, and in the last cell on the map's edge.
fn cells([low, high]: [f64; 2], count: usize) -> std::ops::Range<usize> {
    let first = ((low + TOUCH) as usize).min(count - 1);
    first..((high - TOUCH).ceil() as usize).clamp(first + 1, count)
}
