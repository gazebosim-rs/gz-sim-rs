// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Collada scenes, in metres and with the up axis as it is, as in Gazebo.
use super::{
    Detail, Material, MeshError, Painted, Texture, TriangleMesh, invalid, stl, texture::Images,
};
use glam::{DMat4, DVec3, Vec3};
use std::{collections::BTreeMap, path::Path};

/// Of the default PBR material that Gazebo gives those of a Collada file.
const ROUGHNESS: f32 = 0.5;

const EMPTY: &str = "Collada scene has no triangles";

fn parse(bytes: &[u8]) -> Result<gz_collada::Scene, MeshError> {
    let scene = gz_collada::parse(bytes).map_err(|e| invalid(format!("invalid Collada: {e}")))?;
    match scene.warnings.first() {
        Some(warning) => Err(invalid(format!("Collada: {warning}"))),
        None => Ok(scene),
    }
}

/// The triangles of the scene that have each of its materials.
fn surfaces(
    scene: &gz_collada::Scene,
    detail: Detail,
    material: impl Fn(Option<usize>) -> Option<usize>,
) -> Result<BTreeMap<Option<usize>, stl::Surface>, MeshError> {
    let (_, max_triangles) = detail.limits();
    let mut read = 0;
    let mut surfaces = BTreeMap::new();
    for (rows, primitive) in scene.instances() {
        let gz_collada::Mesh {
            positions,
            texcoords,
            ..
        } = &scene.meshes[primitive.mesh];
        let material = material(primitive.material);
        let textured = material.is_some_and(|i| scene.materials[i].diffuse_texture.is_some());
        if textured && texcoords.is_empty() {
            return Err(invalid(
                "Collada mesh with a texture has no coordinates in it",
            ));
        }
        // Before any of them, as triangles that are left out take time too.
        read += positions.len() / 3;
        if read > max_triangles {
            return Err(invalid(format!(
                "Collada exceeds {max_triangles} triangles"
            )));
        }
        let matrix = DMat4::from_cols_array_2d(&rows.map(|row| row.map(f64::from))).transpose();
        let determinant = matrix.determinant();
        if !matrix.is_finite() || matrix.row(3) != glam::DVec4::W || determinant == 0.0 {
            return Err(invalid(
                "Collada node transform must be finite, affine and nonsingular",
            ));
        }
        let surface = surfaces
            .entry(material)
            .or_insert_with(|| stl::Surface::new("Collada", detail, detail.limits()));
        for (index, face) in positions.chunks_exact(3).enumerate() {
            let [a, b, c] = [face[0], face[1], face[2]].map(|point| {
                let point = matrix.transform_point3(DVec3::from(point.map(f64::from)));
                // No negative zero.
                (point.as_vec3() + Vec3::ZERO).to_array()
            });
            let [d, e, f] = match textured {
                // Up in the file.
                true => std::array::from_fn(|corner| {
                    let [u, v] = texcoords[3 * index + corner];
                    [u, 1.0 - v]
                }),
                false => stl::NOWHERE,
            };
            // A mirrored triangle keeps its outside.
            match determinant < 0.0 {
                true => surface.add([a, c, b], [d, f, e])?,
                false => surface.add([a, b, c], [d, e, f])?,
            };
        }
    }
    Ok(surfaces)
}

pub(super) fn scaled(
    bytes: &[u8],
    scale: [f64; 3],
    detail: Detail,
) -> Result<TriangleMesh, MeshError> {
    let surface = surfaces(&parse(bytes)?, detail, |_| None)?.remove(&None);
    let surface = surface.ok_or_else(|| invalid(EMPTY))?;
    stl::scale_mesh(surface.finish()?, scale, "Collada")
}

pub(super) fn painted(bytes: &[u8], root: &Path) -> Result<Vec<Painted>, MeshError> {
    let scene = parse(bytes)?;
    let mut images = Images::new(root);
    let mut vertices = 0;
    let mut parts = Vec::new();
    for (index, surface) in surfaces(&scene, Detail::Visible, |material| material)? {
        // Of a material may be only triangles without area.
        if surface.is_empty() {
            continue;
        }
        let (mesh, coordinates) = surface.finish_textured()?;
        vertices += mesh.vertices.len();
        let source = index.map(|index| &scene.materials[index]);
        let image = source.and_then(|source| source.diffuse_texture.as_ref());
        parts.push(Painted {
            material: source.map_or(Ok(WHITE), material)?,
            mesh,
            texture: match image {
                Some(image) => Some(Texture {
                    image: images.load(&image.path)?,
                    coordinates,
                }),
                None => None,
            },
        });
    }
    if parts.is_empty() {
        return Err(invalid(EMPTY));
    }
    let (max_vertices, _) = Detail::Visible.limits();
    if vertices > max_vertices {
        return Err(invalid(format!("Collada exceeds {max_vertices} vertices")));
    }
    Ok(parts)
}

/// Gazebo's `Default/White`, which a surface without a material has. It glows.
const WHITE: Material = Material {
    diffuse: [1.0; 3],
    specular: [0.0; 3],
    emissive: [1.0; 3],
    roughness: ROUGHNESS,
};

fn material(source: &gz_collada::Material) -> Result<Material, MeshError> {
    let refuse = |what: &str| {
        let name = source.name.as_deref().unwrap_or_default();
        Err(invalid(format!("Collada material {name}: {what}")))
    };
    if source.opacity != 1.0 || source.transparent_texture.is_some() {
        return refuse("transparency is unsupported");
    }
    let specular = match source.shading {
        gz_collada::Shading::Phong | gz_collada::Shading::Blinn => source.specular,
        gz_collada::Shading::Lambert => [0.0; 4],
        gz_collada::Shading::Constant => return refuse("constant shading is unsupported"),
    };
    let colors = [source.diffuse, source.specular, source.emission];
    if !colors.as_flattened().iter().all(|value| value.is_finite()) {
        return refuse("a color is not finite");
    }
    let color = |[r, g, b, _]: [f32; 4]| [r, g, b].map(|value| value.clamp(0.0, 1.0));
    Ok(Material {
        // As in Gazebo, the texture has it alone.
        diffuse: match source.diffuse_texture {
            Some(_) => [1.0; 3],
            None => color(source.diffuse),
        },
        specular: color(specular),
        emissive: color(source.emission),
        roughness: ROUGHNESS,
    })
}
