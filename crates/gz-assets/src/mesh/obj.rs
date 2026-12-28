// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Admission envelope around maintained tobj. Only [`painted`] reads material files.
use super::{
    Detail, FILE_BYTES, MAX_TRIANGLES, MAX_VERTICES, MeshError, TriangleMesh, invalid, io_error,
    read, stl,
};
use std::{cell::RefCell, collections::BTreeMap, io::Cursor, path::Path};

/// How a surface of an OBJ file looks. Its textures are not supported.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    pub diffuse: [f32; 3],
    pub specular: [f32; 3],
    pub emissive: [f32; 3],
    pub roughness: f32,
}

impl Material {
    /// As Gazebo reads it: what the file leaves out is zero, and the shininess changes nothing.
    fn read(from: &tobj::Material) -> Result<Self, MeshError> {
        let refuse = |what| Err(invalid(format!("OBJ material {}: {what}", from.name)));
        let number = |name| match from.unknown_param.get(name) {
            Some(text) => text.parse().ok(),
            None => Some(0.0_f32),
        };
        let texture = [
            &from.ambient_texture,
            &from.diffuse_texture,
            &from.specular_texture,
            &from.normal_texture,
            &from.shininess_texture,
            &from.dissolve_texture,
        ]
        .into_iter()
        .any(Option::is_some)
            || from.unknown_param.keys().any(|name| {
                let name = name.to_ascii_lowercase();
                name.starts_with("map_")
                    || ["bump", "norm", "refl", "disp", "decal"].contains(&name.as_str())
            });
        if texture {
            return refuse("textures are unsupported");
        }
        if from.dissolve.unwrap_or(1.0) != 1.0 || number("Tr") != Some(0.0) {
            return refuse("transparency is unsupported");
        }
        if number("Pm") != Some(0.0) {
            return refuse("metal is unsupported");
        }
        let Some(roughness) = number("Pr").filter(|value| (0.0..=1.0).contains(value)) else {
            return refuse("the roughness is not between 0 and 1");
        };
        let colors = [from.diffuse, from.specular, from.emissive].map(Option::unwrap_or_default);
        if !colors.as_flattened().iter().all(|value| value.is_finite()) {
            return refuse("a color is not finite");
        }
        let [diffuse, specular, emissive] =
            colors.map(|color| color.map(|value| value.clamp(0.0, 1.0)));
        Ok(Self {
            diffuse,
            specular,
            emissive,
            roughness,
        })
    }
}

fn reference(value: &str, count: usize) -> Result<(), MeshError> {
    // Bound before upstream's optional-channel index arithmetic. Zero may not
    // become its missing-index sentinel; negative references use current counts.
    if value.is_empty() || value.len() > 12 {
        return Err(invalid("OBJ face index is missing or excessive"));
    }
    let index: i64 = value
        .parse()
        .map_err(|_| invalid("invalid OBJ face index"))?;
    let count = i64::try_from(count).map_err(|_| invalid("OBJ declaration overflow"))?;
    if index == 0 || index > count || index < -count {
        return Err(invalid("OBJ face index is zero, forward or out of bounds"));
    }
    Ok(())
}

fn corner(value: &str, counts: [usize; 3]) -> Result<(), MeshError> {
    let fields: Vec<_> = value.split('/').collect();
    match fields.as_slice() {
        [v] => reference(v, counts[0]),
        [v, vt] if !vt.is_empty() => {
            reference(v, counts[0])?;
            reference(vt, counts[1])
        }
        [v, vt, vn] if !vn.is_empty() => {
            reference(v, counts[0])?;
            if !vt.is_empty() {
                reference(vt, counts[1])?;
            }
            reference(vn, counts[2])
        }
        _ => Err(invalid("OBJ face corner has unsupported index arity")),
    }
}

/// What to do with the names of materials and their files.
#[derive(Clone, Copy)]
enum Names {
    Refuse,
    LeaveOut,
    Keep,
}

fn envelope(bytes: &[u8], names: Names) -> Result<Vec<u8>, MeshError> {
    if bytes.is_empty() || bytes.len() > FILE_BYTES || bytes.contains(&0) {
        return Err(invalid(
            "OBJ input is empty, contains NUL or exceeds 16 MiB",
        ));
    }
    let text = std::str::from_utf8(bytes).map_err(|_| invalid("OBJ must be UTF-8 text"))?;
    let mut counts = [0_usize; 3];
    let (mut faces, mut groups) = (0_usize, 0_usize);
    let mut admitted = Vec::new();
    for line in text.lines() {
        if line.len() > 2048 || line.contains('\\') {
            return Err(invalid("OBJ line is excessive or uses continuation syntax"));
        }
        let line = line
            .split('#')
            .next()
            .expect("split retains first part")
            .trim();
        let words: Vec<_> = line.split_whitespace().collect();
        let Some(&command) = words.first() else {
            continue;
        };
        match command {
            "v" | "vt" | "vn" => {
                let (channel, arity) = match command {
                    "v" => (0, 3),
                    "vt" => (1, 2),
                    _ => (2, 3),
                };
                if words.len() != arity + 1 {
                    return Err(invalid("OBJ declaration arity is unsupported"));
                }
                for word in &words[1..] {
                    let value: f32 = word
                        .parse()
                        .map_err(|_| invalid("OBJ coordinate is invalid"))?;
                    if !value.is_finite() {
                        return Err(invalid("OBJ coordinate must remain finite as f32"));
                    }
                }
                counts[channel] += 1;
                if counts[channel] > MAX_VERTICES {
                    return Err(invalid("OBJ exceeds 131072 channel declarations"));
                }
            }
            "f" => {
                if words.len() != 4 {
                    return Err(invalid("OBJ requires triangle faces"));
                }
                faces += 1;
                if faces > MAX_TRIANGLES {
                    return Err(invalid("OBJ exceeds 262144 triangles"));
                }
                for value in &words[1..] {
                    corner(value, counts)?;
                }
            }
            "o" | "g" => {
                groups += 1;
                if groups > 128
                    || words.len() != 2
                    || words[1].len() > 255
                    || !words[1]
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b"._-".contains(&b))
                {
                    return Err(invalid("OBJ object/group label is outside bounded subset"));
                }
            }
            "s" => {
                if words.len() != 2 || !(words[1] == "off" || words[1].parse::<u32>().is_ok()) {
                    return Err(invalid("OBJ smoothing metadata is invalid"));
                }
            }
            "mtllib" | "usemtl" if matches!(names, Names::LeaveOut) => continue,
            "mtllib" | "usemtl" if matches!(names, Names::Keep) => {}
            _ => {
                return Err(invalid(
                    "OBJ directive/material/external resource is unsupported",
                ));
            }
        }
        admitted.extend(line.as_bytes());
        admitted.push(b'\n');
    }
    if faces == 0 {
        return Err(invalid("OBJ has no triangle faces"));
    }
    Ok(admitted)
}

/// Decode local triangle-only OBJ to unscaled Z-up geometry. f32 parsing matches
/// existing STL/glTF inputs; no decimal f64 precision preservation is promised.
/// Names of materials are refused, since a visual without them would look different.
pub fn decode(bytes: &[u8]) -> Result<TriangleMesh, MeshError> {
    decode_with(bytes, Detail::All)
}

/// Materials are refused only for [`Detail::All`].
fn decode_with(bytes: &[u8], detail: Detail) -> Result<TriangleMesh, MeshError> {
    let names = match detail {
        Detail::All => Names::Refuse,
        _ => Names::LeaveOut,
    };
    let forbidden = |_: &Path| Err(tobj::LoadError::MaterialParseError);
    let Parsed { mesh, .. } = parse(&envelope(bytes, names)?, detail, forbidden)?;
    Ok(mesh)
}

/// The triangles of each material that has some, in Z-up axes and without those that have no
/// area. The material files are those the OBJ names, in or below `root`.
pub(super) fn painted(
    bytes: &[u8],
    root: &Path,
) -> Result<Vec<(Material, TriangleMesh)>, MeshError> {
    let failure = RefCell::new(None);
    let library = |name: &Path| {
        let path = root.join(name);
        let read = path
            .canonicalize()
            .map_err(|error| io_error(&path, error))
            .and_then(|path| {
                if path.starts_with(root) {
                    read(&path)
                } else {
                    Err(invalid("OBJ material file is outside its directory"))
                }
            });
        // The parser would panic at a color of fewer numbers.
        let read = read.and_then(|bytes| {
            let short = String::from_utf8_lossy(&bytes).lines().any(|line| {
                let mut words = line.split_whitespace();
                matches!(words.next(), Some("Ka" | "Kd" | "Ks" | "Ke")) && words.count() < 3
            });
            if short {
                return Err(invalid(
                    "OBJ material has a color of fewer than three numbers",
                ));
            }
            Ok(bytes)
        });
        match read {
            Ok(bytes) => tobj::load_mtl_buf(&mut bytes.as_slice()),
            Err(error) => {
                failure.borrow_mut().get_or_insert(error);
                Err(tobj::LoadError::OpenFileFailed)
            }
        }
    };
    let parsed = parse(&envelope(bytes, Names::Keep)?, Detail::Visible, library);
    if let Some(error) = failure.take() {
        return Err(error);
    }
    let Parsed {
        mesh,
        materials,
        painted,
    } = parsed?;
    let mut parts = BTreeMap::new();
    for (face, material) in mesh.triangles.iter().zip(painted) {
        let index = material.ok_or_else(|| invalid("OBJ has a face without a known material"))?;
        let (part, moved) = parts.entry(index).or_insert_with(|| {
            let part = TriangleMesh {
                vertices: Vec::new(),
                triangles: Vec::new(),
            };
            (part, BTreeMap::new())
        });
        part.triangles.push(face.map(|corner| {
            *moved.entry(corner).or_insert_with(|| {
                part.vertices.push(mesh.vertices[corner as usize]);
                part.vertices.len() as u32 - 1
            })
        }));
    }
    parts
        .into_iter()
        .map(|(index, (part, _))| Ok((Material::read(&materials[index])?, part)))
        .collect()
}

struct Parsed {
    mesh: TriangleMesh,
    materials: Vec<tobj::Material>,
    /// The index of the material of each triangle.
    painted: Vec<Option<usize>>,
}

fn parse(
    admitted: &[u8],
    detail: Detail,
    library: impl Fn(&Path) -> tobj::MTLLoadResult,
) -> Result<Parsed, MeshError> {
    let options = tobj::LoadOptions {
        single_index: false,
        triangulate: false,
        ..Default::default()
    };
    let (models, materials) = tobj::load_obj_buf(&mut Cursor::new(admitted), &options, library)
        .map_err(|error| invalid(format!("invalid OBJ: {error}")))?;
    let materials =
        materials.map_err(|error| invalid(format!("invalid OBJ materials: {error}")))?;
    if materials.is_empty() && models.len() > 128 {
        return Err(invalid("OBJ model count is unsupported"));
    }
    let mut painted = Vec::new();
    let mut mesh = TriangleMesh {
        vertices: Vec::new(),
        triangles: Vec::new(),
    };
    let mut indexed = BTreeMap::new();
    let mut left_out = Vec::new();
    for model in models {
        let parsed = model.mesh;
        if !parsed.vertex_color.is_empty()
            || !parsed.positions.len().is_multiple_of(3)
            || !parsed.indices.len().is_multiple_of(3)
            || parsed.face_arities.iter().any(|&n| n != 3)
        {
            return Err(invalid("OBJ contains unsupported mesh data"));
        }
        for triangle in parsed.indices.chunks_exact(3) {
            if mesh.triangles.len() == MAX_TRIANGLES {
                return Err(invalid("OBJ aggregate triangle limit"));
            }
            let mut points = [[0.0; 3]; 3];
            for (output, &index) in points.iter_mut().zip(triangle) {
                let start = usize::try_from(index)
                    .map_err(|_| invalid("OBJ index overflow"))?
                    .checked_mul(3)
                    .ok_or_else(|| invalid("OBJ index overflow"))?;
                let point = parsed
                    .positions
                    .get(start..start + 3)
                    .ok_or_else(|| invalid("OBJ position index out of bounds"))?;
                *output = std::array::from_fn(|i| if point[i] == 0.0 { 0.0 } else { point[i] });
                if output.iter().any(|v: &f32| !v.is_finite()) {
                    return Err(invalid("OBJ position must be finite"));
                }
            }
            if detail.leaves_out(points, &mut left_out) {
                continue;
            }
            let mut face = [0; 3];
            for (output, point) in face.iter_mut().zip(points) {
                let key = point.map(f32::to_bits);
                *output = if let Some(&id) = indexed.get(&key) {
                    id
                } else {
                    if mesh.vertices.len() == MAX_VERTICES {
                        return Err(invalid("OBJ exceeds 131072 unique vertices"));
                    }
                    let id = u32::try_from(mesh.vertices.len())
                        .map_err(|_| invalid("OBJ vertex index overflow"))?;
                    indexed.insert(key, id);
                    mesh.vertices.push(point.map(f64::from));
                    id
                };
            }
            stl::normal(&mesh.vertices, face, "OBJ")?;
            mesh.triangles.push(face);
            painted.push(parsed.material_id);
        }
    }
    if mesh.triangles.is_empty() {
        return Err(invalid("OBJ has no decoded triangles"));
    }
    stl::on_surface(&left_out, &indexed, &mesh.triangles, "OBJ")?;
    Ok(Parsed {
        mesh,
        materials,
        painted,
    })
}

pub(super) fn scaled(
    bytes: &[u8],
    scale: [f64; 3],
    detail: Detail,
) -> Result<TriangleMesh, MeshError> {
    stl::scale_mesh(decode_with(bytes, detail)?, scale, "OBJ")
}

/// Immutable GLB with the existing Z-up/Y-up conversion and generated geometric
/// normals. Validated source UVs, normals, groups and smoothing do not add shading.
pub fn visual_glb(bytes: &[u8]) -> Result<Vec<u8>, MeshError> {
    stl::mesh_visual_glb(&decode(bytes)?, "OBJ")
}
