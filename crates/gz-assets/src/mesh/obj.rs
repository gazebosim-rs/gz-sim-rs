// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Admission envelope around maintained tobj. Only [`painted`] reads material files.
use super::{
    Detail, FILE_BYTES, MAX_TRIANGLES, MAX_VERTICES, MeshError, TriangleMesh, invalid, io_error,
    read, stl,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::Cursor,
    path::{Path, PathBuf},
};

const MAX_MATERIALS: usize = 4096;

/// How a surface of an OBJ file looks. Its textures are not supported.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    pub diffuse: [f32; 3],
    pub specular: [f32; 3],
    pub emissive: [f32; 3],
    pub roughness: f32,
}

/// A material as its lines give it. What they leave out is zero.
#[derive(Default)]
struct Draft {
    name: String,
    colors: [[f32; 3]; 3],
    roughness: f32,
    dissolve: Option<bool>,
    transmission: bool,
    metal: bool,
    texture: bool,
    /// The first property that has no number.
    unreadable: Option<String>,
}

impl Draft {
    /// The numbers after the property `name`. Whatever follows them is no error.
    fn numbers<const N: usize>(&mut self, name: &str, values: &[&str]) -> [f32; N] {
        let numbers: Option<Vec<f32>> = values
            .get(..N)
            .and_then(|values| values.iter().map(|value| value.parse().ok()).collect())
            .filter(|numbers: &Vec<f32>| numbers.iter().all(|number| number.is_finite()));
        let Some(numbers) = numbers else {
            self.unreadable.get_or_insert_with(|| name.to_owned());
            return [0.0; N];
        };
        std::array::from_fn(|index| numbers[index])
    }

    fn property(&mut self, name: &str, values: &[&str]) {
        match name {
            "Kd" => self.colors[0] = self.numbers(name, values),
            "Ks" => self.colors[1] = self.numbers(name, values),
            "Ke" => self.colors[2] = self.numbers(name, values),
            "Pr" => [self.roughness] = self.numbers(name, values),
            "Pm" => self.metal = self.numbers(name, values) != [0.0],
            // It wins over `Tr`, wherever it is.
            "d" => self.dissolve = Some(self.numbers(name, values) != [1.0]),
            "Tr" => self.transmission = self.numbers(name, values) != [0.0],
            _ => {
                let name = name.to_ascii_lowercase();
                self.texture |= !values.is_empty()
                    && (name.starts_with("map_")
                        || ["bump", "norm", "refl", "disp", "decal"].contains(&name.as_str()));
            }
        }
    }

    fn material(&self) -> Result<Material, MeshError> {
        let refuse = |what: &str| Err(invalid(format!("OBJ material {}: {what}", self.name)));
        if let Some(name) = &self.unreadable {
            return refuse(&format!("{name} lacks a number"));
        }
        if self.texture {
            return refuse("textures are unsupported");
        }
        if self.dissolve.unwrap_or(self.transmission) {
            return refuse("transparency is unsupported");
        }
        if self.metal {
            return refuse("metal is unsupported");
        }
        if !(0.0..=1.0).contains(&self.roughness) {
            return refuse("the roughness is not between 0 and 1");
        }
        let [diffuse, specular, emissive] = self
            .colors
            .map(|color| color.map(|value| value.clamp(0.0, 1.0)));
        Ok(Material {
            diffuse,
            specular,
            emissive,
            roughness: self.roughness,
        })
    }
}

/// The materials of the files that an OBJ names, read as Gazebo reads them.
struct Palette<'a> {
    root: &'a Path,
    files: BTreeSet<PathBuf>,
    bytes: usize,
    drafts: Vec<Draft>,
    /// Of several materials of one name, the first.
    names: BTreeMap<String, usize>,
    /// Why the first line without any file that exists failed, which matters once a face lacks a material.
    missing: Option<MeshError>,
    /// The number of faces before each `usemtl`, and its material.
    uses: Vec<(usize, Result<usize, String>)>,
    /// The number of names of files so far.
    named: usize,
}

impl Palette<'_> {
    fn line(&mut self, command: &str, rest: &str, faces: usize) -> Result<(), MeshError> {
        if command == "usemtl" {
            let known = self.names.get(rest).copied();
            self.uses
                .push((faces, known.ok_or_else(|| rest.to_owned())));
            return Ok(());
        }
        // Alternatives, of which the first that exists counts.
        let mut missing = None;
        for name in rest.split_whitespace() {
            self.named += 1;
            if self.named > MAX_MATERIALS {
                return Err(invalid("OBJ names more than 4096 material files"));
            }
            let path = self.root.join(name);
            match path.canonicalize() {
                Ok(path) => return self.library(path),
                Err(error) => missing = missing.or(Some(io_error(&path, error))),
            }
        }
        self.missing = self.missing.take().or(missing);
        Ok(())
    }

    fn library(&mut self, path: PathBuf) -> Result<(), MeshError> {
        if !path.starts_with(self.root) {
            return Err(invalid("OBJ material file is outside its directory"));
        }
        if self.files.contains(&path) {
            return Ok(());
        }
        let bytes = read(&path)?;
        self.files.insert(path);
        self.bytes += bytes.len();
        if self.bytes > FILE_BYTES {
            return Err(invalid("OBJ material files exceed 16 MiB"));
        }
        let first = self.drafts.len();
        for line in String::from_utf8_lossy(&bytes).lines() {
            let (command, rest) = command(line);
            if command == "newmtl" && !rest.is_empty() {
                if self.drafts.len() == MAX_MATERIALS {
                    return Err(invalid("OBJ has more than 4096 materials"));
                }
                self.names
                    .entry(rest.to_owned())
                    .or_insert(self.drafts.len());
                self.drafts.push(Draft {
                    name: rest.to_owned(),
                    ..Draft::default()
                });
            } else if let Some(draft) = self.drafts[first..].last_mut() {
                let values: Vec<_> = rest.split_whitespace().take(3).collect();
                draft.property(command, &values);
            }
        }
        Ok(())
    }

    /// The index of the material of a face.
    fn of(&self, face: usize) -> Result<usize, MeshError> {
        let used = self.uses.partition_point(|(faces, _)| *faces <= face);
        let unknown = match used.checked_sub(1).map(|index| &self.uses[index].1) {
            Some(Ok(material)) => return Ok(*material),
            Some(Err(name)) => format!("OBJ has no material {name:?}"),
            None => "OBJ has a face without a material".into(),
        };
        Err(invalid(match &self.missing {
            Some(error) => format!("{unknown}: {error}"),
            None => unknown,
        }))
    }
}

/// The first word of a line, and the rest, which may have spaces and `#` in names.
fn command(line: &str) -> (&str, &str) {
    let line = line.trim();
    let (command, rest) = line.split_once(char::is_whitespace).unwrap_or((line, ""));
    (command, rest.trim_start())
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

/// The lines for the parser. `material` has those that name materials and their files, with the
/// number of faces before them.
fn envelope(
    bytes: &[u8],
    mut material: impl FnMut(&str, &str, usize) -> Result<(), MeshError>,
) -> Result<Vec<u8>, MeshError> {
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
        let (name, rest) = command(line);
        // With `#` in the word, the rest is a comment.
        let (name, rest) = name
            .split_once('#')
            .map_or((name, rest), |(name, _)| (name, ""));
        if matches!(name, "mtllib" | "usemtl") {
            material(name, rest, faces)?;
            continue;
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
            _ => return Err(unsupported()),
        }
        admitted.extend(line.as_bytes());
        admitted.push(b'\n');
    }
    if faces == 0 {
        return Err(invalid("OBJ has no triangle faces"));
    }
    Ok(admitted)
}

fn unsupported() -> MeshError {
    invalid("OBJ directive/material/external resource is unsupported")
}

/// Decode local triangle-only OBJ to unscaled Z-up geometry. f32 parsing matches
/// existing STL/glTF inputs; no decimal f64 precision preservation is promised.
/// Names of materials are refused, since a visual without them would look different.
pub fn decode(bytes: &[u8]) -> Result<TriangleMesh, MeshError> {
    decode_with(bytes, Detail::All)
}

/// Materials are refused only for [`Detail::All`].
fn decode_with(bytes: &[u8], detail: Detail) -> Result<TriangleMesh, MeshError> {
    let admitted = envelope(bytes, |_, _, _| match detail {
        Detail::All => Err(unsupported()),
        _ => Ok(()),
    })?;
    Ok(parse(&admitted, detail)?.0)
}

/// The triangles of each material that has some, in Z-up axes and without those that have no
/// area. The material files are those the OBJ names, in or below `root`.
pub(super) fn painted(
    bytes: &[u8],
    root: &Path,
) -> Result<Vec<(Material, TriangleMesh)>, MeshError> {
    let mut palette = Palette {
        root,
        files: BTreeSet::new(),
        bytes: 0,
        drafts: Vec::new(),
        names: BTreeMap::new(),
        missing: None,
        uses: Vec::new(),
        named: 0,
    };
    let admitted = envelope(bytes, |command, rest, faces| {
        palette.line(command, rest, faces)
    })?;
    let (mesh, faces) = parse(&admitted, Detail::Visible)?;
    let mut parts = BTreeMap::new();
    for (triangle, face) in mesh.triangles.iter().zip(faces) {
        let (part, moved) = parts.entry(palette.of(face)?).or_insert_with(|| {
            let part = TriangleMesh {
                vertices: Vec::new(),
                triangles: Vec::new(),
            };
            (part, BTreeMap::new())
        });
        part.triangles.push(triangle.map(|corner| {
            *moved.entry(corner).or_insert_with(|| {
                part.vertices.push(mesh.vertices[corner as usize]);
                part.vertices.len() as u32 - 1
            })
        }));
    }
    parts
        .into_iter()
        .map(|(index, (part, _))| Ok((palette.drafts[index].material()?, part)))
        .collect()
}

/// The mesh, and which face of the file each of its triangles is.
fn parse(admitted: &[u8], detail: Detail) -> Result<(TriangleMesh, Vec<usize>), MeshError> {
    let options = tobj::LoadOptions {
        single_index: false,
        triangulate: false,
        ..Default::default()
    };
    let (models, materials) = tobj::load_obj_buf(&mut Cursor::new(admitted), &options, |_| {
        Err(tobj::LoadError::MaterialParseError)
    })
    .map_err(|error| invalid(format!("invalid OBJ: {error}")))?;
    let materials =
        materials.map_err(|error| invalid(format!("invalid OBJ materials: {error}")))?;
    if !materials.is_empty() || models.len() > 128 {
        return Err(invalid("OBJ model count is unsupported"));
    }
    let mut faces = Vec::new();
    let mut read = 0;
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
            let number = read;
            read += 1;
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
            faces.push(number);
        }
    }
    if mesh.triangles.is_empty() {
        return Err(invalid("OBJ has no decoded triangles"));
    }
    stl::on_surface(&left_out, &indexed, &mesh.triangles, "OBJ")?;
    Ok((mesh, faces))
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
