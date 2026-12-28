// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Admission envelope around maintained tobj. Only [`painted`] reads material files.
use super::{
    Detail, FILE_BYTES, MAX_TRIANGLES, MAX_VERTICES, MeshError, Painted, Texture, TriangleMesh,
    invalid, io_error, read, stl, texture::Images,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::Cursor,
    path::{Path, PathBuf},
};

const MAX_MATERIALS: usize = 4096;

/// How a surface of an OBJ or Collada file looks.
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
    has_diffuse: bool,
    /// The file of the diffuse colors.
    texture: Option<String>,
    unsupported_texture: bool,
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
            "Kd" => {
                self.colors[0] = self.numbers(name, values);
                self.has_diffuse = true;
            }
            "Ks" => self.colors[1] = self.numbers(name, values),
            "Ke" => self.colors[2] = self.numbers(name, values),
            "Pr" => [self.roughness] = self.numbers(name, values),
            "Pm" => self.metal = self.numbers(name, values) != [0.0],
            // It wins over `Tr`, wherever it is.
            "d" => self.dissolve = Some(self.numbers(name, values) != [1.0]),
            "Tr" => self.transmission = self.numbers(name, values) != [0.0],
            // Gazebo ignores it, and many files name the diffuse one here again.
            "map_Ka" => (),
            _ => {
                let name = name.to_ascii_lowercase();
                self.unsupported_texture |= !values.is_empty()
                    && (name.starts_with("map_")
                        || ["bump", "norm", "refl", "disp", "decal"].contains(&name.as_str()));
            }
        }
    }

    fn diffuse_texture(&mut self, file: &str) {
        // Options come before the name.
        self.unsupported_texture |= file.starts_with('-');
        if !file.is_empty() {
            self.texture = Some(file.to_owned());
        }
        if !self.has_diffuse {
            // As Gazebo's reader has it, unless a `Kd` follows.
            self.colors[0] = [0.6; 3];
        }
    }

    fn material(&self) -> Result<Material, MeshError> {
        let refuse = |what: &str| Err(invalid(format!("OBJ material {}: {what}", self.name)));
        if let Some(name) = &self.unreadable {
            return refuse(&format!("{name} lacks a number"));
        }
        if self.unsupported_texture {
            return refuse("only a diffuse texture without options is supported");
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
                if command == "map_Kd" {
                    draft.diffuse_texture(rest);
                    continue;
                }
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

/// Whether it has coordinates in an image.
fn corner(value: &str, counts: [usize; 3]) -> Result<bool, MeshError> {
    let fields: Vec<_> = value.split('/').collect();
    match fields.as_slice() {
        [v] => {
            reference(v, counts[0])?;
            Ok(false)
        }
        [v, vt] if !vt.is_empty() => {
            reference(v, counts[0])?;
            reference(vt, counts[1])?;
            Ok(true)
        }
        [v, vt, vn] if !vn.is_empty() => {
            reference(v, counts[0])?;
            if !vt.is_empty() {
                reference(vt, counts[1])?;
            }
            reference(vn, counts[2])?;
            Ok(!vt.is_empty())
        }
        _ => Err(invalid("OBJ face corner has unsupported index arity")),
    }
}

/// The lines for the parser. `material` has those that name materials and their files, with the
/// number of faces before them. Also whether each face has coordinates in an image.
fn envelope(
    bytes: &[u8],
    mut material: impl FnMut(&str, &str, usize) -> Result<(), MeshError>,
) -> Result<(Vec<u8>, Vec<bool>), MeshError> {
    if bytes.is_empty() || bytes.len() > FILE_BYTES || bytes.contains(&0) {
        return Err(invalid(
            "OBJ input is empty, contains NUL or exceeds 16 MiB",
        ));
    }
    let text = std::str::from_utf8(bytes).map_err(|_| invalid("OBJ must be UTF-8 text"))?;
    let mut counts = [0_usize; 3];
    let mut faces = Vec::new();
    let mut groups = 0_usize;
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
            material(name, rest, faces.len())?;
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
                if faces.len() == MAX_TRIANGLES {
                    return Err(invalid("OBJ exceeds 262144 triangles"));
                }
                let mut everywhere = true;
                for value in &words[1..] {
                    everywhere &= corner(value, counts)?;
                }
                faces.push(everywhere);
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
    if faces.is_empty() {
        return Err(invalid("OBJ has no triangle faces"));
    }
    Ok((admitted, faces))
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
    let (admitted, _) = envelope(bytes, |_, _, _| match detail {
        Detail::All => Err(unsupported()),
        _ => Ok(()),
    })?;
    let mut surface = surface(detail);
    triangles(&admitted, |points, _| surface.add(points, stl::NOWHERE))?;
    surface.finish()
}

/// The triangles of each material that has some, in Z-up axes and without those that have no
/// area. The material files are those the OBJ names, in or below `root`.
pub(super) fn painted(bytes: &[u8], root: &Path) -> Result<Vec<Painted>, MeshError> {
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
    let (admitted, placed) = envelope(bytes, |command, rest, faces| {
        palette.line(command, rest, faces)
    })?;
    let mut parts = BTreeMap::new();
    let mut face = 0;
    triangles(&admitted, |points, coordinates| {
        let index = palette.of(face)?;
        let has_coordinates = placed[face];
        face += 1;
        let coordinates = match palette.drafts[index].texture {
            None => stl::NOWHERE,
            Some(_) if has_coordinates => coordinates,
            Some(_) => return Err(invalid("OBJ face with a texture has no coordinates in it")),
        };
        parts
            .entry(index)
            .or_insert_with(|| surface(Detail::Visible))
            .add(points, coordinates)
    })?;
    let mut images = Images::new(root);
    let mut painted = Vec::new();
    for (index, part) in parts {
        // Of a material may be only triangles without area.
        if part.is_empty() {
            continue;
        }
        let draft = &palette.drafts[index];
        let material = draft.material()?;
        let (mesh, coordinates) = part.finish_textured()?;
        painted.push(Painted {
            material,
            mesh,
            texture: match &draft.texture {
                Some(file) => Some(Texture {
                    image: images.load(file)?,
                    coordinates,
                }),
                None => None,
            },
        });
    }
    if painted.is_empty() {
        return Err(invalid("OBJ has no triangles"));
    }
    Ok(painted)
}

fn surface(detail: Detail) -> stl::Surface {
    stl::Surface::new("OBJ", detail, (MAX_VERTICES, MAX_TRIANGLES))
}

type Corners<const N: usize> = [[f32; N]; 3];

/// Calls `add` with the positions of each face, and with its coordinates in an image from the
/// top left, which mean nothing if a corner has none.
fn triangles(
    admitted: &[u8],
    mut add: impl FnMut(Corners<3>, Corners<2>) -> Result<(), MeshError>,
) -> Result<(), MeshError> {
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
    for model in models {
        let parsed = model.mesh;
        if !parsed.vertex_color.is_empty()
            || !parsed.positions.len().is_multiple_of(3)
            || !parsed.indices.len().is_multiple_of(3)
            || parsed.face_arities.iter().any(|&n| n != 3)
        {
            return Err(invalid("OBJ contains unsupported mesh data"));
        }
        for (face, triangle) in parsed.indices.chunks_exact(3).enumerate() {
            let mut points = [[0.0; 3]; 3];
            for (point, &index) in points.iter_mut().zip(triangle) {
                let position = entry::<3>(&parsed.positions, index)?;
                *point = position.map(|value| if value == 0.0 { 0.0 } else { value });
            }
            let mut coordinates = [[0.0; 2]; 3];
            let corners = parsed.texcoord_indices.iter().skip(3 * face);
            for (place, &index) in coordinates.iter_mut().zip(corners) {
                let [u, v] = entry::<2>(&parsed.texcoords, index)?;
                // Up in the file.
                *place = [u, 1.0 - v];
            }
            add(points, coordinates)?;
        }
    }
    Ok(())
}

fn entry<const N: usize>(values: &[f32], index: u32) -> Result<[f32; N], MeshError> {
    values
        .as_chunks::<N>()
        .0
        .get(index as usize)
        .copied()
        .ok_or_else(|| invalid("OBJ index out of bounds"))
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
