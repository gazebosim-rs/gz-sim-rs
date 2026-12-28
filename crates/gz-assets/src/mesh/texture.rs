// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Images that the materials of mesh files name.
use super::{Material, MeshError, Painted, Texture, invalid, io_error, read, stl::Surface};
use image::{ImageFormat, ImageReader, Limits};
use std::{
    collections::BTreeMap,
    io::Cursor,
    path::{Path, PathBuf},
};

/// The largest width and height.
const MAX_SIDE: u32 = 8192;
/// Of all images of a mesh together.
const MAX_PIXELS: u64 = 64 * 1024 * 1024;

/// An image in sRGB colors, from its top left. Its transparency does not show.
#[derive(Debug, Clone)]
pub struct Image {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}

/// The images of a mesh file, each read once.
pub(super) struct Images<'a> {
    /// The directory of the mesh file.
    root: &'a Path,
    indices: BTreeMap<PathBuf, usize>,
    pub loaded: Vec<Image>,
    pixels: u64,
}

impl<'a> Images<'a> {
    pub fn new(root: &'a Path) -> Self {
        Self {
            root,
            indices: BTreeMap::new(),
            loaded: Vec::new(),
            pixels: 0,
        }
    }

    /// The surface in a material, with the image of this name.
    pub fn paint(
        &mut self,
        surface: Surface,
        material: Material,
        name: Option<&str>,
    ) -> Result<Painted, MeshError> {
        let (mesh, coordinates) = surface.finish_textured()?;
        let texture = match name {
            Some(name) => Some(Texture {
                image: self.load(name)?,
                coordinates,
            }),
            None => None,
        };
        Ok(Painted {
            material,
            mesh,
            texture,
        })
    }

    /// As in Gazebo, beside the mesh or in the `materials/textures` beside its directory. Many
    /// models name the latter in full, so an image may be anywhere in that parent directory.
    fn load(&mut self, name: &str) -> Result<usize, MeshError> {
        let beside = self.root.join(name);
        let shared = self.root.join("../materials/textures").join(name);
        let path = match (beside.canonicalize(), shared.canonicalize()) {
            (Ok(path), _) | (Err(_), Ok(path)) => path,
            (Err(error), Err(_)) => return Err(io_error(&beside, error)),
        };
        if !path.starts_with(self.root.parent().unwrap_or(self.root)) {
            return Err(invalid(format!("image {name} is outside its model")));
        }
        if let Some(index) = self.indices.get(&path) {
            return Ok(*index);
        }
        let named = |error: &dyn std::fmt::Display| invalid(format!("image {name}: {error}"));
        let bytes = read(&path).map_err(|error| named(&error))?;
        let reader = || {
            let mut reader = ImageReader::new(Cursor::new(&bytes))
                .with_guessed_format()
                .expect("memory can be read");
            let mut limits = Limits::default();
            limits.max_image_width = Some(MAX_SIDE);
            limits.max_image_height = Some(MAX_SIDE);
            reader.limits(limits);
            reader
        };
        if !matches!(
            reader().format(),
            Some(ImageFormat::Png | ImageFormat::Jpeg)
        ) {
            return Err(named(&"only PNG and JPEG are supported"));
        }
        let (width, height) = reader().into_dimensions().map_err(|e| named(&e))?;
        self.pixels += u64::from(width) * u64::from(height);
        if self.pixels > MAX_PIXELS {
            return Err(invalid("the images of a mesh exceed 64 Mi pixels"));
        }
        let rgba = reader().decode().map_err(|e| named(&e))?.into_rgba8();
        let index = self.loaded.len();
        self.loaded.push(Image {
            width,
            height,
            rgba: rgba.into_raw(),
        });
        self.indices.insert(path, index);
        Ok(index)
    }
}
