// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Images that the materials of mesh files name.
use super::{Material, MeshError, Painted, Texture, invalid, io_error, read, stl::Surface};
use image::{ColorType, DynamicImage, ImageFormat, ImageReader, Limits};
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
    /// models name the latter in full, so an image may be anywhere in that parent directory, or
    /// in that of the model or ROS package.
    fn load(&mut self, name: &str) -> Result<usize, MeshError> {
        let beside = self.root.join(name);
        let shared = self.root.join("../materials/textures").join(name);
        let path = match (beside.canonicalize(), shared.canonicalize()) {
            (Ok(path), _) | (Err(_), Ok(path)) => path,
            (Err(error), Err(_)) => return Err(io_error(&beside, error)),
        };
        let model = |directory: &&Path| {
            let files = ["model.config", "package.xml"];
            files.iter().any(|file| directory.join(file).is_file())
        };
        let allowed = [self.root.parent(), self.root.ancestors().find(model)];
        if !allowed
            .into_iter()
            .flatten()
            .any(|directory| path.starts_with(directory))
        {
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
        let decoded = reader().decode().map_err(|e| named(&e))?;
        let rgba = match decoded.color() {
            ColorType::L8
            | ColorType::L16
            | ColorType::La16
            | ColorType::Rgb16
            | ColorType::Rgba16 => of_light(&decoded),
            _ => decoded.into_rgba8(),
        };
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

/// Gazebo takes a greyscale image, and any of 16 bits, for amounts of light, not for sRGB colors.
fn of_light(image: &DynamicImage) -> image::RgbaImage {
    let srgb: Vec<u8> = (0..=u16::MAX)
        .map(|value| {
            let light = f32::from(value) / f32::from(u16::MAX);
            let color = if light <= 0.003_130_8 {
                12.92 * light
            } else {
                1.055 * light.powf(1.0 / 2.4) - 0.055
            };
            (255.0 * color).round() as u8
        })
        .collect();
    let light = image.to_rgba16();
    image::RgbaImage::from_fn(light.width(), light.height(), |x, y| {
        let [r, g, b, _] = light.get_pixel(x, y).0;
        let [r, g, b] = [r, g, b].map(|value| srgb[usize::from(value)]);
        image::Rgba([r, g, b, u8::MAX])
    })
}
