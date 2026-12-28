// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Images on meshes.
use super::*;
use bevy::{
    image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor},
    render::render_resource::{Extent3d, TextureDimension},
};

/// An image that [`Renderer::add_image`] installed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ImageId(usize);

/// Where an image is on a mesh.
#[derive(Debug, Clone, Copy)]
pub struct Texture<'a> {
    pub image: ImageId,
    /// Of each vertex, from 0 at the left and the top to 1. Beyond, the image repeats.
    pub coordinates: &'a [[f32; 2]],
}

impl Renderer {
    /// Installs RGBA pixels in sRGB colors, from the top left, for any number of meshes. Their
    /// alpha does not show. An image lives as long as this renderer.
    pub fn add_image(&mut self, size: [u32; 2], rgba: Vec<u8>) -> Result<ImageId, RenderError> {
        self.check_device()?;
        let limit = self.app.world().resource::<RenderDevice>().limits();
        let pixels = u64::from(size[0]) * u64::from(size[1]);
        if pixels == 0
            || size.into_iter().max() > Some(limit.max_texture_dimension_2d)
            || rgba.len() as u64 != 4 * pixels
        {
            return Err(RenderError::InvalidImage);
        }
        let extent = Extent3d {
            width: size[0],
            height: size[1],
            depth_or_array_layers: 1,
        };
        let mut image = Image::new_uninit(
            extent,
            TextureDimension::D2,
            TextureFormat::Rgba8UnormSrgb,
            RenderAssetUsages::RENDER_WORLD,
        );
        let (data, levels) = with_smaller(size, rgba);
        image.data = Some(data);
        image.texture_descriptor.mip_level_count = levels;
        image.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
            address_mode_u: ImageAddressMode::Repeat,
            address_mode_v: ImageAddressMode::Repeat,
            ..ImageSamplerDescriptor::linear()
        });
        let mut images = self.app.world_mut().resource_mut::<Assets<Image>>();
        self.images.push(images.add(image));
        Ok(ImageId(self.images.len() - 1))
    }

    pub(super) fn image(&self, id: ImageId) -> Option<&Handle<Image>> {
        self.images.get(id.0)
    }
}

/// The image followed by ever smaller ones, down to one pixel, and how many these are. Without
/// them, an image far away would flicker.
fn with_smaller(mut size: [u32; 2], mut data: Vec<u8>) -> (Vec<u8>, u32) {
    let light: [f32; 256] =
        std::array::from_fn(|value| Color::srgb_u8(value as u8, 0, 0).to_linear().red);
    // A third more, and a few of the smallest are not halves.
    data.reserve_exact(data.len() / 3 + 4 * (size[0] + size[1]) as usize);
    let (mut start, mut levels) = (0, 1);
    while size != [1, 1] {
        let [width, height] = size.map(|side| side as usize);
        let end = data.len();
        size = size.map(|side| (side / 2).max(1));
        for y in 0..size[1] as usize {
            for x in 0..size[0] as usize {
                let [mut r, mut g, mut b] = [0.0; 3];
                for (x, y) in [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(i, j)| (2 * x + i, 2 * y + j))
                {
                    let from = start + 4 * (y.min(height - 1) * width + x.min(width - 1));
                    r += light[usize::from(data[from])] / 4.0;
                    g += light[usize::from(data[from + 1])] / 4.0;
                    b += light[usize::from(data[from + 2])] / 4.0;
                }
                data.extend(Color::linear_rgb(r, g, b).to_srgba().to_u8_array());
            }
        }
        start = end;
        levels += 1;
    }
    (data, levels)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_smaller_image_has_the_mean_light() {
        let [black, white] = [[0, 0, 0, 255], [255; 4]];
        let (data, levels) = with_smaller([4, 1], [black, white, white, white].concat());
        assert_eq!(levels, 3);
        // Half of the light is 188 in sRGB, and three quarters are 225.
        let smaller = [[188, 188, 188, 255], white, [225, 225, 225, 255]];
        assert_eq!(data[16..], *smaller.as_flattened());
    }
}
