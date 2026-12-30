// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Demand-only copy of Bevy's stored, single-sample camera depth attachment.
use super::*;
use bevy::render::render_resource::{BufferDescriptor, Texture};
use glam::{DMat4, DVec3};

/// Optical-forward axial depth in metres, row-major from the upper-left pixel.
/// Background and far-clipped pixels are positive infinity, and those that see a
/// surface between 0.9 of the near distance and the near plane negative infinity.
#[derive(Debug)]
pub struct DepthFrame {
    pub epoch: u64,
    pub time: Duration,
    pub metres: Vec<f32>,
}

pub(super) struct DepthPending {
    pub pending: Pending,
    decoder: Decoder,
}

/// The camera that renders depth for `calibration`. Its near plane is closer, as
/// Gazebo's is, so that a surface before the calibrated one is seen and reported as such.
pub(super) fn rendered(calibration: Calibration) -> Result<Calibration, RenderError> {
    let config = calibration.config();
    Ok(Calibration::new(CameraConfig {
        near: config.near * 0.9,
        ..config
    })?)
}

/// Turns the raw depths of one image into metres.
pub(super) struct Decoder {
    inverse_projection: DMat4,
    pub(super) dimensions: [u32; 2],
    nearest: f64,
}

impl Decoder {
    pub(super) fn new(calibration: Calibration) -> Result<Self, RenderError> {
        let config = calibration.config();
        Ok(Self {
            // Use the exact narrowed matrix sent to Bevy, not a separate ideal camera.
            inverse_projection: rendered(calibration)?
                .render_projection()
                .as_dmat4()
                .inverse(),
            dimensions: [config.width, config.height],
            // Gazebo's tolerance.
            nearest: config.near + 1e-6,
        })
    }

    pub(super) fn decode(&self, bytes: &[u8]) -> Result<Vec<f32>, RenderError> {
        let [width, height] = self.dimensions;
        if bytes.len() != (width * height * 4) as usize {
            return Err(RenderError::ReadbackFailed);
        }
        let mut metres = Vec::with_capacity((width * height) as usize);
        for (index, bytes) in bytes.chunks_exact(4).enumerate() {
            let depth = f32::from_le_bytes(bytes.try_into().expect("four-byte chunk"));
            if !depth.is_finite() || !(0.0..=1.0).contains(&depth) {
                return Err(RenderError::ReadbackFailed);
            }
            if depth == 0.0 {
                metres.push(f32::INFINITY);
                continue;
            }
            let x = (index % width as usize) as f64 + 0.5;
            let y = (index / width as usize) as f64 + 0.5;
            let point = self.inverse_projection.project_point3(DVec3::new(
                2.0 * x / f64::from(width) - 1.0,
                1.0 - 2.0 * y / f64::from(height),
                f64::from(depth),
            ));
            let axial = -point.z as f32;
            if !point.is_finite() || !axial.is_finite() || axial <= 0.0 {
                return Err(RenderError::ReadbackFailed);
            }
            metres.push(if -point.z < self.nearest {
                f32::NEG_INFINITY
            } else {
                axial
            });
        }
        Ok(metres)
    }
}

/// The bytes of one copied row, which wgpu wants aligned.
pub(super) fn padded_row(width: u32) -> u32 {
    (width * 4).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT)
}

pub(super) fn without_padding(copied: &[u8], width: u32) -> Vec<u8> {
    let row = width as usize * 4;
    let padded = padded_row(width) as usize;
    let mut tight = Vec::with_capacity(copied.len() / padded * row);
    for copied in copied.chunks_exact(padded) {
        tight.extend_from_slice(&copied[..row]);
    }
    tight
}

pub(super) fn request(
    device: &RenderDevice,
    queue: &RenderQueue,
    texture: &Texture,
    stamp: (u64, Duration),
    calibration: Calibration,
) -> Result<DepthPending, RenderError> {
    let width = calibration.config().width;
    let height = calibration.config().height;
    if texture.format() != TextureFormat::Depth32Float
        || texture.sample_count() != 1
        || texture.width() != width
        || texture.height() != height
        || !texture.usage().contains(wgpu::TextureUsages::COPY_SRC)
    {
        return Err(RenderError::NotReady);
    }
    let decoder = Decoder::new(calibration)?;
    let buffer = device.create_buffer(&BufferDescriptor {
        label: Some("metric_depth_readback"),
        size: u64::from(padded_row(width)) * u64::from(height),
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("metric_depth_copy"),
    });
    encoder.copy_texture_to_buffer(
        wgpu::TexelCopyTextureInfo {
            texture,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::DepthOnly,
        },
        wgpu::TexelCopyBufferInfo {
            buffer: &buffer,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(padded_row(width)),
                rows_per_image: Some(height),
            },
        },
        wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
    );
    queue.submit([encoder.finish()]);
    let pixels = Arc::new(Mutex::new(None));
    let result = pixels.clone();
    let mapped = buffer.clone();
    buffer
        .slice(..)
        .map_async(wgpu::MapMode::Read, move |status| {
            let bytes = if status.is_ok() {
                let bytes = mapped
                    .slice(..)
                    .get_mapped_range()
                    .map(|view| without_padding(&view, width))
                    .ok();
                mapped.unmap();
                bytes
            } else {
                None
            };
            if let Ok(mut slot) = result.lock() {
                *slot = Some(bytes);
            }
        });
    Ok(DepthPending {
        pending: Pending {
            epoch: stamp.0,
            time: stamp.1,
            valid: true,
            pixels,
        },
        decoder,
    })
}

impl DepthPending {
    pub(super) fn completed_bytes(&self) -> Result<Option<Option<Vec<u8>>>, RenderError> {
        Ok(self
            .pending
            .pixels
            .lock()
            .map_err(|_| RenderError::ReadbackPoisoned)?
            .take())
    }

    pub(super) fn finish(self, bytes: Option<Vec<u8>>) -> Result<Option<DepthFrame>, RenderError> {
        if !self.pending.valid {
            return Ok(None);
        }
        let metres = self
            .decoder
            .decode(&bytes.ok_or(RenderError::ReadbackFailed)?)?;
        Ok(Some(DepthFrame {
            epoch: self.pending.epoch,
            time: self.pending.time,
            metres,
        }))
    }
}
