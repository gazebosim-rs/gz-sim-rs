// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! One queue-ordered copy of both attachments from a completed render cut.
use super::*;
use bevy::render::render_resource::{BufferDescriptor, Texture};

/// Coincident color and optical-forward axial metres from one render. A pixel that
/// sees a surface before the near plane has the background's color.
#[derive(Debug)]
pub struct RgbdFrame {
    pub epoch: u64,
    pub time: Duration,
    pub rgba: Vec<u8>,
    pub metres: Vec<f32>,
}

#[derive(Default)]
struct PlaneResult {
    bytes: Mutex<Option<Option<Vec<u8>>>>,
    done: AtomicBool,
}
pub(super) struct RgbdPending {
    stamp: (u64, Duration),
    size: [u32; 2],
    valid: bool,
    decoder: depth::Decoder,
    background: [u8; 4],
    planes: [Arc<PlaneResult>; 2],
    completed: [Option<Option<Vec<u8>>>; 2],
}
impl RgbdPending {
    pub(super) fn cancel(&mut self) {
        self.valid = false;
    }

    // A failed map is retained too. Neither failure nor cancellation frees the
    // shared slot while the other asynchronous callback still owns its buffer.
    pub(super) fn collect(&mut self) -> bool {
        for (plane, completed) in self.planes.iter().zip(&mut self.completed) {
            if completed.is_none() && plane.done.load(Ordering::Acquire) {
                *completed = Some(match plane.bytes.lock() {
                    Ok(mut result) => result.take().flatten(),
                    Err(_) => None,
                });
            }
        }
        self.completed.iter().all(Option::is_some)
    }

    pub(super) fn finish(self) -> Result<Option<RgbdFrame>, RenderError> {
        if !self.valid {
            return Ok(None);
        }
        let [rgba, depth] = self.completed;
        let mut rgba = rgba.flatten().ok_or(RenderError::ReadbackFailed)?;
        let depth = depth.flatten().ok_or(RenderError::ReadbackFailed)?;
        let [width, height] = self.size;
        if rgba.len() != (width * height * 4) as usize {
            return Err(RenderError::ReadbackFailed);
        }
        let metres = self.decoder.decode(&depth)?;
        for (pixel, metres) in rgba.chunks_exact_mut(4).zip(&metres) {
            if *metres == f32::NEG_INFINITY {
                pixel.copy_from_slice(&self.background);
            }
        }
        Ok(Some(RgbdFrame {
            epoch: self.stamp.0,
            time: self.stamp.1,
            rgba,
            metres,
        }))
    }
}

pub(super) fn request(
    device: &RenderDevice,
    queue: &RenderQueue,
    color: &Texture,
    depth: &Texture,
    stamp: (u64, Duration),
    calibration: Calibration,
    background: [u8; 4],
) -> Result<RgbdPending, RenderError> {
    let config = calibration.config();
    let (width, height) = (config.width, config.height);
    for (texture, format) in [
        (color, TextureFormat::Rgba8UnormSrgb),
        (depth, TextureFormat::Depth32Float),
    ] {
        if texture.format() != format
            || texture.sample_count() != 1
            || texture.width() != width
            || texture.height() != height
            || !texture.usage().contains(wgpu::TextureUsages::COPY_SRC)
        {
            return Err(RenderError::NotReady);
        }
    }
    let buffers = std::array::from_fn::<_, 2, _>(|_| {
        device.create_buffer(&BufferDescriptor {
            label: Some("rgbd_cut_readback"),
            size: u64::from(depth::padded_row(width)) * u64::from(height),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        })
    });
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("rgbd_same_render_cut"),
    });
    for ((texture, aspect), buffer) in [
        (color, wgpu::TextureAspect::All),
        (depth, wgpu::TextureAspect::DepthOnly),
    ]
    .into_iter()
    .zip(&buffers)
    {
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect,
            },
            wgpu::TexelCopyBufferInfo {
                buffer,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(depth::padded_row(width)),
                    rows_per_image: Some(height),
                },
            },
            wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
        );
    }
    // Render submission is synchronous with app.update(). Both copies are in
    // this one following submission, before another update can render a new cut.
    queue.submit([encoder.finish()]);
    let planes: [Arc<PlaneResult>; 2] = std::array::from_fn(|_| Arc::new(PlaneResult::default()));
    for (buffer, result) in buffers.into_iter().zip(&planes) {
        let result = result.clone();
        let mapped = buffer.clone();
        buffer
            .slice(..)
            .map_async(wgpu::MapMode::Read, move |status| {
                let bytes = if status.is_ok() {
                    let bytes = mapped
                        .slice(..)
                        .get_mapped_range()
                        .map(|view| depth::without_padding(&view, width))
                        .ok();
                    mapped.unmap();
                    bytes
                } else {
                    None
                };
                if let Ok(mut slot) = result.bytes.lock() {
                    *slot = Some(bytes);
                }
                result.done.store(true, Ordering::Release);
            });
    }
    Ok(RgbdPending {
        stamp,
        size: [width, height],
        valid: true,
        decoder: depth::Decoder::new(calibration)?,
        background,
        planes,
        completed: [None, None],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pending() -> RgbdPending {
        RgbdPending {
            stamp: (7, Duration::from_millis(11)),
            size: [WIDTH, HEIGHT],
            valid: true,
            decoder: depth::Decoder::new(
                Calibration::from_horizontal_fov(WIDTH, HEIGHT, 1.0, 0.1, 10.0).unwrap(),
            )
            .unwrap(),
            background: [1, 2, 3, 255],
            planes: std::array::from_fn(|_| Arc::new(PlaneResult::default())),
            completed: [None, None],
        }
    }
    fn complete(plane: &PlaneResult, bytes: Option<Vec<u8>>) {
        *plane.bytes.lock().unwrap() = Some(bytes);
        plane.done.store(true, Ordering::Release);
    }

    #[test]
    fn either_map_order_retains_the_first_plane_until_the_actual_second_callback() {
        for first in [0, 1] {
            let mut cut = pending();
            let bytes = [
                vec![255; (WIDTH * HEIGHT * 4) as usize],
                vec![0; (WIDTH * HEIGHT * 4) as usize],
            ];
            *cut.planes[first].bytes.lock().unwrap() = Some(Some(bytes[first].clone()));
            assert!(
                !cut.collect(),
                "buffer bytes alone are not callback retirement"
            );
            cut.planes[first].done.store(true, Ordering::Release);
            assert!(!cut.collect());
            assert!(
                !cut.collect(),
                "first result must remain stored across polls"
            );
            complete(&cut.planes[1 - first], Some(bytes[1 - first].clone()));
            assert!(cut.collect());
            let frame = cut.finish().unwrap().unwrap();
            assert_eq!((frame.epoch, frame.time), (7, Duration::from_millis(11)));
            assert_eq!(frame.rgba, bytes[0]);
            assert_eq!(frame.metres, vec![f32::INFINITY; (WIDTH * HEIGHT) as usize]);
        }
    }

    #[test]
    fn failed_poisoned_and_cancelled_maps_hold_the_cohort_until_both_retire() {
        for case in 0..5 {
            let mut cut = pending();
            match case {
                0 => complete(&cut.planes[0], None),
                1 => complete(&cut.planes[0], Some(vec![0; 3])),
                2 => {
                    let plane = cut.planes[0].clone();
                    assert!(
                        std::thread::spawn(move || {
                            let _held = plane.bytes.lock().unwrap();
                            panic!("test-owned poisoned map metadata");
                        })
                        .join()
                        .is_err()
                    );
                    assert!(
                        !cut.collect(),
                        "poison without callback retirement is still owned"
                    );
                    cut.planes[0].done.store(true, Ordering::Release);
                }
                3 | 4 => {
                    complete(
                        &cut.planes[0],
                        Some(vec![255; (WIDTH * HEIGHT * 4) as usize]),
                    );
                    if case == 4 {
                        cut.cancel();
                    }
                }
                _ => unreachable!(),
            }
            assert!(!cut.collect());
            complete(
                &cut.planes[1],
                Some(if case == 3 {
                    1.1f32.to_le_bytes().repeat((WIDTH * HEIGHT) as usize)
                } else {
                    vec![0; (WIDTH * HEIGHT * 4) as usize]
                }),
            );
            assert!(cut.collect());
            if case == 4 {
                assert!(cut.finish().unwrap().is_none());
            } else {
                assert!(matches!(cut.finish(), Err(RenderError::ReadbackFailed)));
            }
        }
    }
}
