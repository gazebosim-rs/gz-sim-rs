// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0

const MAX_IMAGE_SIDE: u32 = 4096;
/// The most pixels of one image. Four bytes each, they fit a 16 MiB message with its header.
pub const MAX_IMAGE_PIXELS: u32 = 4_000_000;

/// Whether a camera can have images of this size.
pub fn supports_image_size(width: u32, height: u32) -> bool {
    (1..=MAX_IMAGE_SIDE).contains(&width)
        && (1..=MAX_IMAGE_SIDE).contains(&height)
        && width * height <= MAX_IMAGE_PIXELS
}

#[test]
fn image_sizes_stay_within_the_side_and_pixel_limits() {
    for (width, height) in [(1, 1), (65, 33), (1280, 800), (976, 4096), (2000, 2000)] {
        assert!(supports_image_size(width, height), "{width}x{height}");
    }
    for (width, height) in [
        (0, 1),
        (1, 0),
        (4097, 1),
        (1, 4097),
        (2001, 2000),
        (u32::MAX, 2),
    ] {
        assert!(!supports_image_size(width, height), "{width}x{height}");
    }
}
