// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Canonical assertions for the existing default 64x64 RGB fixture.
use gz_sim_proto::{
    msgs::{CameraInfo, Image, PixelFormatType},
    prost::Message,
};
use std::time::Duration;

pub fn assert_pair(
    image: zenoh::sample::Sample,
    info: zenoh::sample::Sample,
    stamp: Duration,
    image_key: &str,
    info_key: &str,
) {
    assert_eq!(image.key_expr().as_str(), image_key);
    assert_eq!(info.key_expr().as_str(), info_key);
    assert_eq!(
        image.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.Image"
    );
    assert_eq!(
        info.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.CameraInfo"
    );
    let image_wire = image.payload().to_bytes();
    let info_wire = info.payload().to_bytes();
    assert!(image_wire.len() <= 16384 && info_wire.len() <= 16384);
    let frame = Image::decode(image_wire.as_ref()).unwrap();
    let calibration = CameraInfo::decode(info_wire.as_ref()).unwrap();
    assert_eq!(frame.encode_to_vec(), image_wire.as_ref());
    assert_eq!(calibration.encode_to_vec(), info_wire.as_ref());
    assert_eq!((frame.width, frame.height, frame.step), (64, 64, 192));
    assert_eq!(frame.pixel_format_type, PixelFormatType::RgbInt8 as i32);
    assert_eq!(frame.data.len(), 64 * 64 * 3);
    assert_eq!((calibration.width, calibration.height), (64, 64));
    let image_header = frame.header.unwrap();
    let info_header = calibration.header.unwrap();
    assert_eq!(image_header.stamp, info_header.stamp);
    let actual = image_header.stamp.unwrap();
    assert_eq!(
        (actual.sec, actual.nsec),
        (stamp.as_secs() as i64, stamp.subsec_nanos() as i32)
    );
    assert_eq!(image_header.data.len(), 2);
    assert_eq!(image_header.data[0].key, "frame_id");
    assert_eq!(image_header.data[0].value, ["camera_frame"]);
    assert_eq!(image_header.data[1].key, "seq");
    assert_eq!(image_header.data[1].value, ["0"]);
    assert_eq!(info_header.data.len(), 1);
    assert_eq!(info_header.data[0].key, "frame_id");
    assert_eq!(info_header.data[0].value, ["camera_frame"]);
    let offset = (32 * 64 + 32) * 3;
    assert_eq!(&frame.data[offset..offset + 3], &[255, 0, 0]);
}
