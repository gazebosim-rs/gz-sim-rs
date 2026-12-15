// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn synchronized_camera_flags_require_explicit_worker_server_and_cloud_intent() {
    let base = ["gz-sim-rs", "world.sdf"];
    let valid = [
        "--server",
        "--camera-worker",
        "/tmp/trusted-worker",
        "--camera-rgbd-pair",
    ];
    let args = Args::try_parse_from(base.into_iter().chain(valid)).unwrap();
    assert!(args.camera_rgbd_pair);
    assert!(!args.camera_mixed_pair);
    assert!(args.camera_xyzrgb_topic.is_none());
    let args = Args::try_parse_from(
        base.into_iter()
            .chain(valid)
            .chain(["--camera-xyzrgb-topic", "/r14/points"]),
    )
    .unwrap();
    assert_eq!(args.camera_xyzrgb_topic.as_deref(), Some("/r14/points"));
    for suffix in [
        vec!["--camera-rgbd-pair"],
        vec!["--server", "--camera-rgbd-pair"],
        vec![
            "--camera-worker",
            "/tmp/trusted-worker",
            "--camera-rgbd-pair",
        ],
        vec!["--server", "--camera-xyzrgb-topic", "/r14/points"],
        vec![
            "--server",
            "--camera-worker",
            "/tmp/trusted-worker",
            "--camera-xyzrgb-topic",
            "/r14/points",
        ],
        vec![
            "--server",
            "--camera-worker",
            "/tmp/trusted-worker",
            "--camera-rgbd-pair",
            "--camera-mixed-pair",
        ],
        vec![
            "--server",
            "--camera-worker",
            "/tmp/trusted-worker",
            "--camera-mixed-pair",
            "--camera-xyzrgb-topic",
            "/r14/points",
        ],
        vec![
            "--server",
            "--camera-worker",
            "/tmp/trusted-worker",
            "--camera-rgbd-pair",
            "--web-viewer",
            "9011",
            "--web-lifecycle",
        ],
        vec![
            "--server",
            "--camera-worker",
            "/tmp/trusted-worker",
            "--camera-rgbd-pair",
            "--web-viewer",
            "9011",
            "--replay",
        ],
        // Clap waives a missing required argument when that argument conflicts
        // with a present flag. These modes must therefore conflict directly,
        // even when the required camera worker or RGBD flag is omitted.
        vec![
            "--server",
            "--camera-rgbd-pair",
            "--web-viewer",
            "9011",
            "--web-lifecycle",
        ],
        vec![
            "--server",
            "--camera-rgbd-pair",
            "--web-viewer",
            "9011",
            "--record-scene",
            "capture",
        ],
        vec![
            "--server",
            "--camera-rgbd-pair",
            "--web-viewer",
            "9011",
            "--replay",
        ],
        vec![
            "--server",
            "--camera-xyzrgb-topic",
            "/r14/points",
            "--web-viewer",
            "9011",
            "--web-lifecycle",
        ],
        vec![
            "--server",
            "--camera-xyzrgb-topic",
            "/r14/points",
            "--web-viewer",
            "9011",
            "--record-scene",
            "capture",
        ],
        vec![
            "--server",
            "--camera-xyzrgb-topic",
            "/r14/points",
            "--web-viewer",
            "9011",
            "--replay",
        ],
    ] {
        assert!(
            Args::try_parse_from(base.into_iter().chain(suffix.iter().copied())).is_err(),
            "{suffix:?}"
        );
    }
    let args = Args::try_parse_from(base).unwrap();
    assert!(!args.camera_rgbd_pair);
    assert!(!args.camera_mixed_pair);
    assert!(args.camera_xyzrgb_topic.is_none());
}

#[cfg(not(feature = "rgb-camera"))]
#[test]
fn synchronized_camera_cli_feature_refusal_precedes_file_loading() {
    let args = Args::try_parse_from([
        "gz-sim-rs",
        "/nonexistent/r14.sdf",
        "--server",
        "--camera-worker",
        "/nonexistent/r14-worker",
        "--camera-rgbd-pair",
        "--camera-xyzrgb-topic",
        "/r14/points",
    ])
    .unwrap();
    assert_eq!(
        run(args).unwrap_err().to_string(),
        "--camera-worker requires a build with the rgb-camera feature"
    );
}
