// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
#[test]
fn replay_and_capture_are_explicit_and_conflicting_native_options_are_refused() {
    let args = Args::try_parse_from([
        "gz-sim-rs",
        "capture",
        "--server",
        "--web-viewer",
        "9012",
        "--replay",
    ])
    .unwrap();
    assert!(args.replay);
    assert!(args.record_scene.is_none());
    let args = Args::try_parse_from([
        "gz-sim-rs",
        "world.sdf",
        "--server",
        "--web-viewer",
        "9011",
        "--web-lifecycle",
        "--record-scene",
        "capture",
    ])
    .unwrap();
    assert_eq!(args.record_scene, Some(PathBuf::from("capture")));
    assert!(!args.replay);
    for extra in [
        vec!["--run"],
        vec!["--iterations", "1"],
        vec!["--step-ns", "1000"],
        vec!["--web-lifecycle"],
        vec!["--record-scene", "other"],
        vec!["--resource-path", "assets"],
        vec!["--camera-worker", "/tmp/worker"],
    ] {
        let mut argv = vec![
            "gz-sim-rs",
            "capture",
            "--server",
            "--web-viewer",
            "9012",
            "--replay",
        ];
        argv.extend(extra);
        assert!(Args::try_parse_from(argv).is_err());
    }
    assert!(Args::try_parse_from(["gz-sim-rs", "world.sdf", "--record-scene", "capture"]).is_err());
}

#[test]
fn local_recording_rejects_a_remote_pool_checkpoint() {
    assert!(
        Args::try_parse_from([
            "gz-sim-rs",
            "world.sdf",
            "--physics-engine",
            "multifidelity",
            "--resume-pool-checkpoint",
            "physical-cut",
            "--server",
            "--web-viewer",
            "9012",
            "--web-lifecycle",
            "--record-scene",
            "recording",
        ])
        .is_err()
    );
}

#[test]
fn explicit_viewer_http_origin_port_requires_viewer_and_nonprivileged_port() {
    use clap::Parser;
    for port in ["1024", "18081", "65535"] {
        let args = Args::try_parse_from([
            "gz-sim-rs",
            "world.sdf",
            "--server",
            "--web-viewer",
            "19014",
            "--web-http-port",
            port,
        ])
        .unwrap();
        assert_eq!(args.web_http_port, Some(port.parse().unwrap()));
        let args = Args::try_parse_from([
            "gz-sim-rs",
            "recording",
            "--server",
            "--web-viewer",
            "19014",
            "--replay",
            "--web-http-port",
            port,
        ])
        .unwrap();
        assert!(args.replay);
        assert_eq!(args.web_http_port, Some(port.parse().unwrap()));
    }
    for port in ["0", "1023", "65536", "-1", "localhost:18081"] {
        assert!(
            Args::try_parse_from([
                "gz-sim-rs",
                "world.sdf",
                "--server",
                "--web-viewer",
                "19014",
                "--web-http-port",
                port
            ])
            .is_err()
        );
    }
    assert!(
        Args::try_parse_from([
            "gz-sim-rs",
            "world.sdf",
            "--server",
            "--web-http-port",
            "18081"
        ])
        .is_err()
    );
    let legacy = Args::try_parse_from([
        "gz-sim-rs",
        "world.sdf",
        "--server",
        "--web-viewer",
        "19014",
    ])
    .unwrap();
    assert_eq!(legacy.web_http_port, None);
}

#[test]
fn selected_replay_dispatch_propagates_archive_admission_before_binding() {
    use std::{io, net::TcpListener};

    let directory = tempfile::tempdir().unwrap();
    let manifest = directory.path().join("manifest.json");
    std::fs::write(&manifest, b"{}").unwrap();
    let viewer = TcpListener::bind((std::net::Ipv4Addr::LOCALHOST, 0)).unwrap();
    let http = TcpListener::bind((std::net::Ipv4Addr::LOCALHOST, 0)).unwrap();
    let viewer_address = viewer.local_addr().unwrap();
    let http_address = http.local_addr().unwrap();
    let args = Args::try_parse_from([
        "gz-sim-rs".into(),
        directory.path().as_os_str().to_owned(),
        "--server".into(),
        "--replay".into(),
        "--web-viewer".into(),
        viewer_address.port().to_string().into(),
        "--web-http-port".into(),
        http_address.port().to_string().into(),
    ])
    .unwrap();
    // Run the real public dispatch. The process-wide Termination registrations
    // are intentionally retained by live.rs; this test never sends a signal.
    let error = run(args).unwrap_err();
    assert_eq!(
        error.downcast_ref::<io::Error>().unwrap().kind(),
        io::ErrorKind::InvalidData
    );
    assert_eq!(
        error.to_string(),
        "manifest.json: missing field `version` at line 1 column 2"
    );
    assert_eq!(std::fs::read(&manifest).unwrap(), b"{}");
    assert_eq!(std::fs::read_dir(directory.path()).unwrap().count(), 1);
    // Both ordinary reservations remain ours: startup did not replace a
    // listener or start playback after the archive failed admission.
    assert_eq!(viewer.local_addr().unwrap(), viewer_address);
    assert_eq!(http.local_addr().unwrap(), http_address);
    drop((viewer, http));
    let _viewer = TcpListener::bind(viewer_address).unwrap();
    let _http = TcpListener::bind(http_address).unwrap();
}
