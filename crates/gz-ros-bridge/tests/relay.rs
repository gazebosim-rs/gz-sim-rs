// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Every relay against messages ROS 2 itself serialized: see ros2_messages.py.
use gz_ros_bridge::{Bridge, Relay, Route, ros_session_config};
use gz_sim_proto::{
    msgs::{
        Axis, Boolean, CameraInfo, Clock, Double, FloatV, Header, Image, Imu, Joint, LaserScan,
        Model, Odometry, PixelFormatType, Pose, PoseV, Quaternion, StringMsg, Time, Twist,
        Vector3d,
        camera_info::{Distortion, Intrinsics, Projection, distortion::DistortionModelType},
        header::Map,
    },
    prost::{Message, Name},
};
use std::{
    collections::BTreeMap,
    num::NonZeroUsize,
    sync::mpsc::{Receiver, channel},
    thread::sleep,
    time::{Duration, Instant},
};
use twox_hash::XxHash3_128;
use zenoh::{Session, Wait, qos::CongestionControl, sample::Sample};

const SOON: Duration = Duration::from_secs(10);

/// Serialized messages by the end of their Zenoh key: type and hash.
fn from_ros() -> BTreeMap<String, String> {
    serde_json::from_str(include_str!("data/ros2_messages.json")).unwrap()
}

/// Type path and message of the ROS type `name`.
fn ros(name: &str) -> (String, Vec<u8>) {
    let (path, hex) = from_ros()
        .into_iter()
        .find(|(path, _)| path.contains(&format!("::{name}_/")))
        .unwrap();
    let bytes = (0..hex.len())
        .step_by(2)
        .map(|at| u8::from_str_radix(&hex[at..at + 2], 16).unwrap())
        .collect();
    (path, bytes)
}

fn isolated_session() -> Session {
    let mut config = zenoh::Config::default();
    for (key, value) in [
        ("listen/endpoints", "[]"),
        ("scouting/multicast/enabled", "false"),
        ("scouting/gossip/enabled", "false"),
    ] {
        config.insert_json5(key, value).unwrap();
    }
    zenoh::open(config).wait().unwrap()
}

fn route(relay: Relay, gz_key: &str, ros_topic: &str, ros_domain: u32) -> Route {
    Route {
        relay,
        gz_key: gz_key.into(),
        ros_topic: ros_topic.into(),
        ros_domain,
        depth: NonZeroUsize::new(10).unwrap(),
    }
}

fn listen(session: &Session, key: &str) -> (zenoh::pubsub::Subscriber<()>, Receiver<Sample>) {
    let (sender, received) = channel();
    let subscriber = session
        .declare_subscriber(key.to_owned())
        .callback(move |sample| drop(sender.send(sample)))
        .wait()
        .unwrap();
    (subscriber, received)
}

fn publish(session: &Session, key: &str, message: &impl Message, name: String) {
    session
        .put(key, message.encode_to_vec())
        .attachment(name)
        .wait()
        .unwrap();
}

/// What is announced under `key`, sorted.
fn tokens(session: &Session, key: &str) -> Vec<String> {
    let replies = session.liveliness().get(key).wait().unwrap();
    let mut tokens: Vec<_> = replies
        .iter()
        .map(|reply| reply.result().unwrap().key_expr().to_string())
        .collect();
    tokens.sort();
    tokens
}

/// Whether anything subscribes to `key`, once that has settled on `expected` or
/// time is up.
fn subscribed(session: &Session, bridge: &mut Bridge, key: &str, expected: bool) -> bool {
    let probe = session.declare_publisher(key.to_owned()).wait().unwrap();
    let end = Instant::now() + SOON;
    let mut settled = 0;
    loop {
        bridge.update().unwrap();
        let matching = probe.matching_status().wait().unwrap().matching();
        settled = if matching == expected { settled + 1 } else { 0 };
        if settled == 5 || Instant::now() > end {
            return matching;
        }
        sleep(Duration::from_millis(5));
    }
}

fn header(frames: &[(&str, &str)]) -> Option<Header> {
    Some(Header {
        stamp: Some(Time {
            sec: 12,
            nsec: 345_000_000,
        }),
        data: frames
            .iter()
            .map(|&(key, value)| Map {
                key: key.into(),
                value: vec![value.into()],
            })
            .collect(),
    })
}

fn vector(x: f64, y: f64, z: f64) -> Option<Vector3d> {
    Some(Vector3d {
        x,
        y,
        z,
        ..Default::default()
    })
}

fn turned() -> Option<Quaternion> {
    Some(Quaternion {
        z: 0.6,
        w: 0.8,
        ..Default::default()
    })
}

fn covariance(at: usize, value: f32) -> Option<FloatV> {
    let mut data = vec![0.0; 9];
    data[at] = value;
    Some(FloatV {
        data,
        ..Default::default()
    })
}

fn scan() -> LaserScan {
    LaserScan {
        header: header(&[("frame_id", "laser")]),
        angle_min: -1.5,
        angle_max: 1.5,
        angle_step: 1.0,
        range_min: 0.125,
        range_max: 30.0,
        count: 4,
        vertical_count: 1,
        ranges: vec![1.0, 2.5, f64::INFINITY, 4.0],
        intensities: vec![0.0, 7.0, 0.0, 2000.0],
        ..Default::default()
    }
}

fn odometry() -> Odometry {
    Odometry {
        header: header(&[("frame_id", "odom"), ("child_frame_id", "base_link")]),
        pose: Some(Pose {
            position: vector(1.0, -2.0, 0.5),
            orientation: turned(),
            ..Default::default()
        }),
        twist: Some(Twist {
            linear: vector(0.75, 0.0, 0.0),
            angular: vector(0.0, 0.0, -0.25),
            ..Default::default()
        }),
    }
}

fn transform(parent: &str, child: &str, x: f64) -> Pose {
    Pose {
        header: header(&[("frame_id", parent), ("child_frame_id", child)]),
        position: vector(x, 0.0, 0.0),
        orientation: turned(),
        ..Default::default()
    }
}

fn imu() -> Imu {
    Imu {
        header: header(&[("frame_id", "imu")]),
        orientation: turned(),
        orientation_covariance: covariance(0, 0.25),
        angular_velocity: vector(0.0, 0.0, 0.5),
        angular_velocity_covariance: covariance(4, 0.5),
        linear_acceleration: vector(0.0, 0.0, 9.75),
        linear_acceleration_covariance: covariance(8, 0.125),
        ..Default::default()
    }
}

/// Two rows of three pixels.
fn image() -> Image {
    Image {
        header: header(&[("frame_id", "camera")]),
        width: 3,
        height: 2,
        step: 9,
        data: (1..=18).collect(),
        pixel_format_type: PixelFormatType::RgbInt8 as i32,
    }
}

fn camera_info() -> CameraInfo {
    CameraInfo {
        header: header(&[("frame_id", "camera")]),
        width: 3,
        height: 2,
        distortion: Some(Distortion {
            model: DistortionModelType::PlumbBob as i32,
            k: vec![0.5, 0.25, 0.0, 0.0, -0.125],
        }),
        intrinsics: Some(Intrinsics {
            k: vec![2.0, 0.0, 1.5, 0.0, 2.5, 1.0, 0.0, 0.0, 1.0],
        }),
        projection: Some(Projection {
            p: vec![2.0, 0.0, 1.5, -0.75, 0.0, 2.5, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        }),
        rectification_matrix: vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
    }
}

/// What a ROS node on domain 7 gets when Gazebo publishes `message`; None when
/// the bridge rejects it.
fn relayed<M: Message + Name>(relay: Relay, name: &str, message: &M) -> Option<Sample> {
    relayed_as(relay, name, message, M::full_name())
}

/// As [`relayed`], with `message` published as the Gazebo type `label`.
fn relayed_as(relay: Relay, name: &str, message: &impl Message, label: String) -> Option<Sample> {
    let session = isolated_session();
    let routes = [route(relay, "@/gz@/topic", "/robot/topic", 7)];
    let mut bridge = Bridge::new(&session, &session, "bridge", &routes).unwrap();
    let (_node, received) = listen(&session, &format!("7/robot/topic/{}", ros(name).0));
    assert!(subscribed(&session, &mut bridge, "@/gz@/topic", true));
    publish(&session, "@/gz@/topic", message, label);
    let end = Instant::now() + SOON;
    while Instant::now() < end {
        if let Ok(sample) = received.recv_timeout(Duration::from_millis(5)) {
            assert_eq!(bridge.rejected(), 0);
            return Some(sample);
        }
        if bridge.rejected() == 1 {
            return None;
        }
    }
    panic!("neither relayed nor rejected");
}

fn assert_matches_ros<M: Message + Name>(relay: Relay, name: &str, message: &M) {
    let sample = relayed(relay, name, message).unwrap();
    assert_eq!(sample.payload().to_bytes().as_ref(), ros(name).1, "{name}");
}

#[test]
fn gazebo_messages_reach_ros_as_ros_serializes_them() {
    let clock = Clock {
        sim: header(&[]).unwrap().stamp,
        // Only simulation time is the ROS clock.
        real: Some(Time { sec: 99, nsec: 0 }),
        ..Default::default()
    };
    assert_matches_ros(Relay::Clock, "Clock", &clock);
    assert_matches_ros(Relay::LaserScan, "LaserScan", &scan());
    assert_matches_ros(Relay::Odometry, "Odometry", &odometry());
    let poses = PoseV {
        pose: vec![
            transform("odom", "base_link", 1.0),
            transform("base_link", "laser_x", 0.25),
        ],
        ..Default::default()
    };
    assert_matches_ros(Relay::Tf, "TFMessage", &poses);
    assert_matches_ros(Relay::Imu, "Imu", &imu());
    assert_matches_ros(Relay::Image, "Image", &image());
    assert_matches_ros(Relay::CameraInfo, "CameraInfo", &camera_info());
    assert_matches_ros(Relay::JointState, "JointState", &joints());
    let text = StringMsg {
        data: "crate_1".into(),
        ..Default::default()
    };
    assert_matches_ros(Relay::String, "String", &text);
}

#[test]
fn text_is_as_long_as_its_bytes() {
    let text = StringMsg {
        data: "Kiste_ä".into(),
        ..Default::default()
    };
    let sample = relayed(Relay::String, "String", &text).unwrap();
    let expected = b"\0\x01\0\0\x09\0\0\0Kiste_\xc3\xa4\0";
    assert_eq!(sample.payload().to_bytes().as_ref(), expected);
}

/// A model with a joint that has no axis among those that do.
fn joints() -> Model {
    let joint = |name: &str, axis1| Joint {
        name: name.into(),
        axis1,
        ..Default::default()
    };
    let axis = |position, velocity, force| {
        Some(Axis {
            position,
            velocity,
            force,
            ..Default::default()
        })
    };
    Model {
        header: header(&[]),
        joint: vec![
            joint("shoulder", axis(0.5, 1.5, -2.0)),
            joint("bracket", None),
            Joint {
                axis2: axis(9.0, 9.0, 9.0),
                ..joint("lift", axis(-0.25, 0.0, 9.75))
            },
        ],
        ..Default::default()
    }
}

#[test]
fn an_odometry_pose_is_the_transform_a_pose_message_would_give() {
    let moved = Odometry {
        pose: Some(transform("unused", "unused", 1.0)),
        ..odometry()
    };
    let poses = PoseV {
        pose: vec![transform("odom", "base_link", 1.0)],
        ..Default::default()
    };
    let from_odometry = relayed(Relay::OdometryTf, "TFMessage", &moved).unwrap();
    let from_poses = relayed(Relay::Tf, "TFMessage", &poses).unwrap();
    assert_eq!(from_odometry.payload(), from_poses.payload());
}

#[test]
fn pixel_formats_become_the_encodings_ros_names() {
    for (format, encoding) in [
        (PixelFormatType::LInt8, Some("mono8")),
        (PixelFormatType::LInt16, Some("mono16")),
        (PixelFormatType::RgbaInt8, Some("rgba8")),
        (PixelFormatType::BgraInt8, Some("bgra8")),
        (PixelFormatType::RgbInt16, Some("rgb16")),
        (PixelFormatType::BgrInt8, Some("bgr8")),
        (PixelFormatType::BgrInt16, Some("bgr16")),
        (PixelFormatType::RFloat32, Some("32FC1")),
        (PixelFormatType::RgbFloat32, Some("32FC3")),
        (PixelFormatType::BayerRggb8, Some("bayer_rggb8")),
        (PixelFormatType::BayerBggr8, Some("bayer_bggr8")),
        (PixelFormatType::BayerGbrg8, Some("bayer_gbrg8")),
        (PixelFormatType::BayerGrbg8, Some("bayer_grbg8")),
        (PixelFormatType::UnknownPixelFormat, None),
        (PixelFormatType::RgbInt32, None),
        (PixelFormatType::RFloat16, None),
    ] {
        // Rows long enough for the largest pixel.
        let image = Image {
            pixel_format_type: format as i32,
            step: 36,
            data: vec![0; 72],
            ..image()
        };
        let sample = relayed(Relay::Image, "Image", &image);
        let named = sample.as_ref().map(|sample| {
            // Header, stamp, "camera" and two sizes precede its length.
            let bytes = &sample.payload().to_bytes()[32..];
            let length = u32::from_le_bytes(bytes[..4].try_into().unwrap()) as usize;
            String::from_utf8(bytes[4..4 + length - 1].to_vec()).unwrap()
        });
        assert_eq!(named.as_deref(), encoding, "{format:?}");
    }
}

#[test]
fn distortion_models_keep_their_ros_names() {
    let distorted = |model: DistortionModelType| Distortion {
        model: model as i32,
        k: Vec::new(),
    };
    for (distortion, name) in [
        (None, "plumb_bob"),
        (
            Some(distorted(DistortionModelType::RationalPolynomial)),
            "rational_polynomial",
        ),
        (
            Some(distorted(DistortionModelType::Equidistant)),
            "equidistant",
        ),
    ] {
        let info = CameraInfo {
            distortion,
            ..camera_info()
        };
        let sample = relayed(Relay::CameraInfo, "CameraInfo", &info).unwrap();
        let bytes = &sample.payload().to_bytes()[36..];
        assert_eq!(&bytes[..name.len() + 1], format!("{name}\0").as_bytes());
    }
}

#[test]
fn images_and_camera_infos_with_parts_missing_are_rejected() {
    let images = [
        Image {
            data: vec![0; 17],
            ..image()
        },
        Image {
            data: vec![0; 19],
            ..image()
        },
        Image {
            step: 8,
            data: vec![0; 16],
            ..image()
        },
        // The product wraps to nothing in 32 bits.
        Image {
            step: 1 << 31,
            data: Vec::new(),
            ..image()
        },
        Image {
            header: None,
            ..image()
        },
    ];
    for image in images {
        assert!(relayed(Relay::Image, "Image", &image).is_none());
    }
    let infos = [
        CameraInfo {
            header: None,
            ..camera_info()
        },
        CameraInfo {
            intrinsics: None,
            ..camera_info()
        },
        CameraInfo {
            intrinsics: Some(Intrinsics { k: vec![1.0; 8] }),
            ..camera_info()
        },
        CameraInfo {
            distortion: Some(Distortion {
                model: 99,
                k: Vec::new(),
            }),
            ..camera_info()
        },
        CameraInfo {
            projection: Some(Projection { p: vec![1.0; 9] }),
            ..camera_info()
        },
        CameraInfo {
            rectification_matrix: Vec::new(),
            ..camera_info()
        },
    ];
    for info in infos {
        assert!(relayed(Relay::CameraInfo, "CameraInfo", &info).is_none());
    }
}

#[test]
fn an_imu_without_orientation_says_so() {
    let blind = Imu {
        orientation: None,
        orientation_covariance: None,
        ..imu()
    };
    let sample = relayed(Relay::Imu, "Imu", &blind).unwrap();
    let bytes = sample.payload().to_bytes();
    // Header, stamp, "imu" and four quaternion numbers precede it.
    let unknown = f64::from_le_bytes(bytes[52..60].try_into().unwrap());
    assert_eq!(unknown, -1.0);
}

#[test]
fn scoped_frame_names_become_tf_names() {
    let scoped = LaserScan {
        header: header(&[("frame_id", "a::b")]),
        ..scan()
    };
    let sample = relayed(Relay::LaserScan, "LaserScan", &scoped).unwrap();
    assert_eq!(&sample.payload().to_bytes()[12..20], b"\x04\0\0\0a/b\0");
}

#[test]
fn messages_ros_cannot_carry_are_rejected() {
    let several_planes = LaserScan {
        vertical_count: 2,
        ..scan()
    };
    let unnamed_frame = LaserScan {
        header: header(&[]),
        ..scan()
    };
    for scan in [several_planes, unnamed_frame] {
        assert!(relayed(Relay::LaserScan, "LaserScan", &scan).is_none());
    }
    let short_covariance = Imu {
        angular_velocity_covariance: Some(FloatV {
            data: vec![1.0; 3],
            ..Default::default()
        }),
        ..imu()
    };
    assert!(relayed(Relay::Imu, "Imu", &short_covariance).is_none());
    let mislabeled = Clock::full_name();
    assert!(relayed_as(Relay::Odometry, "Odometry", &odometry(), mislabeled).is_none());
}

#[test]
fn messages_that_do_not_decode_are_rejected() {
    // Field 2 is a number here, and a string or a message in all of these.
    let other = Vector3d {
        x: 1.0,
        ..Default::default()
    };
    for (relay, name, label) in [
        (Relay::Clock, "Clock", Clock::full_name()),
        (Relay::LaserScan, "LaserScan", LaserScan::full_name()),
        (Relay::Odometry, "Odometry", Odometry::full_name()),
        (Relay::OdometryTf, "TFMessage", Odometry::full_name()),
        (Relay::Tf, "TFMessage", PoseV::full_name()),
        (Relay::Imu, "Imu", Imu::full_name()),
        (Relay::Image, "Image", Image::full_name()),
        (Relay::CameraInfo, "CameraInfo", CameraInfo::full_name()),
        (Relay::JointState, "JointState", Model::full_name()),
        (Relay::String, "String", StringMsg::full_name()),
    ] {
        assert!(
            relayed_as(relay, name, &other, label).is_none(),
            "{relay:?}"
        );
    }
}

#[test]
fn messages_without_a_field_ros_needs_are_rejected() {
    let time = |sec, nsec| Some(Time { sec, nsec });
    for sim in [None, time(1 << 31, 0), time(0, -1)] {
        let clock = Clock {
            sim,
            ..Default::default()
        };
        assert!(
            relayed(Relay::Clock, "Clock", &clock).is_none(),
            "{clock:?}"
        );
    }

    let unstamped = Model {
        header: None,
        ..joints()
    };
    assert!(relayed(Relay::JointState, "JointState", &unstamped).is_none());

    let unstamped = header(&[("frame_id", "a"), ("child_frame_id", "b")]).map(|header| Header {
        stamp: None,
        ..header
    });
    let mut valueless = header(&[("frame_id", "a"), ("child_frame_id", "b")]);
    valueless.as_mut().unwrap().data[0].value.clear();
    let no_parent = header(&[("child_frame_id", "b")]);
    for header in [None, unstamped, valueless, no_parent] {
        let scan = LaserScan {
            header: header.clone(),
            ..scan()
        };
        assert!(
            relayed(Relay::LaserScan, "LaserScan", &scan).is_none(),
            "{header:?}"
        );
        let imu = Imu {
            header: header.clone(),
            ..imu()
        };
        assert!(relayed(Relay::Imu, "Imu", &imu).is_none(), "{header:?}");
        assert_no_transform(header);
    }
    assert_no_transform(header(&[("frame_id", "a")]));

    let no_pose = Odometry {
        pose: None,
        ..odometry()
    };
    let no_twist = Odometry {
        twist: None,
        ..odometry()
    };
    assert!(relayed(Relay::OdometryTf, "TFMessage", &no_pose).is_none());
    for odometry in [no_pose, no_twist] {
        assert!(relayed(Relay::Odometry, "Odometry", &odometry).is_none());
    }
}

/// Neither an odometry nor a pose message under `header` reaches ROS.
fn assert_no_transform(header: Option<Header>) {
    let odometry = Odometry {
        header: header.clone(),
        ..odometry()
    };
    for (relay, name) in [
        (Relay::Odometry, "Odometry"),
        (Relay::OdometryTf, "TFMessage"),
    ] {
        assert!(relayed(relay, name, &odometry).is_none(), "{header:?}");
    }
    let poses = PoseV {
        pose: vec![Pose {
            header: header.clone(),
            ..transform("a", "b", 1.0)
        }],
        ..Default::default()
    };
    assert!(
        relayed(Relay::Tf, "TFMessage", &poses).is_none(),
        "{header:?}"
    );
}

#[test]
fn covariances_gazebo_does_not_state_are_unknown() {
    let unstated = Imu {
        orientation_covariance: None,
        angular_velocity_covariance: Some(FloatV::default()),
        linear_acceleration_covariance: None,
        ..imu()
    };
    let sample = relayed(Relay::Imu, "Imu", &unstated).unwrap();
    let bytes = sample.payload().to_bytes();
    for start in [52, 148, 244] {
        assert_eq!(bytes[start..start + 72], [0; 72], "at {start}");
    }
    assert_eq!(bytes.len(), 244 + 72);
}

/// The relay and type of what a ROS node sends, and the label and message Gazebo gets.
type Command = (Relay, &'static str, (String, Vec<u8>));

fn commands() -> [Command; 4] {
    fn gz<M: Message + Name>(message: &M) -> (String, Vec<u8>) {
        (M::full_name(), message.encode_to_vec())
    }
    let twist = Twist {
        linear: vector(0.5, 0.125, 0.0),
        angular: vector(0.0, 0.0, -1.25),
        ..Default::default()
    };
    let bool = Boolean {
        data: true,
        ..Default::default()
    };
    let number = Double {
        data: -0.75,
        ..Default::default()
    };
    [
        (Relay::CmdVel, "Twist", gz(&twist)),
        (Relay::CmdVelStamped, "TwistStamped", gz(&twist)),
        (Relay::Bool, "Bool", gz(&bool)),
        (Relay::Float64, "Float64", gz(&number)),
    ]
}

#[test]
fn a_command_cut_short_anywhere_is_rejected() {
    let session = isolated_session();
    let routes = commands().map(|(relay, ..)| route(relay, "@/gz@/gz", "/command", 0));
    let bridge = Bridge::new(&session, &session, "bridge", &routes).unwrap();
    let (_gazebo, received) = listen(&session, "@/gz@/gz");
    let mut rejected = 0;
    for (_, name, ..) in commands() {
        let (path, command) = ros(name);
        // ROS pads the end of a Bool.
        let whole = if name == "Bool" { 5 } else { command.len() };
        for end in 0..whole {
            session
                .put(format!("0/command/{path}"), &command[..end])
                .wait()
                .unwrap();
            rejected += 1;
            assert_eq!(bridge.rejected(), rejected, "{name} cut to {end} bytes");
        }
    }
    assert!(received.try_recv().is_err());
}

#[test]
fn ros_commands_reach_gazebo() {
    let session = isolated_session();
    let gz = |name: &str| format!("@/gz@/{name}");
    let routes = commands().map(|(relay, name, ..)| route(relay, &gz(name), "/command", 0));
    let bridge = Bridge::new(&session, &session, "bridge", &routes).unwrap();
    for (rejected, (_, name, (label, expected))) in (1..).zip(commands()) {
        let (path, command) = ros(name);
        let (_gazebo, received) = listen(&session, &gz(name));
        let key = format!("0/command/{path}");
        // A byte order the header does not claim.
        let mut other_endian = command.clone();
        other_endian[1] = 0;
        session.put(&key, other_endian).wait().unwrap();
        session.put(&key, command).wait().unwrap();
        let sample = received.recv_timeout(SOON).unwrap();
        assert_eq!(
            sample.attachment().unwrap().to_bytes().as_ref(),
            label.as_bytes()
        );
        assert_eq!(sample.payload().to_bytes().as_ref(), expected, "{name}");
        assert_eq!(bridge.rejected(), rejected);
    }
}

#[test]
fn a_false_bool_is_false_and_one_that_is_neither_is_rejected() {
    let session = isolated_session();
    let (_gazebo, received) = listen(&session, "@/gz@/gz");
    let routes = [route(Relay::Bool, "@/gz@/gz", "/on", 0)];
    let bridge = Bridge::new(&session, &session, "bridge", &routes).unwrap();
    let (path, mut command) = ros("Bool");
    let key = format!("0/on/{path}");
    command[4] = 0;
    session.put(&key, command.clone()).wait().unwrap();
    let sample = received.recv_timeout(SOON).unwrap();
    let relayed = Boolean::decode(&*sample.payload().to_bytes()).unwrap();
    assert!(!relayed.data);
    command[4] = 2;
    session.put(&key, command).wait().unwrap();
    assert_eq!(bridge.rejected(), 1);
}

#[test]
fn gazebo_topics_are_read_only_while_a_ros_node_reads_them() {
    let session = isolated_session();
    let routes = [
        route(Relay::LaserScan, "@/gz@/one", "/scan", 1),
        route(Relay::LaserScan, "@/gz@/two", "/scan", 2),
    ];
    let mut bridge = Bridge::new(&session, &session, "bridge", &routes).unwrap();
    assert!(!subscribed(&session, &mut bridge, "@/gz@/one", false));
    let path = ros("LaserScan").0;
    let (node, received) = listen(&session, &format!("1/scan/{path}"));
    assert!(subscribed(&session, &mut bridge, "@/gz@/one", true));
    // The same ROS topic on another robot's domain.
    assert!(!subscribed(&session, &mut bridge, "@/gz@/two", false));

    // As rmw_zenoh labels messages: number, time, length of the id, id.
    let labels: Vec<_> = (0..2)
        .map(|_| {
            publish(&session, "@/gz@/one", &scan(), LaserScan::full_name());
            let sample = received.recv_timeout(SOON).unwrap();
            // A ROS node that stops reading must not hold up the simulator.
            assert_eq!(sample.congestion_control(), CongestionControl::Drop);
            sample.attachment().unwrap().to_bytes().into_owned()
        })
        .collect();
    let number = |bytes: &[u8]| i64::from_le_bytes(bytes[..8].try_into().unwrap());
    assert_eq!([1, 2], [0, 1].map(|at: usize| number(&labels[at])));
    let sent = number(&labels[0][8..]);
    let age = std::time::UNIX_EPOCH.elapsed().unwrap().as_nanos() as i64 - sent;
    assert!((0..60_000_000_000).contains(&age), "{age} ns old");
    assert_eq!((labels[0].len(), labels[0][16]), (33, 16));
    // The id ROS nodes derive from the publisher's token.
    let [token] = &tokens(&session, "@ros2_lv/1/*/*/*/MP/**")[..] else {
        panic!("not one publisher on domain 1");
    };
    let id = XxHash3_128::oneshot(token.as_bytes()).to_le_bytes();
    for label in &labels {
        assert_eq!(label[17..], id);
    }

    drop(node);
    assert!(!subscribed(&session, &mut bridge, "@/gz@/one", false));
}

#[test]
fn nodes_and_topics_are_announced_per_domain_until_the_bridge_is_dropped() {
    let session = isolated_session();
    let routes = [
        route(Relay::LaserScan, "@/gz@/one", "/robot/scan", 1),
        route(Relay::CmdVel, "@/gz@/two", "/cmd_vel", 1),
        Route {
            depth: NonZeroUsize::MIN,
            ..route(Relay::LaserScan, "@/gz@/three", "/robot/scan", 2)
        },
    ];
    // The second, with the same names, must not be taken for the first.
    let bridges = [(); 2].map(|()| Bridge::new(&session, &session, "bridge", &routes).unwrap());
    let zid = session.zid();
    let (scan, twist) = (ros("LaserScan").0, ros("Twist").0);
    let qos = "::,10:,:,:,,";
    // `<node id>/<id>` of every node and endpoint, by what it announces.
    let mut ids = BTreeMap::<_, Vec<_>>::new();
    for token in tokens(&session, "@ros2_lv/**") {
        let parts: Vec<_> = token.splitn(6, '/').collect();
        let [root, domain, session, node, id, rest] = parts[..] else {
            panic!("{token}");
        };
        let (node, id): (usize, usize) = (node.parse().unwrap(), id.parse().unwrap());
        ids.entry(format!("{root}/{domain}/{session}/{rest}"))
            .or_default()
            .push((node, id));
    }
    let one = format!("@ros2_lv/1/{zid}/NN/%/%/bridge");
    let two = format!("@ros2_lv/2/{zid}/NN/%/%/bridge");
    let endpoints = [
        (
            &one,
            format!("@ros2_lv/1/{zid}/MP/%/%/bridge/%robot%scan/{scan}/{qos}"),
        ),
        (
            &one,
            format!("@ros2_lv/1/{zid}/MS/%/%/bridge/%cmd_vel/{twist}/{qos}"),
        ),
        (
            &two,
            format!("@ros2_lv/2/{zid}/MP/%/%/bridge/%robot%scan/{scan}/::,1:,:,:,,"),
        ),
    ];
    assert_eq!(ids.len(), 5, "{ids:?}");
    let mut unique: Vec<_> = ids.values().flatten().map(|&(_, id)| id).collect();
    unique.sort_unstable();
    unique.dedup();
    assert_eq!(unique.len(), 10, "{ids:?}");
    for (node, endpoint) in endpoints {
        assert!(ids[node].iter().all(|(node, id)| node == id), "{ids:?}");
        let nodes = |key: &String| {
            let mut nodes: Vec<_> = ids[key].iter().map(|&(node, _)| node).collect();
            nodes.sort_unstable();
            nodes
        };
        assert_eq!(nodes(&endpoint), nodes(node), "{ids:?}");
    }
    drop(bridges);
    assert_eq!(tokens(&session, "@ros2_lv/**"), [""; 0]);
}

#[test]
fn names_ros_does_not_allow_are_refused() {
    let session = isolated_session();
    let start = |node, topic| {
        let routes = [route(Relay::Clock, "@/gz@/clock", topic, 0)];
        Bridge::new(&session, &session, node, &routes).map(drop)
    };
    start("bridge", "/a_1/clock").unwrap();
    for topic in ["clock", "/", "/a//clock", "/1a", "/a/", "/a-b", "/*", ""] {
        assert!(start("bridge", topic).is_err(), "{topic}");
    }
    for node in ["", "a/b", "a b", "1a"] {
        assert!(start(node, "/clock").is_err(), "{node}");
    }
}

#[test]
fn a_ros_session_connects_to_the_named_router_only() {
    let config = ros_session_config("tcp/localhost:7447").unwrap();
    let get = |key| config.get_json(key).unwrap();
    assert_eq!(get("mode"), r#""peer""#);
    assert!(get("connect/endpoints").contains("tcp/localhost:7447"));
    assert_eq!(get("scouting/multicast/enabled"), "false");
    assert_eq!(get("listen/endpoints"), r#"["tcp/localhost:0"]"#);
    assert_eq!(get("scouting/gossip/target"), r#"{"peer":["router"]}"#);
    assert!(ros_session_config("nowhere").is_err());
}
