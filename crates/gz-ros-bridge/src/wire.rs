// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! How `rmw_zenoh` names topics, announces nodes and labels messages. See
//! docs/design.md in <https://github.com/ros2/rmw_zenoh>.
use std::{
    num::NonZeroUsize,
    sync::Mutex,
    time::{SystemTime, UNIX_EPOCH},
};
use twox_hash::XxHash3_128;
use zenoh::{Session, Wait, matching::MatchingListener, qos::CongestionControl};

/// A ROS message type and the hash of its definition (REP 2016). The same in
/// every release from Jazzy to Lyrical.
pub(crate) struct Type {
    package: &'static str,
    name: &'static str,
    hash: &'static str,
}

const fn message(package: &'static str, name: &'static str, hash: &'static str) -> Type {
    Type {
        package,
        name,
        hash,
    }
}

pub(crate) const CLOCK: Type = message(
    "rosgraph_msgs",
    "Clock",
    "RIHS01_692f7a66e93a3c83e71765d033b60349ba68023a8c689a79e48078bcb5c58564",
);
pub(crate) const LASER_SCAN: Type = message(
    "sensor_msgs",
    "LaserScan",
    "RIHS01_64c191398013af96509d518dac71d5164f9382553fce5c1f8cca5be7924bd828",
);
pub(crate) const ODOMETRY: Type = message(
    "nav_msgs",
    "Odometry",
    "RIHS01_3cc97dc7fb7502f8714462c526d369e35b603cfc34d946e3f2eda2766dfec6e0",
);
pub(crate) const TF_MESSAGE: Type = message(
    "tf2_msgs",
    "TFMessage",
    "RIHS01_e369d0f05a23ae52508854b66f6aa0437f3449d652e8cbf22d5abe85d020f087",
);
pub(crate) const IMU: Type = message(
    "sensor_msgs",
    "Imu",
    "RIHS01_7d9a00ff131080897a5ec7e26e315954b8eae3353c3f995c55faf71574000b5b",
);
pub(crate) const IMAGE: Type = message(
    "sensor_msgs",
    "Image",
    "RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47",
);
pub(crate) const CAMERA_INFO: Type = message(
    "sensor_msgs",
    "CameraInfo",
    "RIHS01_b3dfd68ff46c9d56c80fd3bd4ed22c7a4ddce8c8348f2f59c299e73118e7e275",
);
pub(crate) const TWIST: Type = message(
    "geometry_msgs",
    "Twist",
    "RIHS01_9c45bf16fe0983d80e3cfe750d6835843d265a9a6c46bd2e609fcddde6fb8d2a",
);
pub(crate) const TWIST_STAMPED: Type = message(
    "geometry_msgs",
    "TwistStamped",
    "RIHS01_5f0fcd4f81d5d06ad9b4c4c63e3ea51b82d6ae4d0558f1d475229b1121db6f64",
);
pub(crate) const JOINT_STATE: Type = message(
    "sensor_msgs",
    "JointState",
    "RIHS01_a13ee3a330e346c9d87b5aa18d24e11690752bd33a0350f11c5882bc9179260e",
);
pub(crate) const BOOL: Type = message(
    "std_msgs",
    "Bool",
    "RIHS01_feb91e995ff9ebd09c0cb3d2aed18b11077585839fb5db80193b62d74528f6c9",
);
pub(crate) const FLOAT64: Type = message(
    "std_msgs",
    "Float64",
    "RIHS01_705ba9c3d1a09df43737eb67095534de36fd426c0587779bda2bc51fe790182a",
);
pub(crate) const STRING: Type = message(
    "std_msgs",
    "String",
    "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18",
);

impl Type {
    fn path(&self) -> String {
        let Self {
            package,
            name,
            hash,
        } = self;
        format!("{package}::msg::dds_::{name}_/{hash}")
    }
}

/// This process as one node of a ROS domain.
pub(crate) struct Node {
    /// `<domain>/<session>/<node id>`
    prefix: String,
    domain: u32,
    id: usize,
    name: String,
}

impl Node {
    pub fn new(session: &Session, domain: u32, id: usize, name: &str) -> zenoh::Result<Self> {
        if !valid_token(name) {
            return Err(format!("invalid ROS node name {name:?}").into());
        }
        Ok(Self {
            prefix: format!("@ros2_lv/{domain}/{}/{id}", session.zid()),
            domain,
            id,
            name: name.into(),
        })
    }

    pub fn token(&self) -> String {
        let Self {
            prefix, id, name, ..
        } = self;
        format!("{prefix}/{id}/NN/%/%/{name}")
    }

    pub fn endpoint(&self, id: usize, topic: &str, ros: &Type) -> zenoh::Result<Endpoint<'_>> {
        let relative = topic
            .strip_prefix('/')
            .filter(|topic| topic.split('/').all(valid_token))
            .ok_or_else(|| format!("invalid ROS topic {topic:?}"))?;
        Ok(Endpoint {
            node: self,
            id,
            topic: topic.replace('/', "%"),
            path: ros.path(),
            key: format!("{}/{relative}/{}", self.domain, ros.path()),
        })
    }
}

fn valid_token(name: &str) -> bool {
    !name.is_empty()
        && !name.starts_with(|c: char| c.is_ascii_digit())
        && name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
}

/// A topic one node publishes or subscribes to.
pub(crate) struct Endpoint<'a> {
    node: &'a Node,
    id: usize,
    topic: String,
    path: String,
    /// Where the topic's messages travel.
    pub key: String,
}

impl Endpoint<'_> {
    pub fn token(&self, publishes: bool, depth: NonZeroUsize) -> String {
        let Self {
            node,
            id,
            topic,
            path,
            ..
        } = self;
        let kind = if publishes { "MP" } else { "MS" };
        let (prefix, name) = (&node.prefix, &node.name);
        // Reliable and volatile, keeping the last `depth`: the rest is default.
        format!("{prefix}/{id}/{kind}/%/%/{name}/{topic}/{path}/::,{depth}:,:,:,,")
    }
}

pub(crate) struct Publisher {
    publisher: zenoh::pubsub::Publisher<'static>,
    gid: [u8; 16],
    /// Held across a put, so messages leave in the order they are numbered.
    sequence: Mutex<i64>,
}

impl Publisher {
    /// `token` announces the publisher. ROS nodes hash it to the id they list.
    pub fn new(session: &Session, key: &str, token: &str) -> zenoh::Result<Self> {
        Ok(Self {
            publisher: session
                .declare_publisher(key.to_owned())
                .congestion_control(CongestionControl::Drop)
                .wait()?,
            gid: XxHash3_128::oneshot(token.as_bytes()).to_le_bytes(),
            sequence: Mutex::new(0),
        })
    }

    pub fn matching_listener(
        &self,
        callback: impl Fn(bool) + Send + Sync + 'static,
    ) -> zenoh::Result<MatchingListener<()>> {
        self.publisher
            .matching_listener()
            .callback(move |status| callback(status.matching()))
            .wait()
    }

    pub fn put(&self, message: Vec<u8>) -> zenoh::Result<()> {
        let mut sequence = self.sequence.lock().unwrap();
        *sequence += 1;
        let time = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |time| time.as_nanos() as i64);
        self.publisher
            .put(message)
            .attachment(attachment(*sequence, time, self.gid))
            .wait()
    }
}

/// Sequence number, source time [ns] and the publisher's id behind its length.
fn attachment(sequence: i64, time: i64, gid: [u8; 16]) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(33);
    bytes.extend(sequence.to_le_bytes());
    bytes.extend(time.to_le_bytes());
    bytes.push(gid.len() as u8);
    bytes.extend(gid);
    bytes
}
