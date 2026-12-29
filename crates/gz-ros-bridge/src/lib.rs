// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Relays Gazebo topics to and from ROS 2 nodes that use `rmw_zenoh`, with no
//! ROS installation. The counterpart of `ros_gz_bridge`.
//!
//! One [`Bridge`] serves any number of robots over one Zenoh session, each on
//! its own ROS domain or under its own topic names. A Gazebo topic is
//! subscribed to only while a ROS node reads it, so a sensor nobody reads
//! stays idle.
mod cdr;
mod convert;
mod wire;

use gz_sim_proto::{
    msgs::{
        Boolean, CameraInfo, Clock, Double, Image, Imu, LaserScan, Model, Odometry, PoseV,
        StringMsg, Twist,
    },
    prost::Name,
};
use std::{
    collections::{BTreeMap, btree_map::Entry},
    num::NonZeroUsize,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
    },
};
use wire::{Node, Publisher};
use zenoh::{
    Session, Wait, liveliness::LivelinessToken, matching::MatchingListener, pubsub::Subscriber,
    sample::Sample,
};

/// What a route carries, and which way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Relay {
    /// `gz.msgs.Clock` to `rosgraph_msgs/Clock`.
    Clock,
    /// `gz.msgs.LaserScan` to `sensor_msgs/LaserScan`.
    LaserScan,
    /// `gz.msgs.Odometry` to `nav_msgs/Odometry`.
    Odometry,
    /// The pose of a `gz.msgs.Odometry` to `tf2_msgs/TFMessage`, for a drive
    /// that publishes no transform of its own.
    OdometryTf,
    /// `gz.msgs.Pose_V` to `tf2_msgs/TFMessage`.
    Tf,
    /// `gz.msgs.IMU` to `sensor_msgs/Imu`.
    Imu,
    /// `gz.msgs.Image` to `sensor_msgs/Image`.
    Image,
    /// `gz.msgs.CameraInfo` to `sensor_msgs/CameraInfo`.
    CameraInfo,
    /// The joints of a `gz.msgs.Model` to `sensor_msgs/JointState`.
    JointState,
    /// `gz.msgs.StringMsg` to `std_msgs/String`.
    String,
    /// `geometry_msgs/Twist` to `gz.msgs.Twist`.
    CmdVel,
    /// `geometry_msgs/TwistStamped` to `gz.msgs.Twist`.
    CmdVelStamped,
    /// `std_msgs/Bool` to `gz.msgs.Boolean`.
    Bool,
    /// `std_msgs/Float64` to `gz.msgs.Double`, as joint controllers take.
    Float64,
}

struct Spec {
    ros: wire::Type,
    gz: String,
    to_ros: bool,
    convert: fn(&[u8]) -> Option<Vec<u8>>,
}

impl Relay {
    fn spec(self) -> Spec {
        use wire::*;
        let (ros, gz, to_ros, convert): (_, _, _, fn(&[u8]) -> _) = match self {
            Self::Clock => (CLOCK, Clock::full_name(), true, convert::clock),
            Self::LaserScan => (
                LASER_SCAN,
                LaserScan::full_name(),
                true,
                convert::laser_scan,
            ),
            Self::Odometry => (ODOMETRY, Odometry::full_name(), true, convert::odometry),
            Self::OdometryTf => (
                TF_MESSAGE,
                Odometry::full_name(),
                true,
                convert::odometry_tf,
            ),
            Self::Tf => (TF_MESSAGE, PoseV::full_name(), true, convert::tf),
            Self::Imu => (IMU, Imu::full_name(), true, convert::imu),
            Self::Image => (IMAGE, Image::full_name(), true, convert::image),
            Self::CameraInfo => (
                CAMERA_INFO,
                CameraInfo::full_name(),
                true,
                convert::camera_info,
            ),
            Self::JointState => (JOINT_STATE, Model::full_name(), true, convert::joint_state),
            Self::String => (STRING, StringMsg::full_name(), true, convert::string),
            Self::Bool => (BOOL, Boolean::full_name(), false, convert::bool),
            Self::Float64 => (FLOAT64, Double::full_name(), false, convert::float64),
            Self::CmdVel => (TWIST, Twist::full_name(), false, convert::twist),
            Self::CmdVelStamped => (
                TWIST_STAMPED,
                Twist::full_name(),
                false,
                convert::twist_stamped,
            ),
        };
        Spec {
            ros,
            gz,
            to_ros,
            convert,
        }
    }
}

/// One Gazebo topic joined to one ROS topic.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Route {
    pub relay: Relay,
    /// The qualified key, as `ServerOptions::topic_key` in gz-sim-server
    /// returns it.
    pub gz_key: String,
    /// Fully qualified, such as `/robot_1/scan`.
    pub ros_topic: String,
    /// `ROS_DOMAIN_ID` of the nodes to reach.
    pub ros_domain: u32,
    /// The queue depth ROS nodes see in the topic's QoS. It only describes the
    /// topic: messages are relayed one by one and none are kept.
    pub depth: NonZeroUsize,
}

/// Relays until dropped. Its routes are fixed: give robots that come and go a
/// bridge each. Bridges may share a session.
pub struct Bridge {
    gz: Session,
    to_ros: Vec<ToRos>,
    _to_gz: Vec<Subscriber<()>>,
    rejected: Arc<AtomicU64>,
    _presence: Vec<LivelinessToken>,
}

struct ToRos {
    spec: Arc<Spec>,
    gz_key: String,
    publisher: Arc<Publisher>,
    wanted: Arc<AtomicBool>,
    _matching: MatchingListener<()>,
    source: Option<Subscriber<()>>,
}

impl Bridge {
    /// Announce `node` on each route's domain and join the routes. `gz` and
    /// `ros` may be one session. A route to ROS carries nothing before
    /// [`Bridge::update`].
    pub fn new(gz: &Session, ros: &Session, node: &str, routes: &[Route]) -> zenoh::Result<Self> {
        let rejected = Arc::new(AtomicU64::new(0));
        let (mut to_ros, mut to_gz, mut presence) = (Vec::new(), Vec::new(), Vec::new());
        let mut nodes = BTreeMap::new();
        for route in routes {
            let node = match nodes.entry(route.ros_domain) {
                Entry::Occupied(entry) => entry.into_mut(),
                Entry::Vacant(entry) => {
                    let node = Node::new(ros, route.ros_domain, next_id(), node)?;
                    presence.push(ros.liveliness().declare_token(node.token()).wait()?);
                    entry.insert(node)
                }
            };
            let spec = Arc::new(route.relay.spec());
            let endpoint = node.endpoint(next_id(), &route.ros_topic, &spec.ros)?;
            let token = endpoint.token(spec.to_ros, route.depth);
            if spec.to_ros {
                to_ros.push(ToRos::new(ros, &endpoint.key, &token, spec, &route.gz_key)?);
            } else {
                to_gz.push(relay_to_gz(
                    gz,
                    ros,
                    &endpoint.key,
                    spec,
                    &route.gz_key,
                    &rejected,
                )?);
            }
            presence.push(ros.liveliness().declare_token(token).wait()?);
        }
        Ok(Self {
            gz: gz.clone(),
            to_ros,
            _to_gz: to_gz,
            rejected,
            _presence: presence,
        })
    }

    /// Follow ROS nodes as they start and stop reading. Call it regularly, such
    /// as once per simulation step.
    pub fn update(&mut self) -> zenoh::Result<()> {
        for route in &mut self.to_ros {
            let wanted = route.wanted.load(Ordering::Acquire);
            if wanted && route.source.is_none() {
                route.source = Some(route.subscribe(&self.gz, &self.rejected)?);
            } else if !wanted {
                route.source = None;
            }
        }
        Ok(())
    }

    /// Messages dropped because they were not what their route carries.
    pub fn rejected(&self) -> u64 {
        self.rejected.load(Ordering::Relaxed)
    }
}

/// Unique among the nodes and endpoints of every bridge on a session.
fn next_id() -> usize {
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    NEXT.fetch_add(1, Ordering::Relaxed)
}

impl ToRos {
    fn new(
        ros: &Session,
        key: &str,
        token: &str,
        spec: Arc<Spec>,
        gz_key: &str,
    ) -> zenoh::Result<Self> {
        let publisher = Arc::new(Publisher::new(ros, key, token)?);
        let wanted = Arc::new(AtomicBool::new(false));
        let observed = Arc::clone(&wanted);
        let matching = publisher.matching_listener(move |matching| {
            observed.store(matching, Ordering::Release);
        })?;
        Ok(Self {
            spec,
            gz_key: gz_key.into(),
            publisher,
            wanted,
            _matching: matching,
            source: None,
        })
    }

    fn subscribe(&self, gz: &Session, rejected: &Arc<AtomicU64>) -> zenoh::Result<Subscriber<()>> {
        let (spec, publisher) = (Arc::clone(&self.spec), Arc::clone(&self.publisher));
        let rejected = Arc::clone(rejected);
        gz.declare_subscriber(self.gz_key.clone())
            .callback(move |sample| {
                let message = carries(&sample, &spec.gz)
                    .then(|| (spec.convert)(&sample.payload().to_bytes()))
                    .flatten();
                match message {
                    // It fails only once the session has closed.
                    Some(message) => drop(publisher.put(message)),
                    None => _ = rejected.fetch_add(1, Ordering::Relaxed),
                }
            })
            .wait()
    }
}

fn relay_to_gz(
    gz: &Session,
    ros: &Session,
    key: &str,
    spec: Arc<Spec>,
    gz_key: &str,
    rejected: &Arc<AtomicU64>,
) -> zenoh::Result<Subscriber<()>> {
    let publisher = gz.declare_publisher(gz_key.to_owned()).wait()?;
    let rejected = Arc::clone(rejected);
    ros.declare_subscriber(key.to_owned())
        .callback(
            move |sample| match (spec.convert)(&sample.payload().to_bytes()) {
                Some(message) => drop(publisher.put(message).attachment(spec.gz.as_str()).wait()),
                None => _ = rejected.fetch_add(1, Ordering::Relaxed),
            },
        )
        .wait()
}

/// Gazebo publishers name the message type in the attachment.
fn carries(sample: &Sample, name: &str) -> bool {
    sample
        .attachment()
        .is_some_and(|attachment| attachment.to_bytes().as_ref() == name.as_bytes())
}

/// A Zenoh configuration that reaches ROS 2 nodes the way they reach each
/// other: a peer that learns of them from the router at `router`, such as
/// `tcp/localhost:7447`, and connects again whenever that router restarts.
pub fn ros_session_config(router: &str) -> zenoh::Result<zenoh::Config> {
    let mut config = zenoh::Config::default();
    for (key, value) in [
        ("mode", r#""peer""#),
        ("connect/endpoints", &format!("[{router:?}]")),
        ("listen/endpoints", r#"["tcp/localhost:0"]"#),
        ("scouting/multicast/enabled", "false"),
        // The router introduces peers; peers do not introduce each other.
        ("scouting/gossip/target", r#"{"peer":["router"]}"#),
        // A stack starting up opens many links at once.
        ("transport/unicast/open_timeout", "60000"),
        ("transport/unicast/accept_timeout", "60000"),
        ("transport/unicast/max_sessions", "10000"),
    ] {
        config.insert_json5(key, value)?;
    }
    Ok(config)
}
