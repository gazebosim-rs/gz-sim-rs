// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Gazebo messages to and from serialized ROS 2 messages. None means the
//! input does not decode or lacks a field its ROS message needs.
use crate::cdr::{Reader, Writer};
use gz_sim_proto::{
    msgs::{
        Axis, Boolean, Clock, Double, FloatV, Header, Imu, LaserScan, Model, Odometry, Pose, PoseV,
        Quaternion, StringMsg, Time, Twist, Vector3d,
    },
    prost::Message,
};

pub(crate) fn clock(bytes: &[u8]) -> Option<Vec<u8>> {
    let mut out = Writer::new();
    stamp(&mut out, Clock::decode(bytes).ok()?.sim.as_ref())?;
    Some(out.finish())
}

pub(crate) fn laser_scan(bytes: &[u8]) -> Option<Vec<u8>> {
    let scan = LaserScan::decode(bytes).ok()?;
    // A ROS LaserScan is one plane.
    if scan.vertical_count > 1 {
        return None;
    }
    let mut out = Writer::new();
    header(&mut out, scan.header.as_ref()?)?;
    // Rays are simultaneous, and the scan period is not in the Gazebo message.
    let (time_increment, scan_time) = (0.0, 0.0);
    for value in [
        scan.angle_min,
        scan.angle_max,
        scan.angle_step,
        time_increment,
        scan_time,
        scan.range_min,
        scan.range_max,
    ] {
        out.f32(value);
    }
    for values in [&scan.ranges, &scan.intensities] {
        out.length(values.len())?;
        values.iter().for_each(|&value| out.f32(value));
    }
    Some(out.finish())
}

pub(crate) fn odometry(bytes: &[u8]) -> Option<Vec<u8>> {
    let odometry = Odometry::decode(bytes).ok()?;
    let from = odometry.header.as_ref()?;
    let (pose, twist) = (odometry.pose.as_ref()?, odometry.twist.as_ref()?);
    let mut out = Writer::new();
    header(&mut out, from)?;
    out.string(&frame(from, "child_frame_id")?)?;
    out.f64s(vector(pose.position.as_ref()));
    out.f64s(quaternion(pose.orientation.as_ref()));
    out.f64s([0.0; 36]);
    out.f64s(vector(twist.linear.as_ref()));
    out.f64s(vector(twist.angular.as_ref()));
    out.f64s([0.0; 36]);
    Some(out.finish())
}

pub(crate) fn odometry_tf(bytes: &[u8]) -> Option<Vec<u8>> {
    let odometry = Odometry::decode(bytes).ok()?;
    let mut out = Writer::new();
    out.length(1)?;
    transform(&mut out, odometry.header.as_ref()?, odometry.pose.as_ref()?)?;
    Some(out.finish())
}

pub(crate) fn tf(bytes: &[u8]) -> Option<Vec<u8>> {
    let poses = PoseV::decode(bytes).ok()?.pose;
    let mut out = Writer::new();
    out.length(poses.len())?;
    for pose in &poses {
        transform(&mut out, pose.header.as_ref()?, pose)?;
    }
    Some(out.finish())
}

pub(crate) fn imu(bytes: &[u8]) -> Option<Vec<u8>> {
    let imu = Imu::decode(bytes).ok()?;
    let mut out = Writer::new();
    header(&mut out, imu.header.as_ref()?)?;
    out.f64s(quaternion(imu.orientation.as_ref()));
    // ROS marks a quantity the sensor does not measure with a -1 here.
    out.f64s(match imu.orientation {
        Some(_) => covariance(imu.orientation_covariance.as_ref())?,
        None => [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    });
    out.f64s(vector(imu.angular_velocity.as_ref()));
    out.f64s(covariance(imu.angular_velocity_covariance.as_ref())?);
    out.f64s(vector(imu.linear_acceleration.as_ref()));
    out.f64s(covariance(imu.linear_acceleration_covariance.as_ref())?);
    Some(out.finish())
}

/// The first axis of every joint that has one: a ROS joint state is one number.
pub(crate) fn joint_state(bytes: &[u8]) -> Option<Vec<u8>> {
    let model = Model::decode(bytes).ok()?;
    let mut out = Writer::new();
    stamp(&mut out, model.header.as_ref()?.stamp.as_ref())?;
    // Joint states belong to no frame.
    out.string("")?;
    let joints = model.joint.iter();
    let joints: Vec<_> = joints
        .filter_map(|joint| Some((&joint.name, joint.axis1.as_ref()?)))
        .collect();
    out.length(joints.len())?;
    for (name, _) in &joints {
        out.string(name)?;
    }
    let quantities: [fn(&Axis) -> f64; 3] = [|a| a.position, |a| a.velocity, |a| a.force];
    for quantity in quantities {
        out.length(joints.len())?;
        out.f64s(joints.iter().map(|(_, axis)| quantity(axis)));
    }
    Some(out.finish())
}

pub(crate) fn string(bytes: &[u8]) -> Option<Vec<u8>> {
    let mut out = Writer::new();
    out.string(&StringMsg::decode(bytes).ok()?.data)?;
    Some(out.finish())
}

pub(crate) fn bool(bytes: &[u8]) -> Option<Vec<u8>> {
    let message = Boolean {
        data: Reader::new(bytes)?.bool()?,
        ..Default::default()
    };
    Some(message.encode_to_vec())
}

pub(crate) fn float64(bytes: &[u8]) -> Option<Vec<u8>> {
    let message = Double {
        data: Reader::new(bytes)?.f64()?,
        ..Default::default()
    };
    Some(message.encode_to_vec())
}

pub(crate) fn twist(bytes: &[u8]) -> Option<Vec<u8>> {
    read_twist(Reader::new(bytes)?)
}

pub(crate) fn twist_stamped(bytes: &[u8]) -> Option<Vec<u8>> {
    let mut from = Reader::new(bytes)?;
    from.u32()?;
    from.u32()?;
    from.skip_string()?;
    read_twist(from)
}

fn read_twist(mut from: Reader) -> Option<Vec<u8>> {
    let mut vector = || {
        Some(Vector3d {
            x: from.f64()?,
            y: from.f64()?,
            z: from.f64()?,
            ..Default::default()
        })
    };
    let twist = Twist {
        linear: Some(vector()?),
        angular: Some(vector()?),
        ..Default::default()
    };
    Some(twist.encode_to_vec())
}

fn stamp(out: &mut Writer, time: Option<&Time>) -> Option<()> {
    let time = time?;
    out.i32(time.sec.try_into().ok()?);
    out.u32(time.nsec.try_into().ok()?);
    Some(())
}

fn header(out: &mut Writer, from: &Header) -> Option<()> {
    stamp(out, from.stamp.as_ref())?;
    out.string(&frame(from, "frame_id")?)
}

/// tf2 reads `::` as part of a name, so scopes become `/`.
fn frame(from: &Header, key: &str) -> Option<String> {
    let entry = from.data.iter().find(|entry| entry.key == key)?;
    Some(entry.value.first()?.replace("::", "/"))
}

fn transform(out: &mut Writer, from: &Header, pose: &Pose) -> Option<()> {
    header(out, from)?;
    out.string(&frame(from, "child_frame_id")?)?;
    out.f64s(vector(pose.position.as_ref()));
    out.f64s(quaternion(pose.orientation.as_ref()));
    Some(())
}

fn vector(from: Option<&Vector3d>) -> [f64; 3] {
    from.map_or([0.0; 3], |v| [v.x, v.y, v.z])
}

fn quaternion(from: Option<&Quaternion>) -> [f64; 4] {
    from.map_or([0.0, 0.0, 0.0, 1.0], |q| [q.x, q.y, q.z, q.w])
}

/// Zeros, which ROS reads as unknown, when Gazebo states none.
fn covariance(from: Option<&FloatV>) -> Option<[f64; 9]> {
    let Some(from) = from.filter(|from| !from.data.is_empty()) else {
        return Some([0.0; 9]);
    };
    let values: [f32; 9] = from.data.as_slice().try_into().ok()?;
    Some(values.map(f64::from))
}
