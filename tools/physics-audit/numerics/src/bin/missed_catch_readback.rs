// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Read the parcel from the native recording and compare its physical center of
//! mass, orientation and receiver clearance at the actual published timestamps.
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    error::Error,
    fs::{self, File},
    io::{BufRead, BufReader},
    path::Path,
};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const DT_NS: u64 = 200_000;
// The moving-gripper SDF authors a positive 4.5 mm local inertial offset.
const OFFSET: DVec3 = DVec3::new(0.0045, 0., 0.);
const PARCEL: &str = "default::parcel::body::block";
const STAND: &str = "default::receiver::deck::deck";

#[derive(Clone, Copy, Debug)]
struct BoxPose {
    at: DVec3,
    q: DQuat,
    half: DVec3,
}
impl BoxPose {
    fn com(self) -> DVec3 {
        self.at + self.q * OFFSET
    }

    fn new(position: [f64; 3], rotation: [f64; 4], size: [f64; 3]) -> Result<Self> {
        let b = Self {
            at: position.into(),
            q: DQuat::from_array(rotation),
            half: DVec3::from(size) * 0.5,
        };
        if !b.at.is_finite()
            || !b.q.is_normalized()
            || !b.half.is_finite()
            || b.half.min_element() <= 0.
        {
            return Err("invalid box position, quaternion or dimensions".into());
        }
        Ok(b)
    }

    // Maximum separating-axis gap for two oriented boxes. A positive gap proves
    // separation. A negative gap is the smallest projection overlap.
    fn gap(self, other: Self) -> f64 {
        let axes = [DVec3::X, DVec3::Y, DVec3::Z];
        let a = axes.map(|v| self.q * v);
        let b = axes.map(|v| other.q * v);
        let mut gap = f64::NEG_INFINITY;
        for axis in a
            .into_iter()
            .chain(b)
            .chain(a.into_iter().flat_map(|u| b.map(|v| u.cross(v))))
        {
            if axis.length_squared() < 1e-24 {
                continue;
            }
            let dir = axis.normalize();
            let radius = |q: DQuat, h: DVec3| (q.conjugate() * dir).abs().dot(h);
            gap = gap.max(
                (self.at - other.at).dot(dir).abs()
                    - radius(self.q, self.half)
                    - radius(other.q, other.half),
            );
        }
        gap
    }
}
fn quaternion_error(a: DQuat, b: DQuat) -> f64 {
    // Chord distance retains precision at zero angle and handles q / -q.
    let chord = (a - b).length().min((a + b).length());
    4. * (0.5 * chord).min(1.).asin()
}

#[derive(Deserialize)]
struct Visual {
    name: String,
    translation: [f64; 3],
    rotation: [f64; 4],
    shape: Value,
}
#[derive(Deserialize)]
struct Scene {
    seconds: u64,
    nanoseconds: u32,
    visuals: Vec<Visual>,
}
impl Scene {
    fn box_named(&self, name: &str, size: [f64; 3]) -> Result<BoxPose> {
        let mut matches = self.visuals.iter().filter(|v| v.name == name);
        let v = matches.next().ok_or_else(|| format!("missing {name}"))?;
        if matches.next().is_some() || v.shape["kind"] != "box" || v.shape["size"] != json!(size) {
            return Err(format!("wrong shape or duplicate {name}").into());
        }
        BoxPose::new(v.translation, v.rotation, size)
    }
}
#[derive(Clone, Copy)]
struct Frame {
    parcel: BoxPose,
    stand: BoxPose,
}
type Frames = BTreeMap<u64, Frame>;
fn read_archive(root: &Path) -> Result<Frames> {
    let manifest: Value = serde_json::from_slice(&fs::read(root.join("manifest.json"))?)?;
    let mut frames = Frames::new();
    for line in BufReader::new(File::open(root.join("frames.jsonl"))?).lines() {
        let row: Value = serde_json::from_str(&line?)?;
        if row["kind"] != "frame" {
            continue;
        }
        let scene: Scene =
            serde_json::from_str(row["scene"].as_str().ok_or("missing native scene")?)?;
        let ns = scene
            .seconds
            .checked_mul(1_000_000_000)
            .and_then(|t| t.checked_add(u64::from(scene.nanoseconds)))
            .ok_or("invalid replay clock")?;
        if scene.nanoseconds >= 1_000_000_000
            || row["ordinal"] != frames.len() + 1
            || frames.last_key_value().is_some_and(|(&t, _)| ns <= t)
        {
            return Err("invalid native time or ordinal".into());
        }
        frames.insert(
            ns,
            Frame {
                parcel: scene.box_named(PARCEL, [0.03, 0.02, 0.024])?,
                stand: scene.box_named(STAND, [0.020, 0.040, 0.010])?,
            },
        );
    }
    if frames.is_empty() || manifest["complete"] != true || manifest["frames"] != frames.len() {
        return Err("incomplete native recording".into());
    }
    Ok(frames)
}

#[derive(Clone, Copy, Deserialize)]
struct Pose {
    time_ns: u64,
    link_xyz_m: [f64; 3],
    orientation_xyzw: [f64; 4],
}
#[derive(Default, Serialize)]
struct Errors {
    compared_frames: usize,
    max_link_distance_m: f64,
    max_angle_rad: f64,
}
fn check_pose(errors: &mut Errors, physical: Pose, rendered: BoxPose) -> Result<()> {
    let body = BoxPose::new(
        physical.link_xyz_m,
        physical.orientation_xyzw,
        [0.03, 0.02, 0.024],
    )?;
    let linear = rendered.at.distance(body.at);
    let angular = quaternion_error(rendered.q, body.q);
    if linear > 1e-9 || angular > 1e-8 {
        return Err(format!(
            "pose mismatch at {} ns: {linear} m, {angular} rad",
            physical.time_ns
        )
        .into());
    }
    errors.compared_frames += 1;
    errors.max_link_distance_m = errors.max_link_distance_m.max(linear);
    errors.max_angle_rad = errors.max_angle_rad.max(angular);
    Ok(())
}

fn check_trace(root: &Path, frames: &Frames) -> Result<Value> {
    let mut csv = BufReader::new(File::open(root.join("trace.csv"))?).lines();
    let header = csv.next().ok_or("empty force trace")??;
    let column = |name| {
        header
            .split(',')
            .position(|c| c == name)
            .ok_or_else(|| format!("missing trace column {name}"))
    };
    let tick = column("tick")?;
    let z = column("parcel_z_m")?;
    let reaction = column("receiver_n")?;
    let mut hit = None;
    let mut max_z = 0_f64;
    let mut n = 0;
    let mut frame_count = 0;
    for row in csv {
        let row = row?;
        let fields: Vec<_> = row.split(',').collect();
        let field = |i: usize| fields.get(i).ok_or("short force trace");
        let i = field(tick)?.parse::<u64>()?;
        let force = field(reaction)?.parse::<f64>()?;
        let com_z = field(z)?.parse::<f64>()?;
        n += 1;
        if i != n || !force.is_finite() || !com_z.is_finite() {
            return Err("invalid force or public tick".into());
        }
        if force > 0.2 * 0.2 * 9.81 {
            hit.get_or_insert(i * DT_NS);
        }
        if let Some(frame) = frames.get(&(i * DT_NS)) {
            frame_count += 1;
            max_z = max_z.max((frame.parcel.com().z - com_z).abs());
        }
    }
    if frame_count + 1 != frames.len()
        || frames.first_key_value().unwrap().0 != &0
        || frames.last_key_value().unwrap().0 != &(n * DT_NS)
        || max_z > 1e-9
    {
        return Err("native clock or inertial-center elevation mismatch".into());
    }
    let hit = hit.ok_or("no receiver force above 20% of nominal parcel weight")?;
    let mut errors = None;
    let path = root.join("landing-poses.jsonl");
    if path.exists() {
        let mut e = Errors::default();
        let mut rows = 0;
        for line in BufReader::new(File::open(path)?).lines() {
            let p: Pose = serde_json::from_str(&line?)?;
            if p.time_ns != rows * DT_NS {
                return Err("missing physical pose tick".into());
            }
            if let Some(frame) = frames.get(&p.time_ns) {
                check_pose(&mut e, p, frame.parcel)?;
            }
            rows += 1;
        }
        if rows != n + 1 || e.compared_frames != frames.len() {
            return Err("incomplete physical pose history".into());
        }
        errors = Some(e);
    }
    let (lo, prev) = frames.range(..hit).next_back().ok_or("no incoming frame")?;
    let (hi, loaded) = frames.range(hit..).next().ok_or("no loaded frame")?;
    let end = frames.last_key_value().unwrap().1.parcel;
    Ok(
        json!({"frames":frames.len(),"public_ticks":n,"max_com_z_error_m":max_z,"independent_pose_check":errors,"first_receiver_load_ns":hit,"incoming_frame_ns":lo,"loaded_frame_ns":hi,"incoming_separating_axis_gap_m":prev.parcel.gap(prev.stand),"loaded_frame_separating_axis_gap_m":loaded.parcel.gap(loaded.stand),"end_com_m":end.com().to_array()}),
    )
}

fn compare(a: &Frames, b: &Frames) -> Result<Value> {
    if a.first_key_value().unwrap().0 != b.first_key_value().unwrap().0
        || a.last_key_value().unwrap().0 != b.last_key_value().unwrap().0
    {
        return Err("recordings cover different physical intervals".into());
    }
    let mut shared = 0;
    let (mut peak, mut peak_time, mut peak_angle) = (0_f64, 0, 0_f64);
    let mut end = 0.;
    for (&t, f) in a {
        if let Some(g) = b.get(&t) {
            end = f.parcel.com().distance(g.parcel.com());
            if end > peak {
                peak = end;
                peak_time = t;
            }
            peak_angle = peak_angle.max(quaternion_error(f.parcel.q, g.parcel.q));
            shared += 1;
        }
    }
    Ok(
        json!({"shared_native_frames":shared,"peak_com_delta_m":peak,"peak_com_time_ns":peak_time,"peak_rotation_rad":peak_angle,"end_com_delta_m":end}),
    )
}

#[derive(Deserialize)]
struct ImpactMotion {
    time_s: f64,
    link_origin_m: [f64; 3],
    orientation_xyzw: [f64; 4],
    com_m: [f64; 3],
}
#[derive(Deserialize)]
struct Witness {
    support_anchor_m: [f64; 3],
    lever_m: [f64; 3],
    normal_on_parcel: [f64; 3],
    normal_ns: f64,
}
#[derive(Deserialize)]
struct Strike {
    end_time_ns: u64,
    pre_state: ImpactMotion,
    post_state: ImpactMotion,
    points: Vec<Witness>,
}
#[derive(Deserialize)]
struct ImpactTick {
    tick: u64,
    motion: ImpactMotion,
    first: Option<Strike>,
}
fn read_impact(root: &Path, frames: &Frames) -> Result<Value> {
    const CUT: u64 = 2625;
    let mut expected = CUT;
    let mut errors = Errors::default();
    let mut strike = None;
    let mut max_com = 0f64;
    for line in BufReader::new(File::open(root.join("impact.jsonl"))?).lines() {
        let obs: ImpactTick = serde_json::from_str(&line?)?;
        let ns = obs.tick.checked_mul(DT_NS).ok_or("invalid impact tick")?;
        if obs.tick != expected || (obs.motion.time_s * 1e9 - ns as f64).abs() > 0.001 {
            return Err("nonconsecutive impact trace".into());
        }
        expected += 1;
        if let Some(frame) = frames.get(&ns) {
            let pose = Pose {
                time_ns: ns,
                link_xyz_m: obs.motion.link_origin_m,
                orientation_xyzw: obs.motion.orientation_xyzw,
            };
            check_pose(&mut errors, pose, frame.parcel)?;
            max_com = max_com.max(frame.parcel.com().distance(obs.motion.com_m.into()));
        }
        if let Some(hit) = obs.first {
            if strike.is_some()
                || hit.points.is_empty()
                || hit.end_time_ns <= ns - DT_NS
                || hit.end_time_ns > ns
                || (hit.post_state.time_s * 1e9 - hit.end_time_ns as f64).abs() > 0.001
                || hit.pre_state.time_s >= hit.post_state.time_s
            {
                return Err("invalid first strike in matched recording".into());
            }
            let frame = frames
                .get(&ns)
                .ok_or("first loaded public tick missing from replay")?;
            let before = BoxPose::new(
                hit.pre_state.link_origin_m,
                hit.pre_state.orientation_xyzw,
                [0.03, 0.02, 0.024],
            )?;
            let mut excess = 0f64;
            let mut arm_error = 0f64;
            let mut normal = DVec3::ZERO;
            let mut moment = DVec3::ZERO;
            for p in &hit.points {
                let n = DVec3::from(p.normal_on_parcel);
                let anchor = DVec3::from(p.support_anchor_m);
                let lever = DVec3::from(p.lever_m);
                if !n.is_normalized()
                    || !p.normal_ns.is_finite()
                    || p.normal_ns <= 0.
                    || !anchor.is_finite()
                    || !lever.is_finite()
                {
                    return Err("invalid solver witness".into());
                }
                let local = frame.stand.q.conjugate() * (anchor - frame.stand.at);
                excess = excess.max((local.abs() - frame.stand.half).max_element());
                arm_error = arm_error.max((before.com() + lever).distance(anchor));
                let j = n * p.normal_ns;
                normal += j;
                moment += lever.cross(j);
            }
            strike = Some(
                json!({"end_time_ns":hit.end_time_ns,"sample_time_ns":ns,"points":hit.points.len(),
                "native_incoming_separating_axis_gap_m":before.gap(frame.stand),"max_support_anchor_outside_box_m":excess,
                "max_distance_between_frozen_anchors_m":arm_error,"normal_impulse_ns":normal.to_array(),"normal_angular_impulse_nms":moment.to_array()}),
            );
        }
    }
    let end = (expected - 1) * DT_NS;
    if frames.range(CUT * DT_NS..).count() != errors.compared_frames
        || frames.last_key_value().unwrap().0 != &end
        || max_com > 1e-9
        || !frames.contains_key(&(CUT * DT_NS))
    {
        return Err("unmatched checkpoint, missing frame or COM offset mismatch".into());
    }
    Ok(
        json!({"first":strike.ok_or("no first strike")?, "native_frames":frames.len(),"physical_pose_check":errors,"max_com_error_m":max_com,"cut_time_ns":CUT*DT_NS,"end_time_ns":end}),
    )
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    let result = match args.as_slice() {
        [cmd, lane] if cmd == "course" => {
            let lane = Path::new(lane);
            let dense = lane.join("landing-replay");
            let archive = if dense.is_dir() {
                dense
            } else {
                lane.join("replay")
            };
            check_trace(lane, &read_archive(&archive)?)?
        }
        [cmd, lane] if cmd == "impact" => {
            let lane = Path::new(lane);
            read_impact(lane, &read_archive(&lane.join("replay"))?)?
        }
        [cmd, left, right] if cmd == "compare" => compare(
            &read_archive(Path::new(left))?,
            &read_archive(Path::new(right))?,
        )?,
        _ => {
            return Err(
                "usage: missed_catch_readback course LANE | impact LANE | compare ARCHIVE ARCHIVE"
                    .into(),
            );
        }
    };
    println!("{}", serde_json::to_string_pretty(&result)?);
    Ok(())
}

#[cfg(test)]
#[path = "../../tests/missed_catch/readback.rs"]
mod tests;
