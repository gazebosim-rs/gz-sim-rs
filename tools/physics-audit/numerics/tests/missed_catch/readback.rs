// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};

struct Scratch(PathBuf);
impl Scratch {
    fn new() -> Scratch {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let path = std::env::temp_dir().join(format!(
            "gz-catch-check-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&path).unwrap();
        Self(path)
    }
    fn write(&self, name: &str, data: impl AsRef<[u8]>) {
        fs::write(self.0.join(name), data).unwrap();
    }
}
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}
fn shape(name: &str, size: [f64; 3], at: [f64; 3]) -> Value {
    json!({"name":name,"shape":{"kind":"box","size":size},"translation":at,"rotation":[0.,0.,0.,1.]})
}
fn scene() -> Value {
    json!({"seconds":0,"nanoseconds":0,"visuals":[shape(PARCEL,[0.03,0.02,0.024],[0.,0.,0.]),shape(STAND,[0.02,0.04,0.01],[0.,0.,-0.017])]})
}
fn frame(s: &Value, n: usize) -> Value {
    json!({"kind":"frame","ordinal":n,"scene":s.to_string()})
}

#[test]
fn box_distance_and_antipodal_rotations() {
    let a = BoxPose::new([0.; 3], [0., 0., 0., 1.], [2.; 3]).unwrap();
    let b = BoxPose {
        at: DVec3::new(0., 0., 2.03),
        ..a
    };
    assert!((a.gap(b) - 0.03).abs() < 1e-14);
    assert_eq!(a.gap(a), -2.);
    assert!(
        (a.gap(BoxPose {
            q: DQuat::from_rotation_z(0.27),
            ..b
        }) - 0.03)
            .abs()
            < 1e-14
    );
    assert_eq!(quaternion_error(a.q, -a.q), 0.);
    assert!((quaternion_error(DQuat::from_rotation_y(1.2), a.q) - 1.2).abs() < 1e-12);
    assert!(BoxPose::new([0.; 3], [0.; 4], [2.; 3]).is_err());
}

#[test]
fn invalid_native_records_are_rejected() -> Result<()> {
    let d = Scratch::new();
    let s = scene();
    let ok_manifest = json!({"complete":true,"frames":1}).to_string();
    d.write("manifest.json", &ok_manifest);
    d.write("frames.jsonl", frame(&s, 1).to_string());
    assert_eq!(read_archive(&d.0)?.len(), 1);
    for (key, val) in [
        ("seconds", json!(u64::MAX)),
        ("nanoseconds", json!(1_000_000_000)),
    ] {
        let mut bad = s.clone();
        bad[key] = val;
        d.write("frames.jsonl", frame(&bad, 1).to_string());
        assert!(read_archive(&d.0).is_err());
    }
    for mutate in [0, 1, 2] {
        let mut bad = s.clone();
        match mutate {
            0 => {
                bad["visuals"][0]["name"] = json!("not-parcel");
            }
            1 => {
                let first = bad["visuals"][0].clone();
                bad["visuals"].as_array_mut().unwrap().push(first);
            }
            _ => {
                bad["visuals"][1]["shape"]["size"] = json!([1., 1., 1.]);
            }
        }
        d.write("frames.jsonl", frame(&bad, 1).to_string());
        assert!(read_archive(&d.0).is_err());
    }
    for row in [
        json!({"kind":"frame"}),
        frame(&s, 2),
        json!({"kind":"footer"}),
    ] {
        d.write("frames.jsonl", row.to_string());
        assert!(read_archive(&d.0).is_err());
    }
    d.write(
        "frames.jsonl",
        format!("{}\n{}", frame(&s, 1), frame(&s, 2)),
    );
    assert!(read_archive(&d.0).is_err());
    d.write("manifest.json", r#"{"complete":false}"#);
    d.write("frames.jsonl", frame(&s, 1).to_string());
    assert!(read_archive(&d.0).is_err());
    Ok(())
}

#[test]
fn missing_landing_observations_and_wrong_orientation_are_detected() -> Result<()> {
    let d = Scratch::new();
    let template = scene();
    let mut final_frame = template.clone();
    final_frame["nanoseconds"] = json!(DT_NS);
    d.write("manifest.json", r#"{"complete":true,"frames":2}"#);
    d.write(
        "frames.jsonl",
        format!("{}\n{}", frame(&template, 1), frame(&final_frame, 2)),
    );
    let frames = read_archive(&d.0)?;
    let header = "tick,parcel_z_m,receiver_n\n";
    d.write("trace.csv", format!("{header}1,0,1"));
    assert_eq!(check_trace(&d.0, &frames)?["frames"], 2);
    for csv in [
        "",
        "unrelated\n",
        "tick,parcel_z_m,receiver_n\n1",
        "tick,parcel_z_m,receiver_n\n2,0,1",
        "tick,parcel_z_m,receiver_n\n1,NaN,1",
        "tick,parcel_z_m,receiver_n\n1,.2,1",
        "tick,parcel_z_m,receiver_n\n1,0,0",
    ] {
        d.write("trace.csv", csv);
        assert!(check_trace(&d.0, &frames).is_err());
    }
    d.write("trace.csv", format!("{header}1,0,1"));
    let p = |t, q: [f64; 4]| json!({"time_ns":t,"link_xyz_m":[0.,0.,0.],"orientation_xyzw":q});
    let id = [0., 0., 0., 1.];
    for txt in [
        p(DT_NS, id).to_string(),
        p(0, id).to_string(),
        format!(
            "{}\n{}",
            p(0, id),
            p(DT_NS, DQuat::from_rotation_y(0.1).to_array())
        ),
    ] {
        d.write("landing-poses.jsonl", txt);
        assert!(check_trace(&d.0, &frames).is_err());
    }
    d.write(
        "landing-poses.jsonl",
        format!("{}\n{}", p(0, id), p(DT_NS, id)),
    );
    assert_eq!(
        check_trace(&d.0, &frames)?["independent_pose_check"]["compared_frames"],
        2
    );
    let mut mismatched = frames.clone();
    mismatched.remove(&0);
    assert!(compare(&frames, &mismatched).is_err());
    Ok(())
}

#[test]
fn strike_witnesses_must_belong_to_their_native_interval() -> Result<()> {
    let d = Scratch::new();
    let shape = BoxPose::new([0.; 3], [0., 0., 0., 1.], [0.03, 0.02, 0.024])?;
    let base = Frame {
        parcel: shape,
        stand: shape,
    };
    let (cut, end) = (2625 * DT_NS, 2626 * DT_NS);
    let f = BTreeMap::from([(cut, base), (end, base)]);
    let motion = |ns: u64| json!({"time_s":ns as f64*1e-9,"link_origin_m":[0.,0.,0.],"orientation_xyzw":[0.,0.,0.,1.],"com_m":[0.0045,0.,0.]});
    let point = json!({"normal_on_parcel":[0.,0.,1.],"support_anchor_m":[0.,0.,0.],"lever_m":[0.,0.,0.],"normal_ns":0.2});
    let strike = json!({"end_time_ns":end,"pre_state":motion(cut),"post_state":motion(end),"points":[point]});
    let rows = |hit: Value| {
        format!(
            "{}\n{}",
            json!({"tick":2625,"motion":motion(cut),"first":null}),
            json!({"tick":2626,"motion":motion(end),"first":hit})
        )
    };
    d.write("impact.jsonl", rows(strike.clone()));
    assert_eq!(
        read_impact(&d.0, &f)?["physical_pose_check"]["compared_frames"],
        2
    );
    for (k, v) in [
        ("points", json!([])),
        ("end_time_ns", json!(end + 1)),
        ("first", Value::Null),
        (
            "points",
            json!([{"normal_on_parcel":[0.,0.,0.],"support_anchor_m":[0.,0.,0.],"lever_m":[0.,0.,0.],"normal_ns":0.2}]),
        ),
    ] {
        let mut h = strike.clone();
        if k == "first" {
            h = v;
        } else {
            h[k] = v;
        }
        d.write("impact.jsonl", rows(h));
        assert!(read_impact(&d.0, &f).is_err());
    }
    d.write(
        "impact.jsonl",
        rows(strike.clone()).replace("\"tick\":2625", "\"tick\":2624"),
    );
    assert!(read_impact(&d.0, &f).is_err());
    d.write("impact.jsonl", rows(strike.clone()));
    let mut bad = f.clone();
    bad.remove(&end);
    assert!(read_impact(&d.0, &bad).is_err());
    let mut bad = f.clone();
    bad.remove(&cut);
    assert!(read_impact(&d.0, &bad).is_err());
    Ok(())
}
