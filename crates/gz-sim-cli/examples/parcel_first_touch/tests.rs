// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const XML: &str = r#"<sdf version="1.12"><world name="default"><gravity>0 0 -9.81</gravity>
<model name="parcel"><link name="body">
<inertial><pose>0.0045 0 0 0 0 0</pose><mass>0.2</mass><inertia><ixx>0.00001627</ixx><iyy>0.00002055</iyy><izz>0.00001762</izz></inertia></inertial>
<collision name="box"><geometry><box><size>0.03 0.02 0.024</size></box></geometry></collision>
</link></model><model name="receiver"><static>true</static><link name="deck"><pose>0 0 0.25 0 0 0</pose>
<collision name="box"><geometry><box><size>0.06 0.06 0.01</size></box></geometry></collision></link></model></world></sdf>"#;

fn falling(f: &Fixture, q: DQuat, gap: f64) -> Incoming {
    let radius = Cuboid { q, ..f.parcel }.radius(DVec3::Z);
    let com = f.deck.center + DVec3::Z * (f.deck.half.z + radius + gap) + q * f.offset;
    Incoming {
        time_s: 0.4,
        link_origin_m: (com - q * f.offset).into(),
        com_m: com.into(),
        orientation_xyzw: q.to_array(),
        velocity_m_s: [0., 0., -1.],
        omega_rad_s: [0.; 3],
    }
}

#[test]
fn single_corner_and_flat_face_agree_with_ballistic_crossing() -> Result<()> {
    let f = fixture(XML)?;
    for q in [
        DQuat::IDENTITY,
        DQuat::from_rotation_x(0.12) * DQuat::from_rotation_y(0.19),
    ] {
        let gap = 0.0009;
        let s = falling(&f, q, gap);
        let report = evaluate(&f, &s)?;
        let t = report["free_flight_s"].as_f64().unwrap();
        assert!((t + 0.5 * 9.81 * t * t - gap).abs() < 1e-13);
        if q == DQuat::IDENTITY {
            assert!(report["frictionless_single_point_impulse_ns"].is_null());
            assert!(report["witness_radius_m"].as_f64().unwrap() > 0.01);
        } else {
            let j = report["frictionless_single_point_impulse_ns"]
                .as_f64()
                .unwrap();
            assert!(j > 0. && j < f.mass * (1. + 9.81 * t));
            let point = DVec3::from(serde_json::from_value::<[f64; 3]>(
                report["contact_center_m"].clone(),
            )?);
            let lever = point
                - DVec3::from(serde_json::from_value::<[f64; 3]>(
                    report["center_of_mass_m"].clone(),
                )?);
            let impulse = j * DVec3::Z;
            let after = DVec3::Z * (-1. - 9.81 * t)
                + impulse / f.mass
                + (q * ((q.conjugate() * lever.cross(impulse)) / f.inertia)).cross(lever);
            assert!(after.z.abs() < 1e-10);
        }
    }
    Ok(())
}

#[test]
fn finite_receiver_and_spinning_offset_box_in_world_coordinates() -> Result<()> {
    let f = fixture(XML)?;
    let mut s = falling(&f, DQuat::from_rotation_y(0.15), 0.001);
    s.omega_rad_s = [15., 2., 0.5];
    let r = evaluate(&f, &s)?;
    assert!(r["free_flight_s"].as_f64().unwrap() < 0.0011);
    assert!(r["refinement_time_difference_s"].as_f64().unwrap() < 1e-10);
    s.com_m[0] += 1.;
    s.link_origin_m[0] += 1.;
    assert!(evaluate(&f, &s).is_err());
    let intersect = falling(&f, DQuat::IDENTITY, -0.0001);
    assert!(evaluate(&f, &intersect).is_err());
    Ok(())
}

#[test]
fn reject_unusable_geometry_and_states() -> Result<()> {
    let f = fixture(XML)?;
    for (k, v) in [
        ("receiver", "other"),
        ("true", "false"),
        ("name=\"deck\"", "name=\"deck\"/><link name=\"extra\""),
        (
            "<collision name=\"box\">",
            "<collision name=\"body2\"><geometry><sphere><radius>0.1</radius></sphere></geometry></collision><collision name=\"box\">",
        ),
        (
            "<box><size>0.06 0.06 0.01</size></box>",
            "<sphere><radius>0.1</radius></sphere>",
        ),
        (
            "<ixx>0.00001627</ixx>",
            "<ixx>0.00001627</ixx><ixy>0.000001</ixy>",
        ),
        ("0.0045 0 0 0 0 0", "0.0045 0 0 0 0 0.1"),
    ] {
        assert!(fixture(&XML.replace(k, v)).is_err(), "{k}");
    }
    assert!(fixture("<x").is_err());
    assert!(
        fixture("<sdf version='1.12'><model name='standalone'><link name='body'/></model></sdf>")
            .is_err()
    );
    for bad in 0..8 {
        let mut s = falling(&f, DQuat::IDENTITY, 0.0005);
        match bad {
            0 => s.time_s = f64::NAN,
            1 => s.orientation_xyzw[0] = f64::INFINITY,
            2 => s.orientation_xyzw = [2.; 4],
            3 => s.com_m[0] = f64::NAN,
            4 => s.velocity_m_s[0] = f64::NAN,
            5 => s.omega_rad_s[0] = f64::NAN,
            6 => s.link_origin_m[0] += 0.001,
            _ => s.link_origin_m[0] = f64::NAN,
        }
        assert!(Flight::new(&f, &s).is_err());
    }
    Ok(())
}

#[test]
fn rotated_edge_separation_is_symmetric() {
    let a = Cuboid {
        center: DVec3::ZERO,
        q: DQuat::from_rotation_x(0.63),
        half: DVec3::new(0.28, 0.01, 0.015),
    };
    let b = Cuboid {
        center: DVec3::new(0.01, 0.1, 0.12),
        q: DQuat::from_rotation_z(0.9) * DQuat::from_rotation_y(-0.3),
        ..a
    };
    let (gap, normal) = a.separation(b);
    let (back, other) = b.separation(a);
    assert!(gap > 0. && (gap - back).abs() < 1e-14 && normal.dot(other) < -0.9999999);
}

#[test]
fn edge_impulse_stops_both_witnesses_and_conserves_angular_momentum() -> Result<()> {
    let f = fixture(XML)?;
    let q = DQuat::from_rotation_y(0.2);
    let s = falling(&f, q, 0.0005);
    let report = evaluate(&f, &s)?;
    let edge = &report["near_edge"];
    let endpoints: [DVec3; 2] =
        serde_json::from_value::<[[f64; 3]; 2]>(edge["endpoints_m"].clone())?.map(DVec3::from);
    let center = DVec3::from(serde_json::from_value::<[f64; 3]>(
        report["center_of_mass_m"].clone(),
    )?);
    let t = report["free_flight_s"].as_f64().unwrap();
    let j = edge["frictionless_total_normal_impulse_ns"]
        .as_f64()
        .unwrap();
    let spin_impulse = DVec3::from(serde_json::from_value::<[f64; 3]>(
        edge["frictionless_angular_impulse_nms"].clone(),
    )?);
    let v = DVec3::from(s.velocity_m_s) + f.gravity * t + j / f.mass * DVec3::Z;
    let w = q * ((q.conjugate() * spin_impulse) / f.inertia);
    for p in endpoints {
        assert!((v + w.cross(p - center)).z.abs() < 1e-10);
    }
    let sticking = &edge["fully_sticking"];
    let read =
        |key: &str| serde_json::from_value::<[f64; 3]>(sticking[key].clone()).map(DVec3::from);
    let post = read("post_velocity_m_s")?;
    let spin = read("post_spin_rad_s")?;
    let pair = serde_json::from_value::<[[f64; 3]; 2]>(sticking["endpoint_impulses_ns"].clone())?
        .map(DVec3::from);
    for p in endpoints {
        assert!((post + spin.cross(p - center)).length() < 1e-10);
    }
    assert!(sticking["sufficient_friction_for_split"].as_f64().unwrap() > 0.);
    assert!(
        (pair[0] + pair[1] - f.mass * (post - DVec3::from(s.velocity_m_s) - f.gravity * t))
            .length()
            < 1e-12
    );
    let torque = (endpoints[0] - center).cross(pair[0]) + (endpoints[1] - center).cross(pair[1]);
    assert!((torque - q * (f.inertia * (q.conjugate() * spin))).length() < 1e-12);
    let mut s = s;
    s.velocity_m_s = [0., 0., 1.];
    let flight = Flight::new(&f, &s)?;
    assert!(edge_impact(&flight, t, q, DVec3::Z, flight.shape(t, q)).is_none());
    Ok(())
}
