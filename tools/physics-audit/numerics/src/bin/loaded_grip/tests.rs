// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const SOURCE: &str =
    include_str!("../../../../../../examples/worlds/local_offset_gripper_carry.sdf");

#[test]
fn reference_reads_actual_material_gravity_mass_and_finger_area() -> Result<()> {
    // The offset source has a real torque arm. Only the centered edition admits this reference.
    assert!(model::from_sdf(SOURCE).is_err());
    let xml = SOURCE.replace("0.0045 0 0 0 0 0", "0 0 0 0 0 0");
    let m = model::from_sdf(&xml)?;
    assert_eq!((m.mass, m.gravity, m.mu, m.dt), (0.2, 9.81, 0.5, 0.0002));
    assert!(close(m.moving_mass, 0.76));
    assert!(close(m.area, 0.02 * 0.024));
    for (s, replacement) in [
        (
            "<gravity>0 0 -9.81</gravity>",
            "<gravity>0 0 -9.81</gravity><gravity>0 0 -9.81</gravity>",
        ),
        ("<gravity>0 0 -9.81</gravity>", "<gravity>0 -9.81</gravity>"),
        ("0 0 -9.81", "1 0 -9.81"),
        ("0 0 -9.81", "0 0 NaN"),
        ("0 0 -9.81", ""),
        ("0 0 -9.81", "0 0 invalid"),
        ("<mu2>0.5</mu2>", "<mu2>0.4</mu2>"),
        ("0.03 0.02 0.024", "0.03 0.04 0.024"),
        ("0.03 0.02 0.024", "0.03 0.02 -0.024"),
        ("<mass>0.08</mass>", "<mass>0</mass>"),
        ("name=\"right\"", "name=\"other\""),
    ] {
        assert!(
            model::from_sdf(&xml.replace(s, replacement)).is_err(),
            "{s} -> {replacement}"
        );
    }
    Ok(())
}

#[test]
fn impulse_and_motion_have_independent_mass_balance() -> Result<()> {
    let m = Model {
        mass: 0.2,
        moving_mass: 0.76,
        mu: 0.5,
        area: 0.00048,
        gravity: 10.,
        dt: 0.001,
    };
    let row = Row {
        normal_n: [2.41; 2],
        vertical_n: [1.2; 2],
        ..Default::default()
    };
    let rows = [
        row.clone(),
        Row {
            pad_vz_m_s: 0.002,
            parcel_vz_m_s: 0.002,
            ..row.clone()
        },
    ];
    let w = force_window(&m, &rows, 0, 1)?;
    assert!(close(w.required_vertical_force_n, 2.4));
    assert!(close(w.friction_capacity_n, 2.41));
    assert!(close(w.vertical_momentum_residual_ns, 0.));
    for end in [
        Row {
            receiver_n: 1.,
            ..row.clone()
        },
        Row {
            parcel_vz_m_s: 0.1,
            ..row.clone()
        },
        Row {
            normal_n: [0.1; 2],
            ..rows[1].clone()
        },
    ] {
        assert!(force_window(&m, &[row.clone(), end], 0, 1).is_err());
    }
    Ok(())
}

#[test]
fn slip_onset_needs_five_consecutive_samples() {
    let mut rows: Vec<_> = (30..40)
        .map(|tick| Row {
            tick,
            ..Default::default()
        })
        .collect();
    rows[3].normal_n = [0.1, 0.1];
    let unloaded = |r: &Row| r.normal_n[0] == 0.;
    assert_eq!(first_five(&rows[..8], unloaded), None);
    assert_eq!(first_five(&rows, unloaded), Some(34));
}
