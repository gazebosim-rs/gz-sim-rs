// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_physics_multifidelity::{RigidContactPatch, RigidPatchPoint};

fn state() -> BodyState {
    BodyState {
        position: [0.; 3],
        velocity: [0.; 3],
        orientation: DQuat::IDENTITY.to_array(),
        angular_velocity: [0.; 3],
    }
}

#[test]
fn receiver_point_order_preserves_wrench_and_individual_tangents() {
    let id = BodyId::from_raw;
    let mut probe = Probe {
        parcel: id(2),
        stand: id(7),
        tray: id(9),
        steps: 1,
        early_pgs: None,
        trace: None,
        tray_start_ns: None,
        first: None,
        loads: Loads::default(),
    };
    let mut points = Vec::new();
    let p = RigidPatchPoint {
        lever_a: [0.01, 0., -0.02],
        lever_b: [1., 2., 3.],
        normal_impulse: 0.05,
        tangent_impulse_on_a: Some([0.01, 0., 0.]),
    };
    let mut patch = RigidContactPatch {
        a: id(2),
        b: id(7),
        normal_on_a: [0., 0., 1.],
        points: vec![p],
    };
    probe.accumulate_patch(&patch, &mut points, &mut Vec::new(), false);
    std::mem::swap(&mut patch.a, &mut patch.b);
    patch.normal_on_a = [0., 0., -1.];
    let point = &mut patch.points[0];
    std::mem::swap(&mut point.lever_a, &mut point.lever_b);
    patch.points[0].tangent_impulse_on_a = Some([-0.01, 0., 0.]);
    probe.accumulate_patch(&patch, &mut points, &mut Vec::new(), false);
    assert_eq!(points.len(), 2);
    assert_eq!(
        serde_json::to_value(&points[0]).unwrap(),
        serde_json::to_value(&points[1]).unwrap()
    );
    assert_eq!(probe.loads.stand_normal_ns, DVec3::Z * 0.1);
    assert_eq!(probe.loads.stand_normal_angular_nms, DVec3::NEG_Y * 0.001);
    assert_eq!(points[0].tangent_on_parcel_ns, Some([0.01, 0., 0.]));
    patch.a = id(9);
    probe.accumulate_patch(&patch, &mut points, &mut Vec::new(), false);
    assert_eq!(probe.loads.tray_normal_ns, DVec3::Z * 0.05);
    patch.b = id(4);
    probe.accumulate_patch(&patch, &mut points, &mut Vec::new(), false);
    assert_eq!(points.len(), 2);
    assert_eq!(probe.loads.tray_normal_ns, DVec3::Z * 0.05);
}

#[test]
fn angular_momentum_uses_rotated_inertia_about_the_displaced_center() {
    let q = DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2);
    let m = Motion::new(
        525_000_000,
        BodyState {
            position: [0., 0., 0.5],
            orientation: q.to_array(),
            angular_velocity: [2., 0., 0.],
            ..state()
        },
    );
    assert_eq!(m.time_s, 0.525);
    assert!(distance(m.com_m, [0., 0.0045, 0.5]) < 1e-14);
    assert!(m.spin().distance(DVec3::X * (2. * INERTIA.y)) < 1e-14);
}

#[test]
fn missing_or_truncated_impacts_cannot_claim_a_window_result() -> Result<()> {
    let dir = tempfile::tempdir()?;
    assert!(Study::new(1, &dir.path().join("no-parent")).is_err());
    let mut s = Study::new(1, dir.path())?;
    assert!(s.finish().is_err());
    let m = Motion::new(0, state());
    s.first = Some(Impact {
        end_time_ns: 200_000,
        pre_state: m,
        post_state: m,
        points: Vec::new(),
    });
    s.history.push(m);
    assert!(s.finish().is_err());
    let mut sim = Simulation::new(rig::DT)?;
    let mut reading = rig::Reading {
        pad_z: 0.,
        pad_v: 0.,
        parcel_com: [0.; 3],
        parcel_velocity: [0.; 3],
        pad_gap: 0.,
        clearance: 0.,
        jaw: [0.; 2],
        pad_vertical: [0.; 2],
        receiver_vertical: 0.,
        other_vertical: 0.,
        receiver: 0.,
        obstacle: 0.,
        native: 1,
    };
    for (jaw, deck, other) in [([0.; 2], 0.1, 0.), ([0.; 2], 0., 0.3), ([0.2, 0.], 0., 0.)] {
        (reading.jaw, reading.receiver, reading.other_vertical) = (jaw, deck, other);
        assert!(
            s.after_tick(&mut sim, CUT, dir.path(), &reading, 0., 0.)
                .is_err()
        );
    }
    (reading.jaw, reading.receiver, reading.other_vertical) = ([0.; 2], 0., 0.);
    assert!(
        s.after_tick(&mut sim, CUT, dir.path(), &reading, 0., 0.)
            .is_err()
    );
    Ok(())
}

#[test]
fn malformed_and_blocked_studies_report_the_failure() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let entries = dir.path().join("runs");
    fs::create_dir(&entries)?;
    assert!(execute("not an SDF world", &entries).is_err());
    // A failed branch cannot overwrite or silently append another branch's files.
    assert!(execute("", &entries).is_err());
    let reading = rig::Reading {
        pad_z: 0.,
        pad_v: 0.,
        parcel_com: [0.; 3],
        parcel_velocity: [0.; 3],
        pad_gap: 0.,
        clearance: 0.,
        jaw: [0.; 2],
        pad_vertical: [0.; 2],
        receiver_vertical: 0.,
        other_vertical: 0.,
        receiver: 0.,
        obstacle: 0.,
        native: 1,
    };
    let world = rig::world(0.2, false, 0.003, 0., 0.2875, false)?;
    let load = |xml: &str| {
        load_world_with_sdf_step(
            xml,
            "test.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::MultiFidelity,
        )
    };
    let mut study = Study::new(200, dir.path())?;
    for xml in [
        world.replace("name=\"receiver\"", "name=\"other_receiver\""),
        world.clone(),
    ] {
        let mut sim = load(&xml)?;
        assert!(
            study
                .after_tick(&mut sim, CUT, dir.path(), &reading, 0., 0.)
                .is_err()
        );
    }
    let xml=world.replace("  </world>",r#"<model name="catch_basin"><static>true</static><link name="floor"><collision name="floor"><geometry><box><size>1 1 1</size></box></geometry></collision></link></model></world>"#);
    let mut sim = load(&xml)?;
    sim.add_systems(Schedule::PhysicsStep, || {});
    assert!(
        study
            .after_tick(&mut sim, CUT, dir.path(), &reading, 0., 0.)
            .is_err()
    );
    fs::create_dir(dir.path().join("incoming.json"))?;
    let mut sim = load(&xml)?;
    assert!(
        study
            .after_tick(&mut sim, CUT, dir.path(), &reading, 0., 0.)
            .is_err()
    );
    Ok(())
}
