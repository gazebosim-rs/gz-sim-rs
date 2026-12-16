// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent rigid box and Coulomb checks for fixed terrain.
use gz_physics::{BodyId, BodySpec, DynamicBackend, PhysicsError, RotationSpec, Shape};
use gz_physics_multifidelity::{
    IsotropicFriction, MaterialLinkMotion, MultiFidelityBackend as World,
};
use std::time::Duration;

const DT: Duration = Duration::from_millis(1);
const G: f64 = 9.81;
type Result<T = ()> = std::result::Result<T, PhysicsError>;

fn block(position: [f64; 3], mass: Option<f64>) -> BodySpec {
    BodySpec {
        position,
        mass,
        velocity: [0.; 3],
        shape: Shape::Box {
            half_extents: if mass.is_some() {
                [0.1, 0.08, 0.02]
            } else {
                [1., 1., 0.02]
            },
        },
    }
}
fn add(w: &mut World, b: BodySpec, rotation: RotationSpec, mu: f64) -> Result<BodyId> {
    w.spawn_material_link(
        b,
        rotation,
        None,
        MaterialLinkMotion::Ordinary,
        IsotropicFriction::new(mu)?,
    )
}
fn pair(mu: f64, angle: f64, speed: f64, gap: f64) -> Result<(World, BodyId, BodyId)> {
    let mut w = World::new([0., 0., -G])?;
    w.set_static_contact_frequency_hz(240.)?;
    w.set_contact_linear_slop(0.0001)?;
    let r = RotationSpec {
        orientation: [0., (angle / 2.).sin(), 0., (angle / 2.).cos()],
        ..Default::default()
    };
    let (s, c) = angle.sin_cos();
    let ground = add(&mut w, block([-0.02 * s, 0., -0.02 * c], None), r, mu)?;
    let mut b = block([(0.02 + gap) * s, 0., (0.02 + gap) * c], Some(2.));
    b.velocity = [speed * c, 0., -speed * s];
    let foot = add(&mut w, b, r, 0.9)?;
    w.refine_terrain_landings(&[foot], &[ground], 4)?;
    Ok((w, foot, ground))
}

#[test]
fn rotated_face_separation_and_relative_velocity_use_world_witnesses() -> Result {
    let (mut w, f, g) = pair(0.18, 0.3, 0.7, 0.003)?;
    assert!(w.terrain_contact(f, g, 0.002)?.is_none());
    let p = w.terrain_contact(f, g, 0.004)?.unwrap();
    let (s, c) = 0.3_f64.sin_cos();
    assert!((p.gap_m - 0.003).abs() < 1e-12);
    assert!(p.normal_speed_m_s.abs() < 1e-12);
    assert_eq!(p.friction, 0.18);
    for (i, n) in [s, 0., c].into_iter().enumerate() {
        assert!((p.normal[i] - n).abs() < 1e-12);
        assert!((p.foot_point_m[i] - p.support_point_m[i] - p.gap_m * n).abs() < 1e-12);
        assert!((p.slip_m_s[i] - [0.7 * c, 0., -0.7 * s][i]).abs() < 1e-12);
    }
    w.step(DT)?;
    assert_eq!(w.last_landing_substeps(), 1);
    Ok(())
}

#[test]
fn coulomb_slide_and_static_grip_match_force_balance_on_a_slope() -> Result {
    for (angle, mu, u) in [(0., 0.18, 1.), (0.12, 0.18, 0.8), (0.12, 0.8, 0.)] {
        let (mut w, f, g) = pair(mu, angle, u, 0.)?;
        let (s, c) = angle.sin_cos();
        let mut normal = 0.;
        for _ in 0..200 {
            w.step(DT)?;
            let r = w.normal_reaction_on(f, g)?.unwrap();
            assert_eq!(w.upward_fixed_impulse(f)?, r.impulse[2]);
            normal += s * r.impulse[0] + c * r.impulse[2];
        }
        let b = w.state(f).unwrap();
        let t = 0.2;
        let a = if u == 0. { 0. } else { G * (s - mu * c) };
        let v = c * b.velocity[0] - s * b.velocity[2];
        let x = c * b.position[0] - s * b.position[2];
        let errors = [
            normal - 2. * G * c * t,
            v - (u + a * t),
            x - (u * t + 0.5 * a * t * t),
        ];
        eprintln!("angle={angle} mu={mu} u={u} impulse, velocity, position residuals {errors:?}");
        assert!(errors[0].abs() < 2e-6);
        assert!(errors[1].abs() < 2e-6);
        assert!(errors[2].abs() < 5e-5);
        assert!(w.terrain_contact(f, g, 0.01)?.unwrap().gap_m.abs() < 0.0002);
    }
    Ok(())
}

#[test]
fn a_foot_spanning_two_decks_reads_the_integrated_public_reaction() -> Result {
    let mut w = World::new([0., 0., -G])?;
    let mut foot = block([0., 0., 0.02], Some(2.));
    foot.velocity[2] = -0.1;
    let a = add(
        &mut w,
        block([-1., 0., -0.02], None),
        Default::default(),
        0.,
    )?;
    let f = add(&mut w, foot, Default::default(), 0.)?;
    let b = add(&mut w, block([1., 0., -0.02], None), Default::default(), 0.)?;
    w.refine_terrain_landings(&[f], &[b, a], 4)?;
    w.step(DT)?;
    assert_eq!(w.last_landing_substeps(), 4);
    let left = w.normal_reaction_on(f, a)?.unwrap().impulse[2];
    let right = w.normal_reaction_on(f, b)?.unwrap().impulse[2];
    assert!(left > 0. && right > 0.);
    let measured = w.upward_fixed_impulse(f)?;
    assert_eq!(measured, left + right);
    let predicted = 2. * (w.state(f).unwrap().velocity[2] + 0.1 + G * DT.as_secs_f64());
    assert!((measured - predicted).abs() < 1e-9);
    assert_eq!(w.upward_fixed_impulse(a)?, 0.);
    w.reset()?;
    assert_eq!(w.upward_fixed_impulse(f)?, 0.);
    assert!(w.remove(f));
    assert!(w.upward_fixed_impulse(f).is_err());
    Ok(())
}

#[test]
fn recording_started_under_load_attributes_friction_to_each_deck() -> Result {
    let mut w = World::new([0., 0., -G])?;
    let deck = |w: &mut World, x, mu| add(w, block([x, 0., -0.02], None), Default::default(), mu);
    let left = deck(&mut w, -1., 0.05)?;
    let right = deck(&mut w, 1., 0.8)?;
    let mut body = block([0., 0., 0.02], Some(2.));
    body.velocity = [0., 1., -0.1];
    let foot = add(&mut w, body, Default::default(), 0.6)?;
    w.refine_terrain_landings(&[foot], &[right, left], 4)?;
    w.step(DT)?;
    w.set_record_foot_reactions(true)?;
    let before = w.state(foot).unwrap().velocity;
    w.step(DT)?;
    let after = w.state(foot).unwrap().velocity;
    let rows = w.foot_reactions().unwrap();
    assert_eq!([rows[0].support, rows[1].support], [right, left]);
    for row in rows {
        let normal = w.normal_reaction_on(foot, row.support)?.unwrap().impulse;
        assert!((row.normal_ns[2] - normal[2]).abs() < 1e-12);
        assert!(row.normal_ns[2] > 0. && row.friction_ns[1] < 0.);
    }
    for k in 0..3 {
        let delivered: f64 = rows.iter().map(|r| r.normal_ns[k] + r.friction_ns[k]).sum();
        let gravity = if k == 2 { -G * DT.as_secs_f64() } else { 0. };
        assert!((delivered - 2. * (after[k] - before[k] - gravity)).abs() < 1e-9);
    }
    Ok(())
}

#[test]
fn a_ceiling_strike_and_a_dynamic_support_are_excluded_from_fixed_ground_load() -> Result {
    let mut w = World::new([0.; 3])?;
    let ceiling = add(&mut w, block([0., 0., 0.04], None), Default::default(), 0.)?;
    let foot = add(&mut w, block([0.; 3], Some(2.)), Default::default(), 0.)?;
    let mut moving = block([0., 0., -0.04], Some(3.));
    moving.velocity[2] = 0.5;
    let lift = add(&mut w, moving, Default::default(), 0.)?;
    w.step(DT)?;
    assert!(w.normal_reaction_on(foot, lift)?.unwrap().impulse[2] > 0.);
    assert!(w.normal_reaction_on(foot, ceiling)?.unwrap().impulse[2] < 0.);
    assert_eq!(w.upward_fixed_impulse(foot)?, 0.);
    Ok(())
}

#[test]
fn edge_and_spin_select_one_coupled_grid_and_preserve_held_force() -> Result {
    let (mut w, f, g) = pair(0.8, 0., 0., 0.0003)?;
    let far = add(
        &mut w,
        block([3., 0., -0.02], None),
        Default::default(),
        0.4,
    )?;
    w.refine_terrain_landings(&[f], &[far, g], 4)?;
    let mut b = w.state(f).unwrap();
    b.position[0] = 1.2;
    b.angular_velocity[1] = -2.5;
    w.set_body_state(f, b)?;
    w.step(DT)?;
    assert_eq!(w.last_landing_substeps(), 1);
    b.position[0] = 1.02;
    w.set_body_state(f, b)?;
    w.add_world_wrench(f, [4., 0., 0.], [0.; 3])?;
    w.step(DT)?;
    assert_eq!(w.last_landing_substeps(), 4);
    let end = w.state(f).unwrap();
    assert!((end.velocity[0] - 0.002).abs() < 1e-10);
    w.reset()?;
    assert_eq!(w.last_landing_substeps(), 0);
    w.step(DT)?;
    assert_eq!(w.last_landing_substeps(), 1);
    assert!(w.remove(far));
    w.step(DT)?;
    assert_eq!(w.last_landing_substeps(), 0);
    Ok(())
}

#[test]
fn invalid_settings_and_replacement_leave_the_valid_policy_intact() -> Result {
    let (mut w, f, g) = pair(0.8, 0., 0., 0.)?;
    for hz in [f64::NAN, -10., 0., f64::INFINITY, 1e-200, 1e-145, 1e200] {
        assert!(w.set_static_contact_frequency_hz(hz).is_err());
    }
    for distance in [f64::NAN, -0.01, f64::INFINITY] {
        assert!(w.terrain_contact(f, g, distance).is_err());
    }
    for invalid in [&[][..], &[g, g], &[f], &[g, f]] {
        assert!(w.refine_terrain_landings(&[f], invalid, 4).is_err());
    }
    assert!(w.refine_terrain_landings(&[g], &[g], 4).is_err());
    assert!(w.refine_terrain_landings(&[f, f], &[g], 4).is_err());
    assert!(w.refine_terrain_landings(&[f], &[g], 65).is_err());
    w.step(DT)?;
    assert_eq!(w.last_landing_substeps(), 4);
    w.step(DT)?;
    assert_eq!(w.last_landing_substeps(), 1);
    Ok(())
}

#[test]
fn known_torque_and_braking_are_included_in_approach() -> Result {
    let (mut w, f, g) = pair(0.8, 0., 0., 0.00015)?;
    w.add_world_wrench(f, [0.; 3], [0., 25., 0.])?;
    w.step(DT)?;
    assert_eq!(w.last_landing_substeps(), 4);
    assert!(w.normal_reaction_on(f, g)?.unwrap().magnitude > 0.);
    w.reset()?;
    let mut state = w.state(f).unwrap();
    state.velocity[2] = -0.25;
    w.set_body_state(f, state)?;
    w.add_world_wrench(f, [0., 0., 550.], [0.; 3])?;
    w.step(DT)?;
    assert_eq!(w.last_landing_substeps(), 4);
    Ok(())
}

#[test]
fn edge_overlap_uses_deepest_clipped_witness_and_strict_query_range() -> Result {
    let (w, f, g) = pair(0.8, 0., 0., 1e-9)?;
    assert!(w.terrain_contact(f, g, 0.)?.is_none());
    let mut w = World::new([0., 0., -G])?;
    // Replay of the shallow left edge at 6.650 s on the raised step.
    let mut b = block(
        [
            0.20309796645072542,
            0.07776834023504235,
            0.05670452110064296,
        ],
        Some(2.),
    );
    b.shape = Shape::Box {
        half_extents: [0.1275, 0.058, 0.05],
    };
    let rot = RotationSpec {
        orientation: [
            -0.00023987002294923593,
            -0.019934883667624418,
            0.02152593295432402,
            0.9995694958760603,
        ],
        ..Default::default()
    };
    let foot = add(&mut w, b, rot, 0.5)?;
    let mut tile = block([0.255, 0., -0.015], None);
    tile.shape = Shape::Box {
        half_extents: [0.095, 1., 0.02],
    };
    let ground = add(&mut w, tile, Default::default(), 0.8)?;
    let hit = w.terrain_contact(foot, ground, 0.)?.unwrap();
    // Minimum translation from independent projections onto all 15 axes.
    assert!(
        (hit.gap_m + 0.00007730484939817706).abs() < 1e-12,
        "{hit:?}"
    );
    for i in 0..3 {
        assert!(
            (hit.foot_point_m[i] - hit.support_point_m[i] - hit.gap_m * hit.normal[i]).abs()
                < 1e-12
        );
    }
    Ok(())
}

#[test]
fn terrain_height_at_resolves_tilted_deck_above_a_plane_and_ignores_robot_links() -> Result {
    let mut world = World::new([0., 0., -G])?;
    world.spawn_static_plane(gz_physics::PlaneSpec {
        position: [0., 0., -0.75],
        orientation: [0., 0., 0., 1.],
        size: [10.; 2],
    })?;
    let pitch = 0.2_f64;
    let deck = block([0., 0., 0.3], None);
    let orientation = RotationSpec {
        orientation: [0., (pitch / 2.).sin(), 0., (pitch / 2.).cos()],
        ..RotationSpec::default()
    };
    let support = world.spawn_link(deck, orientation, None)?;
    world.spawn_link(
        block([0., 0., 1.5], Some(1.)),
        RotationSpec::default(),
        None,
    )?;
    world.spawn_kinematic_link(block([0., 0., 2.], None), RotationSpec::default(), None)?;
    // The upper tilted face has normal (sin(pitch), 0, cos(pitch)).
    let expected_height = |x: f64| 0.3 + 0.02 / pitch.cos() - x * pitch.tan();
    for x in [-0.6, 0., 0.6] {
        let height = world.terrain_height_at(x, 0., 3., 4.)?.unwrap();
        assert!((height - expected_height(x)).abs() < 1e-12);
    }
    assert_eq!(world.terrain_height_at(1.5, 0., 3., 3.75)?, Some(-0.75));
    assert_eq!(world.terrain_height_at(1.5, 0., 3., 3.74)?, None);
    assert_eq!(world.terrain_height_at(0., 0., 0.3, 4.)?, Some(0.3));

    // Query immediately following a fixed body pose edit and then after reset.
    let mut state = world.state(support).unwrap();
    state.position[0] = 5.;
    world.set_body_state(support, state)?;
    assert_eq!(world.terrain_height_at(0., 0., 3., 4.)?, Some(-0.75));
    assert!(
        (world.terrain_height_at(5., 0., 3., 4.)?.unwrap() - expected_height(0.)).abs() < 1e-12
    );
    world.reset()?;
    assert!(
        (world.terrain_height_at(0., 0., 3., 4.)?.unwrap() - expected_height(0.)).abs() < 1e-12
    );
    assert!(world.remove(support));
    assert_eq!(world.terrain_height_at(0., 0., 3., 4.)?, Some(-0.75));
    Ok(())
}

#[test]
fn terrain_height_at_validates_the_entire_finite_segment() -> Result {
    let world = World::new([0.; 3])?;
    for [x, y, z, range] in [
        [f64::NAN, 0., 0., 1.],
        [0., f64::INFINITY, 0., 1.],
        [0., 0., f64::NEG_INFINITY, 1.],
        [0., 0., 1., f64::NAN],
        [0., 0., 1., 0.],
        [0., 0., 1., -1.],
        [0., 0., -f64::MAX, f64::MAX],
    ] {
        assert_eq!(
            world.terrain_height_at(x, y, z, range),
            Err(PhysicsError::InvalidValue)
        );
    }
    assert_eq!(world.terrain_height_at(0., 0., -1., 0.001)?, None);
    Ok(())
}

#[test]
fn plane_policy_reports_the_loaded_foot_and_replacement_clears_the_receipt() -> Result {
    let mut w = World::new([0., 0., -G])?;
    let ground = w.spawn_static_plane(gz_physics::PlaneSpec {
        position: [0.; 3],
        orientation: [0., 0., 0., 1.],
        size: [5.; 2],
    })?;
    let airborne = w.spawn_link(block([0.3, 0., 1.], Some(1.)), Default::default(), None)?;
    let mut sole = block([0., 0., 0.0201], Some(2.));
    sole.velocity = [0.6, -0.2, -0.7];
    let foot = w.spawn_link(sole, Default::default(), None)?;
    w.refine_foot_landings(&[airborne, foot], ground, 4)?;
    w.set_record_foot_reactions(true)?;
    w.step(DT)?;
    let rows = w.foot_reactions().unwrap();
    assert_eq!(rows.len(), 2);
    assert_eq!((rows[0].foot, rows[0].support), (airborne, ground));
    assert_eq!(rows[0].normal_ns, [0.; 3]);
    assert_eq!(rows[0].friction_ns, [0.; 3]);
    assert_eq!((rows[1].foot, rows[1].support), (foot, ground));
    assert!(rows[1].normal_ns[2] > 0.);
    assert!(rows[1].friction_ns[0] < 0. && rows[1].friction_ns[1] > 0.);
    w.refine_foot_landings(&[foot], ground, 8)?;
    assert!(w.foot_reactions().is_none());
    Ok(())
}

#[test]
fn recorded_ground_impulses_balance_diagonal_motion_over_native_substeps_and_reset() -> Result {
    let angle = 0.2_f64;
    let (mut world, foot, deck) = pair(0.35, angle, 1.2, 0.0002)?;
    let remote = add(
        &mut world,
        block([3., 0., -0.02], None),
        Default::default(),
        0.5,
    )?;
    world.refine_terrain_landings(&[foot], &[deck, remote], 4)?;
    assert!(world.foot_reactions().is_none());
    world.set_record_foot_reactions(true)?;
    let mut s = world.state(foot).unwrap();
    s.velocity[1] = -0.65;
    s.velocity[2] -= 0.6;
    world.set_body_state(foot, s)?;
    let mut saw = [false; 2];
    let mut delivered = false;
    for _ in 0..60 {
        let before = world.state(foot).unwrap().velocity;
        world.step(DT)?;
        let after = world.state(foot).unwrap().velocity;
        let rows = world.foot_reactions().unwrap();
        assert_eq!(rows.len(), 2);
        assert_eq!((rows[0].foot, rows[0].support), (foot, deck));
        assert_eq!((rows[1].foot, rows[1].support), (foot, remote));
        assert_eq!(rows[1].normal_ns, [0.; 3]);
        assert_eq!(rows[1].friction_ns, [0.; 3]);
        let r = rows[0];
        let n = [angle.sin(), 0., angle.cos()];
        let dot = |v: [f64; 3]| (0..3).map(|k| v[k] * n[k]).sum::<f64>();
        let magnitude = dot(r.normal_ns);
        assert!(dot(r.friction_ns).abs() < 1e-10);
        for k in 0..3 {
            assert!((r.normal_ns[k] - magnitude * n[k]).abs() < 1e-8);
            let gravity = if k == 2 { -G * DT.as_secs_f64() } else { 0. };
            let motion = 2. * (after[k] - before[k] - gravity);
            assert!(
                (r.normal_ns[k] + r.friction_ns[k] - motion).abs() < 1e-8,
                "axis {k} expected {motion}, observed {r:?}"
            );
        }
        delivered |= r.friction_ns[0] < -0.1 && r.friction_ns[1] > 0.05;
        saw[usize::from(world.last_landing_substeps() == 4)] = true;
    }
    assert!(delivered && saw == [true, true]);
    let last = world.foot_reactions().unwrap().to_vec();
    world.step(Duration::ZERO)?;
    world.set_record_foot_reactions(true)?;
    assert_eq!(world.foot_reactions(), Some(last.as_slice()));
    world.reset()?;
    assert!(
        world
            .foot_reactions()
            .unwrap()
            .iter()
            .all(|r| r.normal_ns == [0.; 3] && r.friction_ns == [0.; 3])
    );
    world.set_record_foot_reactions(false)?;
    assert!(world.foot_reactions().is_none());
    world.set_record_foot_reactions(true)?;
    assert!(world.remove(deck));
    assert!(world.foot_reactions().is_none());
    assert!(world.set_record_foot_reactions(true).is_err());
    Ok(())
}
