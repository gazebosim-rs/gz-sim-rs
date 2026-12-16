// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Unpinned folded material carried sideways by the arm onto a finite bench.
use super::*;
use gz_sim_scene::grasp_guard::{FiniteDeckMargin, SetdownCommand, SupportedSetdown};
use serde::Serialize;

const DT: f64 = 0.001;
const STEPS: usize = 4_300;
const EXCHANGES: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum, Serialize)]
pub(super) enum Trial {
    Nominal,
    LightSoft,
    LightStiff,
    HeavySoft,
    CompliantFold,
    HeavyStiff,
    OpenJaws,
    Edge,
}

#[derive(Debug, Default, Serialize)]
struct Measurements {
    peak_lift_m: f64,
    final_displacement_y_m: f64,
    peak_structural_strain: f64,
    max_deck_penetration_m: f64,
    peak_linear_residual_ns: f64,
    peak_angular_residual_nms: f64,
    cycle_self_contact_ns: f64,
    min_panel_skin_gap_m: f64,
    contact_first_tick: Option<usize>,
    contact_last_tick: Option<usize>,
    contact_ticks: usize,
    hold_self_contact_ns: f64,
    hold_jaw_support_ns: f64,
    min_hold_grip_n: f64,
    final_deck_support_ratio: f64,
    final_pad_force_n: f64,
    final_pad_clearance_m: f64,
    opening_ms: u16,
    grip_confirmed_tick: Option<usize>,
    first_opening_tick: Option<usize>,
    denied_loaded_ticks: usize,
}

#[derive(Default, Clone, Copy)]
struct Moment {
    center: DVec3,
    linear: DVec3,
    angular: DVec3,
}

/// Signed clearance of a particle skin from an axis-aligned box in box coordinates.
fn box_clearance(center_local: DVec3, half_size: DVec3) -> f64 {
    let q = center_local.abs() - half_size;
    q.max(DVec3::ZERO).length() + q.max_element().min(0.) - arm_sheet::RADIUS
}

fn moment(b: &gz_sim_scene::deformable::DeformableSample, mass: f64, origin: DVec3) -> Moment {
    let mut m = Moment::default();
    for p in b.particles() {
        let x = DVec3::from(p.position);
        let j = mass * DVec3::from(p.velocity);
        m.center += x / arm_sheet::COUNT as f64;
        m.linear += j;
        m.angular += (x - origin).cross(j);
    }
    m
}

pub(super) fn run(out: &Path, trial: Trial) -> Result<()> {
    let (mass_scale, stiffness_scale) = match trial {
        Trial::CompliantFold => (1., 0.5),
        Trial::LightStiff => (0.9, 1.2),
        Trial::HeavySoft => (1.2, 0.9),
        Trial::LightSoft => (0.9, 0.9),
        Trial::HeavyStiff => (1.2, 1.2),
        _ => (1., 1.),
    };
    let case = arm_sheet::Case {
        substeps: 1,
        mass_scale,
        stiffness_scale,
        closed: trial != Trial::OpenJaws,
    };
    run_material(out, trial, case)
}

fn run_material(out: &Path, trial: Trial, case: arm_sheet::Case) -> Result<()> {
    Recording::admit_output(
        out,
        &["world.sdf", "qualification.json", "particle-frames.json"],
    )?;
    let arm_sheet::Case {
        mass_scale,
        stiffness_scale,
        ..
    } = case;
    let xml = sheet_jaws::setdown_case_world(EXCHANGES, true, true, case)?;
    let mut rec = Recording::new(&xml, "cloth_course.sdf", "default")?;
    let ids = [
        "default::arm::left",
        "default::arm::right",
        "default::source::body",
    ]
    .map(|n| entity_id(&rec.sim, n));
    let [left, right, table] = ids;
    let ids = [left?, right?, table?];
    let deck = state(&rec.sim, ids[2])?;
    let origin = DVec3::from(deck.position);
    let half = arm_cable::half_size(&rec.sdf, "source", "body")?;
    let jaw_half = arm_cable::half_size(&rec.sdf, "arm", "left")?;
    let margin = FiniteDeckMargin::new(half.to_array(), 0.055, deck.orientation)
        .ok_or("invalid finite support")?;
    let turn = if trial == Trial::Edge { 0.14 } else { 0.07 };
    let mass = mass_scale * arm_sheet::NODE_MASS;
    let weight = 9.81 * mass * arm_sheet::COUNT as f64;
    let controller = arm::Controller::with_jaw_damping(
        &rec.sim,
        if trial == Trial::CompliantFold {
            3.
        } else {
            1.5
        },
    )?;
    let mut guard = SupportedSetdown::new(weight).unwrap();
    let mut cmd = SetdownCommand::default();
    let mut frames = Vec::new();
    arm_sheet::capture(&mut rec, &mut frames)?;
    let mut before = moment(arm_sheet::cloth(&rec.sim)?, mass, origin);
    let initial = before.center;
    let mut metrics = Measurements {
        min_hold_grip_n: f64::INFINITY,
        min_panel_skin_gap_m: f64::INFINITY,
        final_pad_clearance_m: f64::INFINITY,
        ..Default::default()
    };
    let rest_edges = arm_sheet::structural_edges(arm_sheet::NOMINAL_FLARE);
    let mut consecutive_grip_ms = 0;
    let mut last_deck_j = 0.;
    let mut permitted = false;
    for tick in 1..=STEPS {
        let t = (tick - 1) as f64 * DT;
        if tick > 2550 && metrics.grip_confirmed_tick.is_some() {
            cmd = guard
                .advance_with_support_check(last_deck_j, permitted)
                .ok_or("invalid table load")?;
        }
        // A missed pickup keeps the actuator clock running and holds the approach
        // pose. Only committed pressure from both pads authorizes the next move.
        let t = if metrics.grip_confirmed_tick.is_some() {
            t
        } else {
            t.min(0.85)
        };
        let (yaw, rate) = gripper::ramp(t, 1.40, 0.59);
        sheet_setdown::drive_carry(
            &controller,
            &mut rec.sim,
            t,
            cmd,
            (turn * yaw, turn * rate, 0.),
            if case.closed {
                arm_sheet::JAW_STROKE + 0.0005
            } else {
                0.
            },
        )?;
        let [a, b, c] = ids.map(|id| state(&rec.sim, id));
        let centers = [a?, b?, c?].map(|s| DVec3::from(s.position));
        rec.advance()
            .map_err(|e| format!("step {tick}: {e}: {:?}", rec.sim.fault()))?;
        let cloth = arm_sheet::cloth(&rec.sim)?;
        let after = moment(cloth, mass, origin);
        let [left, right, deck] = cloth.last_boundary_impulses() else {
            return Err("missing cloth boundaries".into());
        };
        let mut pressure = [0.; 2];
        for load in cloth.last_pad_loads() {
            if let Some(p) = pressure.get_mut(load.boundary) {
                *p += DVec3::from(load.normal).length() / DT;
            }
        }
        if tick <= 850 {
            consecutive_grip_ms = if pressure.into_iter().all(|p| p > 0.05) {
                consecutive_grip_ms + 1
            } else {
                0
            };
            if consecutive_grip_ms == 20 {
                metrics.grip_confirmed_tick.get_or_insert(tick);
            }
        }
        let gravity = -weight * DT * DVec3::Z;
        let mut expected = gravity;
        // Trapezoidal gravity torque about the same fixed origin as particle momentum.
        let mut angular = ((before.center + after.center) * 0.5 - origin).cross(gravity);
        for (w, center) in [left, right, deck].into_iter().zip(centers) {
            let j = DVec3::from(w.linear);
            expected -= j;
            angular -= DVec3::from(w.angular) + (center - origin).cross(j);
        }
        metrics.peak_linear_residual_ns = metrics
            .peak_linear_residual_ns
            .max((after.linear - before.linear - expected).length());
        metrics.peak_angular_residual_nms = metrics
            .peak_angular_residual_nms
            .max((after.angular - before.angular - angular).length());
        metrics.peak_lift_m = metrics.peak_lift_m.max(after.center.z - initial.z);
        metrics.final_displacement_y_m = after.center.y - initial.y;
        for &(i, j, rest) in &rest_edges {
            let pos = |i: usize| DVec3::from(cloth.particles()[i].position);
            metrics.peak_structural_strain = metrics
                .peak_structural_strain
                .max((pos(i).distance(pos(j)) / rest - 1.).abs());
        }
        for node in cloth.particles() {
            let p = DVec3::from(node.position) - origin;
            // Signed distance to the actual finite receiver includes its edges and corners.
            metrics.max_deck_penetration_m =
                metrics.max_deck_penetration_m.max(-box_clearance(p, half));
        }
        last_deck_j = -deck.linear[2];
        permitted = margin.accepts(
            (-DVec3::from(deck.linear)).to_array(),
            (-DVec3::from(deck.angular)).to_array(),
            [0.; 3],
        );
        metrics.denied_loaded_ticks +=
            usize::from(tick > 2550 && last_deck_j > 0.8 * weight * DT && !permitted);
        metrics.opening_ms = cmd.opening_ms;
        if cmd.opening_ms > 0 {
            metrics.first_opening_tick.get_or_insert(tick);
        }
        let contact = cloth.last_self_contact_impulse().normal;
        metrics.min_panel_skin_gap_m = metrics
            .min_panel_skin_gap_m
            .min(fold_mesh::panel_gap(cloth.particles(), arm_sheet::COLUMNS)?);
        metrics.cycle_self_contact_ns += contact;
        if contact > 0. {
            metrics.contact_first_tick.get_or_insert(tick);
            metrics.contact_last_tick = Some(tick);
            metrics.contact_ticks += 1;
        }
        if (1451..=1950).contains(&tick) {
            metrics.hold_self_contact_ns += contact;
            metrics.hold_jaw_support_ns -= left.linear[2] + right.linear[2];
            metrics.min_hold_grip_n = metrics.min_hold_grip_n.min(pressure[0].min(pressure[1]));
        }
        if tick > STEPS - 100 {
            metrics.final_deck_support_ratio += last_deck_j / (0.1 * weight);
            for (jaw, id) in [left, right].into_iter().zip(ids) {
                metrics.final_pad_force_n += DVec3::from(jaw.linear).length() / 0.1;
                let s = state(&rec.sim, id)?;
                let inv = glam::DQuat::from_array(s.orientation).conjugate();
                for p in cloth.particles() {
                    let local = inv * (DVec3::from(p.position) - DVec3::from(s.position));
                    let gap = box_clearance(local, jaw_half);
                    metrics.final_pad_clearance_m = metrics.final_pad_clearance_m.min(gap);
                }
            }
        }
        before = after;
        if tick % 25 == 0 {
            arm_sheet::capture(&mut rec, &mut frames)?;
        }
    }
    let m = &metrics;
    let transported = m.grip_confirmed_tick.is_some()
        && m.peak_lift_m > 0.10
        && m.final_displacement_y_m > 0.015
        && m.min_hold_grip_n > 0.01
        && (m.hold_jaw_support_ns / (0.5 * weight) - 1.).abs() < 0.15;
    let released = m.opening_ms == 350
        && m.final_pad_force_n < 0.001
        && m.final_pad_clearance_m > 0.01
        && (m.final_deck_support_ratio - 1.).abs() < 0.1;
    let completed = match trial {
        Trial::OpenJaws => {
            m.grip_confirmed_tick.is_none()
                && m.peak_lift_m < 0.005
                && m.final_displacement_y_m.abs() < 0.002
                && m.min_hold_grip_n == 0.
                && m.opening_ms == 0
                && (m.final_deck_support_ratio - 1.).abs() < 0.1
        }
        Trial::CompliantFold => transported && released && m.cycle_self_contact_ns > 1e-5,
        Trial::Edge => {
            transported
                && m.denied_loaded_ticks > 20
                && m.opening_ms == 0
                && m.cycle_self_contact_ns > 1e-7
        }
        _ => transported && released,
    };
    if !(completed
        && m.peak_structural_strain < 0.05
        && m.max_deck_penetration_m < 0.001
        && m.peak_linear_residual_ns < 1e-7
        && m.peak_angular_residual_nms < 1e-7
        && m.min_panel_skin_gap_m > -0.0001)
    {
        return Err(format!("cloth course {trial:?} failed: {metrics:?}").into());
    }
    fs::write(out.join("world.sdf"), xml)?;
    write_json(
        &out.join("qualification.json"),
        &json!({"trial":trial,"mass_scale":mass_scale,"stiffness_scale":stiffness_scale,"weight_n":weight,"yaw_rad":turn,"exchanges_per_ms":EXCHANGES,"measurements":metrics}),
    )?;
    arm_sheet::save_archive_with_camera(
        rec,
        frames,
        out,
        json!({"pickup":40,"carry":72,"placement":120,"settled":172}),
        "perspective",
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unresolved_compliant_fold_leaves_no_partial_replay() -> Result<()> {
        let parent = tempfile::tempdir()?;
        let out = parent.path().join("trial");
        let error = write_new(&out, |stage| {
            run_material(
                stage,
                Trial::CompliantFold,
                arm_sheet::Case {
                    substeps: 1,
                    stiffness_scale: 0.35,
                    ..Default::default()
                },
            )
        })
        .unwrap_err();
        assert!(error.to_string().contains("UnresolvedSurface"), "{error}");
        assert!(!out.exists());
        Ok(())
    }

    #[test]
    fn rejects_invalid_material_mass_before_acquisition() -> Result<()> {
        let out = tempfile::tempdir()?;
        let result = run_material(
            out.path(),
            Trial::Nominal,
            arm_sheet::Case {
                substeps: 1,
                mass_scale: -1.,
                ..Default::default()
            },
        );
        assert!(result.is_err());
        assert_eq!(fs::read_dir(out.path())?.count(), 0);
        Ok(())
    }

    #[test]
    fn missing_grip_fails_a_requested_delivery() -> Result<()> {
        let parent = tempfile::tempdir()?;
        let out = parent.path().join("delivery");
        let result = write_new(&out, |stage| {
            run_material(
                stage,
                Trial::Nominal,
                arm_sheet::Case {
                    substeps: 1,
                    closed: false,
                    ..Default::default()
                },
            )
        });
        assert!(
            result
                .unwrap_err()
                .to_string()
                .contains("failed: Measurements")
        );
        assert!(!out.exists());
        Ok(())
    }

    #[test]
    fn output_errors_leave_the_destination_unpublished() -> Result<()> {
        let parent = tempfile::tempdir()?;
        for reserved in [
            "world.sdf",
            "qualification.json",
            "particle-frames.json",
            "frames.json",
            "recording.json",
            "replay",
        ] {
            let out = parent.path().join("release");
            let result = write_new(&out, |stage| {
                fs::create_dir(stage.join(reserved))?;
                // A destination collision must precede even material admission,
                // proving no physical acquisition is needed to report this IO error.
                let error = run_material(
                    stage,
                    Trial::OpenJaws,
                    arm_sheet::Case {
                        mass_scale: -1.,
                        ..Default::default()
                    },
                )
                .unwrap_err();
                assert!(error.is::<std::io::Error>(), "{error}");
                run(stage, Trial::OpenJaws)
            });
            assert!(result.unwrap_err().is::<std::io::Error>());
            assert!(!out.exists());
        }
        Ok(())
    }

    #[test]
    fn recording_admission_preserves_existing_files_and_final_write_refusals() -> Result<()> {
        let parent = tempfile::tempdir()?;
        let missing = parent.path().join("missing");
        Recording::admit_output(&missing, &["world.sdf"])?;
        assert!(!missing.exists());
        let blocked = parent.path().join("blocked");
        fs::write(&blocked, b"keep parent file")?;
        assert_eq!(
            Recording::admit_output(&blocked, &[]).unwrap_err().kind(),
            std::io::ErrorKind::NotADirectory
        );
        assert_eq!(fs::read(&blocked)?, b"keep parent file");

        let existing = parent.path().join("existing");
        fs::create_dir(&existing)?;
        for name in ["world.sdf", "frames.json", "recording.json"] {
            fs::write(existing.join(name), b"keep regular file")?;
        }
        Recording::admit_output(&existing, &["world.sdf"])?;
        for name in ["world.sdf", "frames.json", "recording.json"] {
            assert_eq!(fs::read(existing.join(name))?, b"keep regular file");
        }
        fs::create_dir(existing.join("replay"))?;
        assert_eq!(
            Recording::admit_output(&existing, &[]).unwrap_err().kind(),
            std::io::ErrorKind::AlreadyExists
        );

        // Admission is not a replacement for final writer checks. A collision
        // introduced after acquisition still prevents the atomic publication.
        let published = parent.path().join("published");
        let result = write_new(&published, |stage| {
            Recording::admit_output(stage, &[])?;
            let mut recording = Recording::new(arm::SCENE, "writer.sdf", "default")?;
            recording.capture()?;
            recording.advance()?;
            recording.capture()?;
            fs::create_dir(stage.join("frames.json"))?;
            recording.save(stage)
        });
        assert!(result.unwrap_err().is::<std::io::Error>());
        assert!(!published.exists());
        Ok(())
    }
}
