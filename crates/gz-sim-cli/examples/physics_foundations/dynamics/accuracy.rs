// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! For constant acceleration and uniform grids the leading position error
//! scales exactly as 1/N. The N vs 2N difference equals the 2N error.
use super::*;
use gz_physics_multifidelity::{StepEstimate, StepTolerance};

fn measure(position_m: f64) -> Result<Value> {
    let a = DVec3::new(4., 0., 0.);
    let dt = Duration::from_millis(10);

    let mut world = MultiFidelityBackend::new([0.; 3])?;
    let id = body(&mut world, DVec3::ZERO)?;
    world.add_world_wrench(id, (MASS * a).to_array(), [0.; 3])?;
    let budget = StepTolerance {
        position_m,
        angle_rad: 1e-6,
        velocity_m_s: 1e-6,
        angular_velocity_rad_s: 1e-6,
        normal_impulse_ns: 1e-6,
    };
    let estimate = world.estimate_contact_grid(dt, 64, budget)?;
    world.step_contact_interval(dt, estimate.substeps, world.ordinary_contact_iterations())?;
    let end = world.state(id).ok_or("lost accelerated link")?;
    verify(position_m, dt.as_secs_f64(), a, estimate, end)
}

fn verify(
    position_m: f64,
    t: f64,
    a: DVec3,
    estimate: StepEstimate,
    end: BodyState,
) -> Result<Value> {
    let target = ORIGIN + t * VELOCITY + 0.5 * t * t * a;
    let actual = target.distance(DVec3::from(end.position));
    bound(
        "position estimate discrepancy",
        (estimate.difference.position_m - actual).abs(),
        1e-12,
    )?;
    bound(
        "held force velocity error",
        (VELOCITY + t * a).distance(DVec3::from(end.velocity)),
        1e-12,
    )?;
    if (actual > position_m) != (estimate.max_ratio > 1.) {
        return Err("incorrect position tolerance verdict".into());
    }
    Ok(
        json!({"tolerance_m":position_m,"substeps":estimate.substeps,"estimated_error_m":estimate.difference.position_m,"actual_error_m":actual,"over_budget":estimate.max_ratio>1.}),
    )
}

pub(super) fn check() -> Result<Vec<Value>> {
    [50e-6, 10e-6, 2e-6, 1e-7]
        .into_iter()
        .map(measure)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn incorrect_endpoint_force_or_tolerance_verdict_fails_calibration() {
        let mut end = BodyState {
            position: ORIGIN.to_array(),
            velocity: VELOCITY.to_array(),
            orientation: initial_pose().to_array(),
            angular_velocity: [0.; 3],
        };
        let mut estimate = StepEstimate {
            substeps: 2,
            difference: StepTolerance::default(),
            max_ratio: 2.,
        };
        assert!(verify(1., 1., DVec3::ZERO, estimate, end).is_err());
        estimate.max_ratio = 0.;
        end.velocity[0] += 0.01;
        assert!(verify(1., 1., DVec3::ZERO, estimate, end).is_err());
        end.velocity = VELOCITY.to_array();
        end.position[2] += 1e-6;
        assert!(verify(1., 1., DVec3::ZERO, estimate, end).is_err());
    }
    #[test]
    fn tighter_position_budget_selects_finer_steps_and_reports_the_cap() -> Result<()> {
        let r = check()?;
        for pair in r.windows(2) {
            assert!(pair[0]["substeps"].as_u64().unwrap() < pair[1]["substeps"].as_u64().unwrap());
            assert!(
                pair[0]["actual_error_m"].as_f64().unwrap()
                    > pair[1]["actual_error_m"].as_f64().unwrap()
            );
        }
        for (i, row) in r.iter().enumerate() {
            assert_eq!(row["over_budget"], i == 3);
        }
        assert_eq!(r[3]["substeps"], 64);
        assert!(measure(0.).is_err());
        Ok(())
    }
}
