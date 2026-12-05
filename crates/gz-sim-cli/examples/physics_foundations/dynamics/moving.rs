// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Halve only the measured interval after identical driven warm-up trajectories.
use super::*;

const INITIAL: [f64; 2] = [0.35, -0.8];
const GRAVITY: f64 = 9.81;
const WARMUP_MS: u64 = 180;
const WARMUP: [f64; 2] = [4., 1.2];
const EFFORT: [f64; 2] = [2.2, -1.];

#[derive(Clone, Copy, PartialEq)]
struct Incoming {
    angles: [f64; 2],
    rates: [f64; 2],
}

impl Incoming {
    fn read(arm: &Arm) -> Result<Self> {
        let joints = arm.joints()?;
        // The backend reports joint displacement from the construction
        // pose. The equations require actual shoulder and elbow angles.
        let state = Self {
            angles: [0, 1].map(|i| INITIAL[i] + joints[i].position),
            rates: joints.map(|j| j.velocity),
        };
        for (i, id) in arm.links.iter().enumerate() {
            let link = arm.world.state(*id).ok_or("missing moving arm link")?;
            state.verify_link(i, link)?;
        }
        Ok(state)
    }

    fn verify_link(&self, i: usize, link: BodyState) -> Result<()> {
        let q = DQuat::from_rotation_z(self.angles[..=i].iter().sum());
        let w = DVec3::Z * self.rates[..=i].iter().sum::<f64>();
        bound(
            "incoming link angle error",
            angle_error(DQuat::from_array(link.orientation), q)?,
            1e-9,
        )?;
        bound(
            "incoming link velocity error",
            w.distance(DVec3::from(link.angular_velocity)),
            1e-9,
        )
    }

    fn acceleration(&self) -> [f64; 2] {
        expected(self.angles, self.rates, GRAVITY, EFFORT)
    }

    fn compare(
        &self,
        incoming: Self,
        observed: [f64; 2],
        step_us: u64,
        previous: Option<[f64; 2]>,
    ) -> Result<[f64; 2]> {
        if *self != incoming {
            return Err("moving arm warm-up did not reproduce the incoming state".into());
        }
        let reference = self.acceleration();
        let errors = [0, 1].map(|i| (observed[i] - reference[i]).abs());
        for (i, error) in errors.into_iter().enumerate() {
            // First-order finite differences. Require both joints to improve
            // and enforce 0.01 rad/s² absolute accuracy at 125 µs.
            bound(
                "moving arm acceleration error",
                error,
                0.01 * step_us as f64 / 125.,
            )?;
            if let Some(old) = previous {
                bound(
                    "moving arm error after halving dt",
                    error,
                    0.55 * old[i] + 1e-9,
                )?;
            }
        }
        Ok(errors)
    }
}

pub(super) fn check() -> Result<Value> {
    sweep(WARMUP_MS, WARMUP)
}

fn sweep(warmup_ms: u64, warmup: [f64; 2]) -> Result<Value> {
    let mut trials = Vec::new();
    let mut incoming = None;
    let mut previous = None;
    for us in [1000, 500, 250, 125] {
        let mut arm = Arm::new(INITIAL, GRAVITY)?;
        for _ in 0..warmup_ms {
            arm.advance(warmup, Duration::from_millis(1))?;
        }
        let state = Incoming::read(&arm)?;
        let dt = Duration::from_micros(us);
        arm.advance(EFFORT, dt)?;
        let after = arm.joints()?;
        let observed = [0, 1].map(|i| (after[i].velocity - state.rates[i]) / dt.as_secs_f64());
        let error = incoming
            .get_or_insert(state)
            .compare(state, observed, us, previous)?;
        previous = Some(error);
        trials.push(json!({
            "step_us": us, "observed_rad_s2": observed, "absolute_error_rad_s2": error
        }));
    }
    let s = incoming.ok_or("no moving arm intervals")?;
    let static_prediction = expected(s.angles, [0.; 2], GRAVITY, EFFORT);
    // The chosen load reverses the elbow's acceleration if the velocity
    // terms are dropped. Do not accept an effectively stationary fixture.
    if s.acceleration()[1] <= 1. || static_prediction[1] >= -1. {
        return Err("moving arm lacks a discriminating elbow acceleration".into());
    }
    Ok(json!({
        "construction_angles_rad": INITIAL,
        "warmup_ms": warmup_ms,
        "warmup_effort_nm": warmup,
        "effort_nm": EFFORT,
        "gravity_m_s2": GRAVITY,
        "incoming_angles_rad": s.angles,
        "incoming_rates_rad_s": s.rates,
        "velocity_bias_nm": velocity_bias(s.angles[1], s.rates),
        "expected_rad_s2": s.acceleration(),
        "without_velocity_bias_rad_s2": static_prediction,
        "trials": trials
    }))
}

#[cfg(test)]
#[path = "moving_tests.rs"]
mod tests;
