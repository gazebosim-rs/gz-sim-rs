// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare nested grids from the same warm state after sampling public inputs.
use super::*;
use gz_physics::NativeStepGrid;

/// Absolute differences across one public interval. Each field is the largest
/// Euclidean difference over all links (or pairs). Orientation uses the shortest
/// rotation angle. Normal load compares both signed vectors and scalar totals.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StepTolerance {
    pub position_m: f64,
    pub angle_rad: f64,
    pub velocity_m_s: f64,
    pub angular_velocity_rad_s: f64,
    pub normal_impulse_ns: f64,
}

impl StepTolerance {
    fn values(self) -> [f64; 5] {
        [
            self.position_m,
            self.angle_rad,
            self.velocity_m_s,
            self.angular_velocity_rad_s,
            self.normal_impulse_ns,
        ]
    }
}

/// Local disagreement of the last two trials. A capped estimate can still
/// exceed the requested tolerance. No bound on accumulated error is implied.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepEstimate {
    pub substeps: u32,
    pub difference: StepTolerance,
    pub max_ratio: f64,
}

fn distance<const N: usize>(a: [f64; N], b: [f64; N]) -> f64 {
    a.into_iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
}

fn angle(a: [f64; 4], b: [f64; 4]) -> f64 {
    // The two signs represent the same orientation. The chord retains
    // precision for rotations too small to resolve from acos(dot).
    let chord = distance(a, b).min(distance(a, b.map(|v| -v)));
    4. * (0.5 * chord).asin()
}

fn update(max: &mut f64, delta: f64) -> Result<(), PhysicsError> {
    if !delta.is_finite() {
        return Err(PhysicsError::InvalidValue);
    }
    *max = max.max(delta);
    Ok(())
}

impl RapierBackend {
    fn grid_difference(&self, other: &Self) -> Result<StepTolerance, PhysicsError> {
        let mut d = StepTolerance::default();
        for (id, entry) in &self.bodies {
            let a = self.state_from_entry(entry);
            let b = other.state(*id).ok_or(PhysicsError::MissingBody)?;
            update(&mut d.position_m, distance(a.position, b.position))?;
            update(&mut d.angle_rad, angle(a.orientation, b.orientation))?;
            update(&mut d.velocity_m_s, distance(a.velocity, b.velocity))?;
            update(
                &mut d.angular_velocity_rad_s,
                distance(a.angular_velocity, b.angular_velocity),
            )?;
        }
        // A pair absent on one grid contributes zero there, even if the
        // contact has disappeared by the last substep of both trials.
        let a = self
            .exchange_reactions
            .as_ref()
            .ok_or(PhysicsError::InvalidValue)?;
        let b = other
            .exchange_reactions
            .as_ref()
            .ok_or(PhysicsError::InvalidValue)?;
        for key in a.keys().chain(b.keys().filter(|k| !a.contains_key(k))) {
            let lhs = a.get(key).map(|v| v.1).unwrap_or_default();
            let rhs = b.get(key).map(|v| v.1).unwrap_or_default();
            update(
                &mut d.normal_impulse_ns,
                (lhs.magnitude - rhs.magnitude).abs(),
            )?;
            update(&mut d.normal_impulse_ns, distance(lhs.impulse, rhs.impulse))?;
        }
        Ok(d)
    }

    fn grid_trial(&self, dt: Duration, count: u32) -> Result<Self, PhysicsError> {
        let mut held = self.exchange_inputs(dt, count)?;
        let mut trial = self.copy_passive_interval()?;
        trial.set_axial_cap_impact(self.axial_caps.is_some());
        trial.pending_wrenches.clone_from(&self.pending_wrenches);
        trial.exchange_epoch = self.exchange_epoch.clone();
        if matches!(self.fleet_dispatch, fleet_isolation::Dispatch::Candidate) {
            trial.fleet_dispatch = fleet_isolation::Dispatch::Candidate;
        }
        for (index, h) in NativeStepGrid::new(dt, count)?.intervals().enumerate() {
            if index > 0 {
                trial.repeat_exchange_inputs(&held)?;
            }
            trial.step(h)?;
            trial.observe_exchange(&mut held)?;
        }
        trial.finish_exchanges(held)?;
        Ok(trial)
    }

    /// Probe a coupled local rigid world without advancing its clock, contacts
    /// or inputs. Compare 1 vs 2, then 2 vs 4, etc. The first fine grid passing
    /// every test wins. The caller advances that grid once with the same inputs.
    /// Reject nonpositive tolerances, paused or unrepresentable grids, and
    /// independently clocked, parked, or partition-owned worlds.
    pub fn estimate_contact_grid(
        &self,
        dt: Duration,
        limit: u32,
        tolerance: StepTolerance,
    ) -> Result<StepEstimate, PhysicsError> {
        if dt.is_zero()
            || !(2..=64).contains(&limit)
            || !limit.is_power_of_two()
            || tolerance
                .values()
                .iter()
                .any(|x| !x.is_finite() || *x <= 0.)
        {
            return Err(PhysicsError::InvalidValue);
        }
        self.validate_contact_interval(dt, limit, 1)?;
        if !self.support_watch.is_inactive()
            || !self.parked_speed.is_empty()
            || !self.parked_shared.is_empty()
            || !self.solved_shared_groups.is_empty()
            || !self.cold_support_pairs.is_empty()
            || !self.spinning_assemblies.is_empty()
            || !self.fleet_resume_positions.is_empty()
        {
            return Err(PhysicsError::Unsupported {
                engine: "rapier",
                capability: "step doubling on a parked or independently advancing assembly",
            });
        }
        #[cfg(feature = "landing-audit")]
        if self.landing_rows.is_some() {
            return Err(PhysicsError::Unsupported {
                engine: "rapier",
                capability: "step doubling with reordered landing rows",
            });
        }
        let mut coarse = self.grid_trial(dt, 1)?;
        let mut substeps = 2;
        loop {
            let fine = self.grid_trial(dt, substeps)?;
            let difference = coarse.grid_difference(&fine)?;
            let max_ratio = difference
                .values()
                .into_iter()
                .zip(tolerance.values())
                .map(|(d, t)| d / t)
                .fold(0., f64::max);
            if !max_ratio.is_finite() {
                return Err(PhysicsError::InvalidValue);
            }
            if max_ratio <= 1. || substeps == limit {
                return Ok(StepEstimate {
                    substeps,
                    difference,
                    max_ratio,
                });
            }
            coarse = fine;
            substeps *= 2;
        }
    }
}

#[cfg(test)]
#[path = "step_doubling_tests.rs"]
mod tests;
