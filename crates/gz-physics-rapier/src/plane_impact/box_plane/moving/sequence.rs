// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Interval totals and ordered contact events for an opt-in ankle step.
use super::*;

/// Infinite series of sticking side impacts after the final explicit return.
/// The impulses and energy here are from jumps only. Continuous forces during
/// this time are already integrated in [MovingAnkleSequence::support].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AnkleTail {
    /// Time from the last explicit strike to rest, in seconds.
    pub duration_s: f64,
    /// Sum of normal impulses at subsequent strikes.
    pub normal_impulse_ns: f64,
    /// Normal impulses in bottom face order (--, +-, -+, ++).
    pub corner_impulses_ns: [f64; 4],
    /// World horizontal impulse at subsequent strikes.
    pub tangential_impulse_ns: [f64; 3],
    /// Kinetic energy dissipated in subsequent strikes.
    pub energy_loss_j: f64,
}

/// A complete step. All times are relative to its start. A strike at the
/// right boundary belongs to this interval. Pausing produces an empty report.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MovingAnkleSequence {
    /// Instantaneous reports in time order, excluding continuous loads.
    /// Interval quantities such as mean force are zero in these entries.
    pub impacts: Vec<MovingAnkleStep>,
    /// Energy dissipated by each explicit strike, in the same order.
    pub impact_losses_j: Vec<f64>,
    /// Sum of all strike losses, including any analytical tail.
    pub impact_loss_j: f64,
    /// Remaining sticking side returns when they accumulate within this step.
    pub tail: Option<AnkleTail>,
    /// Time when that series ends. A flat slide stopping has no impact series.
    pub settled_time_s: Option<f64>,
    /// All continuous loads, with instantaneous fields at the end of the step.
    pub support: Option<AnkleSupport>,
    /// Every complete release of the foot, in seconds.
    pub liftoff_times_s: Vec<f64>,
    /// Total time in free flight.
    pub airborne_duration_s: f64,
    /// Net work of the constant joint command.
    pub motor_work_j: f64,
    /// World force on the foot from the shank, averaged over the whole step.
    pub mean_hinge_force_n: [f64; 3],
    /// World ground impulse on the foot, including support, strikes and tail.
    pub total_ground_impulse_ns: [f64; 3],
    /// Total normal impulse by local XY corner (--, +-, -+, ++), including
    /// jumps. Vertices sharing X and Y are combined for non-sole strikes.
    pub corner_impulses_ns: [f64; 4],
}

impl MovingAnkleSequence {
    pub(super) fn record(
        &mut self,
        mut bits: u8,
        event: MovingAnkleStep,
    ) -> Result<(), PhysicsError> {
        let hit = event.strike.impact.ok_or_else(unresolved)?;
        if self.impacts.len() >= 512
            || self
                .impacts
                .last()
                .and_then(|s| s.strike.impact)
                .is_some_and(|p| p.time_s >= hit.time_s)
        {
            return Err(unresolved());
        }
        // Impulse work at the individual vertices. The net moment can
        // dissipate energy even with zero slip at the pressure center.
        let mut loss = 0.;
        let mut add = |p: EdgeContact| {
            let i = bits.trailing_zeros() as usize;
            bits &= bits - 1;
            let n = p.impact;
            self.corner_impulses_ns[i & 3] += n.normal_impulse_ns;
            loss -= 0.5
                * (n.normal_impulse_ns * (n.incoming_speed_m_s + n.outgoing_speed_m_s)
                    + Vector::from(p.tangential_impulse_ns).dot(
                        Vector::from(p.incoming_tangent_m_s) + Vector::from(p.outgoing_tangent_m_s),
                    ));
        };
        if let Some(sole) = event.sole {
            for c in sole {
                add(c);
            }
        } else if let Some(edge) = event.edge {
            for c in edge {
                add(c);
            }
        } else {
            add(EdgeContact {
                impact: hit,
                tangential_impulse_ns: event.tangential_impulse_ns,
                incoming_tangent_m_s: event.incoming_tangent_m_s,
                outgoing_tangent_m_s: event.outgoing_tangent_m_s,
                sticking: event.sticking,
            });
        }
        if !loss.is_finite() || loss < -1e-10 {
            return Err(unresolved());
        }
        self.add_impulse(event.tangential_impulse_ns, hit.normal_impulse_ns);
        self.impact_losses_j.push(loss.max(0.));
        self.impact_loss_j += loss.max(0.);
        self.impacts.push(event);
        Ok(())
    }

    fn add_impulse(&mut self, tangent: [f64; 3], normal: f64) {
        self.total_ground_impulse_ns = (Vector::from(self.total_ground_impulse_ns)
            + Vector::from(tangent).with_z(normal))
        .into();
    }

    pub(super) fn finish(&mut self, report: MovingAnkleStep) -> Vector {
        self.support = report.support;
        self.airborne_duration_s = report.airborne_duration_s;
        self.motor_work_j = report.motor_work_j;
        if let Some(t) = self.tail {
            self.impact_loss_j += t.energy_loss_j;
            self.add_impulse(t.tangential_impulse_ns, t.normal_impulse_ns);
            for (n, j) in self.corner_impulses_ns.iter_mut().zip(t.corner_impulses_ns) {
                *n += j;
            }
        }
        if let Some(s) = self.support {
            self.add_impulse(s.tangential_impulse_ns, s.normal_impulse_ns);
            for (n, j) in self.corner_impulses_ns.iter_mut().zip(s.corner_impulses_ns) {
                *n += j;
            }
        }
        self.total_ground_impulse_ns.into()
    }
}
