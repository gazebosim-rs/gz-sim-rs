// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Rock from a stationary edge onto the opposite edge.
use super::*;

/// Integrated motion and one optional inelastic rocking impact.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ReturningAnkleStep {
    /// End loads and continuous ground impulses, excluding the strike.
    /// The mean hinge force includes the strike over the entire command.
    pub motion: AnchoredAnkleStep,
    /// Instantaneous four-corner report. Time is relative to this command,
    /// including its right endpoint. Its interval fields stay empty or zero.
    pub impact: Option<MovingAnkleStep>,
}

/// A command with up to 64 alternating inelastic rocking impacts.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct RockingAnkleSequence {
    /// Integrated support omits instantaneous ground impulses. Mean hinge
    /// force includes both the support intervals and every impact.
    pub motion: AnchoredAnkleStep,
    /// Chronological impacts, timed from the beginning of this command.
    pub impacts: Vec<MovingAnkleStep>,
}

impl RapierBackend {
    /// Check the topology and materials before enabling ordinary rocking steps.
    pub fn validate_rocking_ankle(
        &self,
        joint: JointId,
        plane: BodyId,
    ) -> Result<(), PhysicsError> {
        self.ankle_pair(joint, plane, Duration::from_nanos(1))
            .map(|_| ())
    }

    /// Follow an isolated, unpowered ankle across repeated changes of edge.
    /// Each transfer must grip on the arriving edge and lift off the old
    /// one. A loss of grip, unresolved event or a 65th impact rejects the
    /// entire command before any link, joint or reaction is published.
    pub fn step_rocking_sequence(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<RockingAnkleSequence, PhysicsError> {
        if dt.is_zero() {
            return Ok(RockingAnkleSequence::default());
        }
        let (pair, start, ids) = self.ankle_pair(joint, plane, dt)?;
        if self.pending_joint_effort(joint).is_some() {
            return Err(unsupported());
        }
        let mut impacts = Vec::new();
        let (end, sweep, report) =
            pair.integrate_edges(start, dt.as_secs_f64(), Limit::Return, Some(&mut impacts))?;
        let motion = report.motion;
        let mut normal = motion.grip.tipping.slide.support.normal_impulse_ns;
        for hit in &impacts {
            normal += hit.strike.impact.ok_or_else(unresolved)?.normal_impulse_ns;
        }
        self.write_links(ids, end);
        self.publish_plane_hinge(joint, sweep);
        self.finish_plane_step(ids[1], plane, dt, normal, true);
        Ok(RockingAnkleSequence { motion, impacts })
    }

    /// Continue an isolated unpowered ankle through one rocking return
    /// on a level floor. Both corners must hold before and after the
    /// strike, with the old edge lifting clear. Requires positive friction
    /// and zero restitution. A second return or infeasible transfer
    /// rejects the entire step. A pause returns an empty report.
    pub fn step_returning_ankle(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<ReturningAnkleStep, PhysicsError> {
        if dt.is_zero() {
            return Ok(ReturningAnkleStep::default());
        }
        let (pair, start, ids) = self.ankle_pair(joint, plane, dt)?;
        if self.pending_joint_effort(joint).is_some() {
            return Err(unsupported());
        }
        let (end, sweep, report) = pair.edge_motion(start, dt.as_secs_f64(), Limit::Return)?;
        let impact = report
            .impact
            .and_then(|step| step.strike.impact)
            .map_or(0., |hit| hit.normal_impulse_ns);
        self.write_links(ids, end);
        self.publish_plane_hinge(joint, sweep);
        self.finish_plane_step(
            ids[1],
            plane,
            dt,
            report.motion.grip.tipping.slide.support.normal_impulse_ns + impact,
            true,
        );
        Ok(report)
    }
}

impl<'a> Edge<'a> {
    pub(super) fn gap_rate(&self, p: Path) -> f64 {
        let foot = self.links(p)[1];
        -2. * foot.w.cross(foot.q * self.center.with_z(0.)).z
    }

    // Find the first closing zero inside the accepted RK cell. Use the
    // same two half steps for the kinematics and the force quadrature.
    pub(super) fn closure(
        &self,
        p: Path,
        a: Sample,
        span: f64,
    ) -> Result<(f64, Path, Sample, Sample), PhysicsError> {
        let mut lo = 0.;
        let mut hi = span;
        let mut t = hi;
        for _ in 0..52 {
            let rk = |p, a| {
                integrate::rk(p, a, 0.5 * t, |state| {
                    self.sample(state, roll::Mode::Anchored)
                })
            };
            let (m, b) = rk(p, a)?;
            let (state, c) = rk(m, b)?;
            let gap = self.gap(state)?;
            let rate = self.gap_rate(state);
            if rate < 0.
                && gap.abs() <= 1e-12 * self.frame.half.length()
                && gap.abs() <= -rate * 2e-15
            {
                return Ok((t, state, b, c));
            }
            if gap > 0. {
                lo = t;
            } else {
                hi = t;
            }
            // Newton near a simple root, bisection if the tangent misses
            // the bracket. Keep the opening zero at the left out.
            let next = t - gap / rate;
            t = if next > lo && next < hi {
                next
            } else {
                0.5 * (lo + hi)
            };
        }
        // A small gap on its own does not locate a grazing event in time.
        Err(unresolved())
    }

    pub(super) fn transfer(
        &self,
        p: Path,
        time: f64,
    ) -> Result<(Edge<'a>, MovingAnkleStep), PhysicsError> {
        let pair = self.frame.pair;
        // Remove root-finding roundoff from the roll only. Reconstruct
        // both links about the old midpoint, preserving yaw and hinge pose.
        let q = self.links(p)[1].q;
        let flat = Rotation::from_xyzw(0., 0., q.z, q.w).normalize();
        let before = self.links_at(p, flat);
        let (after, hit) = pair.strike(before, time, Arrival::Rocking, pair.mu)?;
        let corners = hit.sole.ok_or_else(unresolved)?;
        let mask = if self.indices[0] ^ self.indices[1] == 1 {
            2
        } else {
            1
        };
        let indices = self.indices.map(|i| i ^ mask);
        if !hit.sticking
            || self.indices.iter().any(|&i| {
                corners[i].impact.outgoing_speed_m_s <= 0.
                    || corners[i].impact.normal_impulse_ns != 0.
            })
            || indices
                .iter()
                .any(|&i| !corners[i].sticking || corners[i].impact.normal_impulse_ns <= 0.)
        {
            return Err(unsupported());
        }
        let mut next = Edge::new(pair.slide_frame(after)?, indices)?;
        // Patch validation checked normal and tangential residuals at all
        // four corners. Remove the remaining roundoff on the two fixed points.
        let state = roll::Mode::Anchored.project(&next, next.initial(Path::default()));
        if next.gap_rate(state) <= 0. {
            return Err(unsupported());
        }
        let links = next.links_at(state, flat);
        next.frame = pair.slide_frame(links)?;
        Ok((next, hit))
    }
}
