// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Continue the same command on a sliding edge after the opposite side unloads.
use super::*;

/// One complete sliding interval, including any transition to an edge.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct TippingAnkleStep {
    /// Forces at the end and impulses integrated across both parts.
    /// Here `reached_edge` is true only in the transition interval.
    pub slide: FreeAnkleSlide,
    /// Seconds from the start of this call until the flat phase ends.
    /// A transition at the right endpoint belongs to the next call,
    /// which reports zero for entry from that flat boundary.
    pub edge_time_s: Option<f64>,
    /// Indices of the two supported corners at the end, in ascending
    /// sole order. Absent when still in flat support or paused.
    pub edge_corners: Option<[usize; 2]>,
}

impl RapierBackend {
    /// Slide through the first loss of flat support and keep both
    /// endpoints of the loaded edge on the plane. Requires an isolated
    /// unpowered ankle, positive friction, vertical gravity and no bounce.
    /// Sticking, a return strike or release of a loaded endpoint rejects
    /// the entire interval. A pause leaves the last reactions untouched.
    pub fn step_tipping_ankle(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<TippingAnkleStep, PhysicsError> {
        if dt.is_zero() {
            return Ok(TippingAnkleStep::default());
        }
        let (pair, start, ids) = self.ankle_pair(joint, plane, dt)?;
        if self.pending_joint_effort(joint).is_some() {
            return Err(unsupported());
        }
        let (end, sweep, report) = pair.tip(start, dt.as_secs_f64())?;
        self.write_links(ids, end);
        self.publish_plane_hinge(joint, sweep);
        self.finish_plane_step(
            ids[1],
            plane,
            dt,
            report.slide.support.normal_impulse_ns,
            true,
        );
        Ok(report)
    }
}

mod recontact;
pub use recontact::{ReturningAnkleStep, RockingAnkleSequence};
mod anchor;
pub use anchor::AnchoredAnkleStep;
mod dynamics;
mod pin;
pub use pin::GrippingAnkleStep;
mod roll;

const EDGES: [[usize; 2]; 4] = [[0, 1], [2, 3], [0, 2], [1, 3]];

// Coordinates for an edge interval. The midpoint is constrained to
// the plane and the line joining the endpoints stays horizontal.
struct Edge<'a> {
    frame: Slide<'a>,
    indices: [usize; 2],
    center: Vector,
    axis: Vector,
}

impl Ankle {
    pub(in super::super) fn tip(
        &self,
        start: Links,
        dt: f64,
    ) -> Result<(Links, f64, TippingAnkleStep), PhysicsError> {
        let (end, sweep, report) = self.advance_edge(start, dt, Limit::Sliding)?;
        Ok((end, sweep, report.grip.tipping))
    }

    pub(in super::super) fn advance_edge(
        &self,
        start: Links,
        dt: f64,
        limit: Limit,
    ) -> Result<(Links, f64, AnchoredAnkleStep), PhysicsError> {
        let (end, sweep, report) = self.edge_motion(start, dt, limit)?;
        Ok((end, sweep, report.motion))
    }

    pub(in super::super) fn edge_motion(
        &self,
        start: Links,
        dt: f64,
        limit: Limit,
    ) -> Result<(Links, f64, ReturningAnkleStep), PhysicsError> {
        self.integrate_edges(start, dt, limit, None)
    }

    fn integrate_edges(
        &self,
        start: Links,
        dt: f64,
        limit: Limit,
        mut sequence: Option<&mut Vec<MovingAnkleStep>>,
    ) -> Result<(Links, f64, ReturningAnkleStep), PhysicsError> {
        let frame = self.slide_frame(start)?;
        let foot = start[1];
        let (mut edge, flat, at) =
            if foot.q.x == 0. && foot.q.y == 0. && foot.w.with_z(0.) == Vector::ZERO {
                let p = frame.flat_path()?;
                let tol = 1e-12 * self.mass * (-self.model[1].acceleration.z);
                let (flat, last, elapsed, boundary) = frame.advance(p, dt, true)?;
                let state = frame.links(flat);
                if !boundary || dt - elapsed <= 8. * f64::EPSILON * dt {
                    let (end, sweep, slide) = frame.finish(state, flat, last, dt, false)?;
                    return Ok((
                        end,
                        sweep,
                        ReturningAnkleStep {
                            impact: None,
                            motion: AnchoredAnkleStep {
                                grip: GrippingAnkleStep {
                                    tipping: TippingAnkleStep {
                                        slide,
                                        ..Default::default()
                                    },
                                    ..Default::default()
                                },
                                ..Default::default()
                            },
                        },
                    ));
                }
                // Exactly one unloaded side selects the opposite edge.
                // Two at once would leave only a single supported vertex.
                let mut free = last.sides.iter().enumerate().filter(|&(_, &n)| n <= tol);
                let i = free.next().ok_or_else(unresolved)?.0;
                if free.next().is_some() {
                    return Err(unresolved());
                }
                let edge = Edge::new(self.slide_frame(state)?, EDGES[i ^ 1])?;
                (edge, flat, Some(elapsed))
            } else {
                // A flat foot can already be pivoting. At zero tilt
                // select the low edge by the vertical velocity gradient.
                let gradient = |axis| {
                    let e = foot.q * axis;
                    if foot.q.x == 0. && foot.q.y == 0. {
                        foot.w.cross(e).z
                    } else {
                        e.z
                    }
                };
                let x = gradient(Vector::X);
                let y = gradient(Vector::Y);
                let i = if x.abs() > y.abs() {
                    2 + usize::from(x < 0.)
                } else {
                    usize::from(y < 0.)
                };
                // At exact closure both sides are level. The closing side
                // has negative vertical speed, the old support stays still.
                let incoming =
                    limit == Limit::Return && foot.q.x == 0. && foot.q.y == 0. && foot.v.z < 0.;
                (
                    Edge::new(frame, EDGES[i ^ usize::from(incoming)])?,
                    Path::default(),
                    None,
                )
            };
        let remaining = dt - at.unwrap_or(0.);
        let roll::Interval {
            mut p,
            mut last,
            mut return_time,
            grip_time,
            corner,
            anchor_time,
            anchored,
        } = edge.advance(remaining, flat, limit)?;
        let mut impact = None;
        let mut elapsed = at.unwrap_or(0.);
        let mut swept = 0.;
        while let Some(t) = return_time {
            let when = (elapsed + t).min(dt);
            // The very first event may lie at the left boundary. Do not
            // silently exhaust the command on an accumulation of bounces.
            if impact.is_some() && when <= elapsed {
                return Err(unresolved());
            }
            let (opposite, hit) = edge.transfer(p, when)?;
            impact = Some(hit);
            if let Some(events) = &mut sequence {
                if events.len() == 64 {
                    return Err(unresolved());
                }
                events.push(hit);
            }
            p.hinge += Vector::from(hit.strike.hinge_impulse_ns);
            swept += p.turn.y;
            edge = opposite;
            elapsed = when;
            let next = if sequence.is_some() {
                Limit::Return
            } else {
                Limit::Both
            };
            let tail = edge.advance(dt - when, p, next)?;
            if !tail.anchored {
                return Err(unresolved());
            }
            last = tail.last;
            p = tail.p;
            return_time = tail.return_time;
        }
        let indices = edge.indices;
        let end = edge.links(p);
        p.turn.y += swept;
        p.turn.y += flat.turn.y;
        let (end, sweep, mut slide) = edge.frame.finish(end, p, last, dt, at.is_some())?;
        slide.support.sticking = anchored;
        Ok((
            end,
            sweep,
            ReturningAnkleStep {
                impact,
                motion: AnchoredAnkleStep {
                    anchored,
                    anchor_time_s: anchor_time.map(|t| (at.unwrap_or(0.) + t).min(dt)),
                    grip: GrippingAnkleStep {
                        tipping: TippingAnkleStep {
                            slide,
                            edge_time_s: at,
                            edge_corners: Some(indices),
                        },
                        grip_time_s: grip_time.map(|t| (at.unwrap_or(0.) + t).min(dt)),
                        gripping_corner: corner.map(|i| indices[i]),
                    },
                },
            },
        ))
    }
}

impl<'a> Edge<'a> {
    fn new(frame: Slide<'a>, indices: [usize; 2]) -> Result<Self, PhysicsError> {
        let m = &frame.pair.model[1];
        let foot = frame.start[1];
        let [a, b] = indices.map(|i| m.corners[i]);
        let axis = (b - a).normalize();
        for c in [a, b] {
            let vz = foot.w.cross(foot.q * c).z;
            if m.gap(foot, c).abs() > m.tolerance
                || (foot.v.z + vz).abs() > 1e-11 * (1. + vz.abs() + foot.v.z.abs())
            {
                return Err(unsupported());
            }
        }
        Ok(Self {
            frame,
            indices,
            center: 0.5 * (a + b),
            axis,
        })
    }

    fn initial(&self, flat: Path) -> Path {
        let [s, f] = self.frame.start;
        let rate = Vector::new(
            f.w.dot(f.q * self.axis),
            (s.w - f.w).dot(f.q * Vector::Y),
            f.w.z,
        );
        Path {
            travel: Vector::ZERO,
            velocity: (f.v + f.w.cross(f.q * self.center)).with_z(0.),
            turn: Vector::ZERO,
            rate,
            ..flat
        }
    }

    fn links(&self, p: Path) -> Links {
        let start = self.frame.start[1];
        let q = (Rotation::from_rotation_z(p.turn.z)
            * start.q
            * Rotation::from_axis_angle(self.axis, p.turn.x))
        .normalize();
        self.links_at(p, q)
    }

    fn links_at(&self, p: Path, q: Rotation) -> Links {
        let start = self.frame.start[1];
        let pair = self.frame.pair;
        let w = p.rate.z * Vector::Z + p.rate.x * (q * self.axis);
        let r = q * self.center;
        let center = (start.x + start.q * self.center + p.travel).with_z(pair.model[1].floor);
        let foot = State {
            x: center - r,
            v: p.velocity - w.cross(r),
            q,
            w,
        };
        let leg_q = (q * Rotation::from_rotation_y(p.turn.y) * self.frame.relative).normalize();
        let leg_w = w + p.rate.y * (q * Vector::Y);
        let a = q * pair.arms[1];
        let b = leg_q * pair.arms[0];
        let leg = State {
            x: foot.x + (b - a),
            v: foot.v + leg_w.cross(b) - w.cross(a),
            q: leg_q,
            w: leg_w,
        };
        [leg, foot]
    }
}
