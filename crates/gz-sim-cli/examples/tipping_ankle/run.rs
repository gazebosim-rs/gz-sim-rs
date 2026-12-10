// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Shared Bevy recording and verification of a moving support edge.
use super::*;
#[derive(Serialize)]
pub(super) struct GripFrame {
    #[serde(flatten)]
    pub(super) times: GripTimes,
    pub(super) gripping_corner: Option<usize>,
    expected_gripping_corner: Option<usize>,
    pub(super) corner_positions_m: [[f64; 3]; 4],
    expected_corner_positions_m: [[f64; 3]; 4],
    pub(super) corner_speeds_m_s: [f64; 4],
    expected_corner_speeds_m_s: [f64; 4],
    pub(super) corner_utilization: [f64; 4],
    expected_corner_utilization: [f64; 4],
}
fn utilization(c: Case, n: [f64; 4], t: [[f64; 3]; 4]) -> [f64; 4] {
    std::array::from_fn(|j| {
        if n[j] > 0. {
            DVec3::from(t[j]).length() / (c.mu * n[j])
        } else {
            0.
        }
    })
}
impl GripFrame {
    fn new(
        c: Case,
        s: Observation,
        state: State,
        h: &FreeAnkleSlide,
        corner: Option<usize>,
        times: GripTimes,
    ) -> Result<Self> {
        let (p, v, q, w) = state.bodies(c)[0];
        let observed = DQuat::from_array(s.foot.orientation);
        let offsets = SOLE.map(|r| observed * DVec3::from(r));
        let expected = SOLE.map(|r| q * DVec3::from(r));
        let f = if h.support.duration_s > 0. {
            state.end_forces(c)?
        } else {
            [DVec3::ZERO; 4]
        };
        Ok(Self {
            times,
            gripping_corner: corner,
            expected_gripping_corner: state.grip,
            corner_positions_m: offsets.map(|r| (DVec3::from(s.foot.position) + r).to_array()),
            expected_corner_positions_m: expected.map(|r| (p + r).to_array()),
            corner_speeds_m_s: offsets.map(|r| {
                (DVec3::from(s.foot.velocity) + DVec3::from(s.foot.angular_velocity).cross(r))
                    .length()
            }),
            expected_corner_speeds_m_s: expected.map(|r| (v + w.cross(r)).length()),
            corner_utilization: utilization(c, h.support.corner_forces_n, h.corner_tractions_n),
            expected_corner_utilization: utilization(
                c,
                f.map(|u| u.z),
                f.map(|u| u.with_z(0.).to_array()),
            ),
        })
    }
}
#[derive(Serialize)]
pub(super) struct AnchorFrame {
    #[serde(flatten)]
    pub(super) times: AnchorTimes,
    pub(super) anchored: bool,
    expected_anchored: bool,
}
#[derive(Serialize)]
pub(super) struct Tick {
    #[serde(flatten)]
    pub(super) rebound: Option<oracle::jump::Pair>,
    #[serde(flatten)]
    pub(super) anchor: Option<AnchorFrame>,
    #[serde(flatten)]
    pub(super) grip: Option<GripFrame>,
    #[serde(flatten)]
    pub(super) frame: Frame<Contact>,
    pub(super) time_s: f64,
    pub(super) expected_time_s: f64,
    pub(super) reached_edge: bool,
    pub(super) edge_time_s: Option<f64>,
    pub(super) expected_edge_time_s: Option<f64>,
    pub(super) edge_corners: Option<[usize; 2]>,
    pub(super) roll_rad: f64,
    pub(super) expected_roll_rad: f64,
    pub(super) expected_gaps_m: [f64; 4],
    pub(super) pitch_rad: f64,
    pub(super) yaw_rad: f64,
    pub(super) expected_pitch_rad: f64,
    pub(super) expected_yaw_rad: f64,
    pub(super) expected_foot_position_m: [f64; 3],
    pub(super) expected_shank_position_m: [f64; 3],
    pub(super) com_m: [f64; 3],
    pub(super) expected_com_m: [f64; 3],
    pub(super) cumulative_loss_j: f64,
    pub(super) expected_cumulative_loss_j: f64,
    pub(super) cumulative_slip_m: f64,
    pub(super) expected_cumulative_slip_m: f64,
}
pub(super) fn trial(c: Case) -> Result<Trial> {
    let mut count = 0;
    let mut p = Player::new(c)?;
    let mut state = State::initial(c);
    let mut errors = Errors::default();
    let mut prev = p.read()?;
    let initial_energy = measure::energy(prev);
    let (mut slip, mut loss, mut expected_slip, mut expected_loss) = (0., 0., 0., 0.);
    let mut samples = Vec::new();
    let mut edge = None;
    let mut grip = None;
    let mut anchor = None;
    let mut returned = None;
    for ns in (0..=horizon(c)).step_by(c.step() as usize) {
        let step = if ns == 0 {
            StepReport::default()
        } else {
            p.advance().map_err(|e| format!("at {ns} ns: {e}"))?
        };
        let (report, strike) = unpack(step);
        let mut pair = oracle::jump::Pair::default();
        let corner = report.grip.gripping_corner;
        let capture = report.grip.grip_time_s;
        let step = report.grip.tipping;
        let mut anchor_times = AnchorTimes {
            anchor_time_s: report.anchor_time_s,
            expected_anchor_time_s: None,
        };
        let h = step.slide;
        let s = p.read()?;
        let (mut time, mut expected_time) = (0., 0.);
        let mut support = None;
        let mut event = None;
        let mut times = GripTimes {
            grip_time_s: capture,
            expected_grip_time_s: None,
        };
        if ns != 0 {
            let expected = state.advance(c, 20e-6)?;
            let start = (ns - c.step()) as f64 * 1e-9;
            time = start + h.support.duration_s;
            expected_time = start + expected.duration;
            pair = oracle::jump::compare(c, &expected, strike)?;
            if let (Some(hit), Some(reference)) = (pair.impact, pair.expected_impact) {
                count += 1;
                if count > MAX_IMPACTS {
                    return Err("repeated sole return".into());
                }
                returned.get_or_insert((start + hit.time_s, start + reference.time_s));
                loss += hit.energy_loss_j;
                expected_loss += reference.energy_loss_j;
            }
            if !p
                .backend()?
                .normal_reaction_on(p.body, p.plane)?
                .is_some_and(|n| n.loaded_at_end)
            {
                return Err("no support at final state".into());
            }
            support = Some(
                errors
                    .load(c, &h, prev, s, &expected)
                    .map_err(|e| format!("at {ns} ns: {e}"))?,
            );
            state = expected.end;
            event = expected.event;
            times.expected_grip_time_s = expected.capture;
            expected.verify_grip(corner, capture)?;
            expected.verify_anchor(report.anchored, report.anchor_time_s)?;
            anchor_times.expected_anchor_time_s = expected.anchor;
            if let (Some(t), Some(r)) = (report.anchor_time_s, expected.anchor)
                && anchor.replace((start + t, start + r)).is_some()
            {
                return Err("repeated second stop".into());
            }
            if let (Some(t), Some(r)) = (capture, expected.capture)
                && grip.replace((start + t, start + r)).is_some()
            {
                return Err("repeated grip".into());
            }
            if let Some(relative) = expected.verify(c, &step)?
                && edge
                    .replace((
                        start + relative,
                        start + event.ok_or("missing reference transition")?,
                    ))
                    .is_some()
            {
                return Err("repeated edge transition".into());
            }
            slip += h.support.slip_distance_m;
            loss += h.support.friction_loss_j;
            expected_slip += state.slip;
            expected_loss += state.loss;
            straight(c, ns, s)?;
        }
        errors.motion(c, s, state, initial_energy - loss)?;
        check("cumulative slip", slip - expected_slip, 1e-9)?;
        check("cumulative loss", loss - expected_loss, 1e-8)?;
        let q = DQuat::from_array(s.foot.orientation);
        let leg = DQuat::from_array(s.leg.orientation);
        let x = q * DVec3::X;
        let z = q.conjugate() * (leg * DVec3::Z);
        let mut frame = Frame::new(ns, s, strike.unwrap_or_default(), support, 0., 0.);
        frame.axis = (q * DVec3::Y).into();
        frame.anchor_m = (DVec3::from(s.leg.position) - c.leg_arm() * (leg * DVec3::Z)).into();
        frame.mean_hinge_force_n = h.mean_hinge_force_n;
        let [foot, shank] = state.bodies(c);
        samples.push(Tick {
            rebound: RETURN.then_some(pair),
            anchor: ANCHOR.then_some(AnchorFrame {
                times: anchor_times,
                anchored: report.anchored,
                expected_anchored: state.anchored,
            }),
            grip: if CAPTURE {
                Some(GripFrame::new(c, s, state, &h, corner, times)?)
            } else {
                None
            },
            frame,
            time_s: time,
            expected_time_s: expected_time,
            reached_edge: h.reached_edge,
            edge_time_s: step.edge_time_s,
            expected_edge_time_s: event,
            edge_corners: step.edge_corners,
            roll_rad: (q * DVec3::Y).z.atan2((q * DVec3::Z).z),
            expected_roll_rad: state.roll,
            expected_gaps_m: SOLE.map(|r| foot.0.z + (foot.2 * DVec3::from(r)).z),
            pitch_rad: z.x.atan2(z.z),
            yaw_rad: x.y.atan2(x.x),
            expected_pitch_rad: state.q.z,
            expected_yaw_rad: state.q.w,
            expected_foot_position_m: foot.0.into(),
            expected_shank_position_m: shank.0.into(),
            com_m: ((MF * DVec3::from(s.foot.position) + ML * DVec3::from(s.leg.position)) / M)
                .into(),
            expected_com_m: ((MF * foot.0 + ML * shank.0) / M).into(),
            cumulative_loss_j: loss,
            expected_cumulative_loss_j: expected_loss,
            cumulative_slip_m: slip,
            expected_cumulative_slip_m: expected_slip,
        });
        prev = s;
    }
    let mut trace = record(c, &p, errors, edge, samples)?;
    if RETURN {
        if returned.is_some()
            != (c.edge && !matches!(c.name, "tipping_only" | "single_grip" | "anchored_only"))
        {
            return Err("wrong sole return classification".into());
        }
        trace.rebound = Some(ReturnTimes {
            impact_time_s: returned.map(|v| v.0),
            expected_impact_time_s: returned.map(|v| v.1),
        });
    }
    if ANCHOR {
        if anchor.is_some() != (c.edge && !matches!(c.name, "tipping_only" | "single_grip")) {
            return Err("wrong second stop classification".into());
        }
        trace.anchor = Some(AnchorTimes {
            anchor_time_s: anchor.map(|x| x.0),
            expected_anchor_time_s: anchor.map(|x| x.1),
        });
    }
    if CAPTURE {
        if grip.is_some() != (c.edge && c.name != "tipping_only") {
            return Err("wrong capture classification".into());
        }
        trace.grip = Some(GripTimes {
            grip_time_s: grip.map(|x| x.0),
            expected_grip_time_s: grip.map(|x| x.1),
        });
    }
    Ok(trace)
}
