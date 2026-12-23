// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{LOADED_IMPULSE_NS, PLANTED_EXTENSION_M, PLANTED_MINIMUM_SHARE, RISE_MS, trajectory};
use glam::DVec3;
use serde::Serialize;

const LOADED_DELAY_MS: f64 = 17.;

/// The partial catch needs a bounded handoff before the plan comes to rest.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum PartialHandoff {
    #[default]
    Continuing,
    FourStepsThenStand,
    ThreeStepsThenStand,
    TwoStepsThenStand,
    StepThenStand,
    Stand,
}

impl PartialHandoff {
    pub(super) fn for_step(step: u16, count: u16) -> Self {
        match count.checked_sub(step) {
            Some(1) => Self::Stand,
            Some(2) => Self::StepThenStand,
            Some(3) => Self::TwoStepsThenStand,
            Some(4) => Self::ThreeStepsThenStand,
            Some(5) => Self::FourStepsThenStand,
            _ => Self::Continuing,
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct ReboundGains {
    pub(super) reaction: f64,
    pub(super) vertical: f64,
    pub(super) lateral: f64,
    pub(super) walking_partial: bool,
}

impl ReboundGains {
    pub(super) fn from_peak(peak_ns: f64, weight_impulse_ns: f64) -> Self {
        // Use the peak of the reloading pulse, in units of the body's one-tick
        // weight. Deflection scales with the square root of available overload.
        // Vertical follow-through is reserved for a catch above twice body weight.
        let excess = (peak_ns / weight_impulse_ns - 1.).max(0.);
        Self {
            reaction: (excess / 1.25).clamp(0., 1.).sqrt(),
            vertical: (2. * (excess - 1.)).clamp(0., 1.),
            lateral: (2. * excess).clamp(0., 1.),
            walking_partial: false,
        }
    }
}

/// Additional motor references during the planted transfer following a repeated compression.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct SettlingSupportAdjustment {
    /// Signed additional swing-leg height in metres. Positive raises the foot.
    pub height_adjustment_m: f64,
    /// Signed lateral swing-leg displacement in metres, positive along its local left axis.
    pub lateral_adjustment_m: f64,
}

impl SettlingSupportAdjustment {
    pub(super) fn measured(
        age: f64,
        release: f64,
        com_vz_m_s: f64,
        origin_velocity_m_s: DVec3,
        impulse_ns: f64,
        weight_impulse_ns: f64,
    ) -> Self {
        // Briefly yield to incoming speed and normal impulse, then damp the loaded
        // foot laterally. During release, damp vertical motion as planting extension falls.
        const APPROACH_S: f64 = 0.00005;
        const NORMAL_COMPLIANCE_M_PER_NS: f64 = 0.000032;
        const LATERAL_DAMPING_S: f64 = 0.033;
        const RELEASE_DAMPING_S: f64 = 0.002;
        let transition = trajectory::ramp(age, 22, 75);
        let early = 1. - transition;
        let early_height = (APPROACH_S * (-com_vz_m_s).max(0.)
            + NORMAL_COMPLIANCE_M_PER_NS * impulse_ns.min(weight_impulse_ns))
        .clamp(-PLANTED_EXTENSION_M, PLANTED_EXTENSION_M)
            * early;
        let late = transition * release;
        let load = (impulse_ns / weight_impulse_ns).clamp(0., 1.);
        let release_height = (-RELEASE_DAMPING_S * origin_velocity_m_s.z)
            .clamp(-PLANTED_EXTENSION_M, PLANTED_EXTENSION_M)
            * late
            * (1. - release).powi(2);
        let lateral_adjustment_m =
            (-LATERAL_DAMPING_S * origin_velocity_m_s.y * load).clamp(-0.004, 0.004) * late;
        Self {
            height_adjustment_m: release_height + early_height,
            lateral_adjustment_m,
        }
    }
}

/// Integrated normal reaction over the contiguous loaded samples of the return.
#[derive(Clone, Copy)]
pub(super) struct Compression {
    start: u64,
    impulse_ns: f64,
}

/// Contact history after the descending foot stops actively seeking the tread.
#[derive(Clone, Copy, Default)]
pub(super) enum FirstReturn {
    #[default]
    Awaiting,
    Loading {
        pulse: Compression,
        peak_ns: f64,
    },
    Unloading {
        pulse: Compression,
        delay_ms: f64,
        trough_ns: f64,
    },
    Settling(u64),
    Reloading {
        pulse: Compression,
        delay_ms: f64,
        peak_ns: f64,
    },
    WatchingRecoil {
        start: u64,
        delay_ms: f64,
        gains: ReboundGains,
        recoiled: bool,
    },
    SettlingAfterReload {
        start: u64,
        delay_ms: f64,
        gains: ReboundGains,
    },
    Ineligible,
}

impl FirstReturn {
    pub(super) fn observe(
        &mut self,
        tick: u64,
        impulse_ns: f64,
        weight_impulse_ns: f64,
        handoff: PartialHandoff,
    ) -> Option<u64> {
        // A weak but positive reaction distinguishes unloading from an open patch.
        // Remember whether the patch compressed again before it reached this state.
        if impulse_ns > LOADED_IMPULSE_NS {
            match self {
                Self::Loading { pulse, .. }
                | Self::Unloading { pulse, .. }
                | Self::Reloading { pulse, .. } => pulse.impulse_ns += impulse_ns,
                _ => {}
            }
        }
        *self = match *self {
            Self::Awaiting if impulse_ns > LOADED_IMPULSE_NS => Self::Loading {
                pulse: Compression {
                    start: tick,
                    impulse_ns,
                },
                peak_ns: impulse_ns,
            },
            Self::Loading { .. } | Self::Unloading { .. } | Self::Reloading { .. }
                if impulse_ns <= 0. =>
            {
                Self::Ineligible
            }
            Self::Loading { pulse, .. } | Self::Unloading { pulse, .. }
                if impulse_ns <= LOADED_IMPULSE_NS =>
            {
                Self::Settling(pulse.start)
            }
            Self::Loading { pulse, peak_ns } if impulse_ns < peak_ns - LOADED_IMPULSE_NS => {
                // A first touch that supplied little of the requested support can
                // still be grazing. Give the next compression more time before
                // changing the motor, up to the ordinary 22 ms rise time.
                let share = (peak_ns / (PLANTED_MINIMUM_SHARE * weight_impulse_ns)).clamp(0., 1.);
                let delay_ms =
                    LOADED_DELAY_MS + (RISE_MS as f64 - LOADED_DELAY_MS) * (1. - share * share);
                Self::Unloading {
                    pulse,
                    delay_ms,
                    trough_ns: impulse_ns,
                }
            }
            Self::Loading { pulse, peak_ns } => Self::Loading {
                pulse,
                peak_ns: peak_ns.max(impulse_ns),
            },
            Self::Unloading {
                pulse,
                delay_ms,
                trough_ns,
            } if impulse_ns > trough_ns + LOADED_IMPULSE_NS => Self::Reloading {
                pulse,
                delay_ms,
                peak_ns: impulse_ns,
            },
            Self::Unloading {
                pulse,
                delay_ms,
                trough_ns,
            } => Self::Unloading {
                pulse,
                delay_ms,
                trough_ns: trough_ns.min(impulse_ns),
            },
            Self::Reloading {
                pulse,
                delay_ms,
                peak_ns,
            } if impulse_ns <= LOADED_IMPULSE_NS => {
                let standing_impulse_ns = weight_impulse_ns * (tick - pulse.start) as f64;
                let equal_share_ns = 0.5 * standing_impulse_ns;
                let mut gains = ReboundGains::from_peak(peak_ns, weight_impulse_ns);
                let delay_ms = if pulse.impulse_ns >= equal_share_ns && peak_ns >= weight_impulse_ns
                {
                    delay_ms
                } else if handoff != PartialHandoff::Continuing
                    && pulse.impulse_ns >= PLANTED_MINIMUM_SHARE * standing_impulse_ns
                    && peak_ns >= 2. * weight_impulse_ns
                {
                    // A partial catch can carry its planned share, then unload sharply.
                    // Two standing weights correspond to an upward acceleration of g
                    // for the whole mass. Scale knee compliance by the observed overload
                    // and the fraction of an equal-share catch, with a bounded motor gain.
                    let fraction = pulse.impulse_ns / equal_share_ns;
                    let overload = peak_ns / weight_impulse_ns - 1.;
                    let rise_margin_ms = RISE_MS as f64 - LOADED_DELAY_MS;
                    if handoff == PartialHandoff::Stand {
                        gains.reaction = (overload * fraction).min(1.5);
                        LOADED_DELAY_MS + rise_margin_ms * (1. - fraction)
                    } else {
                        // Bound the moving knee more tightly and reserve at least a
                        // quarter of the remaining motor rise for the other leg.
                        gains.walking_partial = true;
                        gains.reaction = (overload * fraction.sqrt()).min(1.375);
                        LOADED_DELAY_MS + rise_margin_ms * (1. - fraction).max(0.25)
                    }
                } else {
                    *self = Self::Ineligible;
                    return None;
                };
                Self::WatchingRecoil {
                    recoiled: false,
                    start: pulse.start,
                    delay_ms,
                    gains,
                }
            }
            Self::Reloading {
                pulse,
                delay_ms,
                peak_ns,
            } => Self::Reloading {
                pulse,
                delay_ms,
                peak_ns: peak_ns.max(impulse_ns),
            },
            phase => phase,
        };
        match *self {
            Self::Settling(start) => Some(tick - start + 1),
            _ => None,
        }
    }
    pub(super) fn observe_recoil(&mut self, tick: u64, vertical_speed_m_s: f64) {
        let Self::WatchingRecoil {
            start,
            delay_ms,
            gains,
            recoiled,
        } = *self
        else {
            return;
        };
        let elapsed_ms = (tick - start + 1) as f64;
        if elapsed_ms <= delay_ms {
            // A sole still rising fast enough to traverse the planting stroke in
            // two motor rise times is rebounding after the catch.
            let recoil_speed_m_s = PLANTED_EXTENSION_M / (2. * RISE_MS as f64 * 0.001);
            *self = Self::WatchingRecoil {
                start,
                delay_ms,
                gains,
                recoiled: recoiled || vertical_speed_m_s > recoil_speed_m_s,
            };
        } else if recoiled {
            *self = Self::SettlingAfterReload {
                start,
                delay_ms,
                gains,
            };
        } else {
            *self = Self::Ineligible;
        }
    }
}
