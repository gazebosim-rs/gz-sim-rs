// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::fixture::START;
use serde::Serialize;
#[derive(Clone, Copy, Serialize)]
pub struct Sample {
    pub pad_z_m: f64,
    pub jaw_x_m: [f64; 2],
    pub ball_m: [f64; 2],
    pub normal_ns: [f64; 3],
    pub upward_pad_ns: f64,
}
impl Sample {
    fn relative_z(self) -> f64 {
        self.ball_m[1] - self.pad_z_m
    }
    fn gripping(self) -> bool {
        self.normal_ns[0].min(self.normal_ns[1]) > 0.00001
    }
}
pub fn quantile(rows: &[u64], p: usize) -> u64 {
    let mut v = rows.to_vec();
    v.sort_unstable();
    v[(v.len() * p).div_ceil(100) - 1]
}
#[derive(Debug, Serialize)]
pub struct Measures {
    pub suspended_at_start: bool,
    pub onset_ms: Option<u64>,
    pub onset_pad_normal_n: Option<[f64; 2]>,
    pub onset_pad_up_n: Option<f64>,
    pub contact_loss_ms: Option<u64>,
    pub table_return_ms: Option<u64>,
    pub terminal_clearance_m: f64,
    pub peak_downward_relative_travel_m: f64,
    pub relative_travel_while_gripped_m: f64,
    pub pad_normal_ns: [f64; 2],
    pub upward_pad_ns: f64,
    pub table_up_ns: f64,
}
pub fn measure(rows: &[Sample]) -> Measures {
    let base = rows[START as usize];
    let airborne = base.gripping() && base.ball_m[1] - 0.022 > 0.08 && base.normal_ns[2] < 1e-8;
    let mut result = Measures {
        suspended_at_start: airborne,
        onset_ms: None,
        onset_pad_normal_n: None,
        onset_pad_up_n: None,
        contact_loss_ms: None,
        table_return_ms: None,
        terminal_clearance_m: rows.last().unwrap().ball_m[1] - 0.022,
        peak_downward_relative_travel_m: 0.,
        relative_travel_while_gripped_m: 0.,
        pad_normal_ns: [0.; 2],
        upward_pad_ns: 0.,
        table_up_ns: 0.,
    };
    let mut falling = 0;
    for i in START as usize + 1..rows.len() {
        let s = rows[i];
        let delta = base.relative_z() - s.relative_z();
        result.peak_downward_relative_travel_m = result.peak_downward_relative_travel_m.max(delta);
        if s.gripping() && rows[i - 1].gripping() {
            result.relative_travel_while_gripped_m +=
                (s.relative_z() - rows[i - 1].relative_z()).abs();
        }
        for j in 0..2 {
            result.pad_normal_ns[j] += s.normal_ns[j];
        }
        result.upward_pad_ns += s.upward_pad_ns;
        result.table_up_ns += s.normal_ns[2];
        if airborne {
            falling = if delta >= 0.0001 && s.gripping() && s.normal_ns[2] < 1e-8 {
                falling + 1
            } else {
                0
            };
            if falling == 3 && result.onset_ms.is_none() {
                let first = i - 2;
                result.onset_ms = Some(first as u64);
                result.onset_pad_normal_n = Some([
                    rows[first].normal_ns[0] * 1000.,
                    rows[first].normal_ns[1] * 1000.,
                ]);
                result.onset_pad_up_n = Some(rows[first].upward_pad_ns * 1000.);
            }
            if !s.gripping() {
                result.contact_loss_ms.get_or_insert(i as u64);
            }
            if s.normal_ns[2] > 1e-6 {
                result.table_return_ms.get_or_insert(i as u64);
            }
        }
    }
    result
}
