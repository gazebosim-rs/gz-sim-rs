// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{Case, Metrics};
use glam::DVec3;
use serde::Serialize;

#[derive(Serialize)]
pub(super) struct Comparison {
    pub pass: bool,
    capture_tick_error: Option<u32>,
    placement_tick_error: Option<u32>,
    receiver_tick_error: u32,
    catch_impulse_error_ns: f64,
    max_path_error_before_receiver_m: f64,
    pub(super) max_path_error_full_m: f64,
    pub(super) final_position_error_m: f64,
}

pub(super) fn compare(case: Case, a: &Metrics, b: &Metrics) -> Comparison {
    let first = a.first_receiver_tick.min(b.first_receiver_tick) as usize;
    let distances: Vec<_> = a
        .parcel_history
        .iter()
        .zip(&b.parcel_history)
        .map(|(x, y)| DVec3::from_array(*x).distance((*y).into()))
        .collect();
    let peak = |values: &[f64]| values.iter().copied().fold(0.0_f64, f64::max);
    let approach = peak(&distances[..first.saturating_sub(1)]);
    let path = peak(&distances);
    let capture = a.catch_tick.zip(b.catch_tick).map(|(x, y)| x.abs_diff(y));
    let place = a.place_tick.zip(b.place_tick).map(|(x, y)| x.abs_diff(y));
    let impulse = (a.catch_pad_vertical_ns - b.catch_pad_vertical_ns).abs();
    let arrival = a.first_receiver_tick.abs_diff(b.first_receiver_tick);
    let weight = 9.81 * case.mass();
    let signals_ok = [a, b].iter().all(|m| {
        let speed = if case == Case::Falling {
            -m.fault_pad_v_m_s
        } else {
            m.fault_pad_v_m_s
        };
        speed > 0.12
            && m.airborne_ticks >= 25
            && m.detected_tick.is_some()
            && m.ballistic_velocity_error_m_s < 1e-6
            && m.last_jaw_force_n.iter().all(|f| *f < 0.02)
            && (m.last_deck_force_n + m.last_basin_force_n - weight).abs() < 0.01 * weight
    });
    let outcome = if case == Case::Miss {
        [a, b].iter().all(|m| {
            m.final_phase == "Missed"
                && m.catch_tick.is_none()
                && m.place_tick.is_none()
                && m.catch_pad_vertical_ns.abs() < 1e-6
        })
    } else {
        [a, b].iter().all(|m| {
            m.final_phase == "Placed"
                && m.last_deck_force_n > 0.99 * weight
                && m.catch_pad_vertical_ns > 0.02
        }) && capture.is_some_and(|n| n <= 25)
            && place.is_some_and(|n| n <= 50)
            && impulse < 0.005
            && path < 0.002
    };
    Comparison {
        pass: signals_ok && outcome && approach < 0.001 && arrival <= 35,
        capture_tick_error: capture,
        placement_tick_error: place,
        receiver_tick_error: arrival,
        catch_impulse_error_ns: impulse,
        max_path_error_before_receiver_m: approach,
        max_path_error_full_m: path,
        final_position_error_m: *distances.last().unwrap(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn held() -> Metrics {
        Metrics {
            fault_pad_v_m_s: 0.2,
            airborne_ticks: 30,
            detected_tick: Some(2),
            close_tick: Some(3),
            catch_tick: Some(4),
            place_tick: Some(6),
            max_airborne_drop_m: 0.003,
            catch_height_m: Some(0.4),
            ballistic_velocity_error_m_s: 0.,
            peak_reclosure_tactile_slip_m_s: 0.,
            catch_pad_vertical_ns: 0.06,
            last_deck_force_n: 1.962,
            last_basin_force_n: 0.,
            first_receiver_tick: 5,
            parcel_history: vec![[0.; 3]; 6],
            last_jaw_force_n: [0.; 2],
            last_parcel_m: [0.; 3],
            final_phase: "Placed".into(),
            p95_step_us: 25.,
        }
    }
    #[test]
    fn rejects_missing_events_and_unphysical_traces() {
        let good = held();
        assert!(compare(Case::Rising, &good, &good).pass);
        for bad in [
            Metrics {
                fault_pad_v_m_s: 0.,
                ..held()
            },
            Metrics {
                airborne_ticks: 0,
                ..held()
            },
            Metrics {
                detected_tick: None,
                ..held()
            },
            Metrics {
                ballistic_velocity_error_m_s: 0.2,
                ..held()
            },
            Metrics {
                last_jaw_force_n: [1.; 2],
                ..held()
            },
            Metrics {
                last_deck_force_n: 0.,
                ..held()
            },
            Metrics {
                catch_tick: None,
                ..held()
            },
            Metrics {
                place_tick: None,
                ..held()
            },
            Metrics {
                catch_pad_vertical_ns: 0.09,
                ..held()
            },
            Metrics {
                catch_pad_vertical_ns: 0.,
                ..held()
            },
            Metrics {
                parcel_history: vec![[1.; 3]; 6],
                ..held()
            },
            Metrics {
                final_phase: "Closing".into(),
                ..held()
            },
        ] {
            assert!(!compare(Case::Rising, &good, &bad).pass);
        }
        assert!(!compare(Case::Miss, &good, &good).pass);
    }
}
