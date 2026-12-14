// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
fn sample(tick_ms: usize, load: [f64; 2]) -> Observation {
    Observation {
        tick_ms,
        foot_positions_m: [[tick_ms as f64, 0., 0.]; 2],
        orientation_xyzw: [[0., 0., 0., 1.]; 2],
        foot_com_velocities_m_s: [[0.; 3]; 2],
        foot_angular_velocities_rad_s: [[0.; 3]; 2],
        vertical_ground_impulses_ns: load,
        com_m: [0.; 3],
        com_velocity_m_s: [0.; 3],
        lowest_sole_z_m: [0.; 2],
        target_x_m: None,
        horizontal_correction_m: None,
        soft_height_adjustment_m: None,
        planted_transfer: None,
    }
}
#[test]
fn windows_include_the_first_loaded_tick_and_preserve_stance_load() {
    let mut rows: Vec<_> = (0..=100).map(|k| sample(k, [0.1, 0.5])).collect();
    rows[1].vertical_ground_impulses_ns = [0.3, 0.];
    let window = Window::measure(&rows, 1, 20, 0).unwrap();
    assert!((window.impulses_ns[0] - 2.2).abs() < 1e-12);
    assert_eq!(window.impulses_ns[1], 9.5);
    assert_eq!(window.both_loaded_ms, 19);
    assert_eq!(window.foot_displacement_m[1], [20., 0., 0.]);
    assert_eq!(window.end_ms_inclusive, 20);
    assert!(Window::measure(&rows, 2, 100, 0).is_err());
    assert!(Window::measure(&rows, 0, 20, 0).is_err());
    assert!(Window::measure(&rows, 1, 0, 0).is_err());
    rows[10].tick_ms += 1;
    assert!(Window::measure(&rows, 1, 20, 0).is_err());
    rows[10].tick_ms -= 1;
    rows[3].vertical_ground_impulses_ns[1] = f64::NAN;
    assert!(Window::measure(&rows, 1, 20, 0).is_err());
    assert!(Window::measure(&[sample(0, [0.; 2]), sample(1, [0.; 2])], 1, 1, 0).is_err());
}
#[test]
fn an_early_touch_does_not_hide_later_loading() {
    let mut rows: Vec<_> = (0..=100).map(|k| sample(k, [0., 0.75])).collect();
    rows[1].vertical_ground_impulses_ns = [0.025, 0.75];
    for row in &mut rows[51..71] {
        row.vertical_ground_impulses_ns = [0.5, 0.25];
    }
    let first = Window::measure(&rows, 1, 20, 0).unwrap();
    let full = Window::measure(&rows, 1, 100, 0).unwrap();
    assert_eq!(first.impulses_ns[0], 0.025);
    assert_eq!(full.peak_20ms_impulses_ns, Some([10., 15.]));
    assert_eq!(full.peak_1ms_impulses_ns[0], 0.5);
    assert_eq!(full.loaded_ms, [21, 100]);
    assert_eq!(
        Window::measure(&rows, 1, 1, 0)
            .unwrap()
            .peak_20ms_impulses_ns,
        None
    );
    assert!(Window::measure(&rows, usize::MAX, 2, 0).is_err());
}
#[test]
fn contact_boundary_is_first_loaded_tick_after_longest_unloaded_swing() {
    let rows: Vec<_> = (9000..9500)
        .map(|k| {
            sample(
                k,
                [
                    if (9050..9470).contains(&k) {
                        LOADED_NS
                    } else {
                        0.2
                    },
                    0.54,
                ],
            )
        })
        .collect();
    assert_eq!(flight(&rows, 0).unwrap(), (9050, 9470));
    assert!(flight(&rows[..460], 0).is_err());
    assert!(flight(&rows, 1).is_err());
}
