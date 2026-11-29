// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
#[test]
fn finite_pad_faces_corners_and_interior_have_correct_outward_normals() {
    let h = [0.01, 0.03];
    let r = 0.02;
    for (p, gap, n) in [
        ([0.04, 0.], 0.01, [1., 0.]),
        ([-0.04, 0.], 0.01, [-1., 0.]),
        ([0., 0.05], 0., [0., 1.]),
        ([0., -0.05], 0., [0., -1.]),
        ([0.013, 0.034], -0.015, [0.6, 0.8]),
        ([0., 0.], -0.03, [1., 0.]),
        ([0., -0.029], -0.021, [0., -1.]),
    ] {
        let (got, normal) = box_gap(p, h, r, 0., 1.);
        assert!(
            (got - gap).abs() < 1e-12
                && (normal[0] - n[0]).abs() < 1e-12
                && (normal[1] - n[1]).abs() < 1e-12
        );
    }
}

#[test]
fn opposed_faces_require_continuous_contact_at_the_native_boundary() {
    let mut v = [0.; WIDTH];
    v[0] = 0.12;
    v[14] = v[0];
    v[9..13].copy_from_slice(&[0.006, 0.018, 0.006, 0.018]);
    v[19] = 0.022;
    v[1] = -0.028;
    v[2] = 0.028;
    let settled = |v: &[f64; WIDTH]| settled_faces(v, 0., 1e-9, 1e-4);
    assert!(settled(&v));
    v[1] += 2e-9; // Small penetration is a closed face, including after a position solve.
    assert!(settled(&v));
    v[38] = 1.;
    v[39] = 1.;
    v[1] -= 2e-6;
    assert!(!settled(&v)); // Past public load is immaterial to an opening.
    v[1] = -0.028;
    v[4] = 0.003;
    assert!(!settled(&v)); // Reimpact has appreciable normal closing speed.
    v[4] = 0.;
    v[14] += 0.019;
    assert!(!settled(&v));
    v[14] = v[0];
    v[2] = -0.028;
    assert!(!settled(&v));
}

#[test]
fn centered_step_respects_floor_and_lift_stop_under_bilateral_load() {
    let mut v = [0.; WIDTH];
    v[0..3].copy_from_slice(&[0.022, -0.028, 0.028]);
    v[6..13].copy_from_slice(&[0.38, 0.12, 0.12, 0.006, 0.018, 0.006, 0.018]);
    v[14] = 0.022;
    v[19] = 0.022;
    v[20] = 0.2;
    v[21] = 9.81;
    v[23..38].copy_from_slice(&[
        0.022, -0.022, 0.022, 270., 1100., 1100., 23., 16., 16., 25., 9., 9., 0.6, 0.6, 0.3,
    ]);
    v[46..52].copy_from_slice(&[0.022, -0.07, 0.015, 0.22, -0.015, 0.07]);
    for _ in 0..40 {
        for (i, x) in advance(v, &[0.00025, 0., 1., 0.5, 1e-9, 1e-4], true) {
            v[i] = x;
        }
        assert!(v[14] >= v[19] + v[22] - 1e-12);
        assert!(v[0] >= v[46] - 1e-12 && v[0] <= v[49] + 1e-12);
    }
}

#[test]
fn pad_material_rejects_nonfinite_and_unrepresentable_coefficients() {
    for (k, c) in [
        (0., 1.),
        (-1., 0.),
        (1., -1.),
        (f64::NAN, 1.),
        (1., f64::INFINITY),
        (f64::INFINITY, 1.),
        (f64::MIN_POSITIVE, 0.),
    ] {
        let pad = FinitePad {
            stiffness_n_m: k,
            damping_ns_m: c,
        };
        assert!(matches!(
            ParallelGripperBatch::with_finite_pads("", vec![], pad),
            Err(GpuError::InvalidPadMaterial)
        ));
    }
    assert!(
        FinitePad {
            stiffness_n_m: 1000.,
            damping_ns_m: 0.
        }
        .coefficients(0.00025)
        .is_ok()
    );
}

#[test]
fn symmetric_preload_realizes_series_springs_and_releases_without_adhesion() {
    for k in [1000., 4000., 16000.] {
        for nominal in [1.1, 3.3, 6.6] {
            let mut v = [0.; WIDTH];
            v[0..3].copy_from_slice(&[0.12, -0.028, 0.028]);
            v[6..13].copy_from_slice(&[0.38, 0.12, 0.12, 0.006, 0.018, 0.006, 0.018]);
            v[14] = v[0];
            v[19] = 0.022;
            v[20] = 0.2;
            let target = -0.028 + nominal / 1100.;
            v[23..38].copy_from_slice(&[
                0.12, target, -target, 270., 1100., 1100., 23., 16., 16., 25., 9., 9., 0.6, 0.6,
                0.3,
            ]);
            v[46..52].copy_from_slice(&[0.02, -0.07, 0.015, 0.22, -0.015, 0.07]);
            let [bias, gamma] = FinitePad {
                stiffness_n_m: k,
                damping_ns_m: 10.,
            }
            .coefficients(0.00025)
            .unwrap();
            let expected = nominal * k / (1100. + k);
            let step = |v: &mut [f64; WIDTH]| {
                for (i, x) in
                    advance_with_pads(*v, &[0.00025, 0., 1., 0.5, bias, gamma], false, true)
                {
                    v[i] = x;
                }
            };
            for _ in 0..600 {
                step(&mut v);
            }
            for (gap, pn) in [(v[13] - v[1] - 0.028, v[38]), (v[2] - v[13] - 0.028, v[39])] {
                assert!(
                    (pn * 1000. - expected).abs() < 1e-8,
                    "force {} vs {expected}",
                    pn * 1000.
                );
                assert!((gap + expected / k).abs() < 1e-10);
            }
            v[24] = -0.06;
            v[25] = 0.06;
            for _ in 0..200 {
                step(&mut v);
                assert!(v[38] >= 0. && v[39] >= 0.);
            }
            assert_eq!(&v[38..40], &[0., 0.]);
        }
    }
}
