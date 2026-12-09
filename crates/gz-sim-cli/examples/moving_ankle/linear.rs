// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::Result;
// Solve the augmented system by partial pivoting.
pub(crate) fn solve<const N: usize, const WIDTH: usize>(
    mut a: [[f64; WIDTH]; N],
) -> Result<[f64; N]> {
    assert_eq!(WIDTH, N + 1);
    for k in 0..N {
        let mut best = k;
        for i in k + 1..N {
            if a[i][k].abs() > a[best][k].abs() {
                best = i;
            }
        }
        a.swap(k, best);
        let d = a[k][k];
        if !d.is_finite() || d.abs() < 1e-12 {
            return Err("singular ankle impulse matrix".into());
        }
        for x in &mut a[k] {
            *x /= d;
        }
        let pivot = a[k];
        for (i, row) in a.iter_mut().enumerate() {
            if i != k {
                let factor = row[k];
                for (x, v) in row.iter_mut().zip(pivot) {
                    *x -= factor * v;
                }
            }
        }
    }
    Ok(a.map(|row| row[N]))
}
