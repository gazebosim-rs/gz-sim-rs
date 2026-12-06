// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! One Newton restitution constraint and an isotropic Coulomb impulse.
//! The direction of sliding is the relative tangent velocity AFTER the jump.
use super::*;

// W maps a world impulse at the toe to its velocity change. Keep the
// off-diagonal normal response: a tangential impulse changes the rebound.
pub(super) fn solve(
    w: Matrix,
    velocity: Vector,
    restitution: f64,
    mu: f64,
) -> Result<(Vector, bool), PhysicsError> {
    let c = w.z_axis.with_z(0.);
    let mass = w.z_axis.z.recip();
    let j0 = -(1. + restitution) * velocity.z * mass;
    // Eliminate the normal row. Then v_t+ = u + B j_t with B SPD.
    let u = velocity.with_z(0.) + j0 * c;
    let xx = w.x_axis.x - mass * c.x * c.x;
    let xy = w.y_axis.x - mass * c.x * c.y;
    let yy = w.y_axis.y - mass * c.y * c.y;
    let det = xx.mul_add(yy, -xy * xy);
    if !det.is_finite() || det <= 64. * f64::EPSILON * xx * yy || xx <= 0. || yy <= 0. {
        return Err(unresolved());
    }

    // Solve (B + alpha I) j_t = -u. Here p = adj(B) u. Sticking has
    // alpha = 0. Sliding has v_t+ = -alpha j_t with alpha > 0.
    let p = Vector::new(yy * u.x - xy * u.y, xx * u.y - xy * u.x, 0.);
    let t = -p / det;
    let n = j0 - mass * c.dot(t);
    let roundoff = 32. * f64::EPSILON;
    if n > 0. && t.x.hypot(t.y) <= (1. + roundoff) * mu * n {
        return Ok((t.with_z(n), true));
    }

    // |j_t| <= |u|/alpha, n >= j0 - mass |c| |j_t|. This upper
    // bracket therefore lies in the cone even under normal coupling.
    let mut hi = u.length() * (mu.recip() + mass * c.length()) / j0;
    let mut lo = 0.;
    if !hi.is_finite() || hi <= 0. {
        return Err(unresolved());
    }
    // Multiply the cone residual by det(B + alpha I) to avoid solving
    // a linear system per iteration. Safeguard Newton with the bracket.
    let trace = xx + yy;
    let slope = mass * c.dot(u);
    let mut alpha = hi;
    for _ in 0..64 {
        let q = p + alpha * u;
        let length = q.length();
        let d = det + alpha * (trace + alpha);
        let normal = j0 * d + mass * c.dot(q);
        let error = length - mu * normal;
        if normal > 0. && error.is_finite() && error.abs() <= roundoff * (mu * normal) {
            return Ok(((-q).with_z(normal) / d, false));
        }
        if error > 0. {
            lo = alpha;
        } else {
            hi = alpha;
        }
        let derivative = q.dot(u) / length - mu * (j0 * (trace + 2. * alpha) + slope);
        let next = alpha - error / derivative;
        alpha = if next > lo && next < hi {
            next
        } else {
            lo + (hi - lo) * 0.5
        };
    }
    Err(unresolved())
}

// Newton's normal restitution law with coupled friction can add energy.
// Refuse that jump before publishing either body. Also check the actual
// reconstructed velocities, including the shank and ankle contributions.
pub(super) fn check(
    before: Vector,
    after: Vector,
    j: Vector,
    restitution: f64,
    sticking: bool,
) -> Result<(), PhysicsError> {
    let slip = after.with_z(0.);
    let t = j.with_z(0.);
    let tol = 1e-11 * before.length();
    let residual = if sticking {
        slip
    } else {
        slip + t.normalize() * slip.length()
    };
    let work = j.dot(before + after);
    let work_tol = tol * j.length();
    if !work.is_finite()
        || !work_tol.is_finite()
        || !residual.is_finite()
        || residual.length() > tol
        || (after.z + restitution * before.z).abs() > tol
        || work > work_tol
    {
        return Err(unresolved());
    }
    Ok(())
}
