// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Grip changes are specified as nominal per-pad forces from a positional preload.
const BASE: &str = include_str!("../../../../examples/gpu_parallel_gripper.sdf");
pub const START: u64 = 700;
pub const END: u64 = 1400;
#[derive(Clone, Copy)]
pub struct Case {
    pub name: &'static str,
    pub mass: f64,
    pub mu: f64,
    pub jaw_n: f64,
    pub ramp_ms: u64,
    pub catch: Option<u64>,
    pub open: bool,
}
const BASE_CASE: Case = Case {
    name: "release",
    mass: 0.2,
    mu: 0.6,
    jaw_n: 0.55,
    ramp_ms: 300,
    catch: None,
    open: false,
};
pub const CASES: &[Case] = &[
    Case {
        name: "hold",
        jaw_n: 6.6,
        ..BASE_CASE
    },
    BASE_CASE,
    Case {
        name: "open",
        open: true,
        ..BASE_CASE
    },
    Case {
        name: "frictionless",
        mu: 0.,
        ..BASE_CASE
    },
    Case {
        name: "low-friction",
        mu: 0.3,
        ..BASE_CASE
    },
    Case {
        name: "high-friction",
        mu: 0.9,
        ..BASE_CASE
    },
    Case {
        name: "light",
        mass: 0.08,
        ..BASE_CASE
    },
    Case {
        name: "heavy",
        mass: 0.35,
        ..BASE_CASE
    },
    Case {
        name: "above-threshold",
        jaw_n: 1.9,
        ..BASE_CASE
    },
    Case {
        name: "below-threshold",
        jaw_n: 1.4,
        ..BASE_CASE
    },
    Case {
        name: "fast-release",
        ramp_ms: 50,
        ..BASE_CASE
    },
    Case {
        name: "catch",
        catch: Some(963),
        ..BASE_CASE
    },
];
/// Separate bench fixtures leave the sphere on its table and hold a known actuator preload.
pub const STATIC: &[Case] = &[
    Case {
        name: "static-1.1",
        jaw_n: 1.1,
        ..BASE_CASE
    },
    Case {
        name: "static-3.3",
        jaw_n: 3.3,
        ..BASE_CASE
    },
    Case {
        name: "static-6.6",
        jaw_n: 6.6,
        ..BASE_CASE
    },
];
impl Case {
    pub fn sdf(self) -> String {
        let tensor = (0.4 * self.mass * 0.022_f64.powi(2)).to_string();
        let source = BASE
            .lines()
            .filter(|line| !line.trim_start().starts_with("<target tick="))
            .collect::<Vec<_>>()
            .join("\n")
            .replace("<mass>0.08</mass>", &format!("<mass>{}</mass>", self.mass))
            .replace("0.000015488", &tensor)
            .replace(
                "<mu>0.6</mu><mu2>0.6</mu2>",
                &format!("<mu>{}</mu><mu2>{}</mu2>", self.mu, self.mu),
            );
        if self.name.starts_with("static-") {
            // Remove lateral table traction so each jaw equilibrates against the other jaw alone.
            source.replace("<mu>0.3</mu><mu2>0.3</mu2>", "<mu>0</mu><mu2>0</mu2>")
        } else {
            source
        }
    }
    pub fn action(self, tick: u64) -> [f64; 3] {
        if self.name.starts_with("static-") {
            let closure = 0.022 + self.jaw_n / 1100.;
            return [0., closure, -closure];
        }
        let frac = (tick.saturating_sub(START) as f64 / self.ramp_ms as f64).min(1.);
        let preload = if self.catch.is_some_and(|t| tick >= t) {
            6.6
        } else {
            6.6 + frac * (self.jaw_n - 6.6)
        };
        // 22 mm travel closes the gap to the sphere before the 1100 N/m spring compresses.
        let closure = if self.open {
            0.
        } else {
            0.022 + preload / 1100.
        };
        [if tick >= 201 { 0.122 } else { 0. }, closure, -closure]
    }
}
