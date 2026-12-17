// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare measured return fixtures from identical incoming trajectories.
use super::*;
use serde::Deserialize;
use serde_json::{Value, json};
use sha2::{Digest, Sha256};

#[derive(Clone, Copy, clap::ValueEnum)]
pub(super) enum CaseId {
    #[value(name = "1559")]
    LeftReturn,
    #[value(name = "1061")]
    RightReturn,
    #[value(name = "1821719")]
    RepeatedRightBounce,
    #[value(name = "3359084")]
    HigherLoadRightBounce,
    #[value(name = "23003")]
    RepeatedLeftBounce,
}

#[derive(Clone, Copy)]
struct Fixture {
    seed: u64,
    step: usize,
    landing: usize,
    loss: usize,
    clip_after_ms: usize,
}

impl CaseId {
    fn fixture(self) -> Fixture {
        match self {
            Self::LeftReturn => Fixture {
                seed: 1559,
                step: 8,
                landing: 22_912,
                loss: 22_913,
                clip_after_ms: 108,
            },
            Self::RepeatedLeftBounce => Fixture {
                seed: 23_003,
                step: 8,
                landing: 22_913,
                loss: 22_914,
                clip_after_ms: 145,
            },
            Self::HigherLoadRightBounce => Fixture {
                seed: 3_359_084,
                step: 7,
                landing: 19_898,
                loss: 19_899,
                clip_after_ms: 145,
            },
            Self::RepeatedRightBounce => Fixture {
                seed: 1_821_719,
                step: 7,
                landing: 19_911,
                loss: 19_912,
                // Include the complete first 30 ms hold after the repeated bounces.
                clip_after_ms: 145,
            },
            Self::RightReturn => Fixture {
                seed: 1061,
                step: 7,
                landing: 19_906,
                loss: 19_907,
                clip_after_ms: 108,
            },
        }
    }
}

#[derive(Debug, Deserialize, PartialEq, Serialize)]
struct Incoming {
    landing_ms: usize,
    loss_ms: usize,
    native_samples: usize,
    world_sha256: String,
    state_sha256: String,
    stored_contact_points: usize,
    contact_history_sha256: String,
}

pub(super) struct Capture {
    fixture: Fixture,
    states: Sha256,
    count: usize,
    split_contacts: Option<(usize, String)>,
}

impl Capture {
    pub(super) fn clip(&self) -> std::ops::RangeInclusive<usize> {
        self.fixture.landing - 32..=self.fixture.landing + self.fixture.clip_after_ms
    }
    pub(super) fn observe(&mut self, sim: &Simulation, sample: &Sample) -> Result<()> {
        if sample.tick > self.fixture.loss {
            return Ok(());
        }
        if sample.tick != self.count || sample.time_ns != sample.tick as u64 * 1_000_000 {
            return Err("missing incoming 1 ms sample".into());
        }
        // The existing digest covers every link pose and twist and all joint states
        // and motor commands. Include both foot reactions and native solve counts.
        self.states.update(sample.digest);
        self.states.update(sample.time_ns.to_le_bytes());
        self.states.update(sample.landing_substeps.to_le_bytes());
        for load in sample.floor_impulse_ns {
            self.states.update(load.to_le_bytes());
        }
        self.count += 1;
        if sample.tick == self.fixture.loss {
            let physics = sim.world().resource::<PhysicsBackend>();
            let native = physics
                .downcast_ref::<MultiFidelityBackend>()
                .ok_or("missing native backend")?;
            let points = native.stored_contact_points();
            let mut hash = Sha256::new();
            for p in &points {
                for (index, generation) in p.colliders {
                    hash.update(index.to_le_bytes());
                    hash.update(generation.to_le_bytes());
                }
                for id in p.subshapes.into_iter().chain(p.features) {
                    hash.update(id.to_le_bytes());
                }
                for v in p
                    .local_anchors
                    .into_iter()
                    .flatten()
                    .chain(p.solver_arms.into_iter().flatten())
                    .chain(p.normal)
                    .chain([p.distance_m, p.normal_ns, p.twist_nms])
                    .chain(p.tangent_basis_ns)
                    .chain(p.tangent_world_ns)
                {
                    hash.update(v.to_le_bytes());
                }
            }
            self.split_contacts = Some((points.len(), format!("{:x}", hash.finalize())));
        }
        Ok(())
    }

    fn finish(self, trial: &Trial, xml: &[u8], side: usize) -> Result<Incoming> {
        let loss_ms = recontact::first_unload(trial, side)?;
        if trial.landing != self.fixture.landing
            || loss_ms != self.fixture.loss
            || self.count != loss_ms + 1
        {
            return Err(format!(
                "course {} did not reproduce the measured landing and loss",
                self.fixture.seed
            )
            .into());
        }
        let (stored_contact_points, contact_history_sha256) = self
            .split_contacts
            .filter(|(n, _)| *n > 0)
            .ok_or("missing native contact history at loss")?;
        Ok(Incoming {
            landing_ms: trial.landing,
            loss_ms,
            native_samples: self.count,
            world_sha256: format!("{:x}", Sha256::digest(xml)),
            state_sha256: format!("{:x}", self.states.finalize()),
            stored_contact_points,
            contact_history_sha256,
        })
    }
}

fn compare(incoming: &Incoming, actual: &Value, reference: &Value) -> Result<Value> {
    let previous: Incoming = serde_json::from_value(reference["incoming"].clone())?;
    if incoming != &previous {
        return Err(
            "incoming robot, motor, contact or clock history differs from reference".into(),
        );
    }
    let impulse = |report: &Value, key: &str| -> Result<f64> {
        report[key]["total_ns"]
            .as_f64()
            .filter(|n| n.is_finite() && *n > 0.)
            .ok_or_else(|| "missing finite reference pulse".into())
    };
    let change =
        |key| -> Result<f64> { Ok(impulse(actual, key)? - impulse(&reference["response"], key)?) };
    Ok(
        json!({"peak_1ms_change_ns":change("peak_1ms")?, "peak_20ms_change_ns":change("peak_20ms")?}),
    )
}

pub(super) fn run(
    output: &Path,
    id: CaseId,
    reference: Option<&Path>,
    ground_reactions: bool,
) -> Result<()> {
    let fixture = id.fixture();
    let step = fixture.step;
    let side = step % 2;
    let course = Course::Cushioned { seed: fixture.seed };
    let mut capture = Capture {
        fixture,
        states: Sha256::new(),
        count: 0,
        split_contacts: None,
    };
    let trial = record_trial(
        output,
        course,
        step,
        None,
        Some(&mut capture),
        ground_reactions,
    )?;
    let xml = fs::read_to_string(output.join("world.sdf"))?;
    let incoming = capture.finish(&trial, xml.as_bytes(), side)?;
    let response = recontact::describe(&trial, side)?;
    let sdf = sdformat::load_str(&xml, "soft_touchdown_probe.sdf", &sdformat::NoResources)?;
    let robot = sdf.worlds[0]
        .models
        .iter()
        .find(|m| m.name == "humanoid")
        .ok_or("missing humanoid")?;
    let foot_mass = |name| -> Result<f64> {
        Ok(robot
            .links
            .iter()
            .find(|l| l.name == name)
            .ok_or("missing foot inertia")?
            .inertial
            .mass)
    };
    let masses = [foot_mass("left_foot")?, foot_mass("right_foot")?];
    let (first, last, count) = recontact::command_window(&trial, side, step, fixture.loss)?;
    let mut momentum = serde_json::Map::new();
    for key in ["peak_1ms", "peak_20ms"] {
        let pulse = &response[key];
        let tick = |v: &str| -> Result<usize> {
            Ok(
                usize::try_from(pulse[v].as_u64().ok_or("missing measured clock")?)?
                    - trial.first(),
            )
        };
        let before = &trial.rows[tick("start_ms")? - 1];
        let end = &trial.rows[tick("end_ms")?];
        let changes = [0, 1].map(|i| {
            (masses[i]
                * (DVec3::from(end.foot_com_velocities_m_s[i])
                    - DVec3::from(before.foot_com_velocities_m_s[i])))
            .to_array()
        });
        momentum.insert(key.into(), json!(changes));
    }
    let mut result = json!({"case":format!("seed-{}", fixture.seed),"step":step,"swing_foot":side,"mass_kg":trial.native[0].mass_kg,
        "foot_mass_kg":masses,"foot_momentum_change_ns":momentum,"landing_ms":trial.landing,
        "command_count":count,"first_command_ms":first,"last_command_ms":last,
        "incoming":incoming,"response":response});
    if let Some(path) = reference {
        let old: Value = serde_json::from_slice(&fs::read(path)?)?;
        result["comparison"] = compare(&incoming, &response, &old)?;
    }
    fs::write(
        output.join("result.json"),
        serde_json::to_vec_pretty(&result)?,
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn peak_cli_retains_the_default_and_supports_the_right_foot() {
        for (option, seed, step, clip_after_ms) in [
            ("--return-peak", 1559, 8, 108),
            ("--return-peak=1061", 1061, 7, 108),
            ("--return-peak=1821719", 1_821_719, 7, 145),
            ("--return-peak=3359084", 3_359_084, 7, 145),
            ("--return-peak=23003", 23_003, 8, 145),
        ] {
            let case = Args::try_parse_from(["probe", "out", option])
                .unwrap()
                .return_peak
                .unwrap()
                .fixture();
            assert_eq!(
                (case.seed, case.step, case.clip_after_ms),
                (seed, step, clip_after_ms)
            );
        }
        assert!(Args::try_parse_from(["probe", "out", "--return-peak=7"]).is_err());
    }

    #[test]
    fn comparison_requires_matching_history_and_counts_short_and_long_hits_separately() {
        let prefix = Incoming {
            landing_ms: 10,
            loss_ms: 11,
            native_samples: 12,
            world_sha256: "world".into(),
            state_sha256: "state".into(),
            stored_contact_points: 2,
            contact_history_sha256: "contacts".into(),
        };
        let mut old = json!({"incoming":prefix,"response":{"peak_1ms":{"total_ns":3.},"peak_20ms":{"total_ns":20.}}});
        let new = json!({"peak_1ms":{"total_ns":4.},"peak_20ms":{"total_ns":18.}});
        let result = compare(&prefix, &new, &old).unwrap();
        assert_eq!(result["peak_1ms_change_ns"], 1.);
        assert_eq!(result["peak_20ms_change_ns"], -2.);
        for key in ["world_sha256", "state_sha256", "contact_history_sha256"] {
            let mut mismatched = old.clone();
            mismatched["incoming"][key] = json!("different");
            assert!(compare(&prefix, &new, &mismatched).is_err());
        }
        old["response"]["peak_20ms"]["total_ns"] = Value::Null;
        assert!(compare(&prefix, &new, &old).is_err());
    }
}
