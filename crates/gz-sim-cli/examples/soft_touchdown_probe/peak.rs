// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Record the sharp return on course 1559 and compare identical incoming trajectories.
use super::*;
use serde::Deserialize;
use serde_json::{Value, json};
use sha2::{Digest, Sha256};

pub(super) const CLIP_START: usize = 22_880;
pub(super) const CLIP_END: usize = 23_020;
const LANDING: usize = 22_912;
const LOSS: usize = LANDING + 1;
const STEP: usize = 8;
const SIDE: usize = 0;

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

#[derive(Default)]
pub(super) struct Capture {
    states: Sha256,
    count: usize,
    split_contacts: Option<(usize, String)>,
}

impl Capture {
    pub(super) fn observe(&mut self, sim: &Simulation, sample: &Sample) -> Result<()> {
        if sample.tick > LOSS {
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
        if sample.tick == LOSS {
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

    fn finish(self, trial: &Trial, xml: &[u8]) -> Result<Incoming> {
        let loss_ms = recontact::first_unload(trial, SIDE)?;
        if trial.landing != LANDING || loss_ms != LOSS || self.count != LOSS + 1 {
            return Err("course 1559 did not reproduce the measured landing and loss".into());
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

pub(super) fn run(output: &Path, reference: Option<&Path>) -> Result<()> {
    let course = Course::Cushioned { seed: 1559 };
    let mut capture = Capture::default();
    let trial = record_trial(output, course, STEP, None, Some(&mut capture))?;
    let xml = fs::read_to_string(output.join("world.sdf"))?;
    let incoming = capture.finish(&trial, xml.as_bytes())?;
    let response = recontact::describe(&trial, SIDE)?;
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
    let (first, last, count) = recontact::command_window(&trial, SIDE, STEP, LOSS)?;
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
    let mut result = json!({"case":"seed-1559","step":STEP,"swing_foot":SIDE,"mass_kg":trial.native[0].mass_kg,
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
    fn comparison_requires_matching_history_and_counts_short_and_long_hits_separately() {
        let prefix = Incoming {
            landing_ms: LANDING,
            loss_ms: LOSS,
            native_samples: LOSS + 1,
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
