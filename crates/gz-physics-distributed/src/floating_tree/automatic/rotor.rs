// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{construction::Profile, *};

/// Construction of a spherical passive receiver carried by one fixed-world revolute.
/// The axis and anchor use world coordinates. The public link's local inertia is explicit.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RotorPadSpec {
    pub model_id: u64,
    pub link: ArticulationLinkSpec,
    pub joint_id: u64,
    pub anchor: [f64; 3],
    pub axis: [f64; 3],
    pub lower: f64,
    pub upper: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AutomaticRotorMaterialSpec {
    pub pad: RotorPadSpec,
    pub material_name: String,
    pub step_ns: u64,
    pub restitution: f64,
}

impl AutomaticConstruction for AutomaticRotorMaterialSpec {
    fn interval_ns(&self) -> u64 {
        self.step_ns
    }
    fn receivers(&self) -> &[u64] {
        std::slice::from_ref(&self.pad.link.id)
    }
    fn coefficient(&self) -> f64 {
        self.restitution
    }
    fn material(&self) -> &str {
        &self.material_name
    }
    fn link_specs(&self) -> &[ArticulationLinkSpec] {
        std::slice::from_ref(&self.pad.link)
    }
}
impl Profile for AutomaticRotorMaterialSpec {
    const WIRE: [u8; 8] = *b"GZROTW01";
    const MAGIC: [u8; 8] = *b"GZROTC01";
    const FILE: &'static str = crate::articulation::ledger::ROTOR_MATERIAL_FILE;
    const FLAG: &'static str = "--managed-rotor-material-v1";
    fn rotor(&self) -> Option<&RotorPadSpec> {
        Some(&self.pad)
    }
    fn sorted_joints(&self) -> BTreeSet<u64> {
        [self.pad.joint_id].into_iter().collect()
    }
    // Native multibody link count includes the synthetic fixed world support.
    fn dimensions(&self) -> (usize, usize) {
        (2, 1)
    }
    fn image_admitted(&self, b: &[u8]) -> bool {
        b.len() <= 512 && b.starts_with(b"GZRTOI01")
    }
    fn validate_native(&self) -> Result<()> {
        let p = &self.pad;
        let l = &p.link;
        if !(1..=1_000_000_000).contains(&self.step_ns)
            || self.material_name.is_empty()
            || self.material_name.len() > 256
            || !(0.0..=1.).contains(&self.restitution)
            || [p.model_id, l.id, p.joint_id]
                .into_iter()
                .collect::<BTreeSet<_>>()
                .len()
                != 3
            || !p.anchor.iter().chain(&p.axis).all(|x| x.is_finite())
            || (glam::DVec3::from(p.axis).length_squared() - 1.).abs() > 1e-9
            || !p.lower.is_finite()
            || !p.upper.is_finite()
            || !(p.lower < 0. && 0. < p.upper)
            || !l.radius.is_finite()
            || l.radius <= 0.
            || !l.mass.is_finite()
            || l.mass <= 0.
        {
            return Err(invalid(
                "invalid finite world-revolute material construction",
            ));
        }
        Ok(())
    }
}
