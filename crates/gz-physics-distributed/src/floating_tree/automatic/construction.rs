// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

mod sealed {
    use super::*;
    pub trait Profile: Sized {
        const WIRE: [u8; 8];
        const MAGIC: [u8; 8];
        const FILE: &'static str;
        const FLAG: &'static str;
        fn tree(&self) -> Option<&ContactTreeSpec> {
            None
        }
        fn rotor(&self) -> Option<&RotorPadSpec> {
            None
        }
        fn validate_native(&self) -> Result<()>;
        fn sorted_joints(&self) -> BTreeSet<u64>;
        fn dimensions(&self) -> (usize, usize);
        fn image_admitted(&self, b: &[u8]) -> bool;
    }
}
pub(super) use sealed::Profile;
/// An admitted physical construction for an automatic, two-way material impact.
pub trait AutomaticConstruction:
    Profile + PartialEq + Clone + Serialize + serde::de::DeserializeOwned + Send + Sync + 'static
{
    fn world_supported(&self) -> bool {
        self.rotor().is_some()
    }
    fn interval_ns(&self) -> u64;
    fn receivers(&self) -> &[u64];
    fn coefficient(&self) -> f64;
    fn material(&self) -> &str;
    fn link_specs(&self) -> &[ArticulationLinkSpec];
    fn link_index(&self, id: u64) -> Result<usize> {
        self.link_specs()
            .binary_search_by_key(&id, |v| v.id)
            .map_err(|_| invalid("unknown automatic material link"))
    }
}
impl AutomaticConstruction for AutomaticMaterialSpec {
    fn interval_ns(&self) -> u64 {
        self.step_ns
    }
    fn receivers(&self) -> &[u64] {
        &self.links
    }
    fn coefficient(&self) -> f64 {
        self.restitution
    }
    fn material(&self) -> &str {
        &self.material_name
    }
    fn link_specs(&self) -> &[ArticulationLinkSpec] {
        &self.tree.tree.links
    }
}
impl Profile for AutomaticMaterialSpec {
    const WIRE: [u8; 8] = WIRE;
    const MAGIC: [u8; 8] = MAGIC;
    const FILE: &'static str = FILE;
    const FLAG: &'static str = "--managed-timed-material-v1";
    fn tree(&self) -> Option<&ContactTreeSpec> {
        Some(&self.tree)
    }
    fn sorted_joints(&self) -> BTreeSet<u64> {
        self.tree.tree.joints.iter().map(|v| v.joint_id).collect()
    }
    fn dimensions(&self) -> (usize, usize) {
        let n = self.tree.tree.links.len();
        (n, n + 5)
    }
    fn image_admitted(&self, b: &[u8]) -> bool {
        b.len() <= gz_physics_multifidelity::FLOATING_TREE_IMAGE_LIMIT + 48
            && b.starts_with(b"GZFTIM01")
    }
    fn validate_native(&self) -> Result<()> {
        self.validate_tree()
    }
}
pub(super) fn validate<S: AutomaticConstruction>(s: &S, cold: &SoftBody) -> Result<()> {
    s.validate_native()?;
    if cold.particles().len() > 256
        || !cold.supports_articulated_impact()
        || cold.config().gravity != [0.; 3]
    {
        return Err(invalid("unsupported automatic material construction"));
    }
    let native = native::TimedWorld::new(s)?;
    let motion = native.swept_spheres()?;
    cold.first_swept_sphere_impact(
        &motion.into_shapes(s, &native.cut()?.state)?,
        Duration::from_nanos(s.interval_ns()),
    )?;
    Ok(())
}
