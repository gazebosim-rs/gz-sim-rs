// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A floating hinge and two separately ownable spherical bodies on local worker processes.
#[cfg(test)]
mod crash_tests;
#[cfg(feature = "sphere-pair-trace")]
pub(crate) mod timing;

// Default builds compile the original expression without a timer or callback.
macro_rules! timed {
    ($field:ident, $operation:expr) => {{
        #[cfg(feature = "sphere-pair-trace")]
        {
            $crate::multi_sphere::timing::measure(|costs| &mut costs.$field, || $operation)
        }
        #[cfg(not(feature = "sphere-pair-trace"))]
        {
            $operation
        }
    }};
}
pub(crate) use timed;
mod cold;
pub use cold::{ColdOrigin, ColdSelection};
mod disk;
mod native;
mod pool;
mod recovery;
pub use disk::{
    InspectedCut, inspect_published_cut, inspect_published_path, inspect_restart_cut,
    read_published_cut,
};
pub use native::{serve, serve_forwarded, validate_forwarded_slot};
pub use pool::MultiSpherePool;
pub use recovery::{FenceReceipt, RecoveryMonitor, RecoveryPhase, RecoveryStatus};

use crate::articulation::{
    ArticulationError, ArticulationLinkSpec, ArticulationLinkState, ArticulationObservation,
    ArticulationSpec, NativeError,
};
use crate::moving::{
    MovingReaction, MovingSpec,
    worker::{self, Peer},
};
use serde::{Deserialize, Serialize};
use std::{
    io,
    path::{Path, PathBuf},
};
type Result<T> = std::result::Result<T, ArticulationError>;
fn invalid(msg: &'static str) -> ArticulationError {
    ArticulationError::Invalid(msg)
}

const WORKER_FLAG: &str = "--managed-multisphere-v2";
pub(crate) const MAGIC: [u8; 8] = *b"GZ2SWK02";
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MultiSphereSpec {
    pub hinge: ArticulationSpec,
    pub spheres: [ArticulationLinkSpec; 2],
}
/// Public fields of one committed two-companion archive, readable while its
/// coordinator is running. The physical tick resides in `observation.hinge.tick`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct PublishedCut {
    pub spec: MultiSphereSpec,
    pub width: u8,
    pub epoch: u64,
    pub generation: u64,
    pub owners: [u8; 3],
    pub pending_effort: Option<f64>,
    pub observation: MultiSphereObservation,
}

impl MultiSphereSpec {
    /// Compare the exact serialized construction recipe used by worker archives,
    /// including floating-point signs at zero.
    pub fn same_recipe(&self, other: &Self) -> Result<bool> {
        Ok(serde_json::to_vec(self).map_err(io::Error::from)?
            == serde_json::to_vec(other).map_err(io::Error::from)?)
    }

    fn single(&self, i: usize) -> MovingSpec {
        MovingSpec {
            hinge: self.hinge,
            sphere: self.spheres[i],
        }
    }
    pub fn validate(&self) -> Result<()> {
        if self.spheres[0].id >= self.spheres[1].id {
            return Err(invalid(
                "expected two distinct spheres in stable identity order",
            ));
        }
        self.single(0).validate()?;
        self.single(1).validate()
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MultiSphereObservation {
    pub hinge: ArticulationObservation,
    pub spheres: [ArticulationLinkState; 2],
    /// Impulse on [sphere index][hinge link index]'s hinge link from that sphere.
    pub reactions: [[MovingReaction; 2]; 2],
    /// Impulse on the first sphere from the second sphere.
    pub sphere_reaction: MovingReaction,
}

// ArticulationObservation uses an optional JSON-only field. The native wire
// schema stores the seven independent hinge velocities/poses in fixed binary fields.
#[derive(Clone, PartialEq, Serialize, Deserialize)]
// The fixed-width bincode schema encodes a byte sequence and a byte buffer
// identically. Use bulk copies for native graphs on the pipe and in the cut.
struct HingePart {
    #[serde(with = "serde_bytes")]
    image: Vec<u8>,
    sample: GraphSample,
}
#[derive(Clone, Serialize, Deserialize)]
struct GraphSample {
    links: [ArticulationLinkState; 2],
    q: f64,
    qdot: f64,
    mask: u8,
    spheres: [ArticulationLinkState; 2],
    reactions: [[MovingReaction; 2]; 2],
    sphere_reaction: MovingReaction,
}
impl GraphSample {
    fn same_hinge_response(&self, other: &Self) -> bool {
        self.links == other.links
            && self.q.to_bits() == other.q.to_bits()
            && self.qdot.to_bits() == other.qdot.to_bits()
            && self.sphere_reaction.same_bits(&other.sphere_reaction)
            && same_link_contacts(&self.reactions, &other.reactions)
    }
}
impl PartialEq for GraphSample {
    fn eq(&self, other: &Self) -> bool {
        self.mask == other.mask && self.spheres == other.spheres && self.same_hinge_response(other)
    }
}
fn same_link_contacts(a: &[[MovingReaction; 2]; 2], b: &[[MovingReaction; 2]; 2]) -> bool {
    a.as_flattened()
        .iter()
        .zip(b.as_flattened())
        .all(|(a, b)| a.same_bits(b))
}
impl MultiSphereObservation {
    fn same_bits(&self, other: &Self) -> bool {
        self.hinge == other.hinge
            && self.spheres == other.spheres
            && same_link_contacts(&self.reactions, &other.reactions)
            && self.sphere_reaction.same_bits(&other.sphere_reaction)
    }
}
#[derive(Clone, Serialize, Deserialize)]
struct PairPart {
    #[serde(with = "serde_bytes")]
    image: Vec<u8>,
    spheres: [ArticulationLinkState; 2],
    reaction: MovingReaction,
    drained: bool,
}
impl PairPart {
    /// An isolated pair exchanges momentum only through its mutual contact,
    /// unless Rapier caps the bodies' speeds during a solver substep.
    fn check_step_impulse(&self, spec: &MultiSphereSpec, tick: u64, before: &Self) -> Result<()> {
        let r = self.reaction;
        if !(r.normal_impulse.is_finite()
            && r.normal_impulse >= 0.
            && r.warmstart_normal_impulse.is_finite()
            && r.warmstart_normal_impulse >= 0.
            && r.normal
                .into_iter()
                .chain(r.tangent_impulse)
                .all(f64::is_finite))
        {
            return Err(invalid("invalid isolated sphere contact impulse"));
        }
        let limit = gz_physics_multifidelity::partition_linear_speed_limit();
        let mut replay = false;
        for (i, state) in before.spheres.iter().enumerate() {
            let sign = if i == 0 { 1. } else { -1. };
            let mass = spec.spheres[i].mass;
            let after = self.spheres[i].velocity;
            let normal = r.normal_impulse / mass;
            let tangent = r.tangent_impulse.map(|j| j / mass);
            let terms = state
                .velocity
                .into_iter()
                .chain(after)
                .chain(tangent)
                .chain([normal]);
            let mut scale = f64::MIN_POSITIVE;
            for value in terms {
                if !value.is_finite() {
                    return Err(invalid("nonfinite isolated sphere velocity change"));
                }
                scale = scale.max(value.abs());
            }
            // A claimed continuation at an impossible speed can appear to conserve
            // momentum, so replay over-limit arrivals and departures even if it does.
            replay |= [state.velocity, after]
                .into_iter()
                .any(|v| glam::DVec3::from(v).length_squared() > limit * limit);
            // Normalize before adding or subtracting. At a grazing contact,
            // normal and friction contributions can cancel along one axis.
            for axis in 0..3 {
                let change = after[axis] / scale - state.velocity[axis] / scale;
                let impulse = r.normal[axis] * (normal / scale) + tangent[axis] / scale;
                if (change - sign * impulse).abs() > 256. * f64::EPSILON {
                    // The speed cap acts within each substep. Its contribution
                    // cannot be reconstructed from the final contact impulse.
                    replay = true;
                }
            }
        }
        if replay {
            native::verify_pair_successor(spec, tick, before, self)?;
        }
        Ok(())
    }
}
impl PartialEq for PairPart {
    fn eq(&self, other: &Self) -> bool {
        self.spheres == other.spheres
            && self.drained == other.drained
            && self.reaction.same_bits(&other.reaction)
            && self.image == other.image
    }
}
#[derive(Clone, Serialize, Deserialize)]
struct Cut {
    width: u8,
    tick: u64,
    epoch: u64,
    generation: u64,
    owners: [u8; 3],
    hinge: HingePart,
    spheres: [ArticulationLinkState; 2],
    pending: Option<f64>,
    // v1 stores this prefix alone. A v2 archive appends the independent pair
    // receipt to the same prefix, atomically with both workers' observations.
    #[serde(skip)]
    pair: Option<PairPart>,
}
impl Cut {
    /// Recreate each occupied native world and compare its install receipt.
    /// The caller supplies either the real worker transport or a local decoder.
    fn install_worlds(
        &self,
        mut install: impl FnMut(u8, Seed) -> Result<Reply>,
    ) -> Result<Option<PairPart>> {
        let Reply::Hinge(h) = install(self.owners[0], Seed::Hinge(Some(self.hinge.image.clone())))?
        else {
            return Err(invalid("missing restored hinge"));
        };
        if *h != self.hinge {
            return Err(invalid(
                "restored multi-sphere hinge differs from its receipt",
            ));
        }
        if pair_owned(self.owners) {
            let Reply::Pair(part) = install(
                self.owners[1],
                Seed::Pair {
                    spheres: self.spheres,
                    image: self.pair.as_ref().map(|p| p.image.clone()),
                },
            )?
            else {
                return Err(invalid("missing sphere pair on install"));
            };
            if part.spheres != self.spheres {
                return Err(invalid(
                    "restored sphere pair differs from its public state",
                ));
            }
            if let Some(expected) = &self.pair
                && *part != *expected
            {
                return Err(invalid("restored sphere pair differs from its receipt"));
            }
            return Ok(Some(*part));
        }
        for i in 0..2 {
            if !includes(self.hinge.sample.mask, i) {
                let Reply::Sphere(s) =
                    install(self.owners[i + 1], Seed::Sphere(i, self.spheres[i]))?
                else {
                    return Err(invalid("missing restored loose sphere"));
                };
                if s != self.spheres[i] {
                    return Err(invalid("restored loose sphere differs from its receipt"));
                }
            }
        }
        Ok(None)
    }

    fn state(&self, joint_id: u64) -> MultiSphereObservation {
        MultiSphereObservation {
            hinge: ArticulationObservation {
                tick: self.tick,
                joint_id,
                links: self.hinge.sample.links,
                q: self.hinge.sample.q,
                qdot: self.hinge.sample.qdot,
                ground_reactions: None,
            },
            spheres: self.spheres,
            reactions: self.hinge.sample.reactions,
            sphere_reaction: self
                .pair
                .as_ref()
                .map_or(self.hinge.sample.sphere_reaction, |p| p.reaction),
        }
    }
    fn validate_layout(&self, spec: &MultiSphereSpec) -> Result<()> {
        if !(3..=8).contains(&self.width)
            || self.owners.iter().any(|s| *s >= self.width)
            || self.epoch > self.generation
            || self.hinge.image.is_empty()
            || self.hinge.sample.mask != owner_mask(self.owners)
            || pair_owned(self.owners) != self.pair.is_some()
            || self.pair.as_ref().is_some_and(|p| p.image.is_empty() || p.spheres != self.spheres)
            || self.spheres.each_ref().map(|s| s.id) != spec.spheres.map(|s| s.id)
            || self.hinge.sample.spheres.each_ref().map(|s| s.id) != spec.spheres.map(|s| s.id)
            || self.hinge.sample.links.each_ref().map(|s| s.id) != spec.hinge.links.map(|s| s.id)
            // Included spheres have two copies in the public cut: the native
            // observation and the coordinator's per-role table. A detached
            // sphere intentionally diverges from its disabled graph slot.
            || self.spheres.iter().enumerate().any(|(i, s)| {
                includes(self.hinge.sample.mask, i) && *s != self.hinge.sample.spheres[i]
            })
        {
            return Err(invalid("invalid multi-sphere cut"));
        }
        Ok(())
    }
    fn validate(&self, spec: &MultiSphereSpec) -> Result<()> {
        self.validate_layout(spec)?;
        self.check_native_effort(&self.hinge.image)
    }
    fn check_native_effort(&self, image: &[u8]) -> Result<()> {
        let native =
            gz_physics_multifidelity::MultiFidelityBackend::moving_checkpoint_effort(image)?;
        if self.pending.map(f64::to_bits) != native.map(f64::to_bits) {
            return Err(invalid(
                "hinge graph differs from the pending multi-sphere effort",
            ));
        }
        Ok(())
    }
    fn accept_hinge(&mut self, h: HingePart) -> Result<()> {
        if h.sample.mask != owner_mask(self.owners) {
            return Err(invalid("worker installed unexpected membership"));
        }
        for i in 0..2 {
            if includes(h.sample.mask, i) {
                self.spheres[i] = h.sample.spheres[i];
            }
        }
        self.hinge = h;
        Ok(())
    }
}
fn pair_owned([h, a, b]: [u8; 3]) -> bool {
    a == b && h != a
}
fn owner_mask(o: [u8; 3]) -> u8 {
    u8::from(o[1] == o[0]) | (u8::from(o[2] == o[0]) << 1)
}
fn includes(mask: u8, i: usize) -> bool {
    mask & (1 << i) != 0
}
#[derive(Serialize, Deserialize)]
enum Seed {
    Hinge(#[serde(with = "serde_bytes")] Option<Vec<u8>>),
    Sphere(usize, ArticulationLinkState),
    Pair {
        #[serde(with = "serde_bytes")]
        image: Option<Vec<u8>>,
        spheres: [ArticulationLinkState; 2],
    },
}
#[derive(Serialize, Deserialize)]
enum Command {
    Fence,
    Install(Seed),
    Step,
    Torque(f64),
    MergePair(Box<PairPart>),
    SplitPair,
    PreviewPair,
    Plan {
        mask: u8,
        spheres: [ArticulationLinkState; 2],
    },
}
impl Command {
    fn name(&self) -> &'static str {
        match self {
            Command::Fence => "fence",
            Command::Install(_) => "install",
            Command::Step => "step",
            Command::Torque(_) => "torque",
            Command::MergePair(_) => "merge_pair",
            Command::SplitPair => "split_pair",
            Command::PreviewPair => "preview",
            Command::Plan { .. } => "plan",
        }
    }
}
#[derive(Serialize, Deserialize)]
enum Reply {
    Empty,
    Hinge(Box<HingePart>),
    Sphere(ArticulationLinkState),
    Pair(Box<PairPart>),
    SplitPair(Box<(HingePart, PairPart)>),
    PairEndpoint([[f64; 3]; 2]),
}

impl Reply {
    fn fenced(self) -> Result<()> {
        match self {
            Self::Empty => Ok(()),
            _ => Err(invalid("unexpected multi-sphere fence response")),
        }
    }
}

#[cfg(test)]
mod codec_tests {
    use super::{Seed, worker};
    use bincode::Options;

    #[test]
    fn native_image_buffers_keep_the_v2_bytes_and_frame_limit() {
        // Legacy Seed::Hinge is variant zero and its optional image is an
        // ordinary length-prefixed sequence of individual bytes.
        for image in [None, Some(vec![]), Some((0..=255).collect::<Vec<u8>>())] {
            let legacy = worker::encode(&(0_u32, &image)).unwrap();
            let Seed::Hinge(restored) = worker::codec().deserialize(&legacy).unwrap() else {
                panic!("wrong seed variant");
            };
            assert_eq!(restored, image);
            assert_eq!(worker::encode(&Seed::Hinge(image)).unwrap(), legacy);
        }

        let mut truncated = worker::encode(&Seed::Hinge(Some(vec![1, 2, 3]))).unwrap();
        truncated.pop();
        assert!(worker::codec().deserialize::<Seed>(&truncated).is_err());
        assert!(worker::encode(&Seed::Hinge(Some(vec![0; worker::LIMIT]))).is_err());
    }
}

#[cfg(test)]
#[path = "../tests/support/multi_sphere_approach.rs"]
mod test_scene;
