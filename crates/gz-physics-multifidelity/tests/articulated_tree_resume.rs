// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#![cfg(feature = "partition-checkpoint")]

use gz_physics::{BodyId, BodySpec, DynamicBackend, Inertia, JointId, PlaneSpec, Shape};
use gz_physics_multifidelity::MultiFidelityBackend;
use gz_physics_rapier::GroundReaction;
use std::time::Duration;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
const DT: Duration = Duration::from_millis(1);

struct Linkage {
    backend: MultiFidelityBackend,
    links: [BodyId; 3],
    joints: [JointId; 2],
    floor: Option<BodyId>,
}

impl Linkage {
    // Use the asymmetric, laterally moving three-link support from the native grounded fixture.
    fn new(floor_height: Option<f64>) -> Result<Self> {
        let gravity = if floor_height.is_some() { -9.81 } else { 0. };
        let mut backend = MultiFidelityBackend::new([0., 0., gravity])?;
        let floor = floor_height
            .map(|height| {
                backend.spawn_static_plane(PlaneSpec {
                    position: [0., 0., height],
                    orientation: [0., 0., 0., 1.],
                    size: [5., 6.],
                })
            })
            .transpose()?;
        let coords = [[0., 0., 0.53], [-0.24, 0., 0.24], [0.23, 0.03, 0.25]];
        let mut link = |position| -> Result<BodyId> {
            let id = backend.spawn_articulation_link(
                BodySpec {
                    position,
                    velocity: [0.18, -0.05, 0.],
                    mass: Some(1.5),
                    shape: Shape::Sphere { radius: 0.12 },
                },
                Default::default(),
                Some(Inertia {
                    center: [0.008, -0.005, 0.012],
                    orientation: [0., 0., 0., 1.],
                    tensor: [0.036, 0.04, 0.042, 0., 0., 0.],
                }),
            )?;
            backend.set_self_collision_group(id, Some(5))?;
            Ok(id)
        };
        let links = [link(coords[0])?, link(coords[1])?, link(coords[2])?];
        let mut hinge = |child: usize| {
            let anchor = std::array::from_fn(|axis| (coords[0][axis] + coords[child][axis]) * 0.5);
            backend.add_limited_revolute(
                Some(links[0]),
                links[child],
                anchor,
                [0., 1., 0.],
                [-0.33, 0.36],
            )
        };
        let joints = [hinge(1)?, hinge(2)?];
        Ok(Self {
            backend,
            links,
            joints,
            floor,
        })
    }

    fn reactions(&self) -> Result<[GroundReaction; 3]> {
        let ground = self.floor.unwrap();
        let reaction = |link| self.backend.ground_reaction(link, ground);
        Ok([
            reaction(self.links[0])?,
            reaction(self.links[1])?,
            reaction(self.links[2])?,
        ])
    }

    fn compare_motion(&self, other: &Self) {
        for (a, b) in self.links.into_iter().zip(other.links) {
            assert_eq!(
                self.backend.state(a).unwrap(),
                other.backend.state(b).unwrap()
            );
        }
        for (a, b) in self.joints.into_iter().zip(other.joints) {
            assert_eq!(
                self.backend.joint_state(a).unwrap(),
                other.backend.joint_state(b).unwrap()
            );
        }
    }
}

#[test]
fn queued_effort_changes_the_first_resumed_ground_reaction() -> Result<()> {
    let mut live = Linkage::new(Some(0.))?;
    let mut loaded = false;
    for _ in 0..600 {
        live.backend.step(DT)?;
        let r = live.reactions()?;
        if r[1].active
            && r[1].normal_impulse > 0.005
            && r[1].warmstart_normal_impulse > 0.
            && r[1].tangent_impulse[0].abs() > 1e-6
        {
            loaded = true;
            break;
        }
    }
    assert!(loaded, "a moving support link must load the floor");
    let no_effort = live.backend.checkpoint_grounded_revolute_tree()?;
    live.backend.add_joint_effort(live.joints[0], 3.)?;
    let image = live.backend.checkpoint_grounded_revolute_tree()?;
    assert_ne!(image, no_effort);
    let mut resumed = Linkage::new(Some(0.))?;
    // A raised plane has the same bodies and joints but a different physical recipe.
    let mut raised = Linkage::new(Some(0.015))?;
    raised.backend.step(DT)?;
    let wrong_height = raised.backend.checkpoint_grounded_revolute_tree()?;
    let pristine = Linkage::new(Some(0.))?;
    assert!(
        resumed
            .backend
            .restore_grounded_revolute_tree(&wrong_height)
            .is_err()
    );
    pristine.compare_motion(&resumed);
    assert_eq!(
        resumed.backend.pending_joint_effort(resumed.joints[0]),
        None
    );
    resumed.backend.restore_grounded_revolute_tree(&image)?;
    assert_eq!(
        resumed.backend.pending_joint_effort(resumed.joints[0]),
        Some(3.)
    );
    let mut unpowered = Linkage::new(Some(0.))?;
    unpowered
        .backend
        .restore_grounded_revolute_tree(&no_effort)?;
    assert_eq!(live.reactions()?, resumed.reactions()?);
    resumed.backend.step(Duration::ZERO)?;
    assert_eq!(resumed.backend.checkpoint_grounded_revolute_tree()?, image);

    live.backend.step(DT)?;
    resumed.backend.step(DT)?;
    unpowered.backend.step(DT)?;
    live.compare_motion(&resumed);
    assert_eq!(
        resumed.backend.pending_joint_effort(resumed.joints[0]),
        None
    );
    let first = live.reactions()?;
    assert_eq!(first, resumed.reactions()?);
    let idle = unpowered.reactions()?;
    let delta = (first[1].normal_impulse - idle[1].normal_impulse).abs();
    assert!(
        first[1].active && first[1].normal_impulse > 0. && delta > 1e-6,
        "first loaded {first:?}; without queued effort {idle:?}"
    );
    println!(
        "First resumed support impulse {} N·s, change from queued torque {} N·s",
        first[1].normal_impulse, delta
    );
    for _ in 0..32 {
        live.backend.step(DT)?;
        resumed.backend.step(DT)?;
        live.compare_motion(&resumed);
        assert_eq!(live.reactions()?, resumed.reactions()?);
    }
    Ok(())
}

#[test]
fn timed_floating_reload_preserves_the_substep_and_queued_effort_across_a_fixed_step() -> Result<()>
{
    let mut live = Linkage::new(None)?;
    let last = Duration::from_micros(375);
    for _ in 0..24 {
        live.backend.add_joint_effort(live.joints[1], -2.)?;
        live.backend.step(last)?;
    }
    let idle = live.backend.checkpoint_timed_revolute_tree(last)?;
    live.backend.add_joint_effort(live.joints[0], 2.5)?;
    let image = live.backend.checkpoint_timed_revolute_tree(last)?;
    assert!(
        live.backend
            .checkpoint_timed_revolute_tree(last + Duration::from_nanos(1))
            .is_err()
    );
    assert!(live.backend.checkpoint_floating_revolute_tree().is_err());
    let mut resumed = Linkage::new(None)?;
    assert!(
        resumed
            .backend
            .restore_floating_revolute_tree(&image)
            .is_err()
    );
    let restored_dt = resumed.backend.restore_timed_revolute_tree(&image)?;
    assert_eq!(restored_dt, last);
    assert_eq!(
        resumed.backend.pending_joint_effort(resumed.joints[0]),
        Some(2.5)
    );
    live.compare_motion(&resumed);
    let mut unpowered = Linkage::new(None)?;
    unpowered.backend.restore_timed_revolute_tree(&idle)?;
    live.backend.step(last)?;
    resumed.backend.step(restored_dt)?;
    unpowered.backend.step(last)?;
    assert_eq!(
        resumed.backend.pending_joint_effort(resumed.joints[0]),
        None
    );
    live.compare_motion(&resumed);
    let rate = |tree: &Linkage| tree.backend.joint_state(tree.joints[0]).unwrap().velocity;
    assert!((rate(&live) - rate(&unpowered)).abs() > 1e-4);
    live.backend.step(DT)?;
    resumed.backend.step(DT)?;
    live.compare_motion(&resumed);
    live.backend.add_joint_effort(live.joints[1], -1.5)?;
    let fixed = live.backend.checkpoint_floating_revolute_tree()?;
    let mut next = Linkage::new(None)?;
    // The 1 ms fixed-step format still requires its own decoder.
    assert!(next.backend.restore_timed_revolute_tree(&fixed).is_err());
    next.backend.restore_floating_revolute_tree(&fixed)?;
    assert_eq!(
        next.backend.pending_joint_effort(next.joints[1]),
        Some(-1.5)
    );
    for _ in 0..24 {
        live.backend.step(DT)?;
        next.backend.step(DT)?;
        live.compare_motion(&next);
    }
    Ok(())
}
