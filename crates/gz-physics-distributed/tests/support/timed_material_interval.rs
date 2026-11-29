// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Conditions on private native contact intervals and their public checkpoints.
use super::*;
use crate::{floating_tree::native::TimedWorld, paged_native::PagedWorld};

type Test<T = ()> = std::result::Result<T, Box<dyn std::error::Error>>;
type World = TimedWorld<AutomaticMaterialSpec>;
const WORLD: &str = include_str!("../../../../examples/articulated_transient_cable.sdf");

fn spec() -> Test<AutomaticMaterialSpec> {
    let s=gz_sim_scene::deformable::articulated_impact::distributed_automatic_material_contact_tree_spec(WORLD,"timed.sdf","default")?;
    Ok(AutomaticMaterialSpec {
        tree: ContactTreeSpec {
            tree: serde_json::from_value(serde_json::to_value(s.tree)?)?,
            limits: serde_json::from_value(serde_json::to_value(s.limits)?)?,
        },
        material_name: s.material_name,
        step_ns: s.step.as_nanos() as u64,
        links: s.links,
        restitution: s.restitution,
    })
}

fn request(world: &mut World, op: Subrequest) -> Result<Subreply> {
    let packet = world.private([7; 32], 3, &encode(&op, NATIVE_LIMIT)?)?;
    decode(&packet, NATIVE_LIMIT)
}

#[test]
fn only_the_matching_applied_contact_can_finish_the_private_interval() -> Test {
    let s = spec()?;
    let mut world = World::new(&s)?;
    let cold = world.capture_bytes(0)?;
    assert!(world.queue(s.tree.tree.joints[0].joint_id, 0.01).is_err());
    assert!(world.motor(s.tree.tree.joints[0].joint_id, None).is_err());
    assert!(world.advance(&[], &[]).is_err());
    assert!(
        request(
            &mut world,
            Subrequest::Head {
                nanos: s.step_ns + 1
            }
        )
        .is_err()
    );
    assert_eq!(world.capture_bytes(0)?, cold);
    let Subreply::Head { stamp, .. } = request(&mut world, Subrequest::Head { nanos: 1_000_000 })?
    else {
        panic!("missing head")
    };
    assert!(world.capture_bytes(0).is_err());
    let missing = encode(&None::<[u8; 32]>, NATIVE_LIMIT)?;
    assert!(world.finish_private(&missing).is_err());
    let site = ArticulatedPointSite {
        link: s.links[0],
        local_point: [0.002, 0., 0.],
    };
    let mut old = stamp;
    old[0] ^= 1;
    assert!(
        request(
            &mut world,
            Subrequest::Sample {
                stamp: old,
                sites: vec![site]
            }
        )
        .is_err()
    );
    let Subreply::Sample { seal, basis } = request(
        &mut world,
        Subrequest::Sample {
            stamp,
            sites: vec![site],
        },
    )?
    else {
        panic!("missing sample")
    };
    assert_eq!(basis.links, s.tree.tree.links.len());
    let apply = |impulse| Subrequest::Apply {
        stamp,
        sites: vec![site],
        seal,
        impulses: vec![impulse],
    };
    assert!(request(&mut world, apply([0.; 3])).is_err());
    let Subreply::Applied(receipt) = request(&mut world, apply([0., 0., 0.007]))? else {
        panic!("missing impulse")
    };
    assert_ne!(receipt.after_velocities, basis.velocities);
    assert!(request(&mut world, apply([0., 0., 0.007])).is_err());
    assert!(
        world
            .finish_private(&encode(&Some(old), NATIVE_LIMIT)?)
            .is_err()
    );
    world.finish_private(&encode(&Some(stamp), NATIVE_LIMIT)?)?;
    let cut = world.capture_bytes(1)?;
    let mut resumed = World::restore_bytes(&s, (), 1, &cut)?;
    assert_eq!(resumed.capture_bytes(1)?, cut);
    resumed.finish_private(&missing)?;
    world.finish_private(&missing)?;
    assert_eq!(resumed.capture_bytes(2)?, world.capture_bytes(2)?);
    Ok(())
}

#[test]
fn native_image_duration_and_observed_pose_must_agree_before_recovery() -> Test {
    let s = spec()?;
    let mut w = World::new(&s)?;
    let no_contact = encode(&None::<[u8; 32]>, NATIVE_LIMIT)?;
    w.finish_private(&no_contact)?;
    let bytes = w.capture_bytes(1)?;
    assert!(w.capture_bytes(0).is_err());
    assert!(World::restore_bytes(&s, (), 0, &bytes).is_err());
    let mut changed: TimedCut = decode(&bytes, NATIVE_LIMIT)?;
    changed.last_ns -= 1;
    let err = World::restore_bytes(&s, (), 1, &encode(&changed, NATIVE_LIMIT)?)
        .err()
        .expect("mismatched solver time");
    assert!(err.to_string().contains("duration disagrees"));
    changed.last_ns += 1;
    changed.state.links[0].position[0] += 0.001;
    let err = World::restore_bytes(&s, (), 1, &encode(&changed, NATIVE_LIMIT)?)
        .err()
        .expect("mismatched solver pose");
    assert!(err.to_string().contains("changed accepted native motion"));
    let good = World::restore_bytes(&s, (), 1, &bytes)?;
    assert_eq!(good.capture_bytes(1)?, bytes);
    Ok(())
}
