// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{
    floating_tree::worker::{Action, Answer},
    moving::worker::stdio_relay::Delivery,
};

#[test]
#[ignore = "requires GZ_FLOATING_TREE_TEST_WORKER pointing to the native worker"]
fn lost_contact_sample_preserves_the_first_finger_pad_reaction() -> Test {
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let (spec, cold) = recipe(CLOTH)?;
    let impact_tick = spec.barriers[0].tick;
    let control_dir = tempfile::tempdir()?;
    let mut control =
        ArticulatedMaterialPool::create(&exe, control_dir.path(), 2, spec, cold.clone())?;
    while control.tick() + 1 < impact_tick {
        control.advance()?;
    }
    assert!(control.last_impact().is_none());
    let prior = fs::read(control_dir.path().join(FILE))?;
    let prior_particles = control.particles().to_vec();
    control.advance()?;
    let expected = control.last_impact().expect("gripper contacted the sheet");
    assert_eq!(expected.tick, impact_tick);
    let [left, right] = expected.loads.as_slice() else {
        panic!("both finger pads must contact the sheet");
    };
    assert_ne!(left.link, right.link);
    assert!(
        expected
            .loads
            .iter()
            .all(|load| load.initial_normal_velocity < 0.
                && load.on_link.iter().any(|component| component.abs() > 0.))
    );

    for available in [true, false] {
        let dir = tempfile::tempdir()?;
        let deployment = dir.path().join("physics_worker");
        let parked = dir.path().join("parked_worker");
        fs::copy(&exe, &deployment)?;
        let archive = dir.path().join(FILE);
        fs::write(&archive, &prior)?;
        let mut live = ArticulatedMaterialPool::resume(&deployment, dir.path(), cold.clone())?;
        let (sent, observed) = std::sync::mpsc::channel();
        let relay = live
            .rigid
            .as_mut()
            .unwrap()
            .relay_owner(move |tick, request, answer| {
                if let (Action::SamplePoints(sites), Answer::Basis(basis)) =
                    (&request.action, &answer)
                {
                    sent.send((tick, sites.clone(), basis.clone())).unwrap();
                    return Delivery::Close;
                }
                Delivery::Reply(answer)
            })?;
        if !available {
            // The running owner is still reachable. Only a replacement needs this path.
            fs::rename(&deployment, &parked)?;
        }
        let result = live.advance();
        relay.join().expect("gripper sample relay panicked")?;
        let (sample_tick, sites, basis) = observed.try_recv()?;
        assert_eq!(sample_tick, impact_tick);
        assert_eq!(basis, expected.basis);
        assert_eq!(sites.len(), expected.loads.len());
        for (site, load) in sites.iter().zip(&expected.loads) {
            assert_eq!((site.link, site.local_point), (load.link, load.local_point));
        }
        if available {
            result?;
        } else {
            assert!(
                matches!(result, Err(ArticulationError::Io(ref error))
                if error.kind() == std::io::ErrorKind::NotFound),
                "{result:?}"
            );
            assert_eq!(fs::read(&archive)?, prior);
            assert_eq!(live.tick() + 1, impact_tick);
            assert!(live.last_impact().is_none());
            assert_eq!(live.particles(), prior_particles);
            assert_eq!(live.worker_pid(live.owner()), None);
            drop(live);
            assert!(matches!(
                ArticulatedMaterialPool::resume(&deployment, dir.path(), cold.clone()),
                Err(ArticulationError::Io(ref error)) if error.kind() == std::io::ErrorKind::NotFound
            ));
            fs::rename(&parked, &deployment)?;
            live = ArticulatedMaterialPool::resume(&deployment, dir.path(), cold.clone())?;
            live.advance()?;
        }
        assert_eq!(live.last_impact(), Some(expected));
        assert_eq!(live.native_image(), control.native_image());
        assert_eq!(live.material_image(), control.material_image());
        drop(live);
        let reopened = ArticulatedMaterialPool::resume(&deployment, dir.path(), cold.clone())?;
        assert_eq!(reopened.last_impact(), Some(expected));
        assert_eq!(reopened.observation(), control.observation());
    }
    Ok(())
}
