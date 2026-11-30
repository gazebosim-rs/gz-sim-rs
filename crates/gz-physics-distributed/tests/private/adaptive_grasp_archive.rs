// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

pub(super) fn prior_replay_at_same_tick(
    exe: &Path,
    queue: &[u8],
    prior: &[u8],
) -> std::result::Result<Vec<u8>, Box<dyn Error>> {
    let (_, _, old_replay): (GraspFleetSpec, Saved, Replay) =
        codec(REPLAY_LIMIT).deserialize(&queue[40..])?;
    let (recipe, after, history): (GraspFleetSpec, Saved, Replay) =
        codec(REPLAY_LIMIT).deserialize(&prior[40..])?;
    refuse_foreign_early_inputs(exe, &recipe, &after, &history)?;
    // An expired journal stores the count of all input events, including each step.
    let mut expired = serde_json::to_value(&old_replay)?;
    expired["budget"]["max_intervals"] = 99.into();
    expired["history"] = serde_json::json!({"Expired": {"intervals":99, "events":98}});
    let too_few_events: Replay = serde_json::from_value(expired.clone())?;
    assert!(too_few_events.validate(&recipe, &after).is_err());
    expired["history"]["Expired"]["events"] = 99.into();
    let at_limit: Replay = serde_json::from_value(expired)?;
    at_limit.validate(&recipe, &after)?;
    let bytes = codec(REPLAY_LIMIT).serialize(&(recipe, after, old_replay))?;
    let mismatch = [
        REPLAY_MAGIC.as_slice(),
        Sha256::digest(&bytes).as_slice(),
        &bytes,
    ]
    .concat();
    let uploaded = tempfile::tempdir()?;
    let file = uploaded.path().join(FILE);
    fs::write(&file, &mismatch)?;
    assert!(
        AdaptiveGraspFleetPool::resume(exe, uploaded.path()).is_err(),
        "accepted a prior journal with a later held torque at the same tick"
    );
    assert_eq!(fs::read(&file)?, mismatch);
    fs::write(&file, prior)?;
    let mut resumed = AdaptiveGraspFleetPool::resume(exe, uploaded.path())?;
    command(&mut resumed, "warm_join", 999)?;
    Ok(fs::read(&file)?)
}

pub(super) fn loaded_joint_after_reopen(exe: &Path, image: &[u8]) -> Test {
    let (spec, saved, replay): (GraspFleetSpec, Saved, Replay) =
        codec(REPLAY_LIMIT).deserialize(&image[40..])?;
    let dir = tempfile::tempdir()?;
    let before = dir.path().join(FILE);
    let mut stale = saved.clone();
    if let Saved::Coupled { cut, joined_at } = &mut stale {
        *joined_at = Some(cut.snapshot.tick);
    } else {
        panic!("expected joined grippers");
    }
    let data = codec(REPLAY_LIMIT).serialize(&(&spec, &stale, &replay))?;
    let bad = [
        REPLAY_MAGIC.as_slice(),
        Sha256::digest(&data).as_slice(),
        &data,
    ]
    .concat();
    fs::write(&before, &bad)?;
    assert!(AdaptiveGraspFleetPool::resume(exe, dir.path()).is_err());
    assert_eq!(fs::read(&before)?, bad);
    fs::write(&before, image)?;
    let control = tempfile::tempdir()?;
    fs::write(control.path().join(FILE), image)?;
    let mut resumed = AdaptiveGraspFleetPool::resume(exe, dir.path())?;
    let mut reference = AdaptiveGraspFleetPool::resume(exe, control.path())?;
    let id = spec.assemblies[0].payload.tree.joints[0].joint_id;
    let owner = resumed.owners()[0];
    // Lose the owner's acknowledgement of a real motor change after both grippers share a world.
    resumed.drop_next_acknowledgement(owner)?;
    for pool in [&mut resumed, &mut reference] {
        pool.set_velocity_motor(id, None)?;
        pool.queue_effort(id, 0.0001)?;
    }
    assert_eq!(resumed.pending_joint_effort(id), Some(0.0001));
    assert!(resumed.velocity_motor(id).is_none());
    for _ in 0..4 {
        resumed.advance()?;
        reference.advance()?;
        assert_eq!(resumed.cross_reactions(), reference.cross_reactions());
        assert_eq!(fs::read(&before)?, fs::read(control.path().join(FILE))?);
    }
    Ok(())
}

fn refuse_foreign_early_inputs(
    exe: &Path,
    recipe: &GraspFleetSpec,
    cut: &Saved,
    replay: &Replay,
) -> Test {
    use serde_json::json;
    let root = tempfile::tempdir()?;
    let file = root.path().join(FILE);
    let joint = recipe.assemblies[0].payload.tree.joints[0].joint_id;
    let part = recipe.assemblies[0].payload.payload.id;
    let value = (0.0002_f64).to_bits();
    let force = [value, 0, 0];
    for (name, kind, changed) in [
        (
            "motor addressed to payload",
            "Motor",
            json!({"Motor":[part,null]}),
        ),
        (
            "queued effort addressed to payload",
            "Motor",
            json!({"Queue":[part,value]}),
        ),
        (
            "force addressed to joint",
            "Step",
            json!({"Step":{"efforts":[], "forces":[[joint,force]]}}),
        ),
        (
            "effort addressed to payload",
            "Step",
            json!({"Step":{"efforts":[[part,value]], "forces":[]}}),
        ),
        (
            "duplicate joint",
            "Step",
            json!({"Step":{"efforts":[[joint,value],[joint,value]], "forces":[]}}),
        ),
        (
            "duplicate payload",
            "Step",
            json!({"Step":{"efforts":[], "forces":[[part,force],[part,force]]}}),
        ),
    ] {
        let mut altered = serde_json::to_value(replay)?;
        let runs = altered["history"]["Recording"]["runs"]
            .as_array_mut()
            .unwrap();
        let position = runs
            .iter()
            .position(|r| r["event"].get(kind).is_some())
            .unwrap();
        assert!(position + 1 < runs.len());
        runs[position]["event"] = changed;
        let altered: Replay = serde_json::from_value(altered)?;
        let body = codec(REPLAY_LIMIT).serialize(&(recipe, cut, &altered))?;
        let bytes = [
            REPLAY_MAGIC.as_slice(),
            Sha256::digest(&body).as_slice(),
            &body,
        ]
        .concat();
        fs::write(&file, &bytes)?;
        assert!(
            AdaptiveGraspFleetPool::open_scene_with_replay(
                exe,
                root.path(),
                Some(cut.width()),
                recipe.clone(),
                replay.budget
            )
            .is_err(),
            "accepted {name}"
        );
        assert_eq!(fs::read(&file)?, bytes);
    }
    Ok(())
}
