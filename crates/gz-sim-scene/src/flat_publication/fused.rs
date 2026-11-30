// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Read each native link once into its public link and model components while
//! their rows are together in cache. Recheck row ownership on every commit.
use super::*;

pub(crate) fn install(sim: &mut Simulation) {
    sim.world_mut().init_resource::<Published>();
    for phase in [Phase::PhysicsCommit, Phase::Reset] {
        sim.add_systems(
            phase,
            (
                publish.after(PhysicsReset),
                (sync_bodies, sync_models, sync_local_poses)
                    .chain()
                    .run_if(|published: Res<Published>| !published.0),
                sync_attached_poses,
            )
                .chain(),
        );
    }
}

type NativeLinks<'w, 's> = Query<
    'w,
    's,
    (
        &'static EntityId,
        &'static ChildOf,
        &'static BodyHandle,
        Option<&'static LinkCenterOfMass>,
        &'static mut WorldPose,
        &'static mut Velocity,
        &'static mut LocalPose,
    ),
    (Without<ModelAnchor>, PoseUpdateFilter),
>;

type Census<'w, 's> = (
    Query<'w, 's, (), With<ModelAnchor>>,
    Query<'w, 's, (), LocalFilter>,
    Query<'w, 's, (), (With<BodyHandle>, With<WorldPose>, With<Velocity>)>,
);

fn publish(
    mut published: ResMut<Published>,
    backend: Res<PhysicsBackend>,
    roots: Query<(Entity, &WorldPose), RootFilter>,
    (all_models, all_locals, native): Census,
    mut models: Models,
    mut links: NativeLinks,
) {
    published.0 = false;
    let count = all_models.count();
    if count == 0 || native.count() != count || all_locals.count() != 2 * count {
        return;
    }
    let Ok((root_entity, &root)) = roots.single() else {
        return;
    };
    // Both queries contain only table-stored components and archetypal filters.
    let Some((entities, parents, anchors, models, model_locals)) = models
        .contiguous_iter_mut()
        .expect("table model query")
        .find(|rows| rows.0.len() == count)
    else {
        return;
    };
    let Some((ids, owners, handles, centers, link_poses, velocities, link_locals)) = links
        .contiguous_iter_mut()
        .expect("table link query")
        .find(|rows| rows.0.len() == count)
    else {
        return;
    };
    let (models, _) = bevy_ecs::change_detection::ContiguousMut::split(models);
    let (model_locals, _) = bevy_ecs::change_detection::ContiguousMut::split(model_locals);
    let (link_poses, _) = bevy_ecs::change_detection::ContiguousMut::split(link_poses);
    let (velocities, _) = bevy_ecs::change_detection::ContiguousMut::split(velocities);
    let (link_locals, _) = bevy_ecs::change_detection::ContiguousMut::split(link_locals);
    let write = |start: usize,
                 models: &mut [WorldPose],
                 model_locals: &mut [LocalPose],
                 poses: &mut [WorldPose],
                 velocities: &mut [Velocity],
                 link_locals: &mut [LocalPose]| {
        let mut valid = true;
        backend.read_states(&mut |states| {
            for j in 0..models.len() {
                let i = start + j;
                if parents[i].parent() != root_entity
                    || owners[i].parent() != entities[i]
                    || anchors[i].link != ids[i].get()
                {
                    valid = false;
                    break;
                }
                let state = states
                    .state(handles[i].id())
                    .expect("scene owns body lifecycle");
                publish_body(
                    state,
                    centers.map(|c| &c[i]),
                    &mut poses[j],
                    &mut velocities[j],
                );
                let model = poses[j].compose(anchors[i].link_to_model);
                models[j] = model;
                model_locals[j] = local_from_world(root, &model);
                link_locals[j] = local_from_world(model, &poses[j]);
            }
        });
        valid
    };
    // Small fleets use the same column join without waking a worker pool.
    published.0 = if parallel_pose_updates(count) {
        let batch = pose_batch_rows(count);
        bevy_tasks::ComputeTaskPool::get()
            .scope(|scope| {
                for (chunk, ((((models, model_locals), poses), velocities), link_locals)) in models
                    .chunks_mut(batch)
                    .zip(model_locals.chunks_mut(batch))
                    .zip(link_poses.chunks_mut(batch))
                    .zip(velocities.chunks_mut(batch))
                    .zip(link_locals.chunks_mut(batch))
                    .enumerate()
                {
                    scope.spawn(async move {
                        write(
                            chunk * batch,
                            models,
                            model_locals,
                            poses,
                            velocities,
                            link_locals,
                        )
                    });
                }
            })
            .into_iter()
            .all(|matched| matched)
    } else {
        write(0, models, model_locals, link_poses, velocities, link_locals)
    };
    // On a partial match the normal systems republish every destination from
    // native state and the true hierarchy before attachments or clients run.
}

#[cfg(test)]
#[path = "../../tests/private/fused_publication.rs"]
mod tests;
