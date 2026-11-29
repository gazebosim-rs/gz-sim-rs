// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_proto::{msgs::CameraInfo, prost::Message};
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step, reset_loaded_world};
use std::{num::NonZeroUsize, sync::Arc};
use zenoh::Wait;

fn source(rate: f64) -> String {
    include_str!("../fixtures/m6-depth.sdf").replace(
        "<update_rate>10</update_rate>",
        &format!("<update_rate>{rate}</update_rate>"),
    )
}

fn load(xml: &str) -> Simulation {
    load_world_with_sdf_step(
        xml,
        "m119-depth-owner",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap()
}

fn open_session() -> Session {
    zenoh::open(zenoh::Config::from_json5("{mode:'peer',listen:{endpoints:['tcp/127.0.0.1:0']},connect:{endpoints:[]},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}").unwrap()).wait().unwrap()
}

fn config() -> CameraOutputConfig {
    CameraOutputConfig {
        origin: [0.; 3],
        frame_id: "m119/depth".into(),
        image_key: "@/m119@/image".into(),
        info_key: "@/m119@/info".into(),
        worker_path: "/nonexistent/worker".into(),
        max_message_bytes: NonZeroUsize::new(1024).unwrap(),
    }
}

fn prepare(
    sim: &Simulation,
    session: &Session,
    scope: &CameraWriterScope,
) -> ScheduledCameraOutput {
    ScheduledCameraOutput::prepare(sim, session, scope, config())
        .unwrap()
        .unwrap()
}

fn stamp(sample: zenoh::sample::Sample) -> Duration {
    let packet = CameraInfo::decode(sample.payload().to_bytes().as_ref()).unwrap();
    let header = packet.header.unwrap();
    assert_eq!(header.data[0].key, "frame_id");
    assert_eq!(header.data[0].value, ["m119/depth"]);
    let k = packet.intrinsics.unwrap().k;
    assert_eq!(k.len(), 9);
    assert!((k[0] - 32.).abs() < 1e-12);
    assert!((k[4] - 32.).abs() < 1e-12);
    assert_eq!((k[2], k[5]), (32., 32.));
    let time = header.stamp.unwrap();
    Duration::new(time.sec.try_into().unwrap(), time.nsec.try_into().unwrap())
}

fn pending_snapshot(owner: &ScheduledCameraOutput) -> Vec<u8> {
    let crate::Phase::Submit(request) = &owner.output.acquisition.as_ref().unwrap().phase else {
        panic!("expected the admitted snapshot before IPC progress");
    };
    let mut bytes = Vec::new();
    gz_render_protocol::write_request(&mut bytes, request).unwrap();
    bytes
}

#[test]
fn m119_depth_rate_changes_preserve_deadline_and_publish_independent_cadence() {
    for (requested, end, expected) in [(50., 50, vec![1, 10, 30, 50]), (200., 15, vec![1, 10, 15])]
    {
        let mut sim = load(&source(100.));
        let session = open_session();
        let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
        let infos = session.declare_subscriber("@/m119@/info").wait().unwrap();
        let mut owner = prepare(&sim, &session, &scope);
        let sensor = owner.output.bound_sensor.0.clone();
        let reservations = scope.entries.lock().unwrap().clone();
        let mut observed = Vec::new();
        for tick in 1..=end {
            sim.step_exact(1).unwrap();
            if tick == 3 {
                let before = (
                    sim.elapsed(),
                    owner.last_attempt,
                    owner.output.next_id,
                    owner.output.sequence,
                );
                assert!(matches!(
                    owner.update_rate(&sim),
                    Err(CameraRateError::UnsupportedMode)
                ));
                assert!(matches!(
                    owner.set_update_rate(&sim, requested),
                    Err(CameraRateError::UnsupportedMode)
                ));
                let rate = owner.set_depth_update_rate(&sim, requested).unwrap();
                assert_eq!(
                    (rate.authored_rate_hz, rate.effective_rate_hz),
                    (100., requested)
                );
                assert_eq!(
                    owner.depth_update_rate(&sim).unwrap().effective_rate_hz,
                    requested
                );
                assert_eq!(
                    before,
                    (
                        sim.elapsed(),
                        owner.last_attempt,
                        owner.output.next_id,
                        owner.output.sequence
                    )
                );
                assert!(!owner.schedule.is_due(Duration::from_millis(9)));
                assert!(owner.schedule.is_due(Duration::from_millis(10)));
                assert!(Arc::ptr_eq(&sensor, &owner.output.bound_sensor.0));
                assert_eq!(sensor.update_rate, 100.);
                assert!(owner.output.client.is_none() && owner.output.acquisition.is_none());
                assert!(infos.try_recv().unwrap().is_none());
                assert_eq!(*scope.entries.lock().unwrap(), reservations);
            }
            if owner.request_due(&sim).unwrap() == Some(Progress::InfoPublished) {
                observed.push(stamp(
                    infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap(),
                ));
            }
            assert_eq!(owner.request_due(&sim).unwrap(), None);
        }
        assert_eq!(
            observed,
            expected
                .into_iter()
                .map(Duration::from_millis)
                .collect::<Vec<_>>()
        );
        assert!(owner.output.client.is_none());
        assert!(infos.try_recv().unwrap().is_none());
        assert_eq!(*scope.entries.lock().unwrap(), reservations);
    }
}

#[test]
fn m119_depth_nonfinite_invalid_period_and_admission_gates_are_atomic() {
    for requested in [0., -0., -2., f64::NEG_INFINITY, f64::NAN, f64::INFINITY] {
        let mut sim = load(&source(100.));
        let session = open_session();
        let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
        let infos = session.declare_subscriber("@/m119@/info").wait().unwrap();
        let mut owner = prepare(&sim, &session, &scope);
        sim.step_exact(1).unwrap();
        assert_eq!(
            owner.request_due(&sim).unwrap(),
            Some(Progress::InfoPublished)
        );
        assert_eq!(
            stamp(infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap()),
            Duration::from_millis(1)
        );
        sim.step_exact(2).unwrap();
        let rate = owner.set_depth_update_rate(&sim, requested).unwrap();
        let effective = owner.depth_update_rate(&sim).unwrap().effective_rate_hz;
        if requested.is_nan() {
            assert!(rate.effective_rate_hz.is_nan() && effective.is_nan());
        } else {
            let expected: f64 = if requested < 0. { 0. } else { requested };
            assert_eq!(rate.effective_rate_hz.to_bits(), expected.to_bits());
            assert_eq!(effective.to_bits(), expected.to_bits());
        }
        assert_eq!(rate.authored_rate_hz, 100.);
        let mut observed = Vec::new();
        for _ in 0..9 {
            sim.step_exact(1).unwrap();
            if owner.request_due(&sim).unwrap() == Some(Progress::InfoPublished) {
                observed.push(stamp(
                    infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap(),
                ));
            }
            assert_eq!(owner.request_due(&sim).unwrap(), None);
        }
        let expected: Vec<_> = if requested == f64::INFINITY {
            vec![10, 11, 12]
        } else {
            (4..=12).collect()
        };
        assert_eq!(
            observed,
            expected
                .into_iter()
                .map(Duration::from_millis)
                .collect::<Vec<_>>()
        );
        assert!(owner.output.client.is_none());
        assert!(infos.try_recv().unwrap().is_none());
    }
    let mut sim = load(&source(-2.));
    let session = open_session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let mut owner = prepare(&sim, &session, &scope);
    let rate = owner.depth_update_rate(&sim).unwrap();
    assert_eq!((rate.authored_rate_hz, rate.effective_rate_hz), (-2., -2.));
    let rate = owner.set_depth_update_rate(&sim, -3.).unwrap();
    assert_eq!((rate.authored_rate_hz, rate.effective_rate_hz), (-2., 0.));
    owner.set_depth_update_rate(&sim, 50.).unwrap();
    sim.step_exact(3).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::NoDemand));
    assert_eq!(owner.last_attempt, None);
    let infos = session.declare_subscriber("@/m119@/info").wait().unwrap();
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(
        stamp(infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap()),
        Duration::from_millis(3)
    );
    for invalid in [1e-300, f64::MIN_POSITIVE] {
        let before = (
            sim.elapsed(),
            owner.last_attempt,
            owner.output.next_id,
            owner.output.sequence,
        );
        assert!(matches!(
            owner.set_depth_update_rate(&sim, invalid),
            Err(CameraRateError::InvalidPeriod)
        ));
        let rate = owner.depth_update_rate(&sim).unwrap();
        assert_eq!((rate.authored_rate_hz, rate.effective_rate_hz), (-2., 50.));
        assert_eq!(
            before,
            (
                sim.elapsed(),
                owner.last_attempt,
                owner.output.next_id,
                owner.output.sequence
            )
        );
        assert!(!owner.schedule.is_due(Duration::from_millis(19)));
        assert!(owner.schedule.is_due(Duration::from_millis(20)));
        assert!(!owner.output.invalidated && !owner.output.retiring);
        assert!(owner.output.client.is_none() && owner.output.acquisition.is_none());
        assert_eq!(scope.entries.lock().unwrap().len(), 2);
        assert!(infos.try_recv().unwrap().is_none());
    }
    assert!(sim.tick().unwrap().dt.is_zero());
    owner.set_depth_update_rate(&sim, 25.).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    owner.set_active(false);
    sim.step_exact(17).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    owner.set_active(true);
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(
        stamp(infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap()),
        Duration::from_millis(20)
    );
    sim.step_exact(39).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    sim.step_exact(1).unwrap();
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(
        stamp(infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap()),
        Duration::from_millis(60)
    );
    assert!(owner.output.client.is_none());
    assert!(infos.try_recv().unwrap().is_none());
}

#[test]
fn m119_depth_binding_mode_clock_failures_are_pure_and_repairable() {
    let mut sim = load(&source(100.));
    let session = open_session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let infos = session.declare_subscriber("@/m119@/info").wait().unwrap();
    let mut owner = prepare(&sim, &session, &scope);
    owner.set_depth_update_rate(&sim, 25.).unwrap();
    let camera = owner.output.bound_entity;
    let honest = sim.world().get::<CameraSensor>(camera).unwrap().0.clone();
    let link = sim.world().get::<ChildOf>(camera).unwrap().parent();
    let original_name = sim.world().get::<Name>(link).unwrap().0.clone();
    let reservations = scope.entries.lock().unwrap().clone();
    for drift in 0..3 {
        match drift {
            0 => {
                sim.world_mut().get_mut::<CameraSensor>(camera).unwrap().0 =
                    Arc::new((*honest).clone())
            }
            1 => sim
                .world_mut()
                .get_mut::<Name>(link)
                .unwrap()
                .0
                .push_str("_drift"),
            _ => {
                sim.world_mut().entity_mut(link).remove::<EntityKind>();
            }
        }
        assert!(matches!(
            owner.depth_update_rate(&sim),
            Err(CameraRateError::OwnerInvalid)
        ));
        assert!(matches!(
            owner.set_depth_update_rate(&sim, 1e-300),
            Err(CameraRateError::OwnerInvalid)
        ));
        assert_eq!(owner.effective_rate_hz, 25.);
        assert_eq!(sim.elapsed(), Duration::ZERO);
        assert_eq!(owner.last_attempt, None);
        assert_eq!((owner.output.next_id, owner.output.sequence), (1, 0));
        assert!(!owner.output.invalidated && !owner.output.retiring);
        assert!(owner.output.client.is_none() && owner.output.acquisition.is_none());
        assert_eq!(*scope.entries.lock().unwrap(), reservations);
        assert!(infos.try_recv().unwrap().is_none());
        match drift {
            0 => sim.world_mut().get_mut::<CameraSensor>(camera).unwrap().0 = honest.clone(),
            1 => sim.world_mut().get_mut::<Name>(link).unwrap().0 = original_name.clone(),
            _ => {
                sim.world_mut().entity_mut(link).insert(EntityKind::Link);
            }
        }
        assert_eq!(
            owner.depth_update_rate(&sim).unwrap().effective_rate_hz,
            25.
        );
    }
    sim.step_exact(1).unwrap();
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(
        stamp(infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap()),
        Duration::from_millis(1)
    );
    session.close().wait().unwrap();
    assert!(matches!(
        owner.depth_update_rate(&sim),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert!(matches!(
        owner.set_depth_update_rate(&sim, 50.),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert_eq!(owner.effective_rate_hz, 25.);
    assert_eq!(owner.last_attempt, Some(Duration::from_millis(1)));
    assert!(!owner.output.invalidated && !owner.output.retiring);
    assert_eq!(*scope.entries.lock().unwrap(), reservations);
    drop(owner);

    let mut malformed = load(&source(100.));
    let session = open_session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let camera = malformed
        .world()
        .iter_entities()
        .find(|e| e.contains::<CameraSensor>())
        .unwrap()
        .id();
    let link = malformed.world().get::<ChildOf>(camera).unwrap().parent();
    let original_local = malformed.world().get::<LocalName>(link).unwrap().0.clone();
    malformed
        .world_mut()
        .get_mut::<LocalName>(link)
        .unwrap()
        .0
        .push_str("_mismatch");
    let mut owner = prepare(&malformed, &session, &scope);
    assert!(owner.rate_ancestry.is_none());
    assert!(matches!(
        owner.depth_update_rate(&malformed),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert!(matches!(
        owner.set_depth_update_rate(&malformed, 20.),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert_eq!(owner.effective_rate_hz, 100.);
    assert!(!owner.output.invalidated && !owner.output.retiring);
    assert!(owner.output.client.is_none() && owner.output.acquisition.is_none());
    assert_eq!(scope.entries.lock().unwrap().len(), 2);
    malformed.world_mut().get_mut::<LocalName>(link).unwrap().0 = original_local;
    drop(owner);
    let owner = prepare(&malformed, &session, &scope);
    assert_eq!(
        owner
            .depth_update_rate(&malformed)
            .unwrap()
            .effective_rate_hz,
        100.
    );
    drop(owner);

    for (depth, triggered) in [(false, false), (false, true), (true, false), (true, true)] {
        let mut xml = source(100.);
        if !depth {
            xml = xml.replace("type=\"depth_camera\"", "type=\"camera\"");
        }
        if triggered {
            xml = xml.replace("<camera>", "<camera><triggered>true</triggered>");
        }
        let sim = load(&xml);
        let session = open_session();
        let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
        let mut owner = if triggered {
            let result = if depth {
                ScheduledCameraOutput::prepare_triggered_depth(
                    &sim,
                    &session,
                    &scope,
                    config(),
                    "@/m119@/trigger".into(),
                )
            } else {
                ScheduledCameraOutput::prepare_triggered_rgb(
                    &sim,
                    &session,
                    &scope,
                    config(),
                    "@/m119@/trigger".into(),
                )
            };
            result.unwrap().unwrap()
        } else {
            prepare(&sim, &session, &scope)
        };
        if depth && !triggered {
            assert_eq!(
                owner.depth_update_rate(&sim).unwrap().effective_rate_hz,
                100.
            );
            assert!(matches!(
                owner.set_depth_update_rate(&sim, 1e-300),
                Err(CameraRateError::InvalidPeriod)
            ));
        } else {
            assert!(matches!(
                owner.depth_update_rate(&sim),
                Err(CameraRateError::UnsupportedMode)
            ));
            assert!(matches!(
                owner.set_depth_update_rate(&sim, 1e-300),
                Err(CameraRateError::UnsupportedMode)
            ));
        }
        if !depth && !triggered {
            assert_eq!(owner.update_rate(&sim).unwrap().effective_rate_hz, 100.);
        }
        let reservations = scope.entries.lock().unwrap().clone();
        sim.world()
            .resource::<gz_sim_core::StepFault>()
            .report(std::io::Error::other("m119 clock precedence"));
        assert!(matches!(
            owner.set_depth_update_rate(&sim, 1e-300),
            Err(CameraRateError::Clock(gz_sim_core::StepError::Faulted))
        ));
        assert!(matches!(
            owner.depth_update_rate(&sim),
            Err(CameraRateError::OwnerInvalid)
        ));
        assert_eq!(owner.effective_rate_hz, 100.);
        assert!(!owner.output.invalidated && !owner.output.retiring);
        assert!(owner.output.client.is_none() && owner.output.acquisition.is_none());
        assert_eq!((owner.output.next_id, owner.output.sequence), (1, 0));
        assert_eq!(owner.last_attempt, None);
        assert_eq!(*scope.entries.lock().unwrap(), reservations);
    }
}

#[test]
fn m119_depth_inflight_retirement_and_reset_preserve_owner_state() {
    let mut sim = load(&source(100.));
    let session = open_session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let images = session.declare_subscriber("@/m119@/image").wait().unwrap();
    let mut owner = prepare(&sim, &session, &scope);
    let sensor = owner.output.bound_sensor.0.clone();
    let reservations = scope.entries.lock().unwrap().clone();
    sim.step_exact(1).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::Pending));
    let witness = owner.output.client.as_ref().unwrap().diagnostic_lifetime();
    let acquisition = owner.output.acquisition.as_ref().unwrap();
    assert!(acquisition.depth);
    let before_snapshot = pending_snapshot(&owner);
    let before = (
        acquisition.stamp,
        acquisition.capture_id,
        owner.output.next_id,
        owner.output.sequence,
        owner.last_attempt,
    );
    owner.set_depth_update_rate(&sim, 200.).unwrap();
    let acquisition = owner.output.acquisition.as_ref().unwrap();
    assert_eq!(
        before,
        (
            acquisition.stamp,
            acquisition.capture_id,
            owner.output.next_id,
            owner.output.sequence,
            owner.last_attempt
        )
    );
    assert!(acquisition.depth);
    assert_eq!(pending_snapshot(&owner), before_snapshot);
    assert!(Arc::ptr_eq(&sensor, &owner.output.bound_sensor.0));
    assert_eq!(sensor.update_rate, 100.);
    assert!(!witness.is_retired());
    sim.step_exact(9).unwrap();
    assert!(matches!(
        owner.request_due(&sim),
        Err(CameraOutputError::Busy)
    ));
    assert_eq!(
        owner.depth_update_rate(&sim).unwrap().effective_rate_hz,
        200.
    );
    owner.retire();
    assert!(witness.is_retired());
    assert_eq!(
        owner.depth_update_rate(&sim).unwrap().effective_rate_hz,
        200.
    );
    assert!(owner.output.client.is_none() && owner.output.acquisition.is_none());
    assert_eq!(
        (
            owner.output.next_id,
            owner.output.sequence,
            owner.last_attempt
        ),
        (before.2, before.3, before.4)
    );
    assert_eq!(*scope.entries.lock().unwrap(), reservations);
    assert!(images.try_recv().unwrap().is_none());
    drop(images);
    let infos = session.declare_subscriber("@/m119@/info").wait().unwrap();
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(
        stamp(infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap()),
        Duration::from_millis(10)
    );
    sim.step_exact(5).unwrap();
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(
        stamp(infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap()),
        Duration::from_millis(15)
    );
    let before_reset = (
        owner.output.next_id,
        owner.output.sequence,
        owner.last_attempt,
    );
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert!(matches!(
        owner.depth_update_rate(&sim),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert!(matches!(
        owner.set_depth_update_rate(&sim, 50.),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert_eq!(owner.effective_rate_hz, 200.);
    assert_eq!(
        (
            owner.output.next_id,
            owner.output.sequence,
            owner.last_attempt
        ),
        before_reset
    );
    assert!(!owner.output.invalidated && !owner.output.retiring);
    assert!(Arc::ptr_eq(&sensor, &owner.output.bound_sensor.0));
    assert_eq!(*scope.entries.lock().unwrap(), reservations);
    assert!(infos.try_recv().unwrap().is_none());
    drop(owner);
    let mut owner = prepare(&sim, &session, &scope);
    let rate = owner.depth_update_rate(&sim).unwrap();
    assert_eq!(
        (rate.authored_rate_hz, rate.effective_rate_hz),
        (100., 100.)
    );
    assert!(Arc::ptr_eq(&sensor, &owner.output.bound_sensor.0));
    assert_eq!(owner.last_attempt, None);
    assert!(owner.schedule.is_due(Duration::ZERO));
    sim.step_exact(1).unwrap();
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(
        stamp(infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap()),
        Duration::from_millis(1)
    );
    sim.step_exact(8).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    sim.step_exact(1).unwrap();
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(
        stamp(infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap()),
        Duration::from_millis(10)
    );
    assert!(owner.output.client.is_none());
    assert_eq!(*scope.entries.lock().unwrap(), reservations);
}
