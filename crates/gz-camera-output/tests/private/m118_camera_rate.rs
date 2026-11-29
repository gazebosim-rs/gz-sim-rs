// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{CameraOutputConfig, CameraRateError, CameraWriterScope};
use gz_sim_proto::{msgs::CameraInfo, prost::Message};
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step, reset_loaded_world};
use std::{num::NonZeroUsize, sync::Arc};
use zenoh::Wait;

fn source(rate: f64) -> String {
    include_str!("../../../gz-sim-scene/tests/fixtures/camera-binding.sdf").replace(
        "<topic>/explicit-camera</topic>",
        &format!("<update_rate>{rate}</update_rate><topic>/explicit-camera</topic>"),
    )
}
fn load(xml: &str) -> Simulation {
    load_world_with_sdf_step(
        xml,
        "m118-owner",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap()
}
fn session() -> Session {
    zenoh::open(zenoh::Config::from_json5("{mode:'peer',listen:{endpoints:['tcp/127.0.0.1:0']},connect:{endpoints:[]},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}").unwrap()).wait().unwrap()
}
fn config() -> CameraOutputConfig {
    CameraOutputConfig {
        origin: [1e9, 0., 0.],
        frame_id: "m118/frame".into(),
        image_key: "@/m118@/image".into(),
        info_key: "@/m118@/info".into(),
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
    assert_eq!(header.data[0].value, ["m118/frame"]);
    let stamp = header.stamp.unwrap();
    Duration::new(
        stamp.sec.try_into().unwrap(),
        stamp.nsec.try_into().unwrap(),
    )
}

#[test]
fn periodic_rate_changes_preserve_deadline_and_publish_exact_slower_and_faster_stamps() {
    for (requested, end, expected) in [(50., 50, vec![1, 10, 30, 50]), (200., 15, vec![1, 10, 15])]
    {
        let mut sim = load(&source(100.));
        let session = session();
        let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
        let infos = session.declare_subscriber("@/m118@/info").wait().unwrap();
        let mut owner = prepare(&sim, &session, &scope);
        assert_eq!(owner.update_rate(&sim).unwrap().effective_rate_hz, 100.);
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
                let sensor = owner.output.bound_sensor.0.clone();
                let info = owner.set_update_rate(&sim, requested).unwrap();
                assert_eq!(
                    (info.authored_rate_hz, info.effective_rate_hz),
                    (100., requested)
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
                assert!(Arc::ptr_eq(&sensor, &owner.output.bound_sensor.0));
                assert!(owner.output.client.is_none());
                assert!(owner.output.acquisition.is_none());
                assert!(infos.try_recv().unwrap().is_none());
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
        assert_eq!(scope.entries.lock().unwrap().len(), 2);
    }
}

#[test]
fn continuous_nonfinite_and_signed_zero_changes_keep_native_values_without_waiting_for_old_deadline()
 {
    for requested in [0., -0., -1., f64::NEG_INFINITY, f64::NAN, f64::INFINITY] {
        let mut sim = load(&source(100.));
        let session = session();
        let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
        let infos = session.declare_subscriber("@/m118@/info").wait().unwrap();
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
        let effective = owner
            .set_update_rate(&sim, requested)
            .unwrap()
            .effective_rate_hz;
        if requested.is_nan() {
            assert!(effective.is_nan());
        } else {
            let expected = if requested < 0. { 0. } else { requested };
            assert_eq!(effective.to_bits(), expected.to_bits());
        }
        assert_eq!(owner.update_rate(&sim).unwrap().authored_rate_hz, 100.);
        assert!(infos.try_recv().unwrap().is_none());
        let mut observed = Vec::new();
        for _ in 0..9 {
            sim.step_exact(1).unwrap();
            let progress = owner.request_due(&sim).unwrap();
            if progress == Some(Progress::InfoPublished) {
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
    }
    let sim = load(&source(-2.));
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let mut owner = prepare(&sim, &session, &scope);
    let initial = owner.update_rate(&sim).unwrap();
    assert_eq!(
        (initial.authored_rate_hz, initial.effective_rate_hz),
        (-2., -2.)
    );
    let changed = owner.set_update_rate(&sim, -3.).unwrap();
    assert_eq!(
        (changed.authored_rate_hz, changed.effective_rate_hz),
        (-2., 0.)
    );
}

#[test]
fn invalid_period_is_atomic_and_no_demand_pause_inactive_gates_keep_the_override() {
    let mut sim = load(&source(100.));
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let mut owner = prepare(&sim, &session, &scope);
    owner.set_update_rate(&sim, 50.).unwrap();
    sim.step_exact(3).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::NoDemand));
    assert_eq!(owner.last_attempt, None);
    let infos = session.declare_subscriber("@/m118@/info").wait().unwrap();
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
            owner.last_attempt,
            owner.output.next_id,
            owner.output.sequence,
            sim.elapsed(),
        );
        assert!(matches!(
            owner.set_update_rate(&sim, invalid),
            Err(CameraRateError::InvalidPeriod)
        ));
        assert_eq!(owner.update_rate(&sim).unwrap().effective_rate_hz, 50.);
        assert_eq!(
            before,
            (
                owner.last_attempt,
                owner.output.next_id,
                owner.output.sequence,
                sim.elapsed()
            )
        );
    }
    assert!(sim.tick().unwrap().dt.is_zero());
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    owner.set_active(false);
    owner.set_update_rate(&sim, 25.).unwrap();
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
fn rate_change_preserves_real_inflight_admission_sequence_and_same_owner_retirement() {
    let mut sim = load(&source(100.));
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let images = session.declare_subscriber("@/m118@/image").wait().unwrap();
    let mut owner = prepare(&sim, &session, &scope);
    sim.step_exact(1).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::Pending));
    let witness = owner.output.client.as_ref().unwrap().diagnostic_lifetime();
    let acquisition = owner.output.acquisition.as_ref().unwrap();
    let original = (
        acquisition.stamp,
        acquisition.capture_id,
        acquisition.depth,
        owner.output.next_id,
        owner.output.sequence,
        owner.last_attempt,
    );
    owner.set_update_rate(&sim, 200.).unwrap();
    let acquisition = owner.output.acquisition.as_ref().unwrap();
    assert_eq!(
        original,
        (
            acquisition.stamp,
            acquisition.capture_id,
            acquisition.depth,
            owner.output.next_id,
            owner.output.sequence,
            owner.last_attempt
        )
    );
    assert!(!witness.is_retired());
    sim.step_exact(9).unwrap();
    assert!(matches!(
        owner.request_due(&sim),
        Err(CameraOutputError::Busy)
    ));
    assert_eq!(owner.update_rate(&sim).unwrap().effective_rate_hz, 200.);
    owner.retire();
    assert!(witness.is_retired());
    assert_eq!(owner.update_rate(&sim).unwrap().effective_rate_hz, 200.);
    assert!(owner.output.acquisition.is_none());
    assert_eq!(scope.entries.lock().unwrap().len(), 2);
    assert!(images.try_recv().unwrap().is_none());
}

#[test]
fn pure_binding_refusals_repair_without_retiring_or_mutating_and_reset_reconstructs_authored_rate()
{
    let mut sim = load(&source(100.));
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let mut owner = prepare(&sim, &session, &scope);
    owner.set_update_rate(&sim, 25.).unwrap();
    let camera = owner.output.bound_entity;
    let honest = sim.world().get::<CameraSensor>(camera).unwrap().0.clone();
    sim.world_mut().get_mut::<CameraSensor>(camera).unwrap().0 = Arc::new((*honest).clone());
    assert!(matches!(
        owner.update_rate(&sim),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert!(matches!(
        owner.set_update_rate(&sim, 50.),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert_eq!(owner.effective_rate_hz, 25.);
    assert!(!owner.output.invalidated);
    sim.world_mut().get_mut::<CameraSensor>(camera).unwrap().0 = honest;
    let link = sim.world().get::<ChildOf>(camera).unwrap().parent();
    let original_name = sim.world().get::<Name>(link).unwrap().0.clone();
    sim.world_mut()
        .get_mut::<Name>(link)
        .unwrap()
        .0
        .push_str("_drift");
    assert!(matches!(
        owner.set_update_rate(&sim, 50.),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert_eq!(owner.effective_rate_hz, 25.);
    sim.world_mut().get_mut::<Name>(link).unwrap().0 = original_name;
    assert_eq!(owner.update_rate(&sim).unwrap().effective_rate_hz, 25.);
    assert_eq!(scope.entries.lock().unwrap().len(), 2);
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert!(matches!(
        owner.update_rate(&sim),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert!(matches!(
        owner.set_update_rate(&sim, 50.),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert_eq!(owner.effective_rate_hz, 25.);
    assert!(!owner.output.invalidated);
    drop(owner);
    let owner = prepare(&sim, &session, &scope);
    assert_eq!(owner.update_rate(&sim).unwrap().effective_rate_hz, 100.);
    session.close().wait().unwrap();
    assert!(matches!(
        owner.update_rate(&sim),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert_eq!(owner.effective_rate_hz, 100.);
}

#[test]
fn malformed_rate_ancestry_does_not_change_legacy_preparation_and_depth_triggered_modes_refuse() {
    let mut sim = load(&source(100.));
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let camera = sim
        .world()
        .iter_entities()
        .find(|e| e.contains::<CameraSensor>())
        .unwrap()
        .id();
    let link = sim.world().get::<ChildOf>(camera).unwrap().parent();
    sim.world_mut()
        .get_mut::<LocalName>(link)
        .unwrap()
        .0
        .push_str("_mismatch");
    let mut owner = prepare(&sim, &session, &scope);
    assert!(matches!(
        owner.update_rate(&sim),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert!(matches!(
        owner.set_update_rate(&sim, 20.),
        Err(CameraRateError::OwnerInvalid)
    ));
    assert_eq!(owner.effective_rate_hz, 100.);
    drop(owner);
    for (xml, triggered) in [
        (include_str!("../fixtures/m6-depth.sdf").to_owned(), false),
        (
            source(100.).replace("<camera>", "<camera><triggered>true</triggered>"),
            true,
        ),
    ] {
        let sim = load(&xml);
        let mut selected_config = config();
        if !triggered {
            selected_config.origin = [0.; 3];
        }
        let mut owner = if triggered {
            ScheduledCameraOutput::prepare_triggered_rgb(
                &sim,
                &session,
                &scope,
                selected_config,
                "@/m118@/trigger".into(),
            )
            .unwrap()
            .unwrap()
        } else {
            ScheduledCameraOutput::prepare(&sim, &session, &scope, selected_config)
                .unwrap()
                .unwrap()
        };
        assert!(matches!(
            owner.update_rate(&sim),
            Err(CameraRateError::UnsupportedMode)
        ));
        assert!(matches!(
            owner.set_update_rate(&sim, 20.),
            Err(CameraRateError::UnsupportedMode)
        ));
        sim.world()
            .resource::<gz_sim_core::StepFault>()
            .report(std::io::Error::other("m118 clock precedence"));
        assert!(matches!(
            owner.set_update_rate(&sim, 20.),
            Err(CameraRateError::Clock(gz_sim_core::StepError::Faulted))
        ));
        assert!(matches!(
            owner.update_rate(&sim),
            Err(CameraRateError::OwnerInvalid)
        ));
        assert!(!owner.output.invalidated);
    }
}
