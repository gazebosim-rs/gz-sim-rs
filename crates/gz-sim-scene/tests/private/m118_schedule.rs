// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn continuous_override_bypasses_future_deadline_without_erasing_its_phase() {
    for continuous in [0.0, -1.0, f64::NAN] {
        let mut schedule = SampleSchedule::new(10.0).unwrap();
        assert!(schedule.take_sample(Duration::ZERO, false).unwrap());
        assert!(!schedule.is_due(Duration::from_millis(3)));
        assert!(!schedule.is_direct_update_due(Duration::from_millis(3)));

        schedule.change_runtime_rate(continuous).unwrap();
        for time in [3, 4] {
            assert!(!schedule.is_due(Duration::from_millis(time)));
            assert!(schedule.is_direct_update_due(Duration::from_millis(time)));
            assert!(
                schedule
                    .take_sample(Duration::from_millis(time), false)
                    .unwrap()
            );
            assert!(!schedule.is_due(Duration::from_millis(time)));
        }
        assert!(!schedule.is_due(Duration::from_millis(99)));
        assert!(schedule.is_due(Duration::from_millis(100)));

        // Native continuous updates leave the former finite deadline intact.
        // Restoring a finite rate uses it before advancing by the new period.
        schedule.change_runtime_rate(20.0).unwrap();
        assert!(!schedule.is_due(Duration::from_millis(99)));
        assert!(
            !schedule
                .take_sample(Duration::from_millis(99), false)
                .unwrap()
        );
        assert!(schedule.is_due(Duration::from_millis(100)));
        assert!(
            schedule
                .take_sample(Duration::from_millis(100), false)
                .unwrap()
        );
        assert!(!schedule.is_due(Duration::from_millis(149)));
        assert!(schedule.is_due(Duration::from_millis(150)));
        assert!(
            schedule
                .take_sample(Duration::from_millis(150), false)
                .unwrap()
        );
    }
}

#[test]
fn invalid_override_preserves_deadline_and_infinite_rate_uses_one_tick() {
    let mut schedule = SampleSchedule::new(10.0).unwrap();
    assert!(schedule.take_sample(Duration::ZERO, false).unwrap());
    assert_eq!(
        schedule.change_runtime_rate(f64::MIN_POSITIVE),
        Err(ScheduleError::InvalidRate)
    );
    assert!(!schedule.is_due(Duration::from_millis(99)));
    assert!(schedule.is_due(Duration::from_millis(100)));
    assert!(!schedule.is_direct_update_due(Duration::from_millis(99)));
    assert!(schedule.is_direct_update_due(Duration::from_millis(100)));

    schedule.change_runtime_rate(f64::INFINITY).unwrap();
    assert!(!schedule.is_due(Duration::from_millis(99)));
    assert!(!schedule.is_direct_update_due(Duration::from_millis(99)));
    let deadline = Duration::from_millis(100);
    assert!(schedule.take_sample(deadline, false).unwrap());
    assert!(!schedule.is_due(deadline));
    assert!(schedule.is_due(deadline + Duration::from_nanos(1)));
    assert!(!schedule.is_direct_update_due(deadline));
    assert!(schedule.is_direct_update_due(deadline + Duration::from_nanos(1)));
    assert!(
        schedule
            .take_sample(deadline + Duration::from_nanos(1), false)
            .unwrap()
    );
}
