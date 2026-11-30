// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_server::{Counters, ServerOptions};
use std::time::{Duration, Instant};
use zenoh::{Session, Wait, pubsub::Publisher};

pub struct OutputRoutes([Publisher<'static>; 3]);

impl OutputRoutes {
    pub fn new(server_session: &Session, options: &ServerOptions, topics: [&str; 3]) -> Self {
        let routes = Self(topics.map(|topic| {
            server_session
                .declare_publisher(options.topic_key(topic).unwrap())
                .wait()
                .unwrap()
        }));
        assert_eq!(routes.matched(), [false; 3]);
        routes
    }

    fn matched(&self) -> [bool; 3] {
        self.0
            .each_ref()
            .map(|publisher| publisher.matching_status().wait().unwrap().matching())
    }

    // The native peer's schema discovery can finish before its data subscriptions reach the actual publishing session.
    pub fn wait(&self, connected: bool) -> Result<(), String> {
        self.wait_for([connected; 3])
    }

    pub fn wait_for(&self, expected: [bool; 3]) -> Result<(), String> {
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            let routes = self.matched();
            if routes == expected {
                return Ok(());
            }
            if Instant::now() >= deadline {
                return Err(format!(
                    "odometry, covariance and transform routes {routes:?}, expected {expected:?}"
                ));
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    }
}

pub fn assert_published(before: &Counters, after: &Counters, at: Duration) {
    assert_eq!(
        (
            after.ground_truth_odometry_queued - before.ground_truth_odometry_queued,
            after.ground_truth_odometry_covariance_queued
                - before.ground_truth_odometry_covariance_queued,
            after.ground_truth_odometry_tf_queued - before.ground_truth_odometry_tf_queued
        ),
        (1, 1, 1),
        "incomplete odometry publication at {at:?}"
    );
}
