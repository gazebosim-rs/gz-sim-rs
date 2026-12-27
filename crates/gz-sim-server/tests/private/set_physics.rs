// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::ServerOptions;
use crate::tests::{ask, isolated_server};
use gz_sim_proto::msgs::Vector3d;
use std::num::NonZeroUsize;

fn server(partition: &str) -> Server {
    let xml = "<sdf version='1.12'><world name='default'><physics type='ode'>\
               <max_step_size>0.001</max_step_size><real_time_factor>0.5</real_time_factor>\
               </physics></world></sdf>";
    let step = Duration::from_millis(1);
    let resolver = &sdformat::NoResources;
    let sim = gz_sim_scene::load_world(xml, "set_physics.sdf", "default", step, resolver).unwrap();
    let options = ServerOptions {
        partition: partition.into(),
        ..Default::default()
    };
    isolated_server(sim, "default", options, NonZeroUsize::new(4).unwrap()).unwrap()
}

fn set(server: &mut Server, physics: Physics) -> bool {
    let poll = Server::poll_set_physics;
    ask(server, "set_physics", physics.encode_to_vec(), poll)
}

fn factor(real_time_factor: f64) -> Physics {
    Physics {
        real_time_factor,
        ..Default::default()
    }
}

#[test]
fn the_real_time_factor_starts_as_declared_and_is_set() {
    let mut server = server("set-physics");
    assert_eq!(server.real_time_factor(), 0.5);
    assert!(set(&mut server, factor(4.0)));
    assert_eq!(server.real_time_factor(), 4.0);
    // The step it has, named with another factor.
    let same_step = Physics {
        max_step_size: 0.001,
        ..factor(2.0)
    };
    assert!(set(&mut server, same_step));
    assert_eq!(server.real_time_factor(), 2.0);
    // Zero, the message's default, asks for nothing.
    assert!(set(&mut server, factor(0.0)));
    assert_eq!(server.real_time_factor(), 2.0);
}

#[test]
fn physics_that_cannot_change_is_refused_whole() {
    let mut server = server("set-physics-refused");
    let other_step = Physics {
        max_step_size: 0.002,
        ..factor(2.0)
    };
    let gravity = Physics {
        gravity: Some(Vector3d::default()),
        ..factor(2.0)
    };
    // Slower than a step a second, beyond a clock, and not a number.
    for physics in [
        other_step,
        gravity,
        factor(0.0009),
        factor(1e300),
        factor(f64::INFINITY),
        factor(f64::NAN),
    ] {
        assert!(!set(&mut server, physics.clone()), "{physics:?}");
        assert_eq!(server.real_time_factor(), 0.5);
    }
    assert_eq!(server.counters().physics_requests_rejected, 6);
    assert_eq!(server.counters().physics_set, 0);
}
