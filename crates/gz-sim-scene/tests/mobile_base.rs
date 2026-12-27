// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A base without wheels goes where its velocity command leads, and no further
//! than what stands in its way.
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    BaseCommand, BaseError, GroundTruthOdometrySample, MAX_ODOMETRY_PUBLISHERS, Name,
    PhysicsEngine, Velocity, WorldPose, base_command, command_base, load_world_with_sdf_step,
    release_base, remove_model,
};
use sdformat::NoResources;
use std::f64::consts::{FRAC_PI_2, TAU};

/// Its mass sits ahead of the link's origin, the point a command moves.
const BASE: &str = "<model name='base'><pose>0 0 0.1 0 0 0</pose><link name='body'>\
    <inertial><pose>0.1 0 0 0 0 0</pose><mass>20</mass>\
    <inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>\
    <collision name='c'><geometry><box><size>0.8 0.6 0.2</size></box></geometry>\
    <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>\
    <visual name='v'><geometry><box><size>0.8 0.6 0.2</size></box></geometry></visual>\
    </link></model>";
const FRICTIONLESS: &str =
    "<surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface>";
const AT_ONCE: BaseCommand = BaseCommand {
    velocity: [0.0, 0.0],
    yaw_rate: 0.0,
    linear_acceleration: f64::INFINITY,
    angular_acceleration: f64::INFINITY,
};

fn still(name: &str, pose: &str, size: &str) -> String {
    let shape = format!("<geometry><box><size>{size}</size></box></geometry>");
    format!(
        "<model name='{name}'><static>true</static><pose>{pose}</pose><link name='l'>\
         <collision name='c'>{shape}</collision></link></model>"
    )
}

/// `models` on a floor, stepped by `step` seconds.
fn world(step: f64, models: &str) -> Simulation {
    world_on(PhysicsEngine::MultiFidelity, step, models)
}

fn world_on(engine: PhysicsEngine, step: f64, models: &str) -> Simulation {
    let floor = still("floor", "0 0 -0.5 0 0 0", "60 60 1");
    load(engine, step, &format!("{floor}{models}"))
}

fn load(engine: PhysicsEngine, step: f64, models: &str) -> Simulation {
    let xml = format!(
        "<sdf version='1.12'><world name='w'><physics name='p' type='ignored'>\
         <max_step_size>{step}</max_step_size></physics>{models}</world></sdf>"
    );
    load_world_with_sdf_step(&xml, "base.sdf", "w", &NoResources, engine).unwrap()
}

fn id(sim: &Simulation, name: &str) -> u64 {
    let mut entities = sim.world().iter_entities();
    let entity = entities.find(|e| e.get::<Name>().is_some_and(|n| n.0 == name));
    let entity = entity.unwrap_or_else(|| panic!("no {name}"));
    entity.get::<EntityId>().unwrap().get()
}

/// Where the base stands, and its heading.
fn pose(sim: &Simulation) -> ([f64; 3], f64) {
    let model = gz_sim_core::entity_by_id(sim.world(), id(sim, "w::base")).unwrap();
    let pose = sim.world().get::<WorldPose>(model).unwrap();
    let [x, y, z, w] = pose.rotation;
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    (pose.translation, yaw)
}

fn velocity(sim: &Simulation) -> Velocity {
    let link = gz_sim_core::entity_by_id(sim.world(), id(sim, "w::base::body")).unwrap();
    *sim.world().get::<Velocity>(link).unwrap()
}

#[track_caller]
fn assert_near(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "{actual} is not within {tolerance} of {expected}"
    );
}

#[test]
fn a_base_drives_an_arc_however_long_the_step() {
    for (step, steps) in [(0.002, 500), (0.01, 100)] {
        let mut sim = world(step, BASE);
        let base = id(&sim, "w::base");
        // A quarter of a circle of radius 2.
        let command = BaseCommand {
            velocity: [2.0 * FRAC_PI_2 / 5.0, 0.0],
            yaw_rate: FRAC_PI_2 / 5.0,
            ..AT_ONCE
        };
        command_base(&mut sim, base, command).unwrap();
        assert_eq!(base_command(&sim, base), Some(command));
        sim.step_exact(5 * steps).unwrap();
        let ([x, y, z], yaw) = pose(&sim);
        assert_near(x, 2.0, 1e-3);
        assert_near(y, 2.0, 1e-3);
        assert_near(z, 0.1, 2e-3);
        assert_near(yaw, FRAC_PI_2, 1e-3);

        // On the spot, about the link's origin and not the centre of mass.
        let turn = BaseCommand {
            yaw_rate: TAU / 5.0 / 4.0,
            ..AT_ONCE
        };
        command_base(&mut sim, base, turn).unwrap();
        sim.step_exact(5 * steps).unwrap();
        let ([x, y, _], _) = pose(&sim);
        assert_near(x, 2.0, 1e-3);
        assert_near(y, 2.0, 1e-3);

        // To its left, which is now down the world's Y.
        let slide = BaseCommand {
            velocity: [0.0, 0.2],
            ..AT_ONCE
        };
        command_base(&mut sim, base, slide).unwrap();
        sim.step_exact(5 * steps).unwrap();
        let ([x, y, _], _) = pose(&sim);
        assert_near(x, 2.0, 2e-3);
        assert_near(y, 1.0, 2e-3);
    }
}

#[test]
fn a_base_changes_speed_within_its_limits() {
    let mut sim = world(0.01, BASE);
    let base = id(&sim, "w::base");
    let command = BaseCommand {
        velocity: [1.0, 0.0],
        yaw_rate: 0.0,
        linear_acceleration: 0.5,
        angular_acceleration: 0.25,
    };
    command_base(&mut sim, base, command).unwrap();
    sim.step_exact(100).unwrap();
    assert_near(velocity(&sim).linear[0], 0.5, 1e-4);
    sim.step_exact(200).unwrap();
    assert_near(velocity(&sim).linear[0], 1.0, 1e-4);

    let turn = BaseCommand {
        velocity: [0.0, 0.0],
        yaw_rate: -1.0,
        ..command
    };
    command_base(&mut sim, base, turn).unwrap();
    sim.step_exact(100).unwrap();
    let slowed = velocity(&sim).linear;
    assert_near(slowed[0].hypot(slowed[1]), 0.5, 5e-3);
    assert_near(velocity(&sim).angular[2], -0.25, 1e-4);
}

#[test]
fn a_wall_stops_a_base_that_then_speeds_up_from_a_standstill() {
    let wall = still("wall", "1.5 0 0.5 0 0 0", "0.2 4 1");
    let mut sim = world(0.01, &format!("{BASE}{wall}"));
    let base = id(&sim, "w::base");
    let forward = BaseCommand {
        velocity: [0.5, 0.0],
        linear_acceleration: 1.0,
        ..AT_ONCE
    };
    command_base(&mut sim, base, forward).unwrap();
    sim.step_exact(1000).unwrap();
    // The wall's face is at 1.4 and the base reaches 0.4 ahead.
    let ([x, y, _], yaw) = pose(&sim);
    assert_near(x, 1.0, 0.01);
    assert_near(y, 0.0, 0.01);
    assert_near(yaw, 0.0, 0.01);
    assert_near(velocity(&sim).linear[0], 0.0, 0.02);

    let wall = id(&sim, "w::wall");
    remove_model(&mut sim, wall).unwrap();
    sim.step_exact(25).unwrap();
    assert_near(velocity(&sim).linear[0], 0.25, 0.03);
}

/// An acceleration limit far below v times the yaw rate, and below what the
/// centre of mass's own circle takes.
#[test]
fn a_limited_base_turns_as_an_unlimited_one_does() {
    for step in [0.002, 0.01] {
        let mut sim = world(step, BASE);
        let base = id(&sim, "w::base");
        let spin = BaseCommand {
            velocity: [0.0, 0.0],
            yaw_rate: 3.0,
            linear_acceleration: 0.1,
            angular_acceleration: 1.0,
        };
        command_base(&mut sim, base, spin).unwrap();
        sim.step_exact((20.0 / step) as u64).unwrap();
        let ([x, y, _], _) = pose(&sim);
        assert_near(x.hypot(y), 0.0, 2e-3);

        let arc = BaseCommand {
            velocity: [1.0, 0.0],
            yaw_rate: 1.0,
            linear_acceleration: 0.25,
            ..spin
        };
        command_base(&mut sim, base, arc).unwrap();
        sim.step_exact((10.0 / step) as u64).unwrap();
        let (_, yaw) = pose(&sim);
        let [x, y, _] = velocity(&sim).linear;
        assert_near(x * yaw.cos() + y * yaw.sin(), 1.0, 5e-3);
        assert_near(y * yaw.cos() - x * yaw.sin(), 0.0, 1e-2);
    }
}

/// The base on a ramp whose top passes through the origin and rises along x.
fn on_a_slope() -> Simulation {
    on_a_slope_by(0.002)
}

fn on_a_slope_by(step: f64) -> Simulation {
    let slope: f64 = 0.17;
    let (sin, cos) = slope.sin_cos();
    let pose_on = |height: f64| {
        let (x, z) = (-sin * height, cos * height);
        format!("{x} 0 {z} 0 {} 0", -slope)
    };
    let ramp = still("ramp", &pose_on(-0.5), "60 60 1");
    let base = BASE.replace("0 0 0.1 0 0 0<", &format!("{}<", pose_on(0.1)));
    load(PhysicsEngine::MultiFidelity, step, &format!("{base}{ramp}"))
}

#[test]
fn a_limited_base_holds_and_climbs_a_slope() {
    let mut sim = on_a_slope();
    let base = id(&sim, "w::base");
    let hold = BaseCommand {
        velocity: [0.0, 0.0],
        linear_acceleration: 0.5,
        ..AT_ONCE
    };
    command_base(&mut sim, base, hold).unwrap();
    let start = pose(&sim).0[0];
    sim.step_exact(2500).unwrap();
    assert_near(pose(&sim).0[0], start, 0.02);

    let climb = BaseCommand {
        velocity: [1.0, 0.0],
        ..hold
    };
    command_base(&mut sim, base, climb).unwrap();
    sim.step_exact(500).unwrap();
    // Pushed level, it gets a little less than the limit along the ramp.
    assert_near(velocity(&sim).linear[0], 0.45, 0.05);
    sim.step_exact(1000).unwrap();
    assert_near(velocity(&sim).linear[0], 1.0, 0.03);

    // Braking keeps to about the limit too, though gravity helps.
    command_base(&mut sim, base, hold).unwrap();
    sim.step_exact(500).unwrap();
    assert_near(velocity(&sim).linear[0], 0.47, 0.05);
}

#[test]
fn a_limited_base_drives_across_and_down_a_slope() {
    let mut sim = on_a_slope();
    let base = id(&sim, "w::base");
    let across = BaseCommand {
        velocity: [0.0, 1.0],
        linear_acceleration: 0.5,
        ..AT_ONCE
    };
    command_base(&mut sim, base, across).unwrap();
    let start = pose(&sim).0[0];
    sim.step_exact(2500).unwrap();
    // 1 m to get up to speed, and 3 m at it.
    let [x, y, _] = pose(&sim).0;
    assert_near(x, start, 0.08);
    assert_near(y, 4.0, 0.05);

    let mut sim = on_a_slope();
    let down = BaseCommand {
        velocity: [-2.0, 0.0],
        ..across
    };
    command_base(&mut sim, base, down).unwrap();
    sim.step_exact(1000).unwrap();
    assert_near(velocity(&sim).linear[0], -0.97, 0.03);
}

#[test]
fn a_base_does_not_creep_down_a_slope_however_long_the_step() {
    for step in [0.001, 0.01, 0.05] {
        for linear_acceleration in [0.5, f64::INFINITY] {
            let mut sim = on_a_slope_by(step);
            let command = BaseCommand {
                linear_acceleration,
                ..AT_ONCE
            };
            let base = id(&sim, "w::base");
            command_base(&mut sim, base, command).unwrap();
            let steps = |seconds: f64| (seconds / step).round() as u64;
            sim.step_exact(steps(1.0)).unwrap();
            let (from, _) = pose(&sim);
            sim.step_exact(steps(3.0)).unwrap();
            let (to, _) = pose(&sim);
            for axis in 0..2 {
                assert_near(to[axis], from[axis], 0.005);
            }
        }
    }
}

/// A tilted base slides less than its tilt says when its other end is held up.
#[test]
fn a_base_on_two_supports_is_not_driven_uphill() {
    let run = |support: &str, base: &str, speed: f64, linear_acceleration: f64| {
        let models = BASE.replace("0 0 0.1 0 0 0", base) + support;
        let mut sim = world(0.002, &models);
        let command = BaseCommand {
            velocity: [speed, 0.0],
            linear_acceleration,
            ..AT_ONCE
        };
        let base = id(&sim, "w::base");
        command_base(&mut sim, base, command).unwrap();
        let mut slowest = f64::INFINITY;
        for step in 0..3000 {
            sim.step_exact(1).unwrap();
            if step > 500 {
                slowest = slowest.min(velocity(&sim).linear[0]);
            }
        }
        (pose(&sim).0[0], slowest)
    };
    // Off the end of a platform, front first.
    let platform = still("platform", "-2 0 0.05 0 0 0", "4 4 0.1");
    let (x, slowest) = run(&platform, "-0.6 0 0.2 0 0 0", 0.2, 0.5);
    assert_near(x, 0.6, 0.05);
    assert!(slowest > 0.1, "{slowest}");
    // At rest with its front on a curb.
    for height in [0.1_f64, 0.15] {
        let curb = still(
            "curb",
            &format!("1.32 0 {} 0 0 0", height / 2.0),
            &format!("2 4 {height}"),
        );
        let tilt = (height / 0.72).asin();
        let (sin, cos) = tilt.sin_cos();
        let start = format!("0 0 {} 0 {} 0", 0.4 * sin + 0.1 * cos + 0.002, -tilt);
        for limit in [0.3, 0.5] {
            let (x, _) = run(&curb, &start, 0.0, limit);
            assert_near(x, 0.0, 0.03);
        }
    }
}

#[test]
fn a_wall_off_centre_stops_a_base_too() {
    // It overlaps 0.2 m of the base's front, whose mass is ahead of its origin.
    let wall = still("wall", "1.5 0.5 0.5 0 0 0", "0.2 0.8 1");
    for angular_acceleration in [f64::INFINITY, 20.0] {
        let mut sim = world(0.002, &format!("{BASE}{wall}"));
        let base = id(&sim, "w::base");
        let forward = BaseCommand {
            velocity: [0.5, 0.0],
            linear_acceleration: 1.0,
            angular_acceleration,
            ..AT_ONCE
        };
        command_base(&mut sim, base, forward).unwrap();
        sim.step_exact(5000).unwrap();
        let ([x, y, _], yaw) = pose(&sim);
        assert_near(x, 1.0, 0.02);
        assert_near(y, 0.0, 0.1);
        assert_near(yaw, 0.0, 0.1);
    }
}

#[test]
fn a_tilted_base_in_the_air_has_no_slope_to_hold_it() {
    for sign in [-1.0, 1.0] {
        let tilted = BASE.replace("0 0 0.1 0 0 0<", "0 0 20 0 0.5 0<");
        let mut sim = world(0.002, &tilted);
        let base = id(&sim, "w::base");
        let command = BaseCommand {
            velocity: [sign, 0.0],
            linear_acceleration: 0.5,
            ..AT_ONCE
        };
        command_base(&mut sim, base, command).unwrap();
        sim.step_exact(100).unwrap();
        let [x, _, z] = velocity(&sim).linear;
        assert_near(x, sign * 0.1, 2e-3);
        assert_near(z, -9.81 * 0.2, 2e-2);
    }
}

#[test]
fn its_acceleration_limit_bounds_a_bases_push() {
    // 20 kg at 1 m/s² is 20 N, against about 200 N of friction.
    let crate_model = "<model name='crate'><pose>1 0 0.25 0 0 0</pose><link name='body'>\
        <inertial><mass>20</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>\
        <collision name='c'><geometry><box><size>0.5 0.5 0.5</size></box></geometry></collision>\
        </link></model>";
    let mut sim = world(0.002, &format!("{BASE}{crate_model}"));
    let base = id(&sim, "w::base");
    let push = BaseCommand {
        velocity: [1.0, 0.0],
        linear_acceleration: 1.0,
        ..AT_ONCE
    };
    command_base(&mut sim, base, push).unwrap();
    sim.step_exact(2500).unwrap();
    let crate_link = gz_sim_core::entity_by_id(sim.world(), id(&sim, "w::crate::body")).unwrap();
    let at = sim.world().get::<WorldPose>(crate_link).unwrap();
    assert_near(at.translation[0], 1.0, 0.05);
    assert_near(pose(&sim).0[0], 0.35, 0.05);
}

#[test]
fn physics_keeps_the_vertical() {
    let mut sim = world(0.001, &BASE.replace("0 0 0.1 0 0 0<", "0 0 1.1 0 0 0<"));
    let base = id(&sim, "w::base");
    let forward = BaseCommand {
        velocity: [1.0, 0.0],
        ..AT_ONCE
    };
    command_base(&mut sim, base, forward).unwrap();
    sim.step_exact(300).unwrap();
    let ([x, _, z], _) = pose(&sim);
    assert_near(x, 0.3, 1e-3);
    assert_near(z, 1.1 - 0.5 * 9.81 * 0.09, 5e-3);
}

#[test]
fn a_release_leaves_the_base_coasting_and_a_reset_drops_its_command() {
    let mut sim = world(0.01, BASE);
    let base = id(&sim, "w::base");
    assert_eq!(release_base(&mut sim, base), Err(BaseError::NotCommanded));
    let forward = BaseCommand {
        velocity: [0.5, 0.0],
        ..AT_ONCE
    };
    command_base(&mut sim, base, forward).unwrap();
    sim.step_exact(100).unwrap();
    release_base(&mut sim, base).unwrap();
    assert_eq!(base_command(&sim, base), None);
    sim.step_exact(100).unwrap();
    assert_near(pose(&sim).0[0], 1.0, 0.01);

    command_base(&mut sim, base, forward).unwrap();
    sim.reset().unwrap();
    assert_eq!(base_command(&sim, base), None);
    sim.step_exact(100).unwrap();
    assert_near(pose(&sim).0[0], 0.0, 1e-6);

    command_base(&mut sim, base, forward).unwrap();
    remove_model(&mut sim, base).unwrap();
    assert_eq!(base_command(&sim, base), None);
    assert_eq!(release_base(&mut sim, base), Err(BaseError::NotCommanded));
    sim.step_exact(1).unwrap();
}

#[test]
fn every_base_of_a_fleet_has_odometry() {
    let count = MAX_ODOMETRY_PUBLISHERS;
    let start = |k: usize| {
        [
            (k % 16) as f64 * 3.0 - 24.0,
            (k / 16) as f64 * 3.0 - 24.0,
            0.1,
        ]
    };
    let models: String = (0..count)
        .map(|k| {
            let [x, y, z] = start(k);
            BASE.replace("name='base'", &format!("name='base_{k}'"))
                .replace(
                    "<pose>0 0 0.1 0 0 0<",
                    &format!("<pose>{x} {y} {z} 0 0 {k}<"),
                )
                .replace(
                    "</model>",
                    "<plugin filename='gz-sim-odometry-publisher-system' \
                     name='gz::sim::systems::OdometryPublisher'/></model>",
                )
        })
        .collect();
    let mut sim = world(0.01, &models);
    let bases: Vec<_> = (0..count)
        .map(|k| id(&sim, &format!("w::base_{k}")))
        .collect();
    let speed = |k: usize| 0.1 + k as f64 * 1e-3;
    for (k, &base) in bases.iter().enumerate() {
        let command = BaseCommand {
            velocity: [speed(k), 0.0],
            ..AT_ONCE
        };
        command_base(&mut sim, base, command).unwrap();
    }
    sim.step_exact(100).unwrap();
    for (k, &base) in bases.iter().enumerate() {
        let entity = gz_sim_core::entity_by_id(sim.world(), base).unwrap();
        let sample = sim
            .world()
            .get::<GroundTruthOdometrySample>(entity)
            .unwrap();
        assert_eq!(sample.revision, 50, "50 Hz unless told otherwise");
        assert_near(sample.linear[0], speed(k), 1e-6);
        assert_near(sample.linear[1], 0.0, 1e-6);
        let (sin, cos) = (k as f64).sin_cos();
        let [x, y, _] = start(k);
        assert_near(sample.pose.translation[0], x + speed(k) * cos, 1e-3);
        assert_near(sample.pose.translation[1], y + speed(k) * sin, 1e-3);
    }
}

#[test]
fn what_cannot_be_a_base_is_refused() {
    let jointed = BASE.replace("name='base'", "name='jointed'").replace(
        "</link></model>",
        "</link><joint name='j' type='revolute'><parent>world</parent><child>body</child>\
         <axis><xyz>0 0 1</xyz></axis></joint></model>",
    );
    let jointed = jointed.replace("<pose>0 0 0.1", "<pose>0 5 0.1");
    let mut sim = world(0.01, &format!("{BASE}{jointed}"));
    for name in ["w::floor", "w::jointed", "w::base::body", "w"] {
        let entity = id(&sim, name);
        let refused = command_base(&mut sim, entity, AT_ONCE);
        assert_eq!(refused, Err(BaseError::UnsupportedModel), "{name}");
    }
    let base = id(&sim, "w::base");
    for command in [
        BaseCommand {
            velocity: [f64::NAN, 0.0],
            ..AT_ONCE
        },
        BaseCommand {
            yaw_rate: 1e160,
            ..AT_ONCE
        },
        BaseCommand {
            linear_acceleration: 0.0,
            ..AT_ONCE
        },
        BaseCommand {
            angular_acceleration: f64::NAN,
            ..AT_ONCE
        },
    ] {
        let refused = command_base(&mut sim, base, command);
        assert_eq!(refused, Err(BaseError::InvalidCommand), "{command:?}");
    }
    assert_eq!(base_command(&sim, base), None);

    for engine in [PhysicsEngine::Rapier, PhysicsEngine::Tpe] {
        let mut sim = world_on(
            engine,
            0.01,
            &BASE
                .replace(FRICTIONLESS, "")
                .replace("0.1 0 0 0 0 0", "0 0 0 0 0 0"),
        );
        let base = id(&sim, "w::base");
        let refused = command_base(&mut sim, base, AT_ONCE);
        assert_eq!(refused, Err(BaseError::UnsupportedModel), "{engine:?}");
    }
}
