// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A LinearBatteryPlugin drains by its power loads, recharges on request,
//! refuses configurations it cannot honour, and reset restores it.
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    BatteryError, BatteryStatus, LoadError, Name, PhysicsEngine, battery_state,
    load_world_with_sdf_step, remove_model, set_battery_charge, set_battery_draining,
    set_battery_power_load, set_battery_recharging,
};
use sdformat::NoResources;

/// 12 V at every charge, no resistance, current following the load within a step.
const FLAT: &str = "<battery_name>pack</battery_name><voltage>12</voltage>\
    <open_circuit_voltage_constant_coef>12</open_circuit_voltage_constant_coef>\
    <capacity>1.2</capacity><smooth_current_tau>0.001</smooth_current_tau>\
    <fix_issue_225>true</fix_issue_225>";

fn world(plugin: &str) -> String {
    format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity>\
         <physics name='p' type='ignored'><max_step_size>0.001</max_step_size></physics>\
         <model name='robot'><link name='body'><inertial><mass>1</mass><inertia><ixx>1</ixx>\
         <iyy>1</iyy><izz>1</izz></inertia></inertial>\
         <collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision></link>\
         <plugin name='gz::sim::systems::LinearBatteryPlugin' \
         filename='gz-sim-linearbatteryplugin-system'>{plugin}</plugin></model>\
         </world></sdf>"
    )
}

fn load(plugin: &str) -> Result<Simulation, LoadError> {
    load_world_with_sdf_step(
        &world(plugin),
        "battery.sdf",
        "default",
        &NoResources,
        PhysicsEngine::Rapier,
    )
}

fn robot(sim: &Simulation) -> u64 {
    sim.world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::robot"))
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get()
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-9, "{actual} != {expected}");
}

#[test]
fn a_battery_drains_by_its_loads_and_reset_restores_it() {
    let mut sim = load(&format!(
        "{FLAT}<power_load>12</power_load><start_draining>true</start_draining>"
    ))
    .unwrap();
    let robot = robot(&sim);
    // 12 W at 12 V is 1 A: 10 s takes 10/3600 Ah.
    sim.step_exact(10_000).unwrap();
    let state = battery_state(&sim, robot).unwrap();
    assert_eq!(state.name, "pack");
    assert_eq!(state.status, BatteryStatus::Discharging);
    close(state.current, 1.0);
    close(state.charge, 1.2 - 10.0 / 3600.0);
    close(state.percentage, (1.2 - 10.0 / 3600.0) / 1.2 * 100.0);
    close(state.voltage, 12.0);

    // Another 12 W doubles the current.
    set_battery_power_load(&mut sim, robot, 7, 12.0).unwrap();
    sim.step_exact(10_000).unwrap();
    close(
        battery_state(&sim, robot).unwrap().charge,
        1.2 - 30.0 / 3600.0,
    );
    assert_eq!(
        set_battery_power_load(&mut sim, robot, 7, -1.0),
        Err(BatteryError::InvalidLoad)
    );
    set_battery_power_load(&mut sim, robot, 7, 0.0).unwrap();

    // Not draining, it holds its charge.
    set_battery_draining(&mut sim, robot, false).unwrap();
    sim.step_exact(1000).unwrap();
    let rested = battery_state(&sim, robot).unwrap();
    close(rested.charge, 1.2 - 30.0 / 3600.0);
    assert_eq!(rested.status, BatteryStatus::Full);
    assert_eq!(
        set_battery_recharging(&mut sim, robot, true),
        Err(BatteryError::RechargeDisabled)
    );

    sim.reset().unwrap();
    let reset = battery_state(&sim, robot).unwrap();
    close(reset.charge, 1.2);
    assert_eq!(reset.status, BatteryStatus::Discharging);
}

#[test]
fn a_battery_recharges_on_request_up_to_ninety_percent() {
    let mut sim = load(&format!(
        "{FLAT}<initial_charge>0.6</initial_charge><power_load>0</power_load>\
         <enable_recharge>true</enable_recharge><charging_time>1</charging_time>\
         <start_draining>false</start_draining>"
    ))
    .unwrap();
    let robot = robot(&sim);
    sim.step_exact(1000).unwrap();
    assert_eq!(
        battery_state(&sim, robot).unwrap().status,
        BatteryStatus::NotCharging
    );
    // A full charge in an hour is 1.2 A.
    set_battery_recharging(&mut sim, robot, true).unwrap();
    sim.step_exact(10_000).unwrap();
    let state = battery_state(&sim, robot).unwrap();
    assert_eq!(state.status, BatteryStatus::Charging);
    close(state.current, -1.2);
    close(state.charge, 0.6 + 1.2 * 10.0 / 3600.0);
    set_battery_recharging(&mut sim, robot, false).unwrap();
    sim.step_exact(1000).unwrap();
    close(
        battery_state(&sim, robot).unwrap().charge,
        0.6 + 1.2 * 10.0 / 3600.0,
    );
}

#[test]
fn the_legacy_state_of_charge_is_a_fraction_that_overcounts() {
    let mut sim = load(
        "<battery_name>pack</battery_name><voltage>12</voltage>\
         <open_circuit_voltage_constant_coef>12</open_circuit_voltage_constant_coef>\
         <capacity>1.2</capacity><smooth_current_tau>0.001</smooth_current_tau>\
         <power_load>12</power_load><start_draining>true</start_draining>",
    )
    .unwrap();
    let robot = robot(&sim);
    sim.step_exact(1000).unwrap();
    let state = battery_state(&sim, robot).unwrap();
    close(state.charge, 1.2 - 1.0 / 3600.0);
    // Upstream subtracts its whole window each step, so the fraction falls
    // faster than the charge.
    assert!(state.percentage < state.charge / 1.2, "{state:?}");
    assert!(state.percentage > 0.9, "{state:?}");
}

#[test]
fn a_paused_world_does_not_drain_and_removal_drops_the_battery() {
    let mut sim = load(&format!(
        "{FLAT}<power_load>12</power_load><start_draining>true</start_draining>"
    ))
    .unwrap();
    let robot = robot(&sim);
    sim.set_paused(true);
    for _ in 0..1000 {
        sim.tick().unwrap();
    }
    close(battery_state(&sim, robot).unwrap().charge, 1.2);
    remove_model(&mut sim, robot).unwrap();
    assert_eq!(battery_state(&sim, robot), Err(BatteryError::NoBattery));
    assert_eq!(
        set_battery_draining(&mut sim, robot, true),
        Err(BatteryError::NoBattery)
    );
}

#[test]
fn configurations_it_cannot_honour_are_refused() {
    let draining = "<power_load>1</power_load><start_draining>true</start_draining>";
    for plugin in [
        // Upstream starts draining on the first joint command.
        format!("{FLAT}<power_load>1</power_load>"),
        format!("{FLAT}{draining}<enable_recharge>true</enable_recharge>"),
        format!("{FLAT}{draining}<initial_charge>2</initial_charge>"),
        format!("{FLAT}{draining}<power_draining_topic>/go</power_draining_topic>"),
        format!("{FLAT}<start_draining>true</start_draining>"),
        format!("{FLAT}<power_load>1</power_load><start_draining>yes</start_draining>"),
        draining.replace("<power_load>1", "<capacity>1</capacity><power_load>1"),
    ] {
        assert!(
            matches!(load(&plugin), Err(LoadError::Unsupported { .. })),
            "{plugin}"
        );
    }
}

#[test]
fn an_empty_battery_stops_and_recharge_stops_at_ninety_percent() {
    // 1 mAh at 1 A is empty after 3.6 s.
    let mut sim = load(&format!(
        "{}<power_load>12</power_load><start_draining>true</start_draining>",
        FLAT.replace("<capacity>1.2</capacity>", "<capacity>0.001</capacity>")
    ))
    .unwrap();
    let robot = robot(&sim);
    sim.step_exact(5000).unwrap();
    let empty = battery_state(&sim, robot).unwrap().charge;
    assert!((-0.001 / 3600.0..0.0).contains(&empty), "{empty}");

    let mut sim = load(&format!(
        "{FLAT}<voltage>0</voltage><power_load>12</power_load><start_draining>true</start_draining>"
    )
    .replace("<voltage>12</voltage>", ""))
    .unwrap();
    let robot = self::robot(&sim);
    sim.step_exact(10).unwrap();
    let dead = battery_state(&sim, robot).unwrap();
    close(dead.voltage, 0.0);
    close(dead.charge, 1.2);

    let mut sim = load(&format!(
        "{FLAT}<initial_charge>1.0799</initial_charge><power_load>0</power_load>\
         <enable_recharge>true</enable_recharge><charging_time>1</charging_time>\
         <start_draining>false</start_draining>"
    ))
    .unwrap();
    let robot = self::robot(&sim);
    set_battery_recharging(&mut sim, robot, true).unwrap();
    sim.step_exact(10_000).unwrap();
    let full = battery_state(&sim, robot).unwrap().charge;
    assert!(
        (1.08..1.08 + 1.2 * 0.001 / 3600.0).contains(&full),
        "{full}"
    );
}

#[test]
fn a_battery_takes_the_charge_it_is_given_until_reset() {
    // The voltage falls 2 V from full to empty; 1 A drops it 0.5 V more.
    let sloped = FLAT.replace("<capacity>", "<resistance>0.5</resistance><open_circuit_voltage_linear_coef>-2</open_circuit_voltage_linear_coef><capacity>");
    for (issue_225, whole) in [("true", 100.0), ("false", 1.0)] {
        let plugin = sloped.replace(
            "<fix_issue_225>true",
            &format!("<fix_issue_225>{issue_225}"),
        );
        let mut sim = load(&format!(
            "{plugin}<power_load>0</power_load><start_draining>true</start_draining>"
        ))
        .unwrap();
        let robot = robot(&sim);
        set_battery_power_load(&mut sim, robot, 7, 12.0).unwrap();
        sim.step_exact(1000).unwrap();
        let before = battery_state(&sim, robot).unwrap();

        set_battery_charge(&mut sim, robot, 0.3).unwrap();
        let state = battery_state(&sim, robot).unwrap();
        close(state.charge, 0.3);
        close(state.percentage, 0.25 * whole);
        close(state.current, before.current);
        close(state.voltage, 12.0 - 2.0 * 0.75 - 0.5 * before.current);

        // What it drew before no longer counts against it.
        set_battery_draining(&mut sim, robot, false).unwrap();
        set_battery_power_load(&mut sim, robot, 7, 0.0).unwrap();
        set_battery_draining(&mut sim, robot, true).unwrap();
        sim.step_exact(1).unwrap();
        close(battery_state(&sim, robot).unwrap().percentage, 0.25 * whole);

        for refused in [-0.1, 1.3, f64::NAN] {
            assert_eq!(
                set_battery_charge(&mut sim, robot, refused),
                Err(BatteryError::InvalidCharge)
            );
        }
        close(battery_state(&sim, robot).unwrap().charge, 0.3);
        sim.reset().unwrap();
        close(battery_state(&sim, robot).unwrap().charge, 1.2);
    }
}

#[test]
fn an_empty_battery_runs_again_once_charged() {
    let mut sim = load(&format!(
        "{FLAT}<power_load>12</power_load><start_draining>true</start_draining>"
    ))
    .unwrap();
    let robot = robot(&sim);
    set_battery_charge(&mut sim, robot, 0.0).unwrap();
    // Below empty it stops.
    sim.step_exact(100).unwrap();
    let empty = battery_state(&sim, robot).unwrap().charge;
    sim.step_exact(100).unwrap();
    close(battery_state(&sim, robot).unwrap().charge, empty);

    set_battery_charge(&mut sim, robot, 0.6).unwrap();
    sim.step_exact(10_000).unwrap();
    close(
        battery_state(&sim, robot).unwrap().charge,
        0.6 - 10.0 / 3600.0,
    );
}

#[test]
fn a_battery_without_voltage_charges_and_a_full_one_takes_no_more() {
    // No voltage when empty, and it charges at 1.2 A.
    let steep = FLAT.replace(
        "<capacity>",
        "<open_circuit_voltage_linear_coef>-12</open_circuit_voltage_linear_coef><capacity>",
    );
    let mut sim = load(&format!(
        "{steep}<power_load>0</power_load><start_draining>true</start_draining>\
         <enable_recharge>true</enable_recharge><charging_time>1</charging_time>"
    ))
    .unwrap();
    let robot = robot(&sim);
    set_battery_power_load(&mut sim, robot, 7, 12.0).unwrap();
    set_battery_charge(&mut sim, robot, 0.0).unwrap();
    assert_eq!(battery_state(&sim, robot).unwrap().voltage, 0.0);
    set_battery_recharging(&mut sim, robot, true).unwrap();
    sim.step_exact(1).unwrap();
    let state = battery_state(&sim, robot).unwrap();
    assert!(state.current < 0.0 && state.charge > 0.0, "{state:?}");

    set_battery_draining(&mut sim, robot, false).unwrap();
    sim.step_exact(5000).unwrap();
    let state = battery_state(&sim, robot).unwrap();
    assert!(state.current < -1.0, "{state:?}");
    set_battery_charge(&mut sim, robot, 1.2).unwrap();
    sim.step_exact(100).unwrap();
    let state = battery_state(&sim, robot).unwrap();
    assert_eq!((state.charge, state.percentage), (1.2, 100.0));
}
