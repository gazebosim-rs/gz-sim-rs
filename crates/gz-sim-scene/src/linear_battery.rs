// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Loaded LinearBatteryPlugin: one battery per model, with a linear
//! open-circuit voltage, drained by its power loads and recharged on request.
use super::*;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// Why a battery request was refused.
#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum BatteryError {
    #[error("model has no battery")]
    NoBattery,
    #[error("battery recharge is not enabled")]
    RechargeDisabled,
    #[error("power load must be finite and not negative")]
    InvalidLoad,
    #[error("charge must be from zero to the battery's capacity")]
    InvalidCharge,
}

/// Whether a battery charges, discharges or rests, as `gz.msgs.BatteryState`
/// reports it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BatteryStatus {
    Charging,
    Discharging,
    NotCharging,
    Full,
}

/// A battery's state, with the units and conventions of
/// `gz.msgs.BatteryState` as the upstream plugin fills it.
#[derive(Clone, Debug, PartialEq)]
pub struct BatteryReading {
    pub name: String,
    /// Volts.
    pub voltage: f64,
    /// Amperes, positive while discharging unless `invert_current_sign`.
    pub current: f64,
    /// Ampere-hours.
    pub charge: f64,
    /// Ampere-hours.
    pub capacity: f64,
    /// State of charge: a fraction, or a percentage with `fix_issue_225`.
    pub percentage: f64,
    pub status: BatteryStatus,
}

#[derive(Clone, Debug, PartialEq)]
pub(super) struct Plan {
    name: String,
    voltage: f64,
    e0: f64,
    e1: f64,
    q0: f64,
    capacity: f64,
    resistance: f64,
    tau: f64,
    power_load: f64,
    /// Hours to charge fully, when recharge is enabled.
    charging_time: Option<f64>,
    start_draining: bool,
    invert_current_sign: bool,
    fix_issue_225: bool,
}

/// The battery on its model entity.
#[derive(Component, Clone, Debug)]
pub(super) struct Battery {
    plan: Plan,
    voltage: f64,
    tau: f64,
    q: f64,
    soc: f64,
    ismooth: f64,
    charging: bool,
    draining: bool,
    /// Power loads others add, by consumer, in watts.
    loads: BTreeMap<u64, f64>,
    /// Upstream's state-of-charge window, without `fix_issue_225`.
    window: VecDeque<(f64, f64)>,
}

#[derive(Resource)]
pub(super) struct Installed;

pub(super) fn is_plugin(plugin: &sdformat::Plugin) -> bool {
    plugin.name == "gz::sim::systems::LinearBatteryPlugin"
        && plugin.filename == "gz-sim-linearbatteryplugin-system"
}

pub(super) fn parse(model: &Model) -> Result<Option<Plan>, LoadError> {
    let mut plugins = model.plugins.iter().filter(|p| is_plugin(p));
    let Some(plugin) = plugins.next() else {
        return Ok(None);
    };
    let bad = || LoadError::Unsupported {
        entity: model.scoped_name.clone(),
        feature: "linear-battery configuration",
    };
    if plugins.next().is_some() || plugin.xml.len() > 65536 {
        return Err(bad());
    }
    let document = roxmltree::Document::parse(&plugin.xml).map_err(|_| bad())?;
    let root = document.root_element();
    if root.tag_name().name() != "plugin"
        || root.namespaces().next().is_some()
        || root
            .attributes()
            .any(|a| a.namespace().is_some() || !matches!(a.name(), "name" | "filename"))
    {
        return Err(bad());
    }
    let mut seen = BTreeSet::new();
    let mut values = BTreeMap::new();
    for child in root.children() {
        if child.is_comment()
            || child.is_text() && child.text().unwrap_or_default().trim().is_empty()
        {
            continue;
        }
        if !child.is_element()
            || child.namespaces().next().is_some()
            || child.attributes().len() != 0
            || child.children().any(|n| !n.is_text())
            || plugin.xml[child.range()].contains("<![CDATA[")
            || !seen.insert(child.tag_name().name())
        {
            return Err(bad());
        }
        values.insert(
            child.tag_name().name(),
            child.text().unwrap_or_default().trim(),
        );
    }
    let number = |name: &str| -> Result<Option<f64>, LoadError> {
        values
            .get(name)
            .map(|text| {
                text.parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite())
                    .ok_or_else(bad)
            })
            .transpose()
    };
    let flag = |name: &str| -> Result<bool, LoadError> {
        match values.get(name).copied() {
            None | Some("false" | "0") => Ok(false),
            Some("true" | "1") => Ok(true),
            Some(_) => Err(bad()),
        }
    };
    for name in values.keys() {
        if !matches!(
            *name,
            "battery_name"
                | "voltage"
                | "open_circuit_voltage_constant_coef"
                | "open_circuit_voltage_linear_coef"
                | "initial_charge"
                | "capacity"
                | "resistance"
                | "smooth_current_tau"
                | "power_load"
                | "enable_recharge"
                | "charging_time"
                | "recharge_by_topic"
                | "fix_issue_225"
                | "invert_current_sign"
                | "start_draining"
        ) {
            return Err(bad());
        }
    }
    let name = values
        .get("battery_name")
        .filter(|name| !name.is_empty())
        .ok_or_else(bad)?;
    let capacity = number("capacity")?.filter(|c| *c > 0.0).ok_or_else(bad)?;
    let q0 = number("initial_charge")?.unwrap_or(capacity);
    let tau = number("smooth_current_tau")?.unwrap_or(1.0);
    let power_load = number("power_load")?.ok_or_else(bad)?;
    let enable_recharge = flag("enable_recharge")?;
    let charging_time = number("charging_time")?;
    // Upstream starts draining on the first joint command; that is not
    // modelled, so a battery states when it starts.
    if !(0.0..=capacity).contains(&q0)
        || tau <= 0.0
        || power_load < 0.0
        || !values.contains_key("start_draining")
        || enable_recharge && !charging_time.is_some_and(|t| t > 0.0)
    {
        return Err(bad());
    }
    flag("recharge_by_topic")?;
    Ok(Some(Plan {
        name: (*name).to_owned(),
        voltage: number("voltage")?.ok_or_else(bad)?,
        e0: number("open_circuit_voltage_constant_coef")?.unwrap_or(0.0),
        e1: number("open_circuit_voltage_linear_coef")?.unwrap_or(0.0),
        q0,
        capacity,
        resistance: number("resistance")?.unwrap_or(0.0),
        tau,
        power_load,
        charging_time: charging_time.filter(|_| enable_recharge),
        start_draining: flag("start_draining")?,
        invert_current_sign: flag("invert_current_sign")?,
        fix_issue_225: flag("fix_issue_225")?,
    }))
}

impl From<Plan> for Battery {
    fn from(plan: Plan) -> Self {
        Self {
            voltage: plan.voltage,
            tau: plan.tau,
            q: plan.q0,
            soc: plan.q0 / plan.capacity,
            ismooth: 0.0,
            charging: false,
            draining: plan.start_draining,
            loads: BTreeMap::new(),
            window: VecDeque::new(),
            plan,
        }
    }
}

pub(super) fn build(sim: &mut Simulation, entity: Entity, plan: &Plan) {
    sim.world_mut()
        .entity_mut(entity)
        .insert(Battery::from(plan.clone()));
}

pub(super) fn install(sim: &mut Simulation) {
    if sim.world().contains_resource::<Installed>()
        || !sim.world().iter_entities().any(|e| e.contains::<Battery>())
    {
        return;
    }
    sim.add_systems(Phase::PostStep, update);
    sim.add_systems(Phase::Reset, reset);
    sim.world_mut().insert_resource(Installed);
}

pub(super) fn retire_if_unused(
    sim: &mut Simulation,
) -> Result<(), bevy_ecs::schedule::ScheduleError> {
    if !sim.world().contains_resource::<Installed>()
        || sim.world().iter_entities().any(|e| e.contains::<Battery>())
    {
        return Ok(());
    }
    sim.initialize_schedules()?;
    sim.remove_systems_in_set(Phase::PostStep, update)?;
    sim.remove_systems_in_set(Phase::Reset, reset)?;
    sim.world_mut().remove_resource::<Installed>();
    Ok(())
}

impl Battery {
    /// One step of upstream's `OnUpdateVoltage`, `dt` seconds long.
    fn step(&mut self, dt: f64) {
        if !self.draining && !self.charging {
            return;
        }
        self.tau = self.tau.max(dt);
        if self.voltage.abs() < 1e-3 && !self.charging {
            self.voltage = 0.0;
            return;
        }
        if self.soc < 0.0 && !self.charging {
            return;
        }
        let power: f64 = if self.draining {
            self.plan.power_load + self.loads.values().sum::<f64>()
        } else {
            0.0
        };
        // Without a voltage it powers nothing, though it may charge.
        let mut iraw = if self.voltage.abs() < 1e-3 {
            0.0
        } else {
            power / self.voltage
        };
        if let Some(hours) = self.plan.charging_time
            && self.charging
            && self.soc < 0.9
        {
            iraw -= self.plan.capacity / hours;
        }
        self.ismooth += dt / self.tau * (iraw - self.ismooth);
        self.q = (self.q - dt * self.ismooth / 3600.0).min(self.plan.capacity);
        self.voltage = self.loaded_voltage();
        if self.plan.fix_issue_225 {
            self.soc = self.q / self.plan.capacity;
        } else {
            // Upstream subtracts its whole 100-step window every step.
            if self.window.len() >= 100 {
                self.window.pop_front();
            }
            self.window.push_back((self.ismooth, dt));
            let drawn: f64 = self.window.iter().map(|(i, dt)| i * dt / 3600.0).sum();
            self.soc -= drawn / self.plan.capacity;
        }
    }

    /// The voltage at the present charge and smoothed current.
    fn loaded_voltage(&self) -> f64 {
        self.plan.e0 + self.plan.e1 * (1.0 - self.q / self.plan.capacity)
            - self.plan.resistance * self.ismooth
    }

    pub(super) fn reading(&self) -> BatteryReading {
        BatteryReading {
            name: self.plan.name.clone(),
            voltage: self.voltage,
            current: if self.plan.invert_current_sign {
                -self.ismooth
            } else {
                self.ismooth
            },
            charge: self.q,
            capacity: self.plan.capacity,
            percentage: if self.plan.fix_issue_225 {
                self.soc * 100.0
            } else {
                self.soc
            },
            status: if self.charging {
                BatteryStatus::Charging
            } else if self.draining {
                BatteryStatus::Discharging
            } else if self.soc > 0.9 {
                BatteryStatus::Full
            } else {
                BatteryStatus::NotCharging
            },
        }
    }
}

fn update(info: Res<UpdateInfo>, mut batteries: Query<&mut Battery>) {
    if info.paused {
        return;
    }
    for mut battery in &mut batteries {
        battery.step(info.dt.as_secs_f64());
    }
}

fn reset(mut batteries: Query<&mut Battery>) {
    for mut battery in &mut batteries {
        *battery = Battery::from(battery.plan.clone());
    }
}

fn battery_mut(sim: &mut Simulation, model: u64) -> Result<Mut<'_, Battery>, BatteryError> {
    let entity = gz_sim_core::entity_by_id(sim.world(), model).ok_or(BatteryError::NoBattery)?;
    sim.world_mut()
        .get_mut::<Battery>(entity)
        .ok_or(BatteryError::NoBattery)
}

/// The state of `model`'s battery.
pub fn battery_state(sim: &Simulation, model: u64) -> Result<BatteryReading, BatteryError> {
    let world = sim.world();
    gz_sim_core::entity_by_id(world, model)
        .and_then(|entity| world.get::<Battery>(entity))
        .map(Battery::reading)
        .ok_or(BatteryError::NoBattery)
}

/// Start or stop recharging `model`'s battery, as upstream's
/// `recharge/start` and `recharge/stop` do.
pub fn set_battery_recharging(
    sim: &mut Simulation,
    model: u64,
    recharging: bool,
) -> Result<(), BatteryError> {
    let mut battery = battery_mut(sim, model)?;
    if battery.plan.charging_time.is_none() {
        return Err(BatteryError::RechargeDisabled);
    }
    battery.charging = recharging;
    Ok(())
}

/// Start or stop draining `model`'s battery, as upstream's power-draining
/// topics do.
pub fn set_battery_draining(
    sim: &mut Simulation,
    model: u64,
    draining: bool,
) -> Result<(), BatteryError> {
    battery_mut(sim, model)?.draining = draining;
    Ok(())
}

/// Set the charge `model`'s battery holds, in ampere-hours, from empty to its
/// capacity. Its voltage and state of charge follow; its smoothed current does
/// not change. Reset restores the initial charge.
pub fn set_battery_charge(
    sim: &mut Simulation,
    model: u64,
    charge: f64,
) -> Result<(), BatteryError> {
    let mut battery = battery_mut(sim, model)?;
    if !(0.0..=battery.plan.capacity).contains(&charge) {
        return Err(BatteryError::InvalidCharge);
    }
    battery.q = charge;
    battery.soc = charge / battery.plan.capacity;
    // The window holds what was drawn before.
    battery.window.clear();
    battery.voltage = battery.loaded_voltage();
    Ok(())
}

/// Set the power `consumer` draws from `model`'s battery, in watts, beside its
/// configured `power_load`, as upstream's `BatteryPowerLoad` component does.
/// Zero removes the consumer. Reset removes them all.
pub fn set_battery_power_load(
    sim: &mut Simulation,
    model: u64,
    consumer: u64,
    watts: f64,
) -> Result<(), BatteryError> {
    if !watts.is_finite() || watts < 0.0 {
        return Err(BatteryError::InvalidLoad);
    }
    let mut battery = battery_mut(sim, model)?;
    if watts == 0.0 {
        battery.loads.remove(&consumer);
    } else {
        battery.loads.insert(consumer, watts);
    }
    Ok(())
}
