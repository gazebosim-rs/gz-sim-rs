// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Advance contact at the requested resolution while holding the public inputs.
use super::{error_control::Control, pressure::FootPressure};
use bevy_ecs::prelude::{Res, ResMut};
use gz_physics::{DynamicBackend, NativeStepGrid, PhysicsBackend, PhysicsError};
use gz_physics_multifidelity::MultiFidelityBackend;
use gz_sim_core::{Phase, Simulation, StepFault, UpdateInfo};
use std::time::Duration;

#[derive(bevy_ecs::prelude::Resource)]
pub(super) struct Cuts(pub(super) u32);

pub(super) fn configure(
    sim: &mut Simulation,
    subdivisions: u32,
) -> Result<(), Box<dyn std::error::Error>> {
    if subdivisions == 1
        && !sim.world().contains_resource::<FootPressure>()
        && !sim.world().contains_resource::<Control>()
    {
        return Ok(());
    }
    if !matches!(subdivisions, 1 | 2 | 4 | 8 | 16 | 32 | 64) {
        return Err("reference-substeps must be 1, 2, 4, 8, 16, 32 or 64".into());
    }
    let backend = sim
        .world()
        .get_resource::<PhysicsBackend>()
        .and_then(|be| be.downcast_ref::<MultiFidelityBackend>())
        .ok_or("reference requires the local multi-fidelity backend")?;
    backend.validate_contact_interval(
        sim.step_duration(),
        subdivisions,
        backend.ordinary_contact_iterations(),
    )?;
    // This example builds a rigid-only workcell with exactly one native step
    // system. Prepare (forces/controller), commit and reset retain their clocks.
    if sim.phase_system_count(Phase::PhysicsStep)? != 1 {
        return Err("humanoid reference requires exactly one rigid step owner".into());
    }
    sim.remove_systems_in_set(Phase::PhysicsStep, Phase::PhysicsStep)?;
    sim.world_mut().insert_resource(Cuts(subdivisions));
    sim.add_systems(
        Phase::PhysicsStep,
        move |time: Res<UpdateInfo>,
              cuts: Res<Cuts>,
              mut control: Option<ResMut<Control>>,
              fault: Res<StepFault>,
              mut pressure: Option<ResMut<FootPressure>>,
              mut resource: Option<ResMut<PhysicsBackend>>| {
            let result = resource
                .as_deref_mut()
                .and_then(PhysicsBackend::downcast_mut::<MultiFidelityBackend>)
                .ok_or(PhysicsError::Unsupported {
                    engine: "reference",
                    capability: "local multi-fidelity backend",
                })
                .and_then(|be| {
                    let count = if let Some(c) = control.as_deref_mut() {
                        c.select(be, time.start_time, time.dt, cuts.0)?
                    } else {
                        cuts.0
                    };
                    advance(be, time.dt, count, pressure.as_deref_mut())
                });
            if let Err(error) = result {
                fault.report(error);
            }
        },
    );
    Ok(())
}

fn advance(
    be: &mut MultiFidelityBackend,
    dt: Duration,
    subdivisions: u32,
    mut pressure: Option<&mut FootPressure>,
) -> Result<(), PhysicsError> {
    if subdivisions == 1 || dt.is_zero() {
        be.step(dt)?;
        if let Some(sensor) = pressure {
            sensor.begin();
            if sensor.record_points && !dt.is_zero() {
                sensor.sample_cut(be);
            }
        }
        return Ok(());
    }
    let grid = NativeStepGrid::new(dt, subdivisions)?;
    let mut held = be.exchange_inputs(dt, subdivisions)?;
    if let Some(sensor) = &mut pressure {
        sensor.begin();
    }
    for (index, h) in grid.intervals().enumerate() {
        if index > 0 {
            be.repeat_exchange_inputs(&held)?;
        }
        be.step(h)?;
        if let Some(sensor) = &mut pressure {
            sensor.sample_cut(be);
        }
        be.observe_exchange(&mut held)?;
    }
    be.finish_exchanges(held)
}

#[cfg(test)]
mod tests {
    use super::*;
    use gz_physics::{BodySpec, PlaneSpec, Shape};

    #[test]
    fn subdivisions_keep_the_entire_weight_impulse_and_a_single_input_clock() {
        let dt = Duration::from_millis(1);
        for n in [1, 2, 4, 8, 16] {
            let mut be = MultiFidelityBackend::new([0., 0., -9.81]).unwrap();
            let floor = be
                .spawn_static_plane(PlaneSpec {
                    position: [0.; 3],
                    orientation: [0., 0., 0., 1.],
                    size: [3.; 2],
                })
                .unwrap();
            let foot = be
                .spawn_link(
                    BodySpec {
                        shape: Shape::Box {
                            half_extents: [0.05; 3],
                        },
                        position: [0., 0., 0.05],
                        velocity: [0.; 3],
                        mass: Some(2.),
                    },
                    Default::default(),
                    None,
                )
                .unwrap();
            be.keep_body_awake(foot).unwrap();
            let mut sim = Simulation::new(dt).unwrap();
            gz_physics::install(&mut sim, be).unwrap();
            configure(&mut sim, n).unwrap();
            assert!(configure(&mut sim, 3).is_err());
            sim.step_exact(500).unwrap();
            let be = sim
                .world()
                .resource::<PhysicsBackend>()
                .downcast_ref::<MultiFidelityBackend>()
                .unwrap();
            let impulse = be.normal_reaction_on(foot, floor).unwrap().unwrap().impulse[2];
            assert!(
                (impulse - 2. * 9.81 * dt.as_secs_f64()).abs() < 1e-5,
                "{n} substeps yielded {impulse} N s"
            );
            let mut backend = sim.world_mut().resource_mut::<PhysicsBackend>();
            let rigid = backend.downcast_mut::<MultiFidelityBackend>().unwrap();
            rigid.apply_impulse(foot, [0., 0., 2.], [0.; 3]).unwrap();
            let before = rigid.state(foot).unwrap().velocity[2];
            rigid
                .add_world_wrench(foot, [0., 0., 19.62], [0.; 3])
                .unwrap();
            if n > 1 {
                advance(rigid, Duration::ZERO, n, None).unwrap();
            }
            sim.step_exact(1).unwrap();
            let after = sim
                .world()
                .resource::<PhysicsBackend>()
                .state(foot)
                .unwrap()
                .velocity[2];
            assert!(
                (before - after).abs() < 1e-6,
                "{n} substeps changed velocity from {before} to {after}"
            );
            assert_eq!(sim.elapsed(), Duration::from_millis(501));
        }
    }
    fn native_fixture() -> MultiFidelityBackend {
        let mut be = MultiFidelityBackend::new([0., 0., -9.81]).unwrap();
        be.spawn_link(
            BodySpec {
                shape: Shape::Box {
                    half_extents: [0.05; 3],
                },
                position: [0., 0., 1.],
                velocity: [0.; 3],
                mass: Some(2.),
            },
            Default::default(),
            None,
        )
        .unwrap();
        be
    }
    #[test]
    fn preflight_preserves_an_ambiguous_phase_and_reports_a_lost_backend() {
        let mut sim = Simulation::new(Duration::from_millis(1)).unwrap();
        gz_physics::install(&mut sim, native_fixture()).unwrap();
        fn extra_step() {}
        sim.add_systems(Phase::PhysicsStep, extra_step);
        let revision = sim.schedule_revision();
        assert!(configure(&mut sim, 2).is_err());
        assert_eq!(sim.phase_system_count(Phase::PhysicsStep).unwrap(), 2);
        assert_eq!(sim.schedule_revision(), revision);
        sim.remove_systems_in_set(Phase::PhysicsStep, extra_step)
            .unwrap();
        configure(&mut sim, 2).unwrap();
        sim.world_mut().remove_resource::<PhysicsBackend>();
        assert_eq!(sim.step_exact(1), Err(gz_sim_core::StepError::Faulted));
        assert!(matches!(
            sim.fault().unwrap().downcast_ref::<PhysicsError>(),
            Some(PhysicsError::Unsupported {
                engine: "reference",
                ..
            })
        ));
    }
    #[test]
    fn invalid_substep_grid_fails_before_advancing() {
        let mut be = MultiFidelityBackend::new([0.; 3]).unwrap();
        assert!(matches!(
            advance(&mut be, Duration::from_nanos(1), 2, None),
            Err(PhysicsError::InvalidValue)
        ));
    }
    #[test]
    fn configuration_refuses_an_unowned_reference_phase() {
        let mut sim = Simulation::new(Duration::from_millis(1)).unwrap();
        assert!(configure(&mut sim, 2).is_err());
        gz_physics::install(&mut sim, native_fixture()).unwrap();
        sim.remove_systems_in_set(Phase::PhysicsStep, Phase::PhysicsStep)
            .unwrap();
        assert!(configure(&mut sim, 4).is_err());
    }
}
