// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use bevy_ecs::prelude::{Res, ResMut};
use gz_physics::{PhysicsBackend, install_with_step};
use gz_sim_core::{Simulation, StepFault, UpdateInfo};
pub(super) fn verify(c: Case, end_ns: u64, expected_hits: usize) -> Result<()> {
    let mut direct = Scene::new(c)?;
    let Scene {
        world,
        body,
        leg,
        plane,
        joint,
    } = Scene::new(c)?;
    let mut sim = Simulation::new(Duration::from_nanos(c.step()))?;
    install_with_step(
        &mut sim,
        world,
        move |t: Res<UpdateInfo>, fault: Res<StepFault>, mut be: ResMut<PhysicsBackend>| {
            let solver = be.downcast_mut::<MultiFidelityBackend>().unwrap();
            let result = (|| {
                if !t.dt.is_zero() {
                    let torque = c.effort((t.start_time + t.dt).as_nanos() as u64);
                    if torque != 0. {
                        solver.add_joint_effort(joint, torque)?;
                    }
                }
                solver.step_moving_ankle_plane(joint, plane, t.dt)
            })();
            if let Err(e) = result {
                fault.report(e);
            }
        },
    )?;
    let verify = |s: &Simulation, b: Observation| {
        let be = s
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<MultiFidelityBackend>()
            .unwrap();
        assert_eq!(be.state(body), Some(b.foot));
        assert_eq!(be.state(leg), Some(b.leg));
        assert_eq!(be.joint_state(joint), Some(b.joint));
        assert_eq!(
            be.normal_reaction_on(body, plane).unwrap().unwrap().impulse[2],
            b.normal
        );
    };
    let initial = direct.read()?;
    sim.set_paused(true);
    let mut hits = 0;
    for end in (c.step()..=end_ns).step_by(c.step() as usize) {
        let h = direct.advance(c, end)?;
        sim.step_exact(1)?;
        let expected = direct.read()?;
        verify(&sim, expected);
        hits += usize::from(h.strike.impact.is_some());
        sim.tick()?;
        assert_eq!(sim.elapsed(), Duration::from_nanos(end));
        verify(&sim, expected);
    }
    assert_eq!(hits, expected_hits);
    sim.reset()?;
    verify(&sim, initial);
    sim.step_exact(end_ns / c.step())?;
    verify(&sim, direct.read()?);
    Ok(())
}
