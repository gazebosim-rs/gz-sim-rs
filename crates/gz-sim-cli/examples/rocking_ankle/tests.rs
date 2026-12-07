// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use bevy_ecs::prelude::{Res, ResMut};
use gz_physics::{PhysicsBackend, install_with_step};
use gz_sim_core::{Simulation, StepFault, UpdateInfo};

#[test]
fn all_four_returns_match_in_both_directions_and_at_each_public_clock() -> Result<()> {
    let fine = trial(grid(250)[0])?;
    for step in [2000, 1000, 500, 250] {
        let [forward, reverse] = grid(step);
        let a = trial(forward)?;
        let b = trial(reverse)?;
        let mut loss = 0.;
        for (index, hit) in a.returns.iter().enumerate() {
            let raised = index % 2;
            let fixed = 1 - raised;
            let back = &b.returns[index];
            let reference = &fine.returns[index];
            let time = hit.resolved_impact.time_s;
            let end = hit.tick_end_ns;
            let k = (end / forward.step()) as usize;
            let tick = &a.samples[k];
            let load = tick.frame.support.as_ref().unwrap();
            let previous = &a.samples[k - 1].frame;
            assert!(time > (end - forward.step()) as f64 * 1e-9 && time < end as f64 * 1e-9);
            assert!(previous.gaps_m[raised] > 0. && previous.gaps_m[fixed].abs() < 1e-12);
            assert!(tick.frame.gaps_m.iter().all(|z| z.abs() < 1e-12));
            assert!(hit.sole[raised].incoming_speed_m_s < -0.1);
            assert!(hit.sole[fixed].incoming_speed_m_s.abs() < 1e-11);
            // The pre-existing support still shares the instantaneous load.
            assert!(hit.sole[fixed].normal_impulse_ns > 0.1);
            assert!(hit.energy_loss_j > 0.);
            loss += hit.energy_loss_j;
            assert_eq!(loss, tick.cumulative_loss_j);
            let strike = hit.resolved_impact.normal_impulse_ns;
            assert!(
                (strike + load.normal_impulse_ns - tick.frame.foot.normal_impulse_ns).abs() < 1e-10
            );
            assert!((load.duration_s - forward.step() as f64 * 1e-9).abs() < 1e-12);
            assert!(load.corner_impulses_ns[raised] > 0. && load.corner_impulses_ns[fixed] > 0.);
            assert!((reference.resolved_impact.time_s - time).abs() < 1e-11);
            assert!((reference.resolved_impact.normal_impulse_ns - strike).abs() < 1e-10);
            assert!((back.resolved_impact.time_s - time).abs() < 1e-11);
            for i in 0..4 {
                assert!(
                    (hit.sole[i].normal_impulse_ns - back.sole[i ^ 1].normal_impulse_ns).abs()
                        < 1e-10
                );
            }
        }
        assert_eq!(
            a.samples
                .iter()
                .filter(|s| s.frame.strike_impulse_ns > 0.)
                .count(),
            4
        );
        for (i, (s, t)) in a.samples.iter().zip(&b.samples).enumerate() {
            let other = &fine.samples[i * (step / 250) as usize];
            assert!((s.frame.angle_rad - other.frame.angle_rad).abs() < 1e-10);
            assert!((s.frame.rate_rad_s - other.frame.rate_rad_s).abs() < 1e-9);
            assert!((s.frame.cumulative_work_j - other.frame.cumulative_work_j).abs() < 1e-10);
            assert!((s.frame.angle_rad + t.frame.angle_rad).abs() < 1e-10);
            assert!((s.frame.gaps_m[0] - t.frame.gaps_m[1]).abs() < 1e-10);
            assert!((s.cumulative_loss_j - t.cumulative_loss_j).abs() < 1e-10);
        }
    }
    Ok(())
}

#[test]
fn independent_reference_converges_through_all_four_jumps() -> Result<()> {
    let c = grid(2000)[0];
    let simulate = |max_step: f64| -> Result<_> {
        let mut exact = Reference::new();
        let mut hits = Vec::new();
        for end in (c.step()..=END).step_by(c.step() as usize) {
            if let Some(j) = exact.advance(c, end, max_step)? {
                hits.push(j);
            }
        }
        assert_eq!(hits.len(), 4);
        Ok((hits, exact.state))
    };
    let (fine, state) = simulate(10e-6)?;
    let mut previous = [f64::INFINITY; 3];
    for h in [2e-3, 1e-3, 500e-6, 250e-6] {
        let (hits, x) = simulate(h)?;
        let mut errors = [0., 0., x.vl.distance(state.vl)];
        for (a, b) in hits.iter().zip(&fine) {
            errors[0] = errors[0].max((a.time - b.time).abs());
            errors[1] = errors[1].max(a.impulse.distance(b.impulse));
        }
        for i in 0..3 {
            assert!(
                errors[i] < previous[i] / 4.,
                "h={h} errors={errors:?}, previous={previous:?}"
            );
        }
        previous = errors;
    }
    assert!(previous[0] < 1e-10 && previous[1] < 1e-8 && previous[2] < 1e-8);
    Ok(())
}

#[test]
fn pausing_after_each_return_preserves_the_step_and_reset_replays_it() -> Result<()> {
    let c = grid(2000)[1];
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
    for end in (c.step()..=END).step_by(c.step() as usize) {
        let h = direct.advance(c, end)?;
        sim.step_exact(1)?;
        let expected = direct.read()?;
        verify(&sim, expected);
        hits += usize::from(h.strike.impact.is_some());
        sim.tick()?;
        assert_eq!(sim.elapsed(), Duration::from_nanos(end));
        verify(&sim, expected);
    }
    assert_eq!(hits, 4);
    sim.reset()?;
    verify(&sim, initial);
    sim.step_exact(END / c.step())?;
    verify(&sim, direct.read()?);
    Ok(())
}

#[test]
fn reject_forged_return_receipts() -> Result<()> {
    let c = grid(2000)[0];
    let mut scene = Scene::new(c)?;
    let mut exact = Reference::new();
    let ns = 38 * MS;
    for end in (c.step()..ns).step_by(c.step() as usize) {
        scene.advance(c, end)?;
        assert!(exact.advance(c, end, 20e-6)?.is_none());
    }
    let hit = scene.advance(c, ns)?;
    let prediction = exact.advance(c, ns, 20e-6)?;
    assert!(prediction.is_some());
    assert!(returns::compare(c, ns, hit, None).is_err());
    assert!(returns::compare(c, ns, MovingAnkleStep::default(), prediction).is_err());
    let corruptions: [fn(&mut MovingAnkleStep); 16] = [
        |h| h.sticking = true,
        |h| h.tangential_impulse_ns[1] = 0.01,
        |h| h.sole.as_mut().unwrap()[0].sticking = true,
        |h| h.sole.as_mut().unwrap()[1].tangential_impulse_ns[0] = 0.2,
        |h| h.sole.as_mut().unwrap()[2].impact.effective_mass_kg = f64::NAN,
        |h| h.sole.as_mut().unwrap()[3].impact.effective_mass_kg = -0.1,
        |h| h.sole.as_mut().unwrap()[0].impact.time_s += 1e-9,
        |h| h.sole.as_mut().unwrap()[1].impact.normal_impulse_ns = 0.,
        |h| h.sole.as_mut().unwrap().swap(0, 2),
        |h| h.strike.impact.as_mut().unwrap().angular_impulse_nms[1] *= -1.,
        |h| h.strike.impact.as_mut().unwrap().incoming_speed_m_s = 0.,
        |h| h.strike.impact.as_mut().unwrap().outgoing_speed_m_s = 0.1,
        |h| h.strike.impact.as_mut().unwrap().effective_mass_kg = 8.,
        |h| h.strike.hinge_impulse_ns[2] *= -1.,
        |h| h.strike.hinge_angular_impulse_nms[1] += 0.1,
        |h| h.strike.outgoing_rate_rad_s = h.strike.incoming_rate_rad_s,
    ];
    for corrupt in corruptions {
        let mut bad = hit;
        corrupt(&mut bad);
        assert!(returns::compare(c, ns, bad, prediction).is_err());
    }
    Ok(())
}

#[test]
fn partial_reports_and_failed_trials_are_not_successful() -> Result<()> {
    let c = grid(2000)[0];
    for direction in [f64::NAN, 0.] {
        let mut bytes = Vec::new();
        assert!(write_report(&mut bytes, [c, Case { direction, ..c }].into_iter()).is_err());
        assert!(bytes.is_empty());
    }
    let mut short = [0u8; 128];
    assert!(write_report(&mut short.as_mut_slice(), [c].into_iter()).is_err());
    let mut bytes = Vec::new();
    write_report(&mut bytes, [c].into_iter())?;
    let value: serde_json::Value = serde_json::from_slice(&bytes)?;
    assert_eq!(value["trials"][0]["returns"].as_array().unwrap().len(), 4);
    Ok(())
}
