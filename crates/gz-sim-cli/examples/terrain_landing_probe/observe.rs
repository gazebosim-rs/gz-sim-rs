// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_scene::joint_posture::footsteps::FootholdDecision;

#[derive(Clone, Copy, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum Branch {
    Fixed,
    Sensed,
    Neither,
    Shift,
    Height,
    Tracked,
}

impl Branch {
    fn directory(self) -> &'static str {
        match self {
            Self::Fixed => "fixed",
            Self::Sensed => "sensed",
            Self::Neither => "neither",
            Self::Shift => "shift",
            Self::Height => "height",
            Self::Tracked => "tracked",
        }
    }

    fn apply(self, sim: &mut Simulation, robot: &Robot, step: usize) -> Result<()> {
        let mut controllers = sim.world_mut().resource_mut::<JointPostures>();
        let ctl = controllers
            .get_mut(robot.id)
            .ok_or("missing posture controller")?;
        let index = u16::try_from(step.checked_sub(1).ok_or("step is one-based")?)?;
        match self {
            Self::Neither | Self::Shift | Self::Height => {
                ctl.set_foothold_probe_components(index, self == Self::Shift, self == Self::Height)?
            }
            Self::Tracked => ctl.set_touchdown_tracking_for_step(index, true)?,
            Self::Sensed | Self::Fixed => {
                return Err("cannot intervene in the unchanged reference".into());
            }
        }
        Ok(())
    }
}

#[derive(Clone, Serialize)]
pub(super) struct Foot {
    pub tick_ms: usize,
    pub position_m: [f64; 3],
    // The foot inertia and its box are both centered on the link in this SDF.
    pub velocity_m_s: [f64; 3],
    pub lowest_corner_z_m: f64,
    pub ground_impulse_ns: f64,
    pub support_impulse_ns: f64,
    pub tracking_correction_m: Option<f64>,
}

pub(super) struct Capture {
    pub branch: Branch,
    pub liftoff: Sample,
    pub landing: usize,
    pub rows: Vec<Foot>,
    pub decision: Option<FootholdDecision>,
}

impl Capture {
    pub fn at(&self, tick: usize) -> &Foot {
        &self.rows[tick - self.rows[0].tick_ms]
    }
    pub fn rise(&self) -> f64 {
        self.rows
            .iter()
            .filter(|f| (self.liftoff.tick..self.landing).contains(&f.tick_ms))
            .map(|f| f.lowest_corner_z_m)
            .fold(f64::NEG_INFINITY, f64::max)
            - self.at(self.liftoff.tick).lowest_corner_z_m
    }
    pub fn check_archive(&self, archive: &Landing) -> Result<()> {
        if self.landing != archive.tick
            || (self.at(self.landing).position_m[0] - archive.touchdown_x_m).abs() > 1e-12
            || (self.rise() - archive.sole_rise_m).abs() > 1e-12
        {
            return Err(format!(
                "{} changed the historical landing at {} ms",
                self.branch.directory(),
                archive.tick
            )
            .into());
        }
        Ok(())
    }
}

// Definition shared with terrain_walk: largest run with at most 1 N average
// upward load, followed by the first 1 ms interval exceeding that threshold.
fn flight(rows: &[Foot]) -> Result<(usize, usize)> {
    let flight = rows
        .split(|row| row.ground_impulse_ns > LOADED_NS)
        .filter(|unloaded| !unloaded.is_empty())
        .max_by_key(|unloaded| unloaded.len())
        .ok_or("no unloaded interval")?;
    let start = flight[0].tick_ms;
    let landing = start + flight.len();
    if flight.len() < 400 || start == rows[0].tick_ms || landing > rows[rows.len() - 1].tick_ms {
        return Err("no complete swing and subsequent loaded contact".into());
    }
    Ok((start, landing))
}

pub(super) fn simulate(
    dir: &Path,
    seed: u64,
    step: usize,
    branch: Branch,
    matched: Option<&Sample>,
) -> Result<Capture> {
    let course = Course::Unseen {
        seed,
        sensed: branch != Branch::Fixed,
    };
    let xml = course.world();
    let sdf = sdformat::load_str(&xml, "terrain_walk.sdf", &sdformat::NoResources)?;
    let mut sim = physics::load(&xml)?;
    let (robot, _) = physics::bind(&mut sim, course)?;
    let path = dir.join(branch.directory());
    fs::create_dir(&path)?;
    fs::write(path.join("world.sdf"), xml)?;
    let start = (step - 1) * CYCLE;
    let end = step * CYCLE;
    let side = 1 - (step - 1) % 2;
    let mut frames = Vec::new();
    let mut rows = Vec::with_capacity(CYCLE);
    let mut native = Vec::with_capacity(CYCLE);
    let mut decision = None;
    for tick in 0..end {
        if tick > 0 {
            sim.step_exact(1)?;
        }
        // Keep the replay on its native clock, including the initial state.
        let period = if tick >= start { 5 } else { 50 };
        if tick % period == 0 {
            frames.push(gz_sim_cli::primitive_frame(
                &sim,
                &sdf,
                "default",
                frames.len() as u64 + 1,
            )?);
        }
        if tick < start {
            continue;
        }
        let sample = robot.sample(&sim, tick)?;
        let backend = sim.world().resource::<PhysicsBackend>();
        let foot = backend
            .state(robot.feet[side])
            .ok_or("missing swing foot")?;
        let ctl = sim
            .world()
            .resource::<JointPostures>()
            .get(robot.id)
            .ok_or("missing control")?;
        let current = ctl
            .foothold_decision()
            .copied()
            .filter(|d| usize::from(d.step_index) == step - 1);
        if tick > start {
            if decision.is_some() && current != decision {
                return Err("decision changed during swing".into());
            }
            decision = current;
        }
        rows.push(Foot {
            tick_ms: tick,
            position_m: foot.position,
            velocity_m_s: foot.velocity,
            lowest_corner_z_m: sample.toe_clearance_m[side].min(sample.heel_clearance_m[side]),
            ground_impulse_ns: sample.floor_impulse_ns[side],
            support_impulse_ns: sample.floor_impulse_ns[1 - side],
            tracking_correction_m: ctl
                .touchdown_tracking()
                .map(|tracking| tracking.correction_m),
        });
        if let Some(reference) = matched.filter(|state| state.tick == tick) {
            // Equality includes all 31 native link poses and twists, all 30 joint
            // states and commands, both foot loads and the landing substep count.
            reference.verify_repeat(&sample)?;
            branch.apply(&mut sim, &robot, step)?;
        }
        native.push(sample);
    }
    let (liftoff, landing) = flight(&rows)?;
    if branch != Branch::Fixed && decision.is_none() {
        return Err("sensed run lacks its measured target".into());
    }
    recording::save(&path, &rows, frames)?;
    Ok(Capture {
        branch,
        liftoff: native.swap_remove(liftoff - start),
        landing,
        rows,
        decision,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_loaded_interval_follows_the_long_swing() {
        let mut rows: Vec<_> = (500..1000)
            .map(|tick_ms| Foot {
                tick_ms,
                position_m: [0.; 3],
                velocity_m_s: [0.; 3],
                lowest_corner_z_m: 0.,
                ground_impulse_ns: if tick_ms == 501 || (550..970).contains(&tick_ms) {
                    LOADED_NS
                } else {
                    0.4
                },
                support_impulse_ns: 0.4,
                tracking_correction_m: None,
            })
            .collect();
        assert_eq!(flight(&rows).unwrap(), (550, 970));
        rows.truncate(470);
        assert!(flight(&rows).is_err());
        assert!(flight(&[]).is_err());
    }
}

#[cfg(test)]
mod native_match {
    use super::*;

    #[test]
    fn hidden_hand_orientation_changes_digest_and_wrong_step_override_is_rejected() {
        ComputeTaskPool::get_or_init(|| TaskPoolBuilder::new().num_threads(1).build());
        let course = Course::Unseen {
            seed: 127,
            sensed: true,
        };
        let mut sim = physics::load(&course.world()).unwrap();
        let (robot, _) = physics::bind(&mut sim, course).unwrap();
        let initial = robot.sample(&sim, 0).unwrap();
        let xml = course.world();
        let hand = "<pose>0.00000 -0.22200 0.73700 0 0 0</pose>";
        assert_eq!(xml.matches(hand).count(), 1);
        let rotated = xml.replace(hand, "<pose>0.00000 -0.22200 0.73700 0 0 0.12</pose>");
        let mut alternate = physics::load(&rotated).unwrap();
        let (alternate_robot, _) = physics::bind(&mut alternate, course).unwrap();
        let changed = alternate_robot.sample(&alternate, 0).unwrap();
        // The checked digest also covers links absent from the published foot trace.
        assert_eq!(
            serde_json::to_value(&initial).unwrap(),
            serde_json::to_value(&changed).unwrap()
        );
        assert!(initial.verify_repeat(&changed).is_err());
        assert!(Branch::Shift.apply(&mut sim, &robot, 1).is_err());
        sim.step_exact(1).unwrap();
        Branch::Shift.apply(&mut sim, &robot, 1).unwrap();
        assert!(Branch::Shift.apply(&mut sim, &robot, 2).is_err());
        assert!(Branch::Fixed.apply(&mut sim, &robot, 1).is_err());
        assert!(Branch::Tracked.apply(&mut sim, &robot, 2).is_err());
        assert!(Branch::Tracked.apply(&mut sim, &robot, 0).is_err());
        assert!(Branch::Shift.apply(&mut sim, &robot, usize::MAX).is_err());
        let mut missing = robot;
        missing.id = u64::MAX;
        assert!(Branch::Shift.apply(&mut sim, &missing, 1).is_err());
        let out = tempfile::tempdir().unwrap();
        assert!(simulate(out.path(), 127, 1, Branch::Shift, Some(&changed)).is_err());
        assert!(!out.path().join("shift/replay/manifest.json").exists());
        assert!(simulate(out.path(), 127, 1, Branch::Shift, Some(&changed)).is_err());
    }
}
