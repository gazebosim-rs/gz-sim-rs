// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use glam::DQuat;
use sha2::{Digest, Sha256};

pub(super) struct Robot {
    pub id: u64,
    links: Vec<BodyId>,
    pelvis: BodyId,
    chest: BodyId,
    pub(super) grounds: Vec<BodyId>,
    pub(super) feet: [BodyId; 2],
    limits: Vec<[f64; 2]>,
    mass_kg: f64,
}

#[derive(Clone, Debug, Default, Serialize, PartialEq)]
pub(super) struct Sample {
    pub tick: usize,
    pub time_ns: u64,
    pub landing_substeps: u32,
    pub com_m: [f64; 3],
    pub velocity_m_s: [f64; 3],
    pub pelvis_m: [f64; 3],
    pub tilt_rad: f64,
    pub foot_centers_m: [[f64; 3]; 2],
    pub foot_roll_rate_rad_s: [f64; 2],
    pub floor_impulse_ns: [f64; 2],
    pub loaded: [bool; 2],
    pub toe_clearance_m: [f64; 2],
    pub heel_clearance_m: [f64; 2],
    pub sole_clearance_m: [f64; 2],
    pub peak_effort_nm: f64,
    #[serde(skip)]
    pub mass_kg: f64,
    #[serde(skip)]
    pub(super) digest: [u8; 32],
}

impl Sample {
    pub fn verify_repeat(&self, other: &Self) -> Result<()> {
        if self != other {
            return Err(format!("reset changed robot state at tick {}", self.tick).into());
        }
        Ok(())
    }
}

// Lowest point on each transverse edge of the 255 x 116 x 100 mm foot box.
fn clearance(z: f64, q: DQuat, x: f64) -> f64 {
    let along = q * DVec3::new(x, 0., -0.050);
    z + along.z - 0.058 * (q * DVec3::Y).z.abs()
}

impl Robot {
    pub fn bind_on(sim: &mut Simulation, extra: &[BodyId]) -> Result<Self> {
        let world = sim.world_mut();
        let mut query = world.query::<(&Name, &EntityId, Option<&BodyHandle>)>();
        let mut named = |s: &str| {
            query
                .iter(world)
                .find(|(n, _, _)| n.0 == s)
                .map(|(_, id, b)| (id.get(), b.map(BodyHandle::id)))
                .ok_or_else(|| format!("missing {s}"))
        };
        let id = named("default::humanoid")?.0;
        let mut body = |s| -> Result<BodyId> { Ok(named(s)?.1.ok_or("missing physical body")?) };
        let pelvis = body("default::humanoid::pelvis")?;
        let chest = body("default::humanoid::chest")?;
        let feet = [
            body("default::humanoid::left_foot")?,
            body("default::humanoid::right_foot")?,
        ];
        let floor = body("default::floor::ground")?;
        set_model_fidelity(sim, id, ArticulationTier::Dynamic)?;
        let grounds = std::iter::once(floor)
            .chain(extra.iter().copied())
            .collect();
        let world = sim.world();
        let ctl = world
            .resource::<JointPostures>()
            .get(id)
            .ok_or("missing posture controller")?;
        let law = ctl.law();
        let links = law
            .link_order
            .into_iter()
            .map(|id| {
                gz_sim_core::entity_by_id(world, id)
                    .and_then(|e| world.get::<BodyHandle>(e))
                    .map(BodyHandle::id)
                    .ok_or("missing robot link")
            })
            .collect::<std::result::Result<Vec<_>, _>>()?;
        let limits = law
            .axes
            .into_iter()
            .map(|axis| axis.limits)
            .collect::<Vec<_>>();
        if links.len() != 31 || limits.len() != 30 {
            return Err("expected 31 physical links and 30 actuators".into());
        }
        Ok(Self {
            id,
            links,
            pelvis,
            chest,
            feet,
            grounds,
            limits,
            mass_kg: ctl.mass(),
        })
    }

    pub fn sample(&self, sim: &Simulation, tick: usize) -> Result<Sample> {
        if sim.elapsed() != Duration::from_millis(tick as u64)
            || model_fidelity(sim, self.id)? != ArticulationTier::Dynamic
        {
            return Err("lost the dynamic owner or 1 ms clock".into());
        }
        let be = sim.world().resource::<PhysicsBackend>();
        let native = be
            .downcast_ref::<MultiFidelityBackend>()
            .ok_or("missing local physics")?;
        let ctl = sim
            .world()
            .resource::<JointPostures>()
            .get(self.id)
            .ok_or("missing controller")?;
        let state = |id| be.state(id).ok_or("missing body state");
        let (com, velocity) = ctl.center_of_mass(be)?;
        let chest = DQuat::from_array(state(self.chest)?.orientation);
        let mut s = Sample {
            tick,
            time_ns: sim.elapsed().as_nanos() as u64,
            landing_substeps: native.last_landing_substeps(),
            mass_kg: self.mass_kg,
            com_m: com.to_array(),
            velocity_m_s: velocity.to_array(),
            pelvis_m: state(self.pelvis)?.position,
            tilt_rad: (chest * DVec3::Z).z.clamp(-1., 1.).acos(),
            ..Default::default()
        };
        // Compare every link pose and twist, joint state and command on reset,
        // including the 49 intervals between each pair of exported frames.
        let mut digest = Sha256::new();
        for &link in &self.links {
            let b = state(link)?;
            for v in b
                .position
                .into_iter()
                .chain(b.orientation)
                .chain(b.velocity)
                .chain(b.angular_velocity)
            {
                if !v.is_finite() {
                    return Err("nonfinite link state".into());
                }
                digest.update(v.to_le_bytes());
            }
            // Public reaction integrates all internal contact solves, even on release.
            // Preserve the sign of a zero impulse for single-deck traces.
            let mut load = -0.0;
            for &ground in &self.grounds {
                let reaction = native
                    .normal_reaction_on(link, ground)?
                    .ok_or("unavailable support impulse")?;
                if !self.feet.contains(&link) && reaction.magnitude > 0. {
                    return Err(format!("non-foot ground reaction at tick {tick}").into());
                }
                load += reaction.impulse[2];
            }
            if let Some(i) = self.feet.iter().position(|f| *f == link) {
                let q = DQuat::from_array(b.orientation);
                s.foot_roll_rate_rad_s[i] = (q.conjugate() * DVec3::from(b.angular_velocity)).x;
                s.foot_centers_m[i] = b.position;
                s.floor_impulse_ns[i] = load;
                s.loaded[i] = load > LOADED_NS;
                s.toe_clearance_m[i] = clearance(b.position[2], q, 0.1275);
                s.heel_clearance_m[i] = clearance(b.position[2], q, -0.1275);
                s.sole_clearance_m[i] = s.toe_clearance_m[i].min(s.heel_clearance_m[i]);
            }
        }
        let cmds = ctl.last_commands();
        if tick > 0 && cmds.len() != self.limits.len() {
            return Err("missing joint efforts".into());
        }
        for ((a, [lo, hi]), cmd) in ctl.axes().iter().zip(&self.limits).zip(cmds) {
            let q = be.joint_state(a.joint).ok_or("missing joint state")?;
            if cmd.joint != a.joint
                || !(lo - 0.001..=hi + 0.001).contains(&q.position)
                || !q.velocity.is_finite()
                || !cmd.target_rad.is_finite()
                || !cmd.effort_nm.is_finite()
                || cmd.effort_nm.abs() > a.max_effort
            {
                return Err(format!("invalid joint motion or effort at tick {tick}").into());
            }
            for v in [q.position, q.velocity, cmd.target_rad, cmd.effort_nm] {
                digest.update(v.to_le_bytes());
            }
            s.peak_effort_nm = s.peak_effort_nm.max(cmd.effort_nm.abs());
        }
        s.digest = digest.finalize().into();
        Ok(s)
    }
}
