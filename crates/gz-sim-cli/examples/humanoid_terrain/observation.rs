// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
pub(super) struct Robot {
    links: Vec<BodyId>,
    pub(super) id: u64,
    floor: BodyId,
    sill: Option<BodyId>,
    pelvis: BodyId,
    chest: BodyId,
    pub(super) feet: [BodyId; 2],
    axes: Vec<(JointId, [f64; 2])>,
}
impl Robot {
    pub(super) fn bind(sim: &Simulation, raised: bool) -> Result<Self> {
        let named = |s: &str| {
            sim.world()
                .iter_entities()
                .find(|e| e.get::<Name>().is_some_and(|n| n.0 == s))
                .ok_or_else(|| format!("missing {s}"))
        };
        let body = |s: &str| -> Result<BodyId> {
            Ok(named(s)?
                .get::<BodyHandle>()
                .ok_or("missing physical link")?
                .id())
        };
        let model = named("default::humanoid")?;
        let id = model
            .get::<EntityId>()
            .ok_or("missing model identity")?
            .get();
        let ctl = sim
            .world()
            .resource::<JointPostures>()
            .get(id)
            .ok_or("missing posture controller")?;
        let axes = ctl
            .axes()
            .iter()
            .zip(ctl.law().axes)
            .map(|(a, b)| (a.joint, b.limits))
            .collect::<Vec<_>>();
        if axes.len() != 30 {
            return Err("expected thirty actuated joints".into());
        }
        Ok(Self {
            links: ctl
                .law()
                .link_order
                .iter()
                .map(|id| {
                    let e = gz_sim_core::entity_by_id(sim.world(), *id).ok_or("missing link")?;
                    Ok::<_, Box<dyn Error>>(
                        sim.world()
                            .get::<BodyHandle>(e)
                            .ok_or("missing physical body")?
                            .id(),
                    )
                })
                .collect::<Result<Vec<_>>>()?,
            id,
            floor: body("default::floor::ground")?,
            sill: raised.then(|| body("default::sill::top")).transpose()?,
            pelvis: body("default::humanoid::pelvis")?,
            chest: body("default::humanoid::chest")?,
            feet: [
                body("default::humanoid::left_foot")?,
                body("default::humanoid::right_foot")?,
            ],
            axes,
        })
    }
    pub(super) fn pressure_sensor(
        &self,
        record_points: bool,
        for_policy: bool,
    ) -> pressure::FootPressure {
        pressure::FootPressure::new(self.feet, self.floor, self.sill, record_points, for_policy)
    }

    pub(super) fn observe(&self, sim: &Simulation, tick: u64, refined: bool) -> Result<Sample> {
        let be = sim.world().resource::<PhysicsBackend>();
        let native = be
            .downcast_ref::<MultiFidelityBackend>()
            .ok_or("missing local physics")?;
        let state = |id| be.state(id).ok_or("missing live body");
        let ctl = sim
            .world()
            .resource::<JointPostures>()
            .get(self.id)
            .ok_or("lost controller")?;
        let (com, vel) = ctl.center_of_mass(be)?;
        let feet = [state(self.feet[0])?, state(self.feet[1])?];
        let mut s = Sample {
            tick,
            com_m: com.to_array(),
            velocity_m_s: vel.to_array(),
            pelvis_height_m: state(self.pelvis)?.position[2],
            tilt_rad: (DQuat::from_array(state(self.chest)?.orientation) * DVec3::Z)
                .z
                .clamp(-1., 1.)
                .acos(),
            foot_centers_m: feet.map(|f| f.position),
            foot_orientations_xyzw: feet.map(|f| f.orientation),
            rear_sole_x_m: feet.map(|f| {
                let q = DQuat::from_array(f.orientation);
                let mut lo = f64::INFINITY;
                for x in [-SOLE_HALF[0], SOLE_HALF[0]] {
                    for y in [-SOLE_HALF[1], SOLE_HALF[1]] {
                        lo = lo.min(f.position[0] + (q * DVec3::new(x, y, -SOLE_HALF[2])).x);
                    }
                }
                lo
            }),
            ..Default::default()
        };
        for &(id, [lo, hi]) in &self.axes {
            let q = be.joint_state(id).ok_or("missing joint sample")?.position;
            s.max_joint_limit_excursion_rad =
                s.max_joint_limit_excursion_rad.max((q - hi).max(lo - q));
        }
        // Each impulse acts on the robot. Native ground and finite-pair point
        // levers are expressed about the body's center of mass in world axes.
        let mut weighted_speed = [0.; 2];
        let mut sample_point = |body, up: f64, lever: [f64; 3], elevated: bool| {
            let up = up.max(0.);
            if let Some(i) = self.feet.iter().position(|&id| id == body) {
                let f = feet[i];
                let point_velocity = DVec3::from(f.velocity)
                    + DVec3::from(f.angular_velocity).cross(DVec3::from(lever));
                weighted_speed[i] += up * point_velocity.truncate().length();
                if elevated {
                    s.sill_impulse_ns[i] += up
                } else {
                    s.floor_impulse_ns[i] += up
                }
            } else {
                s.other_support_impulse_ns += up;
            }
        };
        for patch in native.rigid_contact_patches() {
            let support = |body| body == self.floor || Some(body) == self.sill;
            let (robot, fixed, side_a) = if support(patch.b) {
                (patch.a, patch.b, true)
            } else if support(patch.a) {
                (patch.b, patch.a, false)
            } else {
                continue;
            };
            if !self.links.contains(&robot) {
                continue;
            }
            let normal = if side_a {
                patch.normal_on_a[2]
            } else {
                -patch.normal_on_a[2]
            };
            for pt in patch.points {
                sample_point(
                    robot,
                    normal * pt.normal_impulse,
                    if side_a { pt.lever_a } else { pt.lever_b },
                    Some(fixed) == self.sill,
                );
            }
        }
        for (i, v) in weighted_speed.into_iter().enumerate() {
            let impulse = s.floor_impulse_ns[i] + s.sill_impulse_ns[i];
            if impulse > 0.001 {
                s.slip_speed_m_s[i] = v / impulse;
            }
        }
        // The point geometry is the final native cut. Public normal reactions sum
        // every native slice, including an earlier contact which has since released.
        if refined {
            s.other_support_impulse_ns = 0.;
            for &link in &self.links {
                for support in [Some(self.floor), self.sill].into_iter().flatten() {
                    let up = native
                        .normal_reaction_on(link, support)?
                        .map_or(0., |r| r.impulse[2].max(0.));
                    if let Some(i) = self.feet.iter().position(|&f| f == link) {
                        if support == self.floor {
                            s.floor_impulse_ns[i] = up;
                        } else {
                            s.sill_impulse_ns[i] = up;
                        }
                    } else {
                        s.other_support_impulse_ns += up;
                    }
                }
            }
        }
        Ok(s)
    }
}

#[derive(Default, Serialize, PartialEq, Debug)]
pub(super) struct Sample {
    pub(super) tick: u64,
    pub(super) com_m: [f64; 3],
    pub(super) velocity_m_s: [f64; 3],
    pub(super) pelvis_height_m: f64,
    pub(super) tilt_rad: f64,
    pub(super) foot_centers_m: [[f64; 3]; 2],
    #[serde(skip)]
    pub(super) foot_orientations_xyzw: [[f64; 4]; 2],
    pub(super) rear_sole_x_m: [f64; 2],
    pub(super) floor_impulse_ns: [f64; 2],
    pub(super) sill_impulse_ns: [f64; 2],
    pub(super) slip_speed_m_s: [f64; 2],
    pub(super) max_joint_limit_excursion_rad: f64,
    pub(super) other_support_impulse_ns: f64,
}

impl Sample {
    pub(super) fn fallen(&self) -> bool {
        self.pelvis_height_m < 0.62 || self.tilt_rad > 0.6 || self.other_support_impulse_ns > 0.001
    }
}
