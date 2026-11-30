// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_scene::{BodyHandle, DiffDriveSample, Name};

#[derive(Clone, Copy, Default, Serialize, Debug, PartialEq)]
pub(super) struct Wheel {
    pub normal_ns: f64,
    pub slip_m_s: f64,
    pub exit_load_ns: f64,
}

#[derive(Clone, Default, Serialize, Debug, PartialEq)]
pub(super) struct Sample {
    pub ms: u64,
    pub axle_m: [f64; 2],
    pub yaw_rad: f64,
    pub forward_m_s: f64,
    pub speed_m_s: f64,
    pub wheels: [Wheel; 2],
    pub encoder_ms: u64,
    pub encoder_pose: [f64; 3],
    pub command: [f64; 2],
}

pub(super) struct Rig {
    pub id: u64,
    model: bevy_ecs::entity::Entity,
    chassis: BodyId,
    wheels: [BodyId; 2],
    tiles: [BodyId; 4],
}

impl Rig {
    pub fn bind(sim: &Simulation) -> Result<Self> {
        let entity = |name: &str| {
            sim.world()
                .iter_entities()
                .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
                .ok_or_else(|| format!("missing {name}"))
        };
        let body = |n: &str| -> Result<BodyId> {
            Ok(entity(n)?
                .get::<BodyHandle>()
                .ok_or("missing rigid link")?
                .id())
        };
        let model = entity("default::vehicle")?;
        let [a, b, c, d] = course::TILES.map(|name| body(&format!("default::{name}::surface")));
        Ok(Self {
            id: model
                .get::<EntityId>()
                .ok_or("missing model identity")?
                .get(),
            model: model.id(),
            chassis: body("default::vehicle::chassis")?,
            wheels: [
                body("default::vehicle::left_wheel")?,
                body("default::vehicle::right_wheel")?,
            ],
            tiles: [a?, b?, c?, d?],
        })
    }

    pub fn observe(&self, sim: &Simulation, ms: u64) -> Result<Sample> {
        let be = sim.world().resource::<PhysicsBackend>();
        let native = be
            .downcast_ref::<MultiFidelityBackend>()
            .ok_or("missing local rigid physics")?;
        let state = |id| be.state(id).ok_or("missing bound body");
        let chassis = state(self.chassis)?;
        let states = [state(self.wheels[0])?, state(self.wheels[1])?];
        let center = (DVec3::from(states[0].position) + DVec3::from(states[1].position)) * 0.5;
        let velocity = (DVec3::from(states[0].velocity) + DVec3::from(states[1].velocity)) * 0.5;
        let forward = DQuat::from_array(chassis.orientation) * DVec3::X;
        let mut s = Sample {
            ms,
            axle_m: center.truncate().to_array(),
            yaw_rad: forward.y.atan2(forward.x),
            forward_m_s: forward
                .truncate()
                .normalize_or_zero()
                .dot(velocity.truncate()),
            speed_m_s: velocity.truncate().length(),
            ..Default::default()
        };
        if let Some(odom) = sim.world().get::<DiffDriveSample>(self.model) {
            s.encoder_ms = odom.time.as_millis() as u64;
            s.encoder_pose = odom.pose;
        }
        for patch in native.rigid_contact_patches() {
            let (wheel, tile, sign) = if self.wheels.contains(&patch.a) {
                (patch.a, patch.b, 1.)
            } else {
                (patch.b, patch.a, -1.)
            };
            let Some(i) = self.wheels.iter().position(|&w| w == wheel) else {
                continue;
            };
            let Some(j) = self.tiles.iter().position(|&t| t == tile) else {
                continue;
            };
            let normal = DVec3::from(patch.normal_on_a) * sign;
            for pt in patch.points {
                let impulse = (normal.z * pt.normal_impulse).max(0.);
                let lever = if sign > 0. { pt.lever_a } else { pt.lever_b };
                let v = DVec3::from(states[i].velocity)
                    + DVec3::from(states[i].angular_velocity).cross(DVec3::from(lever));
                let tangent = v - normal * v.dot(normal);
                s.wheels[i].normal_ns += impulse;
                s.wheels[i].slip_m_s += tangent.length() * impulse;
                if j >= 2 {
                    s.wheels[i].exit_load_ns += impulse;
                }
            }
        }
        for w in &mut s.wheels {
            if w.normal_ns > 0. {
                w.slip_m_s /= w.normal_ns;
            }
        }
        Ok(s)
    }
}

pub(super) fn combine(first: &Sample, last: &mut Sample) {
    for (a, b) in first.wheels.iter().zip(&mut last.wheels) {
        let total = a.normal_ns + b.normal_ns;
        if total > 0. {
            b.slip_m_s = (a.normal_ns * a.slip_m_s + b.normal_ns * b.slip_m_s) / total;
        }
        b.normal_ns = total;
        b.exit_load_ns += a.exit_load_ns;
    }
}
