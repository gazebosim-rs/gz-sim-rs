// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent free-flight and frictionless impact reference for the missed-catch course.
use clap::Parser;
use glam::{DQuat, DVec3};
use serde::Deserialize;
use serde_json::{Value, json};
use std::{error::Error, fs, path::PathBuf};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Parser)]
struct Args {
    /// SDF used for the dynamic parcel and static receiver.
    world: PathBuf,
    /// Committed, airborne parcel state immediately before first impact.
    incoming: PathBuf,
}

#[derive(Deserialize)]
struct Incoming {
    time_s: f64,
    link_origin_m: [f64; 3],
    com_m: [f64; 3],
    orientation_xyzw: [f64; 4],
    velocity_m_s: [f64; 3],
    omega_rad_s: [f64; 3],
}
#[derive(Clone, Copy)]
struct Cuboid {
    center: DVec3,
    q: DQuat,
    half: DVec3,
}
impl Cuboid {
    fn axes(self) -> [DVec3; 3] {
        [self.q * DVec3::X, self.q * DVec3::Y, self.q * DVec3::Z]
    }
    fn corner(self, mask: usize) -> DVec3 {
        let sign = |bit: usize| if mask & (1 << bit) == 0 { -1. } else { 1. };
        self.center + self.q * (self.half * DVec3::new(sign(0), sign(1), sign(2)))
    }
    fn radius(self, direction: DVec3) -> f64 {
        self.half.dot((self.q.conjugate() * direction).abs())
    }
    /// Maximum interval separation over the 15 separating axes of two boxes.
    fn separation(self, other: Self) -> (f64, DVec3) {
        let a = self.axes();
        let b = other.axes();
        let mut best = (f64::NEG_INFINITY, DVec3::ZERO);
        let delta = self.center - other.center;
        for n in a
            .into_iter()
            .chain(b)
            .chain(a.into_iter().flat_map(|x| b.map(|y| x.cross(y))))
        {
            if n.length_squared() < 1e-24 {
                continue;
            }
            let unit = n.normalize();
            let side = unit.dot(delta);
            let gap = side.abs() - self.radius(unit) - other.radius(unit);
            if gap > best.0 {
                best = (gap, if side < 0. { -unit } else { unit });
            }
        }
        best
    }
    /// Clip one box's edges against the other's six planes. Both endpoints of
    /// each surviving segment are physical witnesses in the intersection.
    fn clip_edges(self, other: Self, out: &mut Vec<DVec3>) {
        for mask in 0..8 {
            let start = self.corner(mask);
            let p = other.q.conjugate() * (start - other.center);
            for bit in [1, 2, 4] {
                if mask & bit != 0 {
                    continue;
                }
                let edge = self.corner(mask | bit) - start;
                let dir = other.q.conjugate() * edge;
                let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
                for i in 0..3 {
                    let h = other.half[i] + 5e-16;
                    if dir[i].abs() < 1e-15 {
                        if p[i].abs() > h {
                            lo = 2.;
                            break;
                        }
                    } else {
                        let a = (-h - p[i]) / dir[i];
                        let b = (h - p[i]) / dir[i];
                        lo = lo.max(a.min(b));
                        hi = hi.min(a.max(b));
                    }
                }
                if lo <= hi {
                    out.extend([start + lo * edge, start + hi * edge]);
                }
            }
        }
    }
}

struct Fixture {
    mass: f64,
    inertia: DVec3,
    offset: DVec3,
    parcel: Cuboid,
    deck: Cuboid,
    gravity: DVec3,
}
fn fixture(xml: &str) -> Result<Fixture> {
    let sdf = sdformat::load_str(xml, "impact.sdf", &sdformat::NoResources)?;
    let world = sdf.worlds.first().ok_or("missing world")?;
    let body = |name: &str, fixed: bool| -> Result<_> {
        let model = world
            .models
            .iter()
            .find(|m| m.name == name && m.is_static == fixed)
            .ok_or("missing dynamic parcel or static receiver")?;
        let [link] = model.links.as_slice() else {
            return Err("expected one link per measured body".into());
        };
        let [collision] = link.collisions.as_slice() else {
            return Err("expected one collision per measured body".into());
        };
        let sdformat::Geometry::Box { size } = collision.geometry else {
            return Err("the independent reference requires boxes".into());
        };
        let frame = if fixed {
            world.name.as_str()
        } else {
            link.scoped_name.as_str()
        };
        let pose = sdf.resolve_pose(
            &collision.pose,
            &model.scoped_name,
            &link.scoped_name,
            frame,
        )?;
        Ok((
            model,
            link,
            Cuboid {
                center: pose.translation.into(),
                q: DQuat::from_array(pose.rotation),
                half: DVec3::from(size) * 0.5,
            },
        ))
    };
    let (m, l, parcel) = body("parcel", false)?;
    let (_, _, deck) = body("receiver", true)?;
    let ip = sdf.resolve_pose(
        &l.inertial.pose,
        &m.scoped_name,
        &l.scoped_name,
        &l.scoped_name,
    )?;
    let [x, y, z, xy, xz, yz] = l.inertial.inertia;
    if ip.rotation != [0., 0., 0., 1.]
        || [xy, xz, yz] != [0.; 3]
        || x.min(y).min(z) <= 0.
        || l.inertial.mass <= 0.
    {
        return Err("reference requires positive mass and diagonal link-frame inertia".into());
    }
    Ok(Fixture {
        mass: l.inertial.mass,
        inertia: DVec3::new(x, y, z),
        offset: ip.translation.into(),
        parcel,
        deck,
        gravity: world.gravity.into(),
    })
}

struct Flight<'a> {
    fixture: &'a Fixture,
    com: DVec3,
    v: DVec3,
    orientation: DQuat,
    angular_momentum: DVec3,
}
impl<'a> Flight<'a> {
    fn new(f: &'a Fixture, s: &Incoming) -> Result<Self> {
        let orientation = DQuat::from_array(s.orientation_xyzw);
        let com = DVec3::from(s.com_m);
        let v = DVec3::from(s.velocity_m_s);
        let w = DVec3::from(s.omega_rad_s);
        if !orientation.is_finite()
            || (orientation.length_squared() - 1.).abs() > 1e-10
            || !com.is_finite()
            || !v.is_finite()
            || !w.is_finite()
            || !s.time_s.is_finite()
        {
            return Err("invalid incoming rigid body state".into());
        }
        let reconstructed = DVec3::from(s.link_origin_m) + orientation * f.offset;
        if !reconstructed.is_finite() || reconstructed.distance(com) > 1e-9 {
            return Err("checkpoint link origin and SDF center of mass disagree".into());
        }
        Ok(Self {
            fixture: f,
            com,
            v,
            orientation,
            angular_momentum: orientation * (f.inertia * (orientation.conjugate() * w)),
        })
    }
    fn inverse_inertia(&self, q: DQuat, v: DVec3) -> DVec3 {
        q * ((q.conjugate() * v) / self.fixture.inertia)
    }
    fn rotation_after(&self, q: DQuat, h: f64) -> DQuat {
        let omega = |a| self.inverse_inertia(a, self.angular_momentum);
        let mid = DQuat::from_scaled_axis(omega(q) * (0.5 * h)) * q;
        (DQuat::from_scaled_axis(omega(mid) * h) * q).normalize()
    }
    fn com_at(&self, t: f64) -> DVec3 {
        self.com + self.v * t + self.fixture.gravity * (0.5 * t * t)
    }
    fn shape(&self, t: f64, q: DQuat) -> Cuboid {
        let b = self.fixture.parcel;
        Cuboid {
            center: self.com_at(t) + q * (b.center - self.fixture.offset),
            q: q * b.q,
            half: b.half,
        }
    }
    fn hit(&self, step: f64) -> Result<(f64, DQuat)> {
        let mut q = self.orientation;
        let mut t = 0.;
        let gap = |t, q| self.shape(t, q).separation(self.fixture.deck).0;
        if gap(t, q) <= 0. {
            return Err("checkpoint is already touching or penetrating".into());
        }
        while t < 0.01 {
            let next = self.rotation_after(q, step);
            if gap(t + step, next) <= 0. {
                let (mut lo, mut hi) = (0., step);
                for _ in 0..34 {
                    let mid = (lo + hi) * 0.5;
                    if gap(t + mid, self.rotation_after(q, mid)) > 0. {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                return Ok((t + hi, self.rotation_after(q, hi)));
            }
            q = next;
            t += step;
        }
        Err("no receiver collision found within 10 ms of the checkpoint".into())
    }
}
/// For a fully sticking edge, only rotation around its fixed line survives.
/// Conserve angular momentum about that line to obtain the post-impact twist.
fn sticking_edge(flight: &Flight, t: f64, q: DQuat, n: DVec3, a: DVec3, b: DVec3) -> Value {
    let axis = (b - a).normalize();
    let com = flight.com_at(t);
    let arm = com - a;
    let m = flight.fixture.mass;
    let inertia = |v| q * (flight.fixture.inertia * (q.conjugate() * v));
    let v = flight.v + flight.fixture.gravity * t;
    let moment = flight.angular_momentum + arm.cross(m * v);
    let axis_inertia = axis.dot(inertia(axis)) + m * arm.cross(axis).length_squared();
    let spin = axis * (axis.dot(moment) / axis_inertia);
    let linear = spin.cross(arm);
    let impulse = m * (linear - v);
    let torque = inertia(spin) - flight.angular_momentum;
    // Split impulse along the edge equally. The perpendicular components at
    // each endpoint are fixed by the angular impulse about point A.
    let at_b =
        axis * (0.5 * axis.dot(impulse)) - axis.cross(torque + arm.cross(impulse)) / a.distance(b);
    let impulses = [impulse - at_b, at_b];
    let needed = impulses.map(|j| {
        let load = n.dot(j);
        (load > 0.).then(|| (j - n * load).length() / load)
    });
    json!({"total_impulse_ns":impulse.to_array(),"normal_impulse_ns":impulse.dot(n),
        "angular_impulse_nms":torque.to_array(),"post_velocity_m_s":linear.to_array(),"post_spin_rad_s":spin.to_array(),
        "endpoint_impulses_ns":impulses.map(|j| j.to_array()),"sufficient_friction_for_split":needed[0].zip(needed[1]).map(|(a,b)|a.max(b))})
}
/// Frictionless, zero-restitution reference for a nearly simultaneous straight
/// edge. Solve the two normal velocity constraints using the full angular
/// response. Limit the admitted transverse width to one part in a thousand.
fn edge_impact(
    flight: &Flight,
    t: f64,
    q: DQuat,
    normal: DVec3,
    mut parcel: Cuboid,
) -> Option<Value> {
    const SKIN: f64 = 1e-9;
    parcel.center -= normal * SKIN;
    let mut pts = Vec::new();
    parcel.clip_edges(flight.fixture.deck, &mut pts);
    flight.fixture.deck.clip_edges(parcel, &mut pts);
    let (a, b, length) = pts
        .iter()
        .flat_map(|a| pts.iter().map(move |b| (*a, *b, a.distance(*b))))
        .max_by(|a, b| a.2.total_cmp(&b.2))?;
    if length < 1e-5 {
        return None;
    }
    let direction = (b - a) / length;
    let width = pts
        .iter()
        .map(|&p| direction.cross(p - a).length())
        .fold(0., f64::max);
    if width > length * 0.001 {
        return None;
    }
    let com = flight.com_at(t);
    let w = flight.inverse_inertia(q, flight.angular_momentum);
    let v = flight.v + flight.fixture.gravity * t;
    let r = [a - com, b - com];
    let tau = r.map(|r| r.cross(normal));
    let k = |i: usize, j: usize| {
        1. / flight.fixture.mass + tau[i].dot(flight.inverse_inertia(q, tau[j]))
    };
    let [u0, u1] = r.map(|r| -(v + w.cross(r)).dot(normal));
    let (k00, k01, k11) = (k(0, 0), k(0, 1), k(1, 1));
    let det = k00 * k11 - k01 * k01;
    let j0 = (k11 * u0 - k01 * u1) / det;
    let j1 = (k00 * u1 - k01 * u0) / det;
    if !(j0 >= 0. && j1 >= 0.) {
        return None;
    }
    Some(
        json!({"proximity_m":SKIN,"endpoints_m":[a.to_array(),b.to_array()],
        "width_m":width,"span_m":length,"endpoint_impulses_ns":[j0,j1],
        "frictionless_total_normal_impulse_ns":j0+j1,"frictionless_angular_impulse_nms":(j0*tau[0]+j1*tau[1]).to_array(),
        "fully_sticking":sticking_edge(flight,t,q,normal,a,b)}),
    )
}
fn evaluate(f: &Fixture, s: &Incoming) -> Result<Value> {
    let flight = Flight::new(f, s)?;
    let (t0, _) = flight.hit(4e-6)?;
    let (t, q) = flight.hit(1e-6)?;
    if (t0 - t).abs() > 1e-9 {
        return Err("first-touch time changed by over 1 ns with substepping".into());
    }
    let parcel = flight.shape(t, q);
    let (_, n) = parcel.separation(f.deck);
    let mut points = Vec::new();
    parcel.clip_edges(f.deck, &mut points);
    f.deck.clip_edges(parcel, &mut points);
    if points.is_empty() {
        return Err("no intersection witness at first touch".into());
    }
    let point = points.iter().copied().sum::<DVec3>() / points.len() as f64;
    let spread = points.iter().map(|&p| p.distance(point)).fold(0., f64::max);
    let arm = point - flight.com_at(t);
    let omega = flight.inverse_inertia(q, flight.angular_momentum);
    let v = flight.v + f.gravity * t;
    let vn = (v + omega.cross(arm)).dot(n);
    let torque_per_impulse = arm.cross(n);
    let inverse_mass =
        1. / f.mass + torque_per_impulse.dot(flight.inverse_inertia(q, torque_per_impulse));
    // An inelastic impulse at this *single*, frictionless witness sets normal speed to zero.
    // A line/face has a manifold of witnesses and lacks this unique one-point prediction.
    let impulse = (spread < 1e-6 && vn < 0.).then(|| -vn / inverse_mass);
    Ok(
        json!({"incoming_s":s.time_s,"free_flight_s":t,"geometric_first_touch_s":s.time_s+t,
        "refinement_time_difference_s":(t0-t).abs(),"center_of_mass_m":flight.com_at(t).to_array(),
        "contact_center_m":point.to_array(),"witness_radius_m":spread,"normal_into_parcel":n.to_array(),
        "incoming_normal_speed_m_s":vn,"frictionless_single_point_impulse_ns":impulse,
        "near_edge":edge_impact(&flight,t,q,n,parcel),
        "predicted_angular_impulse_nms":impulse.map(|j|(j*torque_per_impulse).to_array())}),
    )
}
fn main() -> Result<()> {
    let args = Args::parse();
    let f = fixture(&fs::read_to_string(args.world)?)?;
    let s = serde_json::from_slice(&fs::read(args.incoming)?)?;
    println!("{}", serde_json::to_string_pretty(&evaluate(&f, &s)?)?);
    Ok(())
}

#[cfg(test)]
#[path = "parcel_first_touch/tests.rs"]
mod tests;
