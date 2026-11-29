// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Repeat the full fine approach, then branch at a verified unloaded public boundary.
use super::*;
use bevy_ecs::prelude::{Res, ResMut, Resource};
use glam::{DQuat, DVec3};
use gz_physics::{BodyId, BodyState, PhysicsBackend};
use gz_physics_multifidelity::{ContactSubstep, MultiFidelityBackend};
use gz_sim_core::{Phase as Schedule, Simulation, UpdateInfo};
use gz_sim_scene::{BodyHandle, Name};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};

#[path = "mirror.rs"]
pub(crate) mod mirror;

pub(super) const CUT: u32 = 2625;
const MASS: f64 = 0.20;
const WINDOW_NS: u64 = 10_000_000;
const INERTIA: DVec3 = DVec3::new(0.00001626666666666667, 0.00002055, 0.00001761666666666667);
const LEVER: DVec3 = DVec3::new(0.0045, 0., 0.);

#[derive(Clone, Copy, Debug, Serialize, PartialEq)]
pub(super) struct Motion {
    time_s: f64,
    link_origin_m: [f64; 3],
    com_m: [f64; 3],
    orientation_xyzw: [f64; 4],
    velocity_m_s: [f64; 3],
    omega_rad_s: [f64; 3],
}
impl Motion {
    fn new(ns: u64, b: BodyState) -> Self {
        Self {
            time_s: ns as f64 * 1e-9,
            link_origin_m: b.position,
            com_m: (DVec3::from(b.position) + DQuat::from_array(b.orientation) * LEVER).into(),
            orientation_xyzw: b.orientation,
            velocity_m_s: b.velocity,
            omega_rad_s: b.angular_velocity,
        }
    }
    fn spin(self) -> DVec3 {
        let rotation = DQuat::from_array(self.orientation_xyzw);
        rotation * (INERTIA * (rotation.conjugate() * DVec3::from(self.omega_rad_s)))
    }
}
#[derive(Clone, Serialize)]
struct Point {
    lever_m: [f64; 3],
    support_anchor_m: [f64; 3],
    normal_on_parcel: [f64; 3],
    normal_ns: f64,
    tangent_on_parcel_ns: Option<[f64; 3]>,
}
#[derive(Clone, Serialize)]
struct Impact {
    end_time_ns: u64,
    pre_state: Motion,
    post_state: Motion,
    points: Vec<Point>,
}
#[derive(Default)]
struct Loads {
    stand_normal_ns: DVec3,
    stand_normal_angular_nms: DVec3,
    tray_normal_ns: DVec3,
}
#[derive(Resource)]
struct Probe {
    parcel: BodyId,
    stand: BodyId,
    tray: BodyId,
    steps: u32,
    first: Option<Impact>,
    loads: Loads,
    early_pgs: Option<usize>,
    trace: Option<Vec<mirror::Native>>,
    tray_start_ns: Option<u64>,
}

impl Probe {
    fn in_window(&self, start_ns: u64) -> bool {
        self.first
            .as_ref()
            .is_none_or(|hit| start_ns < hit.end_time_ns + WINDOW_NS)
    }

    fn accumulate_patch(
        &mut self,
        patch: &gz_physics_multifidelity::RigidContactPatch,
        stand_points: &mut Vec<Point>,
        tray_points: &mut Vec<Point>,
        trace_stand: bool,
    ) {
        let (other, on_a) = if patch.a == self.parcel {
            (patch.b, true)
        } else if patch.b == self.parcel {
            (patch.a, false)
        } else {
            return;
        };
        let sign = if on_a { 1. } else { -1. };
        let normal = DVec3::from(patch.normal_on_a) * sign;
        for p in &patch.points {
            let (lever, support_anchor) = if on_a {
                (p.lever_a, p.lever_b)
            } else {
                (p.lever_b, p.lever_a)
            };
            let j = normal * p.normal_impulse;
            let points = if other == self.stand {
                self.loads.stand_normal_ns += j;
                self.loads.stand_normal_angular_nms += DVec3::from(lever).cross(j);
                if self.first.is_some() && !trace_stand {
                    continue;
                }
                &mut *stand_points
            } else if other == self.tray {
                self.loads.tray_normal_ns += j;
                if self.trace.is_none() {
                    continue;
                }
                &mut *tray_points
            } else {
                continue;
            };
            if p.normal_impulse > 0. {
                points.push(Point {
                    lever_m: lever,
                    support_anchor_m: support_anchor,
                    normal_on_parcel: normal.into(),
                    normal_ns: p.normal_impulse,
                    tangent_on_parcel_ns: p
                        .tangent_impulse_on_a
                        .map(|v| (DVec3::from(v) * sign).into()),
                });
            }
        }
    }

    fn observe(&mut self, mut before: Motion, start_ns: u64, step: ContactSubstep) -> Motion {
        let now = start_ns + step.elapsed.as_nanos() as u64;
        let after = Motion::new(now, step.state(self.parcel).unwrap());
        let trace_stand = self.trace.is_some()
            && self
                .first
                .as_ref()
                .is_none_or(|hit| now <= hit.end_time_ns + mirror::TRACE_NS);
        let mut first = Vec::new();
        let mut tray = Vec::new();
        for patch in step.contact_patches() {
            self.accumulate_patch(&patch, &mut first, &mut tray, trace_stand);
        }
        if let Some(trace) = &mut self.trace {
            if trace_stand && !first.is_empty() {
                trace.push(mirror::Native::new("stand", before, after, &first));
            }
            if !tray.is_empty() && now <= *self.tray_start_ns.get_or_insert(now) + mirror::TRACE_NS
            {
                trace.push(mirror::Native::new("tray", before, after, &tray));
            }
        }
        if self.first.is_none() && !first.is_empty() {
            // Keep the preceding native boundary beside the first loaded one.
            before.time_s = (now - step.duration.as_nanos() as u64) as f64 * 1e-9;
            self.first = Some(Impact {
                end_time_ns: now,
                pre_state: before,
                post_state: after,
                points: first,
            });
        }
        after
    }
}

fn solve(
    clock: Res<UpdateInfo>,
    mut engine: ResMut<PhysicsBackend>,
    mut tick: ResMut<rig::interval::FineTick>,
    mut probe: ResMut<Probe>,
) {
    let start = clock.start_time.as_nanos() as u64;
    let mut before = Motion::new(start, engine.state(probe.parcel).unwrap());
    let backend = engine.downcast_mut::<MultiFidelityBackend>().unwrap();
    probe.loads = Loads::default();
    // Only the first 10 ms of impact need individual patch impulses. Later
    // public samples still record the complete trajectory, stand and tray load.
    // A sphere of radius 26 mm bounds the offset parcel. Start observing the
    // tray before that sphere reaches its 225 mm top. A missed first tray
    // impulse is independently detected against the public pair receipt.
    let near_tray = probe.trace.is_some()
        && before.com_m[2] < 0.255
        && probe
            .tray_start_ns
            .is_none_or(|hit| start < hit + mirror::TRACE_NS);
    if probe.in_window(start) || near_tray {
        let early = probe
            .first
            .as_ref()
            .is_none_or(|hit| start < hit.end_time_ns + mirror::TRACE_NS);
        let iterations = gz_physics_multifidelity::ContactSolverIterations {
            temporal: 4,
            pgs: probe.early_pgs.filter(|_| early),
            relaxation: None,
        };
        tick.0 = backend
            .observe_contact_interval(clock.dt, probe.steps, iterations, |step| {
                before = probe.observe(before, start, step);
            })
            .unwrap();
    } else {
        tick.0 = backend
            .step_contact_interval(clock.dt, probe.steps, 4)
            .unwrap();
        for p in &tick.0.pairs {
            let (other, sign) = if p.a == probe.parcel {
                (p.b, 1.)
            } else if p.b == probe.parcel {
                (p.a, -1.)
            } else {
                continue;
            };
            let j = DVec3::from(p.normal_impulse_on_a) * sign;
            if other == probe.stand {
                probe.loads.stand_normal_ns += j;
            }
            if other == probe.tray {
                probe.loads.tray_normal_ns += j;
            }
        }
    }
}

#[derive(Serialize)]
pub(super) struct Report {
    steps_per_tick: u32,
    cut: Motion,
    first: Impact,
    ten_ms: Motion,
    window_normal_ns: [f64; 3],
    window_normal_angular_nms: [f64; 3],
    window_net_contact_ns: [f64; 3],
    window_net_angular_nms: [f64; 3],
    final_motion: Motion,
    first_tray_tick: Option<u32>,
    prefix_sha256: String,
}

pub(super) struct Study {
    steps: u32,
    branch: Option<(mirror::Input, u32)>,
    history: Vec<Motion>,
    digest: Sha256,
    first: Option<Impact>,
    normal: DVec3,
    moment: DVec3,
    ten_index: usize,
    first_tray_tick: Option<u32>,
    out: BufWriter<fs::File>,
    native_out: Option<BufWriter<fs::File>>,
    tray_first_wrench: Option<mirror::Native>,
}
impl Study {
    pub(super) fn new(steps: u32, dir: &Path) -> Result<Self> {
        Ok(Self {
            steps,
            branch: None,
            history: Vec::new(),
            digest: Sha256::new(),
            first: None,
            normal: DVec3::ZERO,
            moment: DVec3::ZERO,
            ten_index: 0,
            first_tray_tick: None,
            native_out: None,
            tray_first_wrench: None,
            out: BufWriter::new(fs::File::create(dir.join("impact.jsonl"))?),
        })
    }
    pub(super) fn after_tick(
        &mut self,
        sim: &mut Simulation,
        tick: u32,
        dir: &Path,
        reading: &rig::Reading,
        jaw: f64,
        lift: f64,
    ) -> Result<()> {
        if tick <= CUT {
            // Hash the measured robot/parcel state and every held input through
            // the cut. Each branch actually executes the entire donor prefix.
            let (com, velocity) = sim
                .world()
                .get_resource::<mirror::Checkpoint>()
                .and_then(|checkpoint| checkpoint.donor)
                .map(|state| (Motion::new(0, state).com_m, state.velocity))
                .unwrap_or((reading.parcel_com, reading.parcel_velocity));
            for x in com.into_iter().chain(velocity).chain(reading.jaw).chain([
                reading.pad_z,
                reading.pad_v,
                reading.receiver,
                reading.pad_gap,
                jaw,
                lift,
            ]) {
                self.digest.update(x.to_le_bytes());
            }
        }
        if tick + 1 == CUT
            && let Some((input, _)) = self.branch
        {
            mirror::install_cut(sim, input)?;
        }
        if tick < CUT {
            return Ok(());
        }
        if tick == CUT {
            if reading.receiver != 0. || reading.other_vertical != 0. || reading.jaw != [0.; 2] {
                return Err("matched cut must precede all support impulses".into());
            }
            let mut q = sim.world_mut().query::<(&Name, &BodyHandle)>();
            let mut body = |name: &str| {
                q.iter(sim.world())
                    .find(|(n, _)| n.0 == name)
                    .map(|(_, b)| b.id())
                    .ok_or_else(|| format!("missing impact body {name}"))
            };
            let p = Probe {
                parcel: body("default::parcel::body")?,
                stand: body("default::receiver::deck")?,
                tray: body("default::catch_basin::floor")?,
                steps: self.steps,
                early_pgs: self.branch.map(|(_, passes)| passes as usize),
                tray_start_ns: None,
                trace: self.branch.map(|_| Vec::new()),
                first: None,
                loads: Loads::default(),
            };
            if self.branch.is_some() {
                let engine = sim.world().resource::<PhysicsBackend>();
                let native = engine.downcast_ref::<MultiFidelityBackend>().unwrap();
                let cache = |support| -> Result<Value> {
                    let w = native.native_contact_warmstart(p.parcel, support)?;
                    Ok(
                        json!({"points":w.points, "normal_ns":w.normal_ns, "tangent_on_parcel_ns":w.tangent_on_a_ns}),
                    )
                };
                fs::write(
                    dir.join("checkpoint-cache.json"),
                    serde_json::to_vec_pretty(&json!({
                        "stand":cache(p.stand)?, "tray":cache(p.tray)?
                    }))?,
                )?;
            }
            if sim.remove_systems_in_set(Schedule::PhysicsStep, Schedule::PhysicsStep)? != 1 {
                return Err("expected a single fine stepping system".into());
            }
            sim.world_mut().insert_resource(p);
            sim.add_systems(Schedule::PhysicsStep, solve);
        }
        if let Some(out) = &mut self.native_out {
            let mut p = sim.world_mut().resource_mut::<Probe>();
            for native in p
                .trace
                .as_mut()
                .expect("mirror tracing is installed")
                .drain(..)
            {
                serde_json::to_writer(&mut *out, &native)?;
                out.write_all(b"\n")?;
                if native.support == "tray" && self.tray_first_wrench.is_none() {
                    self.tray_first_wrench = Some(native);
                }
            }
            if reading.jaw != [0.; 2]
                || (p.loads.tray_normal_ns.z > 0. && self.tray_first_wrench.is_none())
            {
                return Err("unaccounted jaw or tray impulse during mirror study".into());
            }
        }
        let p = sim.world().resource::<Probe>();
        let state = sim
            .world()
            .resource::<PhysicsBackend>()
            .state(p.parcel)
            .unwrap();
        let now = sim.elapsed().as_nanos() as u64;
        let motion = Motion::new(now, state);
        if tick == CUT {
            fs::write(
                dir.join("incoming.json"),
                serde_json::to_vec_pretty(&motion)?,
            )?;
        }
        if p.loads.tray_normal_ns.z > 0. {
            self.first_tray_tick.get_or_insert(tick);
        }
        let new_first = if self.first.is_none() {
            p.first.as_ref()
        } else {
            None
        };
        serde_json::to_writer(
            &mut self.out,
            &json!({"tick":tick,"motion":motion,"stand_normal_ns":p.loads.stand_normal_ns.to_array(),
            "stand_normal_angular_nms":p.in_window(now.saturating_sub(rig::DT.as_nanos() as u64)).then(||p.loads.stand_normal_angular_nms.to_array()),
            "tray_normal_ns":p.loads.tray_normal_ns.to_array(),"first":new_first}),
        )?;
        self.out.write_all(b"\n")?;
        if let Some(hit) = new_first {
            self.first = Some(hit.clone());
        }
        let within = self
            .first
            .as_ref()
            .is_none_or(|f| now < f.end_time_ns + WINDOW_NS);
        if self.ten_index == 0 {
            self.normal += p.loads.stand_normal_ns;
            self.moment += p.loads.stand_normal_angular_nms;
            if !within {
                self.ten_index = self.history.len();
            }
        }
        self.history.push(motion);
        Ok(())
    }

    fn finish(&mut self) -> Result<Report> {
        self.out.flush()?;
        if let Some(out) = &mut self.native_out {
            out.flush()?;
        }
        let first = self.first.clone().ok_or("no stand impulse")?;
        let ten = *self
            .history
            .get(self.ten_index)
            .filter(|_| self.ten_index > 0)
            .ok_or("incomplete post-impact window")?;
        let cut = self.history[0];
        let duration = ten.time_s - cut.time_s;
        let net = (DVec3::from(ten.velocity_m_s) - DVec3::from(cut.velocity_m_s)
            + DVec3::Z * 9.81 * duration)
            * MASS;
        Ok(Report {
            steps_per_tick: self.steps,
            cut,
            first,
            ten_ms: ten,
            window_normal_ns: self.normal.into(),
            window_normal_angular_nms: self.moment.into(),
            window_net_contact_ns: net.into(),
            window_net_angular_nms: (ten.spin() - cut.spin()).into(),
            final_motion: *self.history.last().unwrap(),
            first_tray_tick: self.first_tray_tick,
            prefix_sha256: format!("{:x}", self.digest.clone().finalize()),
        })
    }
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    DVec3::from(a).distance(DVec3::from(b))
}

pub(super) fn execute(xml: &str, out: &Path) -> Result<()> {
    let mut reports = Vec::new();
    let mut paths = Vec::new();
    for (lane, steps) in [("coarse", 1), ("medium", 10), ("fine", 200), ("finer", 400)] {
        let dir = out.join(lane);
        fs::create_dir(&dir)?;
        let mut study = Study::new(steps, &dir)?;
        super::run_study(xml, &dir, &mut study)?;
        let report = study.finish()?;
        if let Some((_, first)) = reports.first() {
            let initial: &Report = first;
            if initial.cut != report.cut || initial.prefix_sha256 != report.prefix_sha256 {
                return Err("impact branch has a different incoming state or input prefix".into());
            }
        } else {
            fs::write(
                out.join("incoming.json"),
                serde_json::to_vec_pretty(&report.cut)?,
            )?;
        }
        paths.push(study.history);
        reports.push((lane, report));
    }
    let reference = &reports.last().unwrap().1;
    let ref_path = paths.last().unwrap();
    let mut diffs = Vec::new();
    for ((name, s), path) in reports.iter().zip(&paths) {
        let window_idx =
            ((s.ten_ms.time_s - s.cut.time_s) / rig::DT.as_secs_f64()).round() as usize;
        let ref_at = ref_path[window_idx];
        // Reference wrench is evaluated at the identical *public* endpoint.
        let dg = (DVec3::from(s.ten_ms.velocity_m_s) - DVec3::from(ref_at.velocity_m_s)) * MASS;
        let mut peak_error = 0.;
        let mut thresholds = Vec::new();
        for threshold in [0.0001, 0.001, 0.01] {
            let crossing = path
                .iter()
                .zip(ref_path)
                .find(|(a, b)| distance(a.com_m, b.com_m) > threshold)
                .map(|(a, _)| a.time_s);
            thresholds.push(json!({"threshold_m":threshold,"first_public_time_s":crossing}));
        }
        for (a, b) in path.iter().zip(ref_path) {
            peak_error = f64::max(peak_error, distance(a.com_m, b.com_m));
        }
        diffs.push(json!({"lane":name,"first_time_error_ns":s.first.end_time_ns.abs_diff(reference.first.end_time_ns),
            "ten_ms_position_error_m":distance(s.ten_ms.com_m,ref_at.com_m),"ten_ms_net_impulse_error_ns":dg.length(),
            "ten_ms_angular_impulse_error_nms":(s.ten_ms.spin()-ref_at.spin()).length(),
            "first_path_divergences":thresholds,"max_path_error_m":peak_error,
            "final_position_error_m":distance(s.final_motion.com_m,reference.final_motion.com_m)}));
    }
    let report: Value = json!({"cut_tick":CUT,"duration_s":1.44,"public_dt_s":0.0002,"reference":"finer","branches":reports,"errors_against_finer":diffs});
    fs::write(out.join("impact.json"), serde_json::to_vec_pretty(&report)?)?;
    println!("{}", serde_json::to_string_pretty(&diffs)?);
    Ok(())
}

#[cfg(test)]
#[path = "impact_tests.rs"]
mod tests;
