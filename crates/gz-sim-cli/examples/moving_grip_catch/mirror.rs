// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Reflect free-body data across the stand's Y=0 symmetry plane at the unloaded cut.
use super::*;

pub(super) const TRACE_NS: u64 = 1_000_000;

fn polar([x, y, z]: [f64; 3]) -> [f64; 3] {
    [x, -y, z]
}

fn reflected(s: BodyState) -> BodyState {
    let [x, y, z, w] = s.orientation;
    let [wx, wy, wz] = s.angular_velocity;
    BodyState {
        position: polar(s.position),
        velocity: polar(s.velocity),
        orientation: [-x, y, -z, w],
        angular_velocity: [-wx, wy, -wz],
    }
}

#[derive(Clone, Copy)]
pub(super) enum Input {
    Measured,
    Tilted,
    Midplane,
    MirrorMeasured,
    MirrorTilted,
    Overhang,
    MirrorOverhang,
}
impl Input {
    pub(super) fn apply(self, mut state: BodyState) -> BodyState {
        match self {
            Self::Measured => state,
            Self::MirrorMeasured => reflected(state),
            Self::Tilted => {
                let q = DQuat::from_array(state.orientation);
                // Impose a known transverse approach and roll at the same COM position.
                let tilt = DQuat::from_rotation_x(0.02) * q;
                state.position = (DVec3::from(state.position) + q * LEVER - tilt * LEVER).into();
                state.orientation = tilt.to_array();
                state.velocity[1] += 0.025;
                state.angular_velocity[0] += 0.5;
                state
            }
            Self::MirrorTilted => reflected(Self::Tilted.apply(state)),
            Self::Overhang => {
                let mut tilted = Self::Tilted.apply(state);
                // Place the COM 4 mm beyond the 20 mm transverse stand edge.
                tilted.position[1] += 0.024;
                tilted
            }
            Self::MirrorOverhang => reflected(Self::Overhang.apply(state)),
            Self::Midplane => {
                let [_, y, _, w] = state.orientation;
                state.position[1] = 0.;
                state.velocity[1] = 0.;
                state.orientation = DQuat::from_xyzw(0., y, 0., w).normalize().to_array();
                state.angular_velocity = [0., state.angular_velocity[1], 0.];
                state
            }
        }
    }
}

#[derive(Resource)]
pub(super) struct Checkpoint {
    pub(super) donor: Option<BodyState>,
    parcel: BodyId,
    input: Input,
}

/// Execute the last ordinary 1 µs approach tick, then apply the edit before
/// PhysicsCommit so the ECS, receiver receipts and recording share one clock.
pub(super) fn install_cut(sim: &mut Simulation, input: Input) -> Result<()> {
    let parcel = sim
        .world_mut()
        .query::<(&Name, &BodyHandle)>()
        .iter(sim.world())
        .find(|(n, _)| n.0 == "default::parcel::body")
        .ok_or("missing parcel at checkpoint")?
        .1
        .id();
    if sim.remove_systems_in_set(Schedule::PhysicsStep, Schedule::PhysicsStep)? != 1 {
        return Err("one native approach system is required".into());
    }
    sim.world_mut().insert_resource(Checkpoint {
        donor: None,
        parcel,
        input,
    });
    sim.add_systems(
        Schedule::PhysicsStep,
        |clock: Res<UpdateInfo>,
         mut engine: ResMut<PhysicsBackend>,
         mut tick: ResMut<rig::interval::FineTick>,
         mut cut: ResMut<Checkpoint>| {
            tick.0 = engine
                .downcast_mut::<MultiFidelityBackend>()
                .unwrap()
                .step_contact_interval(clock.dt, 200, 4)
                .unwrap();
            let state = engine.state(cut.parcel).unwrap();
            cut.donor = Some(state);
            engine
                .set_body_state(cut.parcel, cut.input.apply(state))
                .unwrap();
        },
    );
    Ok(())
}

/// One loaded native solve. Gravitational torque about the COM is zero.
/// Grouped Coulomb friction has no per-point tangent in the native receipt.
#[derive(Serialize)]
pub(super) struct Native {
    pub(super) support: &'static str,
    end_time_s: f64,
    net_contact_ns: [f64; 3],
    net_angular_nms: [f64; 3],
    normal_angular_nms: [f64; 3],
    witnesses: Vec<Point>,
}
impl Native {
    pub(super) fn new(
        support: &'static str,
        before: Motion,
        after: Motion,
        points: &[Point],
    ) -> Self {
        let dt = after.time_s - before.time_s;
        let net = MASS
            * (DVec3::from(after.velocity_m_s) - DVec3::from(before.velocity_m_s)
                + DVec3::Z * 9.81 * dt);
        let torque: DVec3 = points
            .iter()
            .map(|p| DVec3::from(p.lever_m).cross(DVec3::from(p.normal_on_parcel) * p.normal_ns))
            .sum();
        Self {
            support,
            end_time_s: after.time_s,
            net_contact_ns: net.into(),
            net_angular_nms: (after.spin() - before.spin()).into(),
            normal_angular_nms: torque.into(),
            witnesses: points.to_vec(),
        }
    }
}

fn mirror_difference(a: &Motion, b: &Motion) -> f64 {
    distance(polar(a.com_m), b.com_m)
}

fn pair(a: &[Motion], b: &[Motion]) -> Value {
    let first_above = |threshold| {
        a.iter()
            .zip(b)
            .find(|(a, b)| mirror_difference(a, b) > threshold)
            .map(|(a, _)| a.time_s)
    };
    let end = mirror_difference(a.last().unwrap(), b.last().unwrap());
    json!({"final_mirror_error_m":end,"peak_mirror_error_m":a.iter().zip(b)
        .map(|(a,b)|mirror_difference(a,b)).fold(0., f64::max),
        "first_over_0_1mm_s":first_above(0.0001),"first_over_1mm_s":first_above(0.001)})
}

pub(crate) fn execute(xml: &str, out: &Path, steps: u32, early_pgs: u32) -> Result<()> {
    let mut histories = Vec::new();
    let mut digest = None;
    let mut reports = Vec::new();
    for (name, input) in [
        ("measured", Input::Measured),
        ("mirror", Input::MirrorMeasured),
        ("tilted", Input::Tilted),
        ("mirror_tilted", Input::MirrorTilted),
        ("midplane", Input::Midplane),
        ("overhang", Input::Overhang),
        ("mirror_overhang", Input::MirrorOverhang),
    ] {
        let dir = out.join(name);
        fs::create_dir(&dir)?;
        let mut study = Study::new(steps, &dir)?;
        study.native_out = Some(BufWriter::new(fs::File::create(dir.join("native.jsonl"))?));
        study.branch = Some((input, early_pgs));
        super::super::run_study(xml, &dir, &mut study)?;
        let report = study.finish()?;
        if digest.get_or_insert_with(|| report.prefix_sha256.clone()) != &report.prefix_sha256 {
            return Err("mirror trial approach differs before the unloaded cut".into());
        }
        histories.push(study.history);
        let first_wrench = Native::new(
            "stand",
            report.first.pre_state,
            report.first.post_state,
            &report.first.points,
        );
        reports.push(json!({"lane":name, "first_wrench":first_wrench,"first_tray_wrench":study.tray_first_wrench,"impact":report}));
    }
    let summary = json!({"cut_s":0.525,"public_dt_s":rig::DT.as_secs_f64(),"native_steps":steps,
        "temporal_iterations":4,"early_pgs":early_pgs,"measured":pair(&histories[0], &histories[1]),
        "tilted":pair(&histories[2], &histories[3]),"overhang":pair(&histories[5],&histories[6]),"branches":reports});
    fs::write(
        out.join("mirror.json"),
        serde_json::to_vec_pretty(&summary)?,
    )?;
    println!("{}", serde_json::to_string_pretty(&summary["measured"])?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn equal_edge_loads_have_zero_roll_and_gravity_is_removed_once() {
        let b = BodyState {
            position: [0.; 3],
            velocity: [0.2, -0.1, 0.],
            orientation: DQuat::IDENTITY.to_array(),
            angular_velocity: [0.; 3],
        };
        let mut a = b;
        a.velocity = [0.2, 0.1, 0.5 - 0.001 * 9.81];
        a.angular_velocity[0] = 2.;
        let witness = |y| Point {
            lever_m: [0.015, y, -0.012],
            support_anchor_m: [0.; 3],
            normal_on_parcel: [0., 0., 1.],
            normal_ns: 0.05,
            tangent_on_parcel_ns: None,
        };
        let points = [witness(-0.01), witness(0.01)];
        let n = Native::new(
            "stand",
            Motion::new(0, b),
            Motion::new(1_000_000, a),
            &points,
        );
        assert!(distance(n.net_contact_ns, [0., 0.04, 0.10]) < 1e-14);
        assert!(distance(n.normal_angular_nms, [0., -0.0015, 0.]) < 1e-14);
        assert!(distance(n.net_angular_nms, [2. * INERTIA.x, 0., 0.]) < 1e-14);
        assert_eq!(n.witnesses.len(), 2);
    }

    #[test]
    fn invalid_checkpoint_cannot_start_a_comparison() -> Result<()> {
        let dir = tempfile::tempdir()?;
        assert!(execute("missing scene", dir.path(), 1, 1).is_err());
        let mut sim = Simulation::new(rig::DT)?;
        assert!(install_cut(&mut sim, Input::Measured).is_err());
        Ok(())
    }

    #[test]
    fn reflection_transforms_offset_com_rotation_and_angular_momentum() {
        let q = DQuat::from_scaled_axis(DVec3::new(0.2, -0.4, 0.9));
        let s = BodyState {
            position: [1., 2., 3.],
            velocity: [0.1, -0.4, 0.7],
            orientation: q.to_array(),
            angular_velocity: [2., -1., 3.],
        };
        assert_eq!(reflected(reflected(s)), s);
        for input in [
            Input::Measured,
            Input::Tilted,
            Input::Midplane,
            Input::Overhang,
        ] {
            let a = input.apply(s);
            let b = reflected(a);
            let ma = Motion::new(0, a);
            let mb = Motion::new(0, b);
            assert!(mirror_difference(&ma, &mb) < 1e-15);
            assert!(mb.spin().distance(-DVec3::from(polar(ma.spin().into()))) < 1e-16);
            assert_eq!(b.velocity, polar(a.velocity));
        }
        let centered = Input::Midplane.apply(s);
        assert_eq!(reflected(centered), centered);
        assert!(
            distance(
                Motion::new(0, Input::Tilted.apply(s)).com_m,
                Motion::new(0, s).com_m
            ) < 1e-15
        );
    }
}
