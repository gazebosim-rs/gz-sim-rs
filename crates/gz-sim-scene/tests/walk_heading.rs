// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use glam::{DQuat, DVec3};
use gz_physics::{PhysicsBackend, PhysicsError};
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    JointHandle, LoadError, Name, PhysicsEngine, WorldPose,
    joint_posture::{
        JointPostures,
        footsteps::{FootstepController, FootstepMotion, FootstepPlan},
    },
    load_world_with_sdf_step, queue_link_world_wrench, reset_loaded_world,
};

#[path = "private/planted_transfer.rs"]
mod planted_transfer;

const ROBOT: &str = include_str!("../../../examples/humanoid_stand.sdf");
const WALK: &str = r#"<footsteps motion="walk" lateral_m="0.08" length_m="0.10" count="2" placement_feedback="true" support_relative="true" heading_gain="0.6"/>"#;
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
fn fixture() -> String {
    ROBOT.replacen("<actuator", &format!("{WALK}\n      <actuator"), 1)
}
fn load(xml: &str) -> std::result::Result<Simulation, LoadError> {
    load_world_with_sdf_step(
        xml,
        "walk.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )
}
fn public_id(sim: &Simulation, name: &str) -> u64 {
    sim.world()
        .iter_entities()
        .find_map(|e| (e.get::<Name>()?.0 == name).then(|| e.get::<EntityId>().unwrap().get()))
        .unwrap()
}
fn heading(sim: &Simulation, id: u64) -> f64 {
    let node = entity_by_id(sim.world(), id).unwrap();
    let pose = sim.world().get::<WorldPose>(node).unwrap();
    let forward = DQuat::from_array(pose.rotation) * DVec3::X;
    forward.y.atan2(forward.x)
}
fn hips(sim: &Simulation) -> [u64; 2] {
    [
        "default::humanoid::left_hip_yaw",
        "default::humanoid::right_hip_yaw",
    ]
    .map(|name| public_id(sim, name))
}
fn targets(sim: &Simulation, hip_ids: [u64; 2]) -> [f64; 2] {
    let model = public_id(sim, "default::humanoid");
    let goals = sim
        .world()
        .resource::<JointPostures>()
        .get(model)
        .unwrap()
        .targets();
    hip_ids.map(|id| {
        goals
            .axes
            .iter()
            .find(|goal| goal.joint_id == id)
            .unwrap()
            .target_rad
    })
}
fn positions(sim: &Simulation, hip_ids: [u64; 2]) -> [f64; 2] {
    hip_ids.map(|id| {
        let entity = entity_by_id(sim.world(), id).unwrap();
        let joint = sim.world().get::<JointHandle>(entity).unwrap().id();
        sim.world()
            .resource::<PhysicsBackend>()
            .joint_state(joint)
            .unwrap()
            .position
    })
}
#[test]
fn pelvis_and_swing_foot_headings_set_hip_targets_and_reproduce_after_reset() -> Result<()> {
    let mut sim = load(&fixture())?;
    let links = ["pelvis", "left_foot", "right_foot"]
        .map(|name| public_id(&sim, &format!("default::humanoid::{name}")));
    let hip_ids = hips(&sim);
    let initial = links.map(|id| heading(&sim, id));
    queue_link_world_wrench(&mut sim, links[0], [0.; 3], [0., 0., 20.])?;
    sim.step_exact(1)?;
    let mut initial_step = [0.; 2];
    // First stride: the left foot remains the stance foot. Sample the start,
    // midpoint and end of the right-foot heading transfer.
    for (phase, airborne) in [(1u64, 0.), (2725, 0.5), (3100, 1.)] {
        let current = sim.elapsed().as_millis() as u64;
        if phase > current {
            sim.step_exact(phase - current)?;
        }
        let absolute = links.map(|id| heading(&sim, id));
        let error = std::array::from_fn::<_, 3, _>(|i| {
            let d = absolute[i] - initial[i];
            d.sin().atan2(d.cos())
        });
        let q = positions(&sim, hip_ids);
        let correction = [error[0], (1. - airborne) * error[0] - airborne * error[2]];
        assert!(error[0].abs() > 1e-8);
        if airborne > 0. {
            assert!(error[2].abs() > 1e-8);
        }
        sim.step_exact(1)?;
        let actual = targets(&sim, hip_ids);
        for side in 0..2 {
            let expected = q[side] + 0.6 * correction[side];
            assert!(
                (actual[side] - expected).abs() < 1e-12,
                "phase {phase}, hip {side}: {} != {expected}",
                actual[side]
            );
        }
        if phase == 1 {
            initial_step = actual;
        }
        eprintln!(
            "phase={phase} pelvis_yaw={} right_foot_yaw={} q={q:?} targets={actual:?}",
            error[0], error[2]
        );
    }
    reset_loaded_world(&mut sim, |_| ())?;
    assert_eq!(links.map(|id| heading(&sim, id)), initial);
    let model = public_id(&sim, "default::humanoid");
    assert!(
        sim.world()
            .resource::<JointPostures>()
            .get(model)
            .unwrap()
            .targets()
            .axes
            .is_empty()
    );
    queue_link_world_wrench(&mut sim, links[0], [0.; 3], [0., 0., 20.])?;
    sim.step_exact(2)?;
    assert_eq!(targets(&sim, hip_ids), initial_step);
    Ok(())
}
#[test]
fn yaw_request_saturates_at_the_authored_hip_limit() -> Result<()> {
    let xml = fixture();
    let (prefix, hip) = xml.split_once("<joint name=\"right_hip_yaw\"").unwrap();
    let narrow = hip.replacen(
        "<lower>-0.65</lower><upper>0.65</upper>",
        "<lower>-0.0000001</lower><upper>0.0000001</upper>",
        1,
    );
    assert_ne!(hip, narrow);
    let mut sim = load(&format!("{prefix}<joint name=\"right_hip_yaw\"{narrow}"))?;
    let root = public_id(&sim, "default::humanoid::pelvis");
    let hip_ids = hips(&sim);
    let start = heading(&sim, root);
    for impulse_sign in [-1., 1.] {
        queue_link_world_wrench(&mut sim, root, [0.; 3], [0., 0., 20. * impulse_sign])?;
        sim.step_exact(1)?;
        let desired = positions(&sim, hip_ids)[1] + 0.6 * (heading(&sim, root) - start);
        assert!(desired * impulse_sign > 1e-7);
        sim.step_exact(1)?;
        let bounded = targets(&sim, hip_ids)[1];
        assert_eq!(bounded, impulse_sign * 1e-7);
        eprintln!("unbounded_yaw_request={desired} bounded_target={bounded}");
        reset_loaded_world(&mut sim, |_| ())?;
    }
    Ok(())
}
#[test]
fn invalid_heading_gains_and_hips_fail_during_sdf_load() {
    let xml = fixture();
    for invalid in [
        xml.replace("heading_gain=\"0.6\"", "heading_gain=\"-0.01\""),
        xml.replace("heading_gain=\"0.6\"", "heading_gain=\"1.01\""),
        xml.replace("support_relative=\"true\"", "support_relative=\"false\""),
    ] {
        assert!(matches!(
            load(&invalid),
            Err(LoadError::JointPosture { .. })
        ));
    }
    for side in ["left", "right"] {
        let invalid = xml.replace(&format!("{side}_hip_yaw"), &format!("{side}_other_axis"));
        assert!(matches!(
            load(&invalid),
            Err(LoadError::Physics(PhysicsError::MissingJoint))
        ));
    }
    let axis = r#"<pose relative_to="left_hip_yaw_housing">0.00000 0.00000 0.00000 0 0 0</pose><axis><xyz>0.00000 0.00000 1.00000</xyz>"#;
    assert!(xml.contains(axis));
    assert!(matches!(
        load(&xml.replace(axis, &axis.replace("1.00000</xyz>", "-1.00000</xyz>"))),
        Err(LoadError::Physics(PhysicsError::InvalidValue))
    ));
}

fn walking_plan() -> FootstepPlan {
    FootstepPlan {
        motion: FootstepMotion::Walk,
        lateral_m: 0.08,
        length_m: 0.10,
        count: 2,
        placement_feedback: true,
        support_relative: true,
        lateral_correction_limit_m: None,
        heading_gain: Some(0.6),
        recovery_landing: false,
    }
}

#[test]
fn a_walk_cannot_rebind_or_drive_with_a_retired_heading_body() -> Result<()> {
    use gz_sim_scene::BodyHandle;
    let xml = fixture();
    let sdf = sdformat::load_str(&xml, "walk.sdf", &sdformat::NoResources)?;
    let world = &sdf.worlds[0];
    let model = world.models.iter().find(|m| m.name == "humanoid").unwrap();
    let plan = walking_plan();
    for name in ["pelvis", "left_foot", "right_foot"] {
        let mut sim = load(&xml)?;
        let model_id = public_id(&sim, "default::humanoid");
        let rule = FootstepController::bind(&sdf, world, model, &sim, plan)?;
        let mut controller = sim
            .world()
            .resource::<JointPostures>()
            .get(model_id)
            .unwrap()
            .clone();
        let id = public_id(&sim, &format!("default::humanoid::{name}"));
        let entity = entity_by_id(sim.world(), id).unwrap();
        let body = sim.world().get::<BodyHandle>(entity).unwrap().id();
        // A cached physical walking program can outlive a native body. Both
        // binding and driving use the live backend, even while an ECS ID exists.
        assert!(
            sim.world_mut()
                .resource_mut::<PhysicsBackend>()
                .remove(body)
        );
        assert!(matches!(
            FootstepController::bind(&sdf, world, model, &sim, plan),
            Err(LoadError::Physics(PhysicsError::MissingBody))
        ));
        assert!(matches!(
            rule.drive(&mut controller, sim.world().resource::<PhysicsBackend>(), 1),
            Err(PhysicsError::MissingBody)
        ));
    }
    Ok(())
}

#[test]
fn walking_rejects_a_footprint_or_floor_outside_the_controller_geometry() -> Result<()> {
    let base = fixture();
    let native = load(&base)?;
    let sole = "<collision name=\"body\"><geometry><box><size>0.25500 0.11600 0.10000</size></box></geometry></collision>";
    let floor = "<collision name=\"support\"><geometry><plane><normal>0 0 1</normal><size>12 12</size></plane></geometry></collision>";
    for (from, to, expected) in [
        (sole, String::new(), "one support box per sole"),
        (
            sole,
            sole.replace(
                "<box><size>0.25500 0.11600 0.10000</size></box>",
                "<sphere><radius>0.06</radius></sphere>",
            ),
            "box soles",
        ),
        (
            sole,
            sole.replace("<geometry>", "<pose>0.01 0 0 0 0 0</pose><geometry>"),
            "centered sole collisions",
        ),
        (sole, sole.replace("0.11600", "0.10399"), "too small"),
        (
            floor,
            floor.replace("<geometry>", "<pose>0 0 0.01 0 0 0</pose><geometry>"),
            "world height zero",
        ),
        (
            floor,
            format!(
                "{floor}{}",
                floor.replace("name=\"support\"", "name=\"second\"")
            ),
            "one physical horizontal floor",
        ),
    ] {
        assert!(base.contains(from));
        let xml = base.replacen(from, &to, 1);
        let sdf = sdformat::load_str(&xml, "walk.sdf", &sdformat::NoResources)?;
        let world = &sdf.worlds[0];
        let model = world.models.iter().find(|m| m.name == "humanoid").unwrap();
        let err = FootstepController::bind(&sdf, world, model, &native, walking_plan())
            .err()
            .expect("incompatible walking geometry");
        assert!(
            matches!(&err, LoadError::JointPosture {reason,..} if reason.contains(expected)),
            "{err}"
        );
    }
    let mut sim = load(&base.replacen(sole, &sole.replace("0.11600", "0.10400"), 1))?;
    sim.step_exact(1)?;
    assert!(targets(&sim, hips(&sim)).iter().all(|q| q.is_finite()));
    Ok(())
}

#[test]
fn missed_step_reacquires_the_loaded_foot_and_repeats_after_reset() -> Result<()> {
    use gz_physics_multifidelity::MultiFidelityBackend;
    use gz_sim_scene::BodyHandle;

    let step = r#"<footsteps motion="step" lateral_m="0.1" length_m="0.095" count="1" placement_feedback="true" recovery_landing="true" support_relative="true"/>"#;
    let push = r#"<plugin filename="gz-sim-scheduled-link-force-system" name="gz::sim::systems::ScheduledLinkForce"><force link="default::humanoid::chest" begin_tick="3380" end_tick="3460" xyz="0 -60 0"/></plugin>"#;
    let xml = ROBOT
        .replacen("<balance", &format!("{step}<balance"), 1)
        .replacen("<plugin ", &format!("{push}<plugin "), 1);
    let mut acquired = load(&xml)?;
    let mut planned =
        load(&xml.replace("support_relative=\"true\"", "support_relative=\"false\""))?;
    let body = |name| {
        let e = entity_by_id(acquired.world(), public_id(&acquired, name)).unwrap();
        acquired.world().get::<BodyHandle>(e).unwrap().id()
    };
    let foot = body("default::humanoid::right_foot");
    let pelvis = body("default::humanoid::pelvis");
    let floor = body("default::floor::ground");
    let reaction = |sim: &Simulation| -> Result<_> {
        Ok(sim
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<MultiFidelityBackend>()
            .unwrap()
            .ground_reaction(foot, floor)?
            .normal_impulse)
    };
    let image = |sim: &Simulation| -> Result<_> {
        Ok(sim
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<MultiFidelityBackend>()
            .unwrap()
            .checkpoint_grounded_robot_tree(pelvis, floor)?)
    };
    acquired.step_exact(2400)?;
    planned.step_exact(2400)?;
    assert_eq!(image(&acquired)?, image(&planned)?);
    let mut separated = false;
    let mut first_recontact = None;
    let mut final_load = 0.;
    for t in 2401..=6700 {
        acquired.step_exact(1)?;
        planned.step_exact(1)?;
        let impulse = reaction(&acquired)?;
        if (2500..3380).contains(&t) && impulse == 0. {
            separated = true;
        }
        if t >= 3380 && separated && impulse > 0.001 && first_recontact.is_none() {
            first_recontact = Some((t, impulse));
        }
        if t > 6600 {
            final_load += impulse;
        }
    }
    let (tick, impulse) = first_recontact.expect("a previously airborne swing sole landed");
    assert!(
        tick < 5000 && final_load > 0.1,
        "recontact at {tick}; terminal impulse {final_load}"
    );
    eprintln!(
        "right foot regained load at tick {tick} with {impulse:.7} Ns, final 100 ms carried {final_load:.6} Ns"
    );
    let accepted = image(&acquired)?;
    assert_ne!(accepted, image(&planned)?);
    reset_loaded_world(&mut acquired, |_| ())?;
    acquired.step_exact(tick)?;
    assert_eq!(reaction(&acquired)?, impulse);
    acquired.step_exact(6700 - tick)?;
    assert_eq!(image(&acquired)?, accepted);
    Ok(())
}

#[test]
fn posture_plan_requires_a_supported_motion_and_finite_joint_actuation() -> Result<()> {
    let xml = fixture();
    let balance = ROBOT
        .lines()
        .find(|line| line.contains("<balance "))
        .unwrap()
        .trim();
    let actuator = ROBOT
        .lines()
        .find(|line| line.contains("<actuator "))
        .unwrap()
        .trim();
    let without_actuators = xml
        .lines()
        .filter(|line| !line.contains("<actuator "))
        .collect::<Vec<_>>()
        .join("\n");
    let cases = [
        (
            xml.replace("position_gain=\"2.8\"", "position_gain=\"-2\""),
            "gains and limits",
        ),
        (
            xml.replace("motion=\"walk\"", "motion=\"fly\""),
            "invalid footstep motion",
        ),
        (
            xml.replace("count=\"2\"", "count=\"0.5\""),
            "invalid footstep count",
        ),
        (
            xml.replace(
                "placement_feedback=\"true\"",
                "placement_feedback=\"sometimes\"",
            ),
            "invalid foot placement feedback",
        ),
        (
            xml.replace(
                "support_relative=\"true\"",
                "support_relative=\"sometimes\"",
            ),
            "invalid support-relative",
        ),
        (
            xml.replace("heading_gain=\"0.6\"", "heading_gain=\"NaN\""),
            "nonfinite heading_gain",
        ),
        (
            xml.replace("heading_gain=\"0.6\"", "lateral_correction_limit_m=\"NaN\""),
            "nonfinite lateral_correction_limit_m",
        ),
        (xml.replace(balance, ""), "feedback needs balance"),
        (without_actuators, "at least one actuator"),
        (
            xml.replace(
                actuator,
                &actuator.replace("/>", "><effort>3</effort></actuator>"),
            ),
            "invalid actuator attributes",
        ),
        (
            xml.replace(
                actuator,
                &actuator.replace("damping=\"22\"", "damping=\"unmeasured\""),
            ),
            "nonfinite damping",
        ),
        (
            xml.replace(
                "name=\"gz::sim::systems::JointPosture\"",
                "name=\"gz::sim::systems::JointPosture\" version=\"3\"",
            ),
            "invalid plugin attributes",
        ),
        (
            xml.replace(
                "<link name=\"pelvis\">",
                "<link name=\"pelvis\"><kinematic>true</kinematic>",
            ),
            "massive dynamic links",
        ),
    ];
    for (source, expected) in cases {
        assert_ne!(source, xml);
        let e = load(&source).err().expect("invalid robot gait admitted");
        assert!(
            matches!(&e, LoadError::JointPosture { reason, .. } if reason.contains(expected)),
            "{e}; expected {expected}"
        );
    }
    let e = load_world_with_sdf_step(
        &xml,
        "other.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .err()
    .expect("wrong backend admitted posture");
    assert!(
        matches!(e, LoadError::JointPosture { reason, .. } if reason.contains("multifidelity reduced-coordinate"))
    );
    let mut admitted = load(&xml)?;
    admitted.step_exact(1)?;
    assert!(
        targets(&admitted, hips(&admitted))
            .iter()
            .all(|goal| goal.is_finite())
    );
    Ok(())
}

#[test]
fn invalid_posture_controls_keep_the_active_torque_and_retirement_clears_its_receipt() -> Result<()>
{
    use gz_physics::{JointId, PhysicsError};
    let mut sim = load(ROBOT)?;
    let model = public_id(&sim, "default::humanoid");
    let shoulder = public_id(&sim, "default::humanoid::right_shoulder_pitch");
    let handle = sim
        .world()
        .get::<JointHandle>(entity_by_id(sim.world(), shoulder).unwrap())
        .unwrap()
        .id();
    let limit = {
        let mut postures = sim.world_mut().resource_mut::<JointPostures>();
        let ctl = postures.get_mut(model).unwrap();
        let limit = ctl
            .axes()
            .iter()
            .find(|a| a.joint == handle)
            .unwrap()
            .max_effort;
        ctl.set_target(handle, -0.2)?;
        ctl.set_feedforward(handle, 1.5)?;
        ctl.set_direct_effort(handle, Some(2. * limit))?;
        ctl.set_balance_offset([0.001, 0.])?;
        let expected = ctl.targets();
        assert!(matches!(
            ctl.set_feedforward(handle, f64::INFINITY),
            Err(PhysicsError::InvalidValue)
        ));
        assert!(matches!(
            ctl.set_direct_effort(handle, Some(f64::NAN)),
            Err(PhysicsError::InvalidValue)
        ));
        assert!(matches!(
            ctl.set_balance_offset([0., f64::NAN]),
            Err(PhysicsError::InvalidValue)
        ));
        assert!(matches!(
            ctl.set_target(handle, 1000.),
            Err(PhysicsError::InvalidValue)
        ));
        let unknown = JointId::from_raw(u64::MAX);
        assert!(matches!(
            ctl.set_target(unknown, 0.),
            Err(PhysicsError::MissingJoint)
        ));
        assert!(matches!(
            ctl.set_feedforward(unknown, 0.),
            Err(PhysicsError::MissingJoint)
        ));
        assert!(matches!(
            ctl.set_direct_effort(unknown, None),
            Err(PhysicsError::MissingJoint)
        ));
        assert_eq!(ctl.targets(), expected);
        limit
    };
    sim.step_exact(1)?;
    let mut detached = sim
        .world()
        .resource::<JointPostures>()
        .get(model)
        .unwrap()
        .clone();
    let accepted = detached
        .last_commands()
        .iter()
        .find(|c| c.joint == handle)
        .unwrap();
    assert_eq!((accepted.effort_nm, accepted.target_rad), (limit, -0.2));
    gz_sim_scene::remove_model(&mut sim, model)?;
    assert!(matches!(
        detached.apply(&mut sim.world_mut().resource_mut::<PhysicsBackend>()),
        Err(PhysicsError::MissingBody | PhysicsError::MissingJoint)
    ));
    assert!(detached.last_commands().is_empty());
    reset_loaded_world(&mut sim, |_| ())?;
    sim.step_exact(1)?;
    let restored = sim.world().resource::<JointPostures>().get(model).unwrap();
    let accepted = restored
        .last_commands()
        .iter()
        .find(|c| c.joint == handle)
        .unwrap();
    assert_eq!(accepted.target_rad, 0.);
    assert!(accepted.effort_nm.abs() < limit);
    Ok(())
}

#[test]
fn walking_feedforward_requires_a_complete_mass_and_joint_tree_before_it_can_be_rebound()
-> Result<()> {
    use gz_sim_scene::BodyHandle;
    let xml = fixture();
    let sdf = sdformat::load_str(&xml, "walk.sdf", &sdformat::NoResources)?;
    let world = &sdf.worlds[0];
    let model = world.models.iter().find(|m| m.name == "humanoid").unwrap();
    let mut sim = load(&xml)?;
    let mut reference = load(&xml)?;
    for s in [&mut sim, &mut reference] {
        s.step_exact(120)?;
    }
    let try_bind = |s: &Simulation| FootstepController::bind(&sdf, world, model, s, walking_plan());
    let rejected = |s: &Simulation, detail: &str| {
        let e = try_bind(s)
            .err()
            .expect("incomplete limb admitted to inverse dynamics");
        assert!(
            matches!(&e,LoadError::JointPosture{reason,..} if reason.contains(detail)),
            "{e}"
        );
    };
    // A scene edit can detach either foot, the floor, or an actuated roll
    // joint while the rest of the articulated model is still present.
    for name in [
        "default::humanoid::left_foot",
        "default::humanoid::right_foot",
        "default::floor::ground",
    ] {
        let entity = entity_by_id(sim.world(), public_id(&sim, name)).unwrap();
        let handle = sim
            .world_mut()
            .entity_mut(entity)
            .take::<BodyHandle>()
            .unwrap();
        rejected(&sim, "missing gait support body");
        sim.world_mut().entity_mut(entity).insert(handle);
    }
    let roll = entity_by_id(
        sim.world(),
        public_id(&sim, "default::humanoid::left_ankle_roll"),
    )
    .unwrap();
    let hinge = sim
        .world_mut()
        .entity_mut(roll)
        .take::<JointHandle>()
        .unwrap();
    rejected(&sim, "missing native gait actuator");
    sim.world_mut().entity_mut(roll).insert(hinge);
    // Neither is a selected gait axis, but its articulated mass still affects the foot loads.
    let arm = entity_by_id(
        sim.world(),
        public_id(&sim, "default::humanoid::right_forearm"),
    )
    .unwrap();
    let wrist = entity_by_id(
        sim.world(),
        public_id(&sim, "default::humanoid::right_forearm_yaw"),
    )
    .unwrap();
    let handle = sim
        .world_mut()
        .entity_mut(arm)
        .take::<BodyHandle>()
        .unwrap();
    rejected(&sim, "missing gait link");
    sim.world_mut().entity_mut(arm).insert(handle);
    let name = sim.world_mut().entity_mut(arm).take::<Name>().unwrap();
    rejected(&sim, "missing gait link entity");
    sim.world_mut().entity_mut(arm).insert(name);
    let handle = sim
        .world_mut()
        .entity_mut(wrist)
        .take::<JointHandle>()
        .unwrap();
    rejected(&sim, "missing native gait joint");
    sim.world_mut().entity_mut(wrist).insert(handle);
    let name = sim.world_mut().entity_mut(wrist).take::<Name>().unwrap();
    rejected(&sim, "missing gait joint entity");
    sim.world_mut().entity_mut(wrist).insert(name);
    try_bind(&sim)?;
    let model_id = public_id(&sim, "default::humanoid");
    for _ in 0..16 {
        sim.step_exact(1)?;
        reference.step_exact(1)?;
        assert_eq!(
            sim.world()
                .resource::<JointPostures>()
                .get(model_id)
                .unwrap()
                .last_commands(),
            reference
                .world()
                .resource::<JointPostures>()
                .get(model_id)
                .unwrap()
                .last_commands()
        );
        assert_eq!(
            positions(&sim, hips(&sim)),
            positions(&reference, hips(&reference))
        );
    }
    Ok(())
}

#[test]
fn second_swing_bounds_the_return_to_the_original_lane_from_the_measured_stance() -> Result<()> {
    let limit = 0.0001;
    let xml = fixture().replace(
        "heading_gain=\"0.6\"",
        &format!("lateral_correction_limit_m=\"{limit}\""),
    );
    let mut sim = load(&xml)?;
    let stance = entity_by_id(
        sim.world(),
        public_id(&sim, "default::humanoid::right_foot"),
    )
    .unwrap();
    let initial_y = sim.world().get::<WorldPose>(stance).unwrap().translation[1];
    // The left foot is in the air 3.2 s into the second stride. With the
    // stance carrying all the planned load, the lateral reach has a closed form.
    sim.step_exact(10_200)?;
    let drift = sim.world().get::<WorldPose>(stance).unwrap().translation[1] - initial_y;
    assert!(drift.abs() > limit, "stance displacement {drift}");
    sim.step_exact(1)?;
    let robot = public_id(&sim, "default::humanoid");
    let targets = sim
        .world()
        .resource::<JointPostures>()
        .get(robot)
        .unwrap()
        .targets();
    let left = |name| {
        let id = public_id(&sim, name);
        targets
            .axes
            .iter()
            .find(|a| a.joint_id == id)
            .unwrap()
            .target_rad
    };
    let expected = ((0.08 - drift.clamp(-limit, limit)) / (0.748 - 0.012 - 0.052)).atan();
    assert!((left("default::humanoid::left_hip_roll") - expected).abs() < 1e-12);
    assert!((left("default::humanoid::left_ankle_roll") + expected).abs() < 1e-12);
    Ok(())
}

#[test]
fn a_support_relative_gait_requires_a_robot_actuator_set_and_a_measured_stride() {
    let xml = fixture();
    let model = "<model>default::humanoid</model>";
    for (needle, replacement, reason) in [
        (model, "", "missing model name"),
        (
            model,
            "<model>default::missing</model>",
            "unknown top-level model",
        ),
        (
            "position_gain=\"2.8\"",
            "position_gain=\"?\"",
            "position_gain",
        ),
        ("velocity_gain=\"0.58\"", "", "velocity_gain"),
        ("max_y=\"0.20\"", "max_y=\"NaN\"", "max_y"),
        ("reference=\"0\"", "reference=\"?\"", "reference"),
        ("max_effort=\"105\"", "", "max_effort"),
        ("length_m=\"0.10\"", "", "length_m"),
        (
            "heading_gain=\"0.6\"",
            "recovery_landing=\"2\"",
            "recovery landing switch",
        ),
        (
            "heading_gain=\"0.6\"",
            "lateral_correction_limit_m=\"-0.01\"",
            "displacement",
        ),
        (
            "<actuator joint=\"neck_yaw\" reference=\"0\" stiffness=\"12\" damping=\"0.35\" max_effort=\"14\"/>",
            "",
            "all thirty",
        ),
    ] {
        assert!(xml.contains(needle));
        let error = load(&xml.replacen(needle, replacement, 1))
            .err()
            .expect("incomplete robot gait");
        assert!(
            matches!(&error, LoadError::JointPosture {reason: cause, ..} if cause.contains(reason)),
            "{error}, expected {reason}"
        );
    }
}

const PLANE: &str =
    r#"<geometry><plane><normal>0 0 1</normal><size>12 12</size></plane></geometry>"#;
const DECK: &str = r#"<pose>0.25 0 -0.02 0 0 0</pose><geometry><box><size>2.5 2 0.04</size></box></geometry><surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface>"#;

fn deck_walk() -> String {
    let plan = r#"<footsteps motion="walk" lateral_m="0.100" length_m="0.095" count="1" step_ms="3000" support_link="default::floor::ground" placement_feedback="true" support_relative="true" recovery_landing="true" heading_gain="0.15" lateral_correction_limit_m="0.014"/>"#;
    fixture().replace(WALK, plan).replace(PLANE, DECK).replace(
        r#"ankle_roll" reference="0" stiffness="800" damping="16""#,
        r#"ankle_roll" reference="0" stiffness="800" damping="6""#,
    )
}

#[test]
fn cadence_and_finite_starting_deck_are_checked_before_actuation() -> Result<()> {
    let xml = deck_walk();
    let named_plane = xml.replace(DECK, PLANE);
    let second = format!(r#"{DECK}</collision><collision name="second">{DECK}"#);
    for bad in [
        xml.replace("step_ms=\"3000\"", "step_ms=\"2999\""),
        xml.replace("step_ms=\"3000\"", "step_ms=\"7001\""),
        xml.replace("step_ms=\"3000\"", "step_ms=\"3150.5\""),
        xml.replace(r#"motion="walk""#, r#"motion="step""#).replace(
            r#"heading_gain="0.15" lateral_correction_limit_m="0.014""#,
            "",
        ),
        xml.replace("default::floor::ground", "default::floor::absent"),
        xml.replace("default::floor::ground", "default::humanoid::pelvis"),
        xml.replace(DECK, &second),
        named_plane,
        xml.replace(DECK, &DECK.replace("-0.02 0 0 0", "-0.02 0.01 0 0")),
        xml.replace(DECK, &DECK.replace("-0.02 0 0 0", "-0.03 0 0 0")),
        xml.replace(DECK, &DECK.replace("2.5 2 0.04", "2.5 0.32 0.04")),
        xml.replace(DECK, &DECK.replace("0.25 0 -0.02", "1.15 0 -0.02")),
    ] {
        assert!(
            matches!(load(&bad), Err(LoadError::JointPosture { .. })),
            "{bad}"
        );
    }
    // A rotated deck is valid when it contains the complete initial footprint.
    load(&xml.replace(
        DECK,
        &DECK.replace("-0.02 0 0 0", "-0.02 0 0 1.5707963267948966"),
    ))?;
    let mut sim = load(&xml)?;
    let model = public_id(&sim, "default::humanoid");
    // Controller commands at step 411 use the committed state at 410 ms.
    // The reference phase is 956 + 2/3 ms and must never be rounded to 956.
    sim.step_exact(411)?;
    let offset = sim
        .world()
        .resource::<JointPostures>()
        .get(model)
        .unwrap()
        .targets()
        .balance_offset;
    let fraction = (410. * 7000. / 3000. - 600.) / 1600.;
    let expected = 0.05 * (1. - (std::f64::consts::PI * fraction).cos());
    assert!((offset[1] - expected).abs() < 1e-13);
    reset_loaded_world(&mut sim, |_| ())?;
    sim.step_exact(411)?;
    assert_eq!(
        sim.world()
            .resource::<JointPostures>()
            .get(model)
            .unwrap()
            .targets()
            .balance_offset,
        offset
    );
    Ok(())
}

#[test]
fn sideways_push_brings_forward_measured_contact_on_a_finite_deck() -> Result<()> {
    use gz_physics_multifidelity::{ArticulationTier, MultiFidelityBackend};
    use gz_sim_scene::{BodyHandle, set_model_fidelity};
    let push = r#"<plugin filename="gz-sim-scheduled-link-force-system" name="gz::sim::systems::ScheduledLinkForce"><force link="default::humanoid::chest" begin_tick="1500" end_tick="1580" xyz="0 -120 0"/></plugin>"#;
    let xml = deck_walk().replace("</world>", &format!("{push}</world>"));
    let trial = |xml: &str| -> Result<_> {
        let mut sim = load(xml)?;
        let model = public_id(&sim, "default::humanoid");
        let body = |name: &str| {
            sim.world()
                .get::<BodyHandle>(entity_by_id(sim.world(), public_id(&sim, name)).unwrap())
                .unwrap()
                .id()
        };
        let foot = body("default::humanoid::right_foot");
        let deck = body("default::floor::ground");
        set_model_fidelity(&mut sim, model, ArticulationTier::Dynamic)?;
        {
            let mut be = sim.world_mut().resource_mut::<PhysicsBackend>();
            let solver = be.downcast_mut::<MultiFidelityBackend>().unwrap();
            solver.use_stiff_static_contacts();
            solver.set_contact_linear_slop(0.0001)?;
        }
        let reaction = |sim: &Simulation| -> Result<f64> {
            Ok(sim
                .world()
                .resource::<PhysicsBackend>()
                .downcast_ref::<MultiFidelityBackend>()
                .unwrap()
                .normal_reaction_on(foot, deck)?
                .map_or(0., |r| r.impulse[2]))
        };
        sim.step_exact(1500)?;
        let incoming = sim
            .world()
            .resource::<PhysicsBackend>()
            .state(foot)
            .unwrap()
            .position;
        assert!(incoming[2] > 0.095 && reaction(&sim)? == 0.);
        let mut landing = None;
        for t in 1501..=2200 {
            sim.step_exact(1)?;
            if reaction(&sim)? > 0.001 {
                landing = Some(t);
                break;
            }
        }
        Ok((incoming, landing.ok_or("missed deck")?, sim, model))
    };
    let (incoming, early, mut recovered, model) = trial(&xml)?;
    let (control, late, _, _) =
        trial(&xml.replace(r#"recovery_landing="true""#, r#"recovery_landing="false""#))?;
    assert_eq!(incoming, control);
    assert!((1580..1700).contains(&early) && late > early + 200);
    recovered.step_exact(5000 - early)?;
    let be = recovered.world().resource::<PhysicsBackend>();
    let (com, v) = recovered
        .world()
        .resource::<JointPostures>()
        .get(model)
        .unwrap()
        .center_of_mass(be)?;
    assert!(com.x > 0.045 && com.y.abs() < 0.02 && com.z > 0.85 && v.length() < 0.002);
    Ok(())
}

#[test]
fn default_cadence_uses_the_measured_support_on_the_second_swing() -> Result<()> {
    use gz_sim_scene::joint_posture::footsteps::trajectory;
    let xml = fixture();
    let sim = load(&xml)?;
    let sdf = sdformat::load_str(&xml, "walk.sdf", &sdformat::NoResources)?;
    let world = &sdf.worlds[0];
    let model = world.models.iter().find(|m| m.name == "humanoid").unwrap();
    let plan = FootstepPlan {
        support_relative: false,
        heading_gain: None,
        ..walking_plan()
    };
    let rule = FootstepController::bind(&sdf, world, model, &sim, plan)?;
    let mut ctl = sim
        .world()
        .resource::<JointPostures>()
        .get(public_id(&sim, "default::humanoid"))
        .unwrap()
        .clone();
    // Evaluate both swings against the same standing snapshot. The right
    // support in the second swing is 100 mm behind its planned position.
    for tick in [3500, 10500] {
        let target = trajectory::target(
            FootstepMotion::Walk,
            tick,
            plan.lateral_m,
            plan.length_m,
            plan.count,
        )?;
        assert!(target.lifted && target.local_tick == 3500);
        rule.drive(&mut ctl, sim.world().resource::<PhysicsBackend>(), tick)?;
        let applied = ctl.targets().balance_offset;
        let correction = if tick == 3500 { 0. } else { 0.85 * 0.09 };
        assert!((applied[0] - (target.balance[0] - correction)).abs() < 1e-12);
        assert_eq!(applied[1], target.balance[1]);
    }
    Ok(())
}

#[test]
fn sensed_footprints_hold_until_the_next_swing_and_clear_on_reset() -> Result<()> {
    let xml = deck_walk().replace("count=\"1\"", "count=\"2\" sense_terrain=\"true\"");
    let mut sim = load(&xml)?;
    let robot = public_id(&sim, "default::humanoid");
    let decision = |s: &Simulation| {
        s.world()
            .resource::<JointPostures>()
            .get(robot)
            .unwrap()
            .foothold_decision()
            .copied()
    };
    sim.set_paused(true);
    sim.tick()?;
    assert!(decision(&sim).is_none());
    sim.step_exact(1)?;
    let first = decision(&sim).unwrap();
    assert_eq!((first.step_index, first.swing_foot), (0, 1));
    assert_eq!(first.nominal_x_m, first.chosen_x_m);
    assert!(first.relief_m.abs() < 1e-12);
    // Move the live support during the first transfer. Its decision stays latched
    // even though the next swing must now sense a different physical elevation.
    sim.step_exact(2998)?;
    let floor = public_id(&sim, "default::floor");
    let mut deck = gz_sim_scene::model_state(&sim, floor)?;
    deck.translation[2] -= 0.005;
    gz_sim_scene::set_model_state(&mut sim, floor, deck)?;
    sim.step_exact(1)?;
    sim.tick()?;
    assert_eq!(decision(&sim), Some(first));
    sim.step_exact(1)?;
    let second = decision(&sim).unwrap();
    assert_eq!((second.step_index, second.swing_foot), (1, 0));
    assert!((second.support_z_m + 0.005).abs() < 1e-12);
    assert!((second.nominal_x_m - first.nominal_x_m - 0.095).abs() < 1e-12);
    reset_loaded_world(&mut sim, |_| ())?;
    assert!(decision(&sim).is_none());
    sim.step_exact(1)?;
    assert_eq!(decision(&sim), Some(first));
    reset_loaded_world(&mut sim, |_| ())?;
    let mut deck = gz_sim_scene::model_state(&sim, floor)?;
    deck.translation[2] -= 1.;
    gz_sim_scene::set_model_state(&mut sim, floor, deck)?;
    assert!(sim.step_exact(1).is_err());
    assert!(decision(&sim).is_none());

    // The report's field names are also the public JSON recording contract.
    assert_eq!(
        serde_json::to_value(first)?["lift_height_m"],
        first.lift_height_m
    );
    let unsupported = deck_walk().replace(
        "motion=\"walk\"",
        "motion=\"walk\" sense_terrain=\"sometimes\"",
    );
    assert!(matches!(
        load(&unsupported),
        Err(LoadError::JointPosture { .. })
    ));
    let single = fixture().replace(WALK, r#"<footsteps motion="step" sense_terrain="true" length_m="0.06" lateral_m="0.08" count="1"/>"#);
    assert!(matches!(load(&single), Err(LoadError::JointPosture { .. })));
    Ok(())
}

#[test]
fn touchdown_feedback_uses_committed_state_on_each_swing_and_resets() -> Result<()> {
    use gz_physics_multifidelity::{ArticulationTier, MultiFidelityBackend};
    use gz_sim_scene::{BodyHandle, set_model_fidelity};
    let xml = deck_walk().replace(
        r#"count="1""#,
        r#"count="2" sense_terrain="true" track_touchdown="true""#,
    );
    for invalid in [
        xml.replace(r#"sense_terrain="true""#, ""),
        xml.replace(r#"track_touchdown="true""#, r#"track_touchdown="yes""#),
    ] {
        assert!(matches!(
            load(&invalid),
            Err(LoadError::JointPosture { .. })
        ));
    }

    let mut sim = load(&xml)?;
    let model = public_id(&sim, "default::humanoid");
    let feet = ["left", "right"].map(|side| {
        let id = public_id(&sim, &format!("default::humanoid::{side}_foot"));
        sim.world()
            .get::<BodyHandle>(entity_by_id(sim.world(), id).unwrap())
            .unwrap()
            .id()
    });
    let telemetry = |sim: &Simulation| {
        sim.world()
            .resource::<JointPostures>()
            .get(model)
            .unwrap()
            .touchdown_tracking()
            .copied()
    };
    assert!(
        sim.world_mut()
            .resource_mut::<JointPostures>()
            .get_mut(model)
            .unwrap()
            .set_foothold_probe_components(0, false, false)
            .is_err()
    );
    let mut first = Vec::new();
    for epoch in 0..2 {
        set_model_fidelity(&mut sim, model, ArticulationTier::Dynamic)?;
        {
            let mut be = sim.world_mut().resource_mut::<PhysicsBackend>();
            let native = be.downcast_mut::<MultiFidelityBackend>().unwrap();
            native.use_stiff_static_contacts();
            native.set_contact_linear_slop(0.0001)?;
        }
        sim.set_paused(true);
        let mut history = Vec::new();
        for (step, swing) in [(0u16, 1usize), (1, 0)] {
            let clock = sim.elapsed().as_millis() as u64;
            sim.step_exact(u64::from(step) * 3000 + 1690 - clock)?;
            let committed = sim
                .world()
                .resource::<PhysicsBackend>()
                .state(feet[swing])
                .unwrap();
            sim.step_exact(1)?;
            let t = telemetry(&sim).ok_or("descending foot has no correction")?;
            assert_eq!((t.step_index, t.swing_foot), (step, swing));
            assert_eq!(t.foot_x_m, committed.position[0]);
            assert!(t.correction_m.abs() > 0.00001 && t.correction_m.abs() <= 0.05);
            sim.tick()?;
            assert_eq!(telemetry(&sim), Some(t));
            let mut postures = sim.world_mut().resource_mut::<JointPostures>();
            let ctl = postures.get_mut(model).unwrap();
            assert!(
                ctl.set_touchdown_tracking_for_step(step + 1, false)
                    .is_err()
            );
            let seen = *ctl.foothold_decision().unwrap();
            ctl.set_foothold_probe_components(step, false, false)?;
            ctl.set_touchdown_tracking_for_step(step, false)?;
            assert_eq!(ctl.foothold_decision(), Some(&seen));
            sim.step_exact(1)?;
            assert!(telemetry(&sim).is_none());
            let mut postures = sim.world_mut().resource_mut::<JointPostures>();
            let ctl = postures.get_mut(model).unwrap();
            ctl.set_foothold_probe_components(step, true, true)?;
            ctl.set_touchdown_tracking_for_step(step, true)?;
            sim.step_exact(1)?;
            history.push(telemetry(&sim).ok_or("feedback did not resume")?);
            sim.step_exact(600)?;
            assert!(telemetry(&sim).is_none());
        }
        sim.step_exact(6010 - sim.elapsed().as_millis() as u64)?;
        assert!(
            sim.world_mut()
                .resource_mut::<JointPostures>()
                .get_mut(model)
                .unwrap()
                .set_touchdown_tracking_for_step(1, true)
                .is_err()
        );
        if epoch == 0 {
            first = history;
        } else {
            assert_eq!(first, history);
        }
        reset_loaded_world(&mut sim, |_| ())?;
        assert!(telemetry(&sim).is_none());
    }
    Ok(())
}

#[test]
fn softer_descent_requires_tracking_and_obeys_swing_pause_override_and_reset() -> Result<()> {
    use gz_physics_multifidelity::ArticulationTier;
    use gz_sim_scene::set_model_fidelity;

    let xml = deck_walk().replace(
        r#"count="1""#,
        r#"count="2" sense_terrain="true" track_touchdown="true" soft_touchdown="true""#,
    );
    for bad in [
        xml.replace(r#"soft_touchdown="true""#, r#"soft_touchdown="yes""#),
        xml.replace(r#"track_touchdown="true""#, ""),
    ] {
        assert!(matches!(load(&bad), Err(LoadError::JointPosture { .. })));
    }
    let mut sim = load(&xml)?;
    let model = public_id(&sim, "default::humanoid");
    let soft = |sim: &Simulation| {
        sim.world()
            .resource::<JointPostures>()
            .get(model)
            .unwrap()
            .soft_touchdown()
            .copied()
    };
    let mut history = Vec::new();
    for epoch in 0..2 {
        set_model_fidelity(&mut sim, model, ArticulationTier::Dynamic)?;
        sim.set_paused(true);
        let mut run = Vec::new();
        let mut observed_loaded_transition = false;
        for (step, swing) in [(0, 1), (1, 0)] {
            let tick = u64::from(step) * 3000 + 1350;
            sim.step_exact(tick - sim.elapsed().as_millis() as u64)?;
            assert!(soft(&sim).is_none());
            sim.step_exact(350)?;
            let active = soft(&sim).ok_or("descending leg has no soft reference")?;
            assert_eq!((active.step_index, active.swing_foot), (step, swing));
            assert!((-0.052..0.).contains(&active.height_adjustment_m));
            sim.tick()?;
            assert_eq!(soft(&sim), Some(active));
            run.push(active);
            let mut postures = sim.world_mut().resource_mut::<JointPostures>();
            let c = postures.get_mut(model).unwrap();
            assert!(c.set_soft_touchdown_for_step(step + 1, true).is_err());
            c.set_soft_touchdown_for_step(step, false)?;
            sim.step_exact(1)?;
            assert!(soft(&sim).is_none());
            let mut postures = sim.world_mut().resource_mut::<JointPostures>();
            let c = postures.get_mut(model).unwrap();
            c.set_touchdown_tracking_for_step(step, false)?;
            assert!(c.set_soft_touchdown_for_step(step, true).is_err());
            c.set_touchdown_tracking_for_step(step, true)?;
            c.set_soft_touchdown_for_step(step, true)?;
            sim.step_exact(1)?;
            assert!(soft(&sim).is_some());
            let side = ["left", "right"][swing];
            let foot = public_id(&sim, &format!("default::humanoid::{side}_foot"));
            let foot = sim
                .world()
                .get::<gz_sim_scene::BodyHandle>(entity_by_id(sim.world(), foot).unwrap())
                .unwrap()
                .id();
            let mut landed = false;
            for _ in 0..540 {
                let loaded = sim
                    .world()
                    .resource::<PhysicsBackend>()
                    .downcast_ref::<gz_physics_multifidelity::MultiFidelityBackend>()
                    .unwrap()
                    .has_upward_fixed_contact(foot, 1.)?;
                sim.step_exact(1)?;
                if loaded && !landed {
                    let ctl = sim.world().resource::<JointPostures>().get(model).unwrap();
                    assert!(ctl.touchdown_tracking().is_none());
                    // The swing leg completes the continuous vertical curve through contact.
                    if let Some(s) = ctl.soft_touchdown() {
                        let phase = ((sim.elapsed().as_millis() - 1) % 3000) as f64 * 7. / 3.;
                        let height_fraction = |start: f64, end: f64| {
                            let u = ((phase - start) / (end - start)).clamp(0., 1.);
                            (1. + (std::f64::consts::PI * u).cos()) / 2.
                        };
                        let d = ctl.foothold_decision().unwrap();
                        let expected = (d.takeoff_z_m + d.lift_height_m - d.support_z_m)
                            * (height_fraction(3400., 4730.) - height_fraction(4030., 4880.));
                        assert!((expected - s.height_adjustment_m).abs() < 1e-13);
                        observed_loaded_transition = true;
                    }
                    landed = true;
                }
            }
            assert!(landed);
            assert!(soft(&sim).is_none());
        }
        assert!(
            observed_loaded_transition,
            "expected a first load during the descent"
        );
        if epoch == 0 {
            history = run;
        } else {
            assert_eq!(run, history);
        }
        reset_loaded_world(&mut sim, |_| ())?;
        assert!(soft(&sim).is_none());
    }
    Ok(())
}

#[test]
fn soft_descent_yields_to_an_early_recovery_from_a_lateral_push() -> Result<()> {
    use gz_physics_multifidelity::{ArticulationTier, MultiFidelityBackend};
    use gz_sim_scene::{BodyHandle, set_model_fidelity};

    let push = r#"<plugin filename="gz-sim-scheduled-link-force-system" name="gz::sim::systems::ScheduledLinkForce"><force link="default::humanoid::chest" begin_tick="1470" end_tick="1570" xyz="0 -150 0"/></plugin>"#;
    let world = deck_walk().replace(
        r#"count="1""#,
        r#"count="1" sense_terrain="true" track_touchdown="true" soft_touchdown="true""#,
    );
    let active = |xml: &str| -> Result<Vec<(bool, bool, bool)>> {
        let mut sim = load(xml)?;
        let model = public_id(&sim, "default::humanoid");
        set_model_fidelity(&mut sim, model, ArticulationTier::Dynamic)?;
        let foot = sim
            .world()
            .get::<BodyHandle>(
                entity_by_id(
                    sim.world(),
                    public_id(&sim, "default::humanoid::right_foot"),
                )
                .unwrap(),
            )
            .unwrap()
            .id();
        sim.step_exact(1630)?;
        let mut observed = Vec::new();
        for _ in 0..170 {
            let loaded = sim
                .world()
                .resource::<PhysicsBackend>()
                .downcast_ref::<MultiFidelityBackend>()
                .unwrap()
                .has_upward_fixed_contact(foot, 1.)?;
            sim.step_exact(1)?;
            let controller = sim.world().resource::<JointPostures>().get(model).unwrap();
            observed.push((
                loaded,
                controller.touchdown_tracking().is_some(),
                controller.soft_touchdown().is_some(),
            ));
        }
        Ok(observed)
    };
    let unperturbed = active(&world)?;
    let pushed = active(&world.replacen("<plugin ", &format!("{push}<plugin "), 1))?;
    // During this interval both policies normally track the unloaded foot. A
    // capture response takes precedence while the pushed foot is still airborne.
    assert!(
        unperturbed
            .iter()
            .zip(pushed)
            .any(|(normal, push)| *normal == (false, true, true) && push == (false, false, false))
    );
    Ok(())
}
