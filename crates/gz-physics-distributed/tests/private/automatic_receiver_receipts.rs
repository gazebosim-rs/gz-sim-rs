// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::moving::worker::stdio_relay::{self, Delivery};
use std::{
    error::Error,
    fs,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
};
type Test<T = ()> = std::result::Result<T, Box<dyn Error>>;

#[test]
#[ignore = "requires GZ_FLOATING_TREE_TEST_WORKER pointing to the native worker"]
fn the_first_material_strike_uses_the_committed_receiver_geometry_and_motion() -> Test {
    use gz_sim_scene::deformable::articulated_impact::{
        distributed_automatic_material_contact_tree_spec, distributed_rotor_material_contact_spec,
    };
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let tree = distributed_automatic_material_contact_tree_spec(
        include_str!("../../../../examples/articulated_transient_cable.sdf"),
        "cable.sdf",
        "default",
    )?;
    let spec = AutomaticMaterialSpec {
        tree: ContactTreeSpec {
            tree: serde_json::from_value(serde_json::to_value(tree.tree)?)?,
            limits: serde_json::from_value(serde_json::to_value(tree.limits)?)?,
        },
        material_name: tree.material_name,
        step_ns: tree.step.as_nanos() as u64,
        links: tree.links,
        restitution: tree.restitution,
    };
    strike(&exe, spec, tree.material)?;
    let rotor = distributed_rotor_material_contact_spec(
        include_str!("../../../../examples/rotating_pad_cable.sdf"),
        "rotor.sdf",
        "default",
    )?;
    let spec = AutomaticRotorMaterialSpec {
        pad: serde_json::from_value(serde_json::to_value(rotor.pad)?)?,
        material_name: rotor.material_name,
        step_ns: rotor.step.as_nanos() as u64,
        restitution: rotor.restitution,
    };
    strike(&exe, spec, rotor.material)
}

fn strike<S: AutomaticConstruction>(exe: &Path, spec: S, cold: SoftBody) -> Test {
    let dir = tempfile::tempdir()?;
    let control = tempfile::tempdir()?;
    let mut good = AutomaticPool::create(exe, control.path(), 2, spec.clone(), cold.clone())?;
    let mut p = AutomaticPool::create(exe, dir.path(), 2, spec, cold.clone())?;
    let file = dir.path().join(S::FILE);
    // Locate the interval independently with the real unmodified worker.
    for _ in 0..256 {
        good.advance()?;
        if good.last_impact().is_some() {
            break;
        }
        p.advance()?;
    }
    let expected = good
        .last_impact()
        .expect("authored receiver must strike the cable");
    assert_eq!(expected.input_tick, p.tick());
    assert!(expected.contact.loads.iter().any(|r| r.on_link != [0.; 3]));
    let bytes = fs::read(&file)?;
    for fault in [
        "sweep center",
        "sweep radius",
        "sweep velocity",
        "head geometry",
        "head type",
        "sample type",
        "sample stamp",
        "apply type",
        "finish clock",
        "dropped impulse",
    ] {
        let receiver = p.owner();
        let idx = usize::from(receiver);
        let workers = p.workers.as_mut().unwrap();
        drop(workers.slots.remove(idx));
        let fired = Arc::new(AtomicBool::new(false));
        let seen = Arc::clone(&fired);
        let (peer, relay) = stdio_relay::launch(
            exe,
            S::FLAG,
            S::WIRE,
            receiver,
            &p.ledger.slot(receiver),
            &p.spec,
            move |_, req: &Req, mut answer: Answer| {
                if let (Op::Private(request), Answer::Private(response)) = (&req.op, &mut answer) {
                    let op: Subrequest = decode(request, NATIVE_LIMIT).unwrap();
                    let mut reply: Subreply = decode(response, NATIVE_LIMIT).unwrap();
                    match (fault, op, &mut reply) {
                        (
                            "sweep center",
                            Subrequest::Motion,
                            Subreply::Motion { geometry, .. } | Subreply::Orbit { geometry, .. },
                        ) => {
                            for (center, _) in geometry {
                                center[0] += 12.;
                            }
                        }
                        (
                            "sweep radius",
                            Subrequest::Motion,
                            Subreply::Motion { geometry, .. } | Subreply::Orbit { geometry, .. },
                        ) => {
                            for (_, r) in geometry {
                                *r *= 0.5;
                            }
                        }
                        (
                            "sweep velocity",
                            Subrequest::Motion,
                            Subreply::Motion { velocity, .. },
                        ) => velocity[0] += 3.,
                        (
                            "sweep velocity",
                            Subrequest::Motion,
                            Subreply::Orbit { angular_speed, .. },
                        ) => *angular_speed *= 0.5,
                        (
                            "head geometry",
                            Subrequest::Head { .. },
                            Subreply::Head { geometry, .. },
                        ) => geometry[0].0[0] += 0.0001,
                        ("head type", Subrequest::Head { .. }, _)
                        | ("sample type", Subrequest::Sample { .. }, _)
                        | ("apply type", Subrequest::Apply { .. }, _) => {
                            reply = Subreply::Motion {
                                geometry: vec![],
                                velocity: [0.; 3],
                            }
                        }
                        (
                            "sample stamp",
                            Subrequest::Sample { .. },
                            Subreply::Sample { seal, .. },
                        ) => seal[0] ^= 1,
                        ("dropped impulse", Subrequest::Apply { .. }, _) => {
                            seen.store(true, Ordering::Release);
                            return Delivery::Close;
                        }
                        _ => return Delivery::Reply(answer),
                    }
                    *response = encode(&reply, NATIVE_LIMIT).unwrap();
                } else if let ("finish clock", Op::FinishPrivate(_), Answer::Inline(b)) =
                    (fault, &req.op, &mut answer)
                {
                    let mut c: TimedCut = decode(b, NATIVE_LIMIT).unwrap();
                    c.state.tick += 1;
                    *b = encode(&c, NATIVE_LIMIT).unwrap();
                } else {
                    return Delivery::Reply(answer);
                }
                seen.store(true, Ordering::Release);
                Delivery::Reply(answer)
            },
        )?;
        workers.slots.insert(idx, peer);
        workers.install(&p.cut)?;
        let result = p.advance();
        assert!(
            fired.load(Ordering::Acquire),
            "{} {fault} was not delivered",
            S::FILE
        );
        if fault == "dropped impulse" {
            result?;
        } else {
            assert!(result.is_err(), "{} published {fault}", S::FILE);
            assert_eq!(fs::read(&file)?, bytes);
        }
        relay.join().expect("material receipt relay panicked")?;
    }
    assert_eq!(p.last_impact(), Some(expected));
    assert_eq!(fs::read(&file)?, fs::read(control.path().join(S::FILE))?);
    drop(p);
    let mut resumed = AutomaticPool::<S>::resume(exe, dir.path(), cold)?;
    resumed.advance()?;
    good.advance()?;
    assert_eq!(fs::read(&file)?, fs::read(control.path().join(S::FILE))?);
    Ok(())
}
