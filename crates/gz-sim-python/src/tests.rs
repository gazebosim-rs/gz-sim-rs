// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_core::UpdateInfo;
use pyo3::types::PyDict;
use std::{ffi::CString, sync::Arc, time::Duration};

const EMPTY: &str = "<sdf version='1.6'><world name='empty_world'/></sdf>";

fn iteration(server: &ServerOwner) -> UpdateInfo {
    *server
        .0
        .get()
        .unwrap()
        .as_ref()
        .unwrap()
        .simulation()
        .world()
        .resource::<UpdateInfo>()
}

fn embedded(code: &str) {
    // Explicit initialization belongs to the test harness, never the product.
    Python::initialize();
    Python::attach(|py| {
        let module = pyo3::wrap_pymodule!(_gz_sim_rs)(py);
        let module = module.bind(py);
        let globals = PyDict::new(py);
        globals
            .set_item("Server", module.getattr("Server").unwrap())
            .unwrap();
        globals
            .set_item("ServerConfig", module.getattr("ServerConfig").unwrap())
            .unwrap();
        globals.set_item("EMPTY", EMPTY).unwrap();
        py.run(&CString::new(code).unwrap(), Some(&globals), None)
            .unwrap();
    });
}

#[test]
fn actual_simulation_and_server_are_send_without_unsafe_adapters() {
    fn assert_send<T: Send>() {}
    assert_send::<gz_sim_core::Simulation>();
    assert_send::<gz_sim_server::Server>();
    assert_send::<ServerOwner>();
    assert_send::<PythonServer>();
}

#[test]
fn raw_sdf_admission_refuses_explicit_configuration_without_replacing_snapshot() {
    let config = Configuration::new();
    assert_eq!(config.snapshot().unwrap(), "");
    let original = format!("\n {EMPTY}\n");
    config.set(original.clone()).unwrap();
    for xml in [
        "",
        "<sdf version='1.6'/>",
        "<!DOCTYPE sdf><sdf version='1.6'><world name='a'/></sdf>",
        "<sdf version='1.6'><world name='a'/><world name='b'/></sdf>",
        "<sdf version='1.6'><model name='a'/></sdf>",
        "<sdf version='1.6'><world name='a'><physics name='p' type='ignored'/></world></sdf>",
        "<sdf version='1.6'><world name='a'><include><uri>file:///never-read</uri></include></world></sdf>",
        "<sdf version='1.6'><world name='a'><plugin name='p' filename='never-loaded'/></world></sdf>",
        "<sdf version='1.6'><world name='a'><light name='l' type='point'/></world></sdf>",
        "<sdf version='1.6'><world name='a'><frame name='f'/></world></sdf>",
        "<sdf version='1.6'><world name='a'><joint name='j' type='fixed'/></world></sdf>",
        "<sdf version='1.6' extra='x'><world name='a'/></sdf>",
        "<sdf version='1.6'><world name='a' extra='x'/></sdf>",
        "<sdf xmlns='urn:other' version='1.6'><world name='a'/></sdf>",
        "<sdf version='1.6'><world name='a'>non-whitespace</world></sdf>",
        "<?unsupported data?><sdf version='1.6'><world name='a'/></sdf>",
    ] {
        assert!(
            matches!(config.set(xml.into()), Err(Error::Value(_))),
            "{xml}"
        );
        assert_eq!(config.snapshot().unwrap(), original);
    }
    let oversize = format!("{EMPTY}{}", " ".repeat(config::MAX_SDF_BYTES));
    assert!(matches!(config.set(oversize), Err(Error::Value(_))));
    assert_eq!(config.snapshot().unwrap(), original);
    let exact = format!("{EMPTY}{}", " ".repeat(config::MAX_SDF_BYTES - EMPTY.len()));
    config.set(exact.clone()).unwrap();
    assert_eq!(config.snapshot().unwrap(), exact);
}

#[test]
fn real_server_owns_snapshot_and_commits_one_step_with_registered_world_identity() {
    let config = Configuration::new();
    config.set(EMPTY.into()).unwrap();
    let server = ServerOwner::new(config.snapshot().unwrap()).unwrap();
    config
        .set("<sdf version='1.6'><world name='later'/></sdf>".into())
        .unwrap();
    assert!(server.has_entity("empty_world", 0).unwrap());
    assert!(!server.has_entity("later", 0).unwrap());
    assert!(!server.has_entity("absent", 0).unwrap());
    let before = iteration(&server);
    assert_eq!(before.iteration, 0);
    assert_eq!(before.sim_time, Duration::ZERO);
    assert!(server.run(true, 1, false).unwrap());
    let after = iteration(&server);
    assert_eq!(after.iteration, 1);
    assert_eq!(after.sim_time, Duration::from_millis(1));
    assert!(!after.paused);
    assert_eq!(after.epoch, before.epoch);
    assert!(server.has_entity("empty_world", 0).unwrap());
    server.close().unwrap();
}

#[test]
fn unsupported_modes_and_runner_refuse_before_actual_server_mutation() {
    let server = ServerOwner::new(EMPTY.into()).unwrap();
    let before = iteration(&server);
    for args in [
        (false, 1, false),
        (true, 0, false),
        (true, 2, false),
        (true, 1, true),
    ] {
        assert!(matches!(
            server.run(args.0, args.1, args.2),
            Err(Error::Value(_))
        ));
        assert_eq!(iteration(&server), before);
    }
    assert!(matches!(
        server.has_entity("empty_world", 1),
        Err(Error::Value(_))
    ));
    assert_eq!(iteration(&server), before);
    assert!(server.run(true, 1, false).unwrap());
    server.close().unwrap();
}

#[test]
fn wrong_thread_precedes_busy_and_mode_validation_without_state_changes() {
    let server = Arc::new(ServerOwner::new(EMPTY.into()).unwrap());
    let guard = server.0.get().unwrap();
    assert!(
        matches!(server.ensure_open(), Err(Error::Runtime(message)) if message.contains("busy"))
    );
    let other = Arc::clone(&server);
    std::thread::spawn(move || {
        for result in [
            other.run(false, 0, true).map(|_| ()),
            other.close(),
            other.ensure_open(),
        ] {
            assert!(
                matches!(result, Err(Error::Runtime(message)) if message.contains("creator thread"))
            );
        }
    })
    .join()
    .unwrap();
    drop(guard);
    assert_eq!(iteration(&server).iteration, 0);
    assert!(server.run(true, 1, false).unwrap());
    server.close().unwrap();
}

#[test]
fn configuration_thread_and_busy_refusals_preserve_exact_string() {
    let config = Arc::new(Configuration::new());
    config.set(EMPTY.into()).unwrap();
    let guard = config.0.get().unwrap();
    assert!(matches!(config.snapshot(), Err(Error::Runtime(message)) if message.contains("busy")));
    let other = Arc::clone(&config);
    std::thread::spawn(move || {
        assert!(matches!(other.set("bad".into()), Err(Error::Runtime(message)) if message.contains("creator thread")));
        assert!(matches!(other.snapshot(), Err(Error::Runtime(message)) if message.contains("creator thread")));
    }).join().unwrap();
    drop(guard);
    assert_eq!(config.snapshot().unwrap(), EMPTY);
}

#[test]
fn real_close_is_idempotent_and_closed_operations_do_not_resurrect_server() {
    let server = ServerOwner::new(EMPTY.into()).unwrap();
    assert!(server.run(true, 1, false).unwrap());
    server.close().unwrap();
    server.close().unwrap();
    assert!(server.0.get().unwrap().is_none());
    assert!(
        matches!(server.run(true, 1, false), Err(Error::Runtime(message)) if message == "server is closed")
    );
    assert!(
        matches!(server.has_entity("empty_world", 0), Err(Error::Runtime(message)) if message == "server is closed")
    );
    assert!(
        matches!(server.ensure_open(), Err(Error::Runtime(message)) if message == "server is closed")
    );
    assert!(server.0.get().unwrap().is_none());
}

#[test]
fn runtime_policy_does_not_treat_abi3_minimum_as_other_interpreter_qualification() {
    let ubuntu = "ID=ubuntu\nVERSION_ID=\"24.04\"\n";
    assert!(runtime::supported("cpython", 3, 12, false, ubuntu));
    for (implementation, major, minor, disabled, os) in [
        ("pypy", 3, 12, false, ubuntu),
        ("cpython", 3, 11, false, ubuntu),
        ("cpython", 3, 13, false, ubuntu),
        ("cpython", 3, 12, true, ubuntu),
        ("cpython", 3, 12, false, "ID=ubuntu\nVERSION_ID=22.04"),
        ("cpython", 3, 12, false, "ID=debian\nVERSION_ID=24.04"),
    ] {
        assert!(!runtime::supported(
            implementation,
            major,
            minor,
            disabled,
            os
        ));
    }
}

#[test]
fn embedded_python_roundtrip_real_step_and_context_close() {
    embedded(
        r#"
config = ServerConfig()
original = '\n  ' + EMPTY + '\n'
config.set_sdf_string(original)
assert config.sdf_string() == original
assert config.sdf_file() == ''
with Server(config) as server:
    config.set_sdf_string("<sdf version='1.6'><world name='changed'/></sdf>")
    assert server.run(True, 1, False) is True
    assert server.has_entity('empty_world', 0)
    assert not server.has_entity('changed', 0)
server.close()
try:
    server.has_entity('empty_world', 0)
    raise AssertionError('closed server unexpectedly usable')
except RuntimeError:
    pass
"#,
    );
}

#[test]
fn embedded_python_value_and_runtime_errors_preserve_original_owner() {
    embedded(
        r#"
config = ServerConfig()
try:
    Server(config)
    raise AssertionError('empty configuration accepted')
except ValueError:
    pass
config.set_sdf_string(EMPTY)
try:
    config.set_sdf_string("<sdf version='1.6'><world name='a'><model name='m'/></world></sdf>")
    raise AssertionError('model accepted')
except ValueError:
    pass
assert config.sdf_string() == EMPTY
with Server(config) as server:
    class IndexTrap:
        def __index__(self):
            raise AssertionError('__index__ must not be called')
    class IntSubclass(int):
        pass
    for args in [(False,1,False), (True,2,False), (True,1,True),
                 (True,-1,False), (True,1 << 100,False), (True,IndexTrap(),False),
                 (True,IntSubclass(1),False)]:
        try:
            server.run(*args)
            raise AssertionError('unsupported run accepted')
        except ValueError:
            pass
    for runner in [1, -1, 1 << 100, IndexTrap(), IntSubclass(0)]:
        try:
            server.has_entity('empty_world', runner)
            raise AssertionError('runner accepted')
        except ValueError:
            pass
    assert server.run(True,1,False)
    assert server.has_entity('empty_world',0)
"#,
    );
}

#[test]
fn embedded_python_context_exception_propagates_and_wrong_thread_cannot_close() {
    embedded(
        r#"
import threading
config = ServerConfig()
config.set_sdf_string(EMPTY)
server = Server(config)
errors = []
def foreign():
    for action in [lambda: server.run(True,1,False), server.close, config.sdf_string,
                   lambda: server.run(True,-1,False), lambda: server.run(True,1 << 100,False),
                   lambda: server.has_entity('empty_world',-1),
                   lambda: server.has_entity('empty_world',1 << 100)]:
        try:
            action()
        except RuntimeError as error:
            errors.append(str(error))
thread = threading.Thread(target=foreign)
thread.start()
thread.join(timeout=3)
assert not thread.is_alive()
assert len(errors) == 7 and all('creator thread' in error for error in errors)
try:
    with server:
        assert server.run(True,1,False)
        raise LookupError('retain original exception')
except LookupError as error:
    assert str(error) == 'retain original exception'
else:
    raise AssertionError('context suppressed original exception')
server.close()
try:
    server.__enter__()
    raise AssertionError('closed context reopened')
except RuntimeError:
    pass
"#,
    );
}

#[test]
fn new_scene_environment_and_mixed_capabilities_do_not_expand_the_python_empty_world_gate() {
    let config = Configuration::new();
    let original = format!("\n{EMPTY}\n");
    config.set(original.clone()).unwrap();
    for xml in [
        include_str!("../../gz-sim-scene/tests/fixtures/environmental_data.sdf.in"),
        include_str!("../../gz-sim-scene/tests/fixtures/revolute_joint_original.sdf"),
        "<sdf version='1.12'><world name='empty_world'><plugin name='gz::sim::systems::EnvironmentPreload' filename='gz-sim-environment-preload-system'><data>/never-opened/environment.csv</data></plugin></world></sdf>",
    ] {
        assert!(matches!(config.set(xml.to_owned()), Err(Error::Value(_))));
        assert_eq!(config.snapshot().unwrap(), original);
    }
    assert_eq!(config::world_name(&original).unwrap(), "empty_world");
    // This pure configuration control never constructs a Server, performs
    // resource IO, or changes the retained full native Python method.
}

// New boundary controls preserve the twelve original bodies above verbatim.
#[test]
fn typed_sdf_names_versions_and_trivia_preserve_the_last_admitted_snapshot() {
    let config = Configuration::new();
    let original = "<?xml version='1.0'?><!--before--><sdf version='1.6'><!--inside--><world name='empty_world'> \n<!--world--></world><!--after-world--></sdf><!--after-->";
    config.set(original.into()).unwrap();
    assert_eq!(config.snapshot().unwrap(), original);
    assert_eq!(config::world_name(original).unwrap(), "empty_world");
    for xml in [
        "<sdf version='1.3'><world name='empty_world'/></sdf>",
        "<sdf version='1.13'><world name='empty_world'/></sdf>",
        "<sdf version=''><world name='empty_world'/></sdf>",
        "<sdf version='1.6'><world name=''/></sdf>",
        "<sdf version='1.6'><world name=' padded '/></sdf>",
        "<sdf version='1.6'><world name='world'/></sdf>",
        "<sdf version='1.6'><world name='__reserved__'/></sdf>",
        "<sdf version='1.6'><world name='a::b'/></sdf>",
        "<sdf version='1.6'><world xmlns='urn:other' name='empty_world'/></sdf>",
        "<other version='1.6'><world name='empty_world'/></other>",
        "<sdf version='1.6'><world name='@'/></sdf>",
    ] {
        assert!(
            matches!(config.set(xml.into()), Err(Error::Value(_))),
            "{xml}"
        );
        assert_eq!(config.snapshot().unwrap(), original, "{xml}");
    }
    assert!(matches!(
        config::world_name("<sdf version='1.6'><world name='@'/></sdf>"),
        Err(Error::Value(message)) if message == "world has no usable endpoint name"
    ));
    config.set(EMPTY.into()).unwrap();
    assert_eq!(config.snapshot().unwrap(), EMPTY);
}

#[test]
fn valid_busy_mutations_and_foreign_entity_queries_preserve_real_owners() {
    let config = Configuration::new();
    config.set(EMPTY.into()).unwrap();
    let guard = config.0.get().unwrap();
    assert!(
        matches!(config.set(EMPTY.into()), Err(Error::Runtime(message)) if message == "object is busy or poisoned")
    );
    // Thread admission precedes XML validation, but on the creator thread the
    // real XML boundary still precedes mutation-lock acquisition.
    assert!(matches!(config.set("bad".into()), Err(Error::Value(_))));
    assert_eq!(*guard, EMPTY);
    drop(guard);
    assert_eq!(config.snapshot().unwrap(), EMPTY);

    let server = Arc::new(ServerOwner::new(EMPTY.into()).unwrap());
    let before = iteration(&server);
    let guard = server.0.get().unwrap();
    assert!(
        matches!(server.run(true, 1, false), Err(Error::Runtime(message)) if message == "object is busy or poisoned")
    );
    assert!(
        matches!(server.has_entity("empty_world", 0), Err(Error::Runtime(message)) if message == "object is busy or poisoned")
    );
    let foreign = Arc::clone(&server);
    std::thread::spawn(move || {
        assert!(matches!(foreign.has_entity("empty_world", u64::MAX), Err(Error::Runtime(message)) if message == "object belongs to a different creator thread"));
    }).join().unwrap();
    drop(guard);
    assert_eq!(iteration(&server), before);
    assert!(server.has_entity("empty_world", 0).unwrap());
    assert!(server.run(true, 1, false).unwrap());
    assert_eq!(iteration(&server).iteration, before.iteration + 1);
    server.close().unwrap();
}

fn boundary_simulation() -> gz_sim_core::Simulation {
    gz_sim_scene::load_world_with_sdf_step(
        EMPTY,
        "python-boundary-test",
        "empty_world",
        &sdformat::NoResources,
        gz_sim_scene::PhysicsEngine::Rapier,
    )
    .unwrap()
}

fn boundary_owner(simulation: gz_sim_core::Simulation) -> ServerOwner {
    let options = gz_sim_server::ServerOptions {
        partition: format!("python-boundary-{}", uuid::Uuid::new_v4()),
        ..gz_sim_server::ServerOptions::default()
    };
    let server = gz_sim_server::Server::with_zenoh_config(
        simulation,
        "empty_world",
        options,
        server::network().unwrap(),
        std::num::NonZeroUsize::new(1).unwrap(),
    )
    .unwrap();
    ServerOwner(owner::Owner::new(Some(server)))
}

#[test]
fn real_server_clock_overflow_and_paused_postcondition_refuse_without_repair() {
    let mut simulation = boundary_simulation();
    simulation.set_paused(false);
    simulation
        .world_mut()
        .resource_mut::<UpdateInfo>()
        .iteration = u64::MAX;
    let overflow = boundary_owner(simulation);
    let before = iteration(&overflow);
    assert!(
        matches!(overflow.run(true, 1, false), Err(Error::Runtime(message)) if message == "iteration overflow")
    );
    assert_eq!(iteration(&overflow), before);
    assert!(overflow.has_entity("empty_world", 0).unwrap());
    overflow.close().unwrap();
    assert!(overflow.0.get().unwrap().is_none());

    let mut simulation = boundary_simulation();
    simulation.set_paused(true);
    let paused = boundary_owner(simulation);
    let before = iteration(&paused);
    assert!(
        matches!(paused.run(true, 1, false), Err(Error::Runtime(message)) if message == "server did not commit exactly one advancing iteration")
    );
    let after = iteration(&paused);
    assert!(after.paused);
    assert_eq!(after.iteration, before.iteration);
    assert_eq!(after.sim_time, before.sim_time);
    assert!(paused.has_entity("empty_world", 0).unwrap());
    {
        let mut guard = paused.0.get().unwrap();
        assert!(
            guard
                .as_mut()
                .unwrap()
                .apply_local_control(Default::default())
        );
    }
    assert!(paused.run(true, 1, false).unwrap());
    let recovered = iteration(&paused);
    assert!(!recovered.paused);
    assert_eq!(recovered.iteration, before.iteration + 1);
    assert_eq!(
        recovered.sim_time,
        before.sim_time + Duration::from_millis(1)
    );
    paused.close().unwrap();
    assert!(paused.0.get().unwrap().is_none());
}

#[test]
fn real_entity_query_rejects_unregistered_and_aliased_world_metadata() {
    let mut simulation = boundary_simulation();
    let original = simulation
        .world()
        .iter_entities()
        .find(|entity| {
            entity.get::<gz_sim_scene::EntityKind>() == Some(&gz_sim_scene::EntityKind::World)
                && entity
                    .get::<gz_sim_scene::Name>()
                    .is_some_and(|name| name.0 == "empty_world")
        })
        .unwrap();
    let original_entity = original.id();
    let original_id = original.get::<gz_sim_core::EntityId>().unwrap().get();
    // EntityId deliberately is not Clone/Copy. Move a real component from an
    // independently loaded world instead of fabricating or unsafely copying it.
    let mut foreign = boundary_simulation();
    let foreign_entity = foreign
        .world()
        .iter_entities()
        .find(|entity| {
            entity.get::<gz_sim_scene::EntityKind>() == Some(&gz_sim_scene::EntityKind::World)
        })
        .unwrap()
        .id();
    let foreign_id = foreign
        .world_mut()
        .entity_mut(foreign_entity)
        .take::<gz_sim_core::EntityId>()
        .unwrap();
    assert_eq!(foreign_id.get(), original_id);
    simulation.world_mut().spawn((
        gz_sim_scene::EntityKind::World,
        gz_sim_scene::Name("unregistered_world".into()),
    ));
    simulation.world_mut().spawn((
        gz_sim_scene::EntityKind::World,
        gz_sim_scene::Name("aliased_world".into()),
        foreign_id,
    ));
    assert_eq!(
        gz_sim_core::entity_by_id(simulation.world(), original_id),
        Some(original_entity)
    );
    let server = boundary_owner(simulation);
    let before = iteration(&server);
    assert!(server.has_entity("empty_world", 0).unwrap());
    assert!(!server.has_entity("unregistered_world", 0).unwrap());
    assert!(!server.has_entity("aliased_world", 0).unwrap());
    assert!(!server.has_entity("missing_world", 0).unwrap());
    assert_eq!(iteration(&server), before);
    server.close().unwrap();
    assert!(server.0.get().unwrap().is_none());
}

#[test]
fn embedded_python_all_owner_entry_points_and_argument_errors_fail_closed() {
    embedded(
        r#"
import threading
config = ServerConfig()
config.set_sdf_string(EMPTY)
server = Server(config)
errors = []
def foreign():
    for action in [config.sdf_file, lambda: config.set_sdf_string(EMPTY),
                   lambda: Server(config), server.__enter__,
                   lambda: server.__exit__(None, None, None)]:
        try:
            action()
            errors.append('unexpected success')
        except RuntimeError as error:
            errors.append(str(error))
thread = threading.Thread(target=foreign)
thread.start()
thread.join(timeout=3)
assert not thread.is_alive()
assert len(errors) == 5 and all('creator thread' in value for value in errors)
assert config.sdf_string() == EMPTY and config.sdf_file() == ''
for action in [lambda: ServerConfig(1), lambda: Server(),
               lambda: config.set_sdf_string(3), lambda: config.sdf_string(1),
               lambda: config.sdf_file(1), lambda: server.close(1),
               lambda: server.run(True, 1), lambda: server.has_entity('empty_world')]:
    try:
        action()
        raise AssertionError('bad call shape accepted')
    except TypeError:
        pass
for action in [lambda: server.run(True, True, False),
               lambda: server.has_entity('empty_world', False)]:
    try:
        action()
        raise AssertionError('bool accepted as exact built-in integer')
    except ValueError:
        pass
assert server.run(True, 1, False) is True
assert server.has_entity('empty_world', 0)
server.close()
try:
    server.__enter__()
    raise AssertionError('closed server reopened')
except RuntimeError:
    pass
"#,
    );
}

#[test]
fn runtime_initializer_refusals_are_isolated_from_parallel_interpreters() {
    assert!(runtime::supported(
        "cpython",
        3,
        12,
        false,
        r#"ID="ubuntu"
VERSION_ID=24.04
"#
    ));
    const CHILD: &str = "GZ_SIM_PYTHON_RUNTIME_ADMISSION_CHILD";
    if let Some(value) = std::env::var_os(CHILD) {
        assert_eq!(value, "isolated-runtime-policy");
        Python::initialize();
        Python::attach(|py| {
            let globals = PyDict::new(py);
            py.run(c"import sys, sysconfig, types\nsaved_impl = sys.implementation\nsaved_version = sys.version_info\nsaved_config = sysconfig.get_config_var\nsaved_sys = sys.modules['sys']\nsaved_sysconfig = sys.modules['sysconfig']", Some(&globals), None).unwrap();
            runtime::admit(py).unwrap();
            for (mutation, expected) in [
                (
                    "sys.implementation = types.SimpleNamespace(name='pypy')",
                    "import",
                ),
                (
                    "sys.implementation = types.SimpleNamespace(name=42)",
                    "type",
                ),
                ("sys.implementation = types.SimpleNamespace()", "attribute"),
                ("del sys.implementation", "attribute"),
                ("del sys.version_info", "attribute"),
                (
                    "sys.version_info = types.SimpleNamespace(minor=12)",
                    "attribute",
                ),
                (
                    "sys.version_info = types.SimpleNamespace(major=3)",
                    "attribute",
                ),
                (
                    "sys.version_info = types.SimpleNamespace(major=256, minor=12)",
                    "overflow",
                ),
                (
                    "sys.version_info = types.SimpleNamespace(major=3, minor='12')",
                    "type",
                ),
                (
                    "sys.version_info = types.SimpleNamespace(major=3, minor=13)",
                    "import",
                ),
                ("sysconfig.get_config_var = lambda name: 1", "import"),
                (
                    "sysconfig.get_config_var = lambda name: 'not-an-integer'",
                    "type",
                ),
                (
                    "def bad(name):\n    raise LookupError('metadata failure')\nsysconfig.get_config_var = bad",
                    "lookup",
                ),
                ("sys.modules['sysconfig'] = None", "import"),
                ("sys.modules['sys'] = None", "import"),
            ] {
                py.run(&CString::new(mutation).unwrap(), Some(&globals), None)
                    .unwrap();
                let module = PyModule::new(py, "runtime_refusal_probe").unwrap();
                let error = _gz_sim_rs(&module).unwrap_err();
                let correct = match expected {
                    "import" => error.is_instance_of::<pyo3::exceptions::PyImportError>(py),
                    "type" => error.is_instance_of::<pyo3::exceptions::PyTypeError>(py),
                    "attribute" => error.is_instance_of::<pyo3::exceptions::PyAttributeError>(py),
                    "overflow" => error.is_instance_of::<pyo3::exceptions::PyOverflowError>(py),
                    "lookup" => error.is_instance_of::<pyo3::exceptions::PyLookupError>(py),
                    _ => unreachable!("closed test case table"),
                };
                assert!(correct, "{mutation}: {error}");
                assert!(!module.hasattr("ServerConfig").unwrap());
                assert!(!module.hasattr("Server").unwrap());
                py.run(c"sys.implementation = saved_impl\nsys.version_info = saved_version\nsysconfig.get_config_var = saved_config\nsys.modules['sys'] = saved_sys\nsys.modules['sysconfig'] = saved_sysconfig", Some(&globals), None).unwrap();
                runtime::admit(py).unwrap();
            }
            let module = PyModule::new(py, "runtime_recovered_probe").unwrap();
            _gz_sim_rs(&module).unwrap();
            assert!(module.hasattr("ServerConfig").unwrap());
            assert!(module.hasattr("Server").unwrap());
        });
        return;
    }

    // Reuse the maintained timeout/output/process-group/reap owner. The parent
    // never mutates sys metadata or its process environment; only the child copy
    // receives the marker. Keep LLVM_PROFILE_FILE so actual child coverage is
    // retained by the existing normal harness.
    let directory =
        std::env::temp_dir().join(format!("gz-python-runtime-{}", uuid::Uuid::new_v4()));
    std::fs::create_dir(&directory).unwrap();
    let executable = std::env::current_exe().unwrap();
    // Run the maintained owner in an actual Python main thread: signal.signal
    // cannot be assumed to work in an arbitrary Rust unit-test worker thread.
    // timeout supplies the supervisor's own outer bound; TERM lets the helper
    // retire/reap its child before the delayed KILL fallback.
    let supervisor = r#"
import os, pathlib, sys
namespace = {'__name__': 'runtime_process_owner', '__file__': 'profile_process.py'}
exec(compile(sys.argv[1], 'profile_process.py', 'exec', dont_inherit=True), namespace)
environment = os.environ.copy()
environment['GZ_SIM_PYTHON_RUNTIME_ADMISSION_CHILD'] = 'isolated-runtime-policy'
result = namespace['run'](
    [sys.argv[2], '--exact', 'tests::runtime_initializer_refusals_are_isolated_from_parallel_interpreters', '--nocapture', '--test-threads=1'],
    cwd=sys.argv[3], env=environment, directory=pathlib.Path(sys.argv[4]),
    label='runtime-child', timeout=30, output_limit=32768)
sys.stdout.write(result.stdout)
sys.stderr.write(result.stderr)
raise SystemExit(result.returncode)
"#;
    let outcome = std::process::Command::new("/usr/bin/timeout")
        .args([
            "--signal=TERM",
            "--kill-after=15s",
            "45s",
            "/usr/bin/python3",
            "-I",
            "-B",
            "-c",
            supervisor,
        ])
        .arg(include_str!("../../../scripts/profile_process.py"))
        .arg(&executable)
        .arg(env!("CARGO_MANIFEST_DIR"))
        .arg(&directory)
        .output()
        .unwrap();
    // The maintained helper caps each child channel. The small supervisor only
    // copies those bounded channels or reports its own ordinary exception.
    assert!(outcome.stdout.len() <= 64 * 1024 && outcome.stderr.len() <= 64 * 1024);
    let stdout = String::from_utf8(outcome.stdout).unwrap();
    let stderr = String::from_utf8(outcome.stderr).unwrap();
    assert!(
        outcome.status.success(),
        "{stdout}\n{stderr}\nretained at {}",
        directory.display()
    );
    assert!(
        stdout.contains("test result: ok. 1 passed; 0 failed; 0 ignored;"),
        "{stdout}"
    );
    assert!(stderr.is_empty(), "{stderr}");
    std::fs::remove_dir_all(&directory).unwrap();
}

#[test]
fn real_shutdown_transport_error_preserves_the_owned_registered_world() {
    let server = ServerOwner::new(EMPTY.into()).unwrap();
    // No run/prepare_run precedes shutdown: the maintained constructor starts
    // with root_clock None. Keep the real Server in Some to exercise propagation
    // of its transport error rather than the wrapper's already-covered None.
    {
        let mut guard = server.0.get().unwrap();
        let actual = guard.as_mut().unwrap();
        assert!(!actual.is_shutdown());
        actual.shutdown();
        assert!(actual.is_shutdown());
    }
    let before = iteration(&server);
    let counters = format!("{:?}", server.0.get().unwrap().as_ref().unwrap().counters());
    assert!(server.has_entity("empty_world", 0).unwrap());
    assert!(matches!(
        server.run(true, 1, false),
        Err(Error::Runtime(message))
            if message == "Zenoh world endpoint: root clock preparation unavailable"
    ));
    assert_eq!(iteration(&server), before);
    {
        let guard = server.0.get().unwrap();
        let actual = guard.as_ref().unwrap();
        assert!(actual.is_shutdown());
        assert_eq!(format!("{:?}", actual.counters()), counters);
        assert_eq!(actual.simulation().elapsed(), Duration::ZERO);
    }
    assert!(server.has_entity("empty_world", 0).unwrap());
    server.ensure_open().unwrap();
    server.close().unwrap();
    server.close().unwrap();
    assert!(server.0.get().unwrap().is_none());
    assert!(
        matches!(server.ensure_open(), Err(Error::Runtime(message)) if message == "server is closed")
    );
}

#[test]
fn real_server_timestamp_range_error_precedes_any_core_time_advance() {
    // This is the existing public Core/Server huge-duration premise, not a
    // made-up setter or solver. The real Server rejects the future protobuf
    // timestamp in validate_steps before calling Simulation::tick.
    let mut simulation = gz_sim_core::Simulation::new(Duration::MAX).unwrap();
    simulation.set_paused(false);
    let server = boundary_owner(simulation);
    let before = iteration(&server);
    let counters = format!("{:?}", server.0.get().unwrap().as_ref().unwrap().counters());
    assert_eq!(before.iteration, 0);
    assert_eq!(before.sim_time, Duration::ZERO);
    assert!(matches!(
        server.run(true, 1, false),
        Err(Error::Runtime(message))
            if message == "timestamp exceeds the signed protobuf seconds range"
    ));
    assert_eq!(iteration(&server), before);
    {
        let guard = server.0.get().unwrap();
        let actual = guard.as_ref().unwrap();
        assert!(!actual.is_shutdown());
        assert_eq!(actual.simulation().elapsed(), Duration::ZERO);
        assert_eq!(actual.simulation().step_duration(), Duration::MAX);
        assert!(!actual.simulation().is_paused());
        assert_eq!(format!("{:?}", actual.counters()), counters);
    }
    server.ensure_open().unwrap();
    server.close().unwrap();
    server.close().unwrap();
    assert!(server.0.get().unwrap().is_none());
    assert!(
        matches!(server.ensure_open(), Err(Error::Runtime(message)) if message == "server is closed")
    );
}
