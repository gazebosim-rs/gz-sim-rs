# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
import json
import os
import re
import shutil
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import local_release_scope as gate


class LocalReleaseScopeTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name).resolve()
        (self.root / "Cargo.lock").write_text("package=[]\n")
        self.covered = gate.UPSTREAM | gate.LOCAL | {"additional-local-physics"}
        self.packages = []
        for name in sorted(self.covered | {gate.TEST_SUPPORT}):
            path = self.root / "crates" / name / "Cargo.toml"
            path.parent.mkdir(parents=True)
            path.touch()
            self.packages.append(dict(name=name, id=name, manifest_path=str(path),
                                      dependencies=[], targets=[], features={}))
        gpu = next(p for p in self.packages if p["name"] == "gz-physics-gpu")
        path = self.root / "crates/gz-physics-gpu/src/bin/gz_pair_worker.rs"
        path.parent.mkdir(parents=True)
        path.touch()
        gpu["targets"].append(dict(name="gz_pair_worker", kind=["bin"], src_path=str(path)))
        self.data = {"workspace_members": [p["id"] for p in self.packages],
                     "packages": self.packages}

    def check(self):
        gate.check_inventory(self.root, self.data, self.covered)

    def test_all_shipped_crates_stay_in_the_inventory(self):
        self.check()
        with self.assertRaisesRegex(ValueError, "union"):
            gate.check_inventory(self.root, self.data, self.covered - {"additional-local-physics"})
        self.data["workspace_members"].remove("gz-physics-gpu")
        with self.assertRaisesRegex(ValueError, "missing required"):
            self.check()

    def test_unregistered_source_and_worker_behind_optional_feature_are_rejected(self):
        path = self.root / "crates" / "forgotten" / "Cargo.toml"
        path.parent.mkdir()
        path.touch()
        with self.assertRaisesRegex(ValueError, "unregistered"):
            self.check()
        path.unlink()
        (self.root / "crates" / gate.WORKER).mkdir()
        with self.assertRaisesRegex(ValueError, "source is present"):
            self.check()
        (self.root / "crates" / gate.WORKER).rmdir()
        self.packages[0]["dependencies"].append(dict(name=gate.WORKER, optional=True))
        with self.assertRaisesRegex(ValueError, "dependency"):
            self.check()

    def test_registered_pressure_cases_are_bound_to_a_real_harness(self):
        source = self.root / gate.SERIAL
        source.parent.mkdir(parents=True, exist_ok=True)
        functions = ["#[test] #[ignore] fn " + name.split("::")[-1] + "() {}"
                     for name in gate.PRESSURE]
        source.write_text("mod carry {mod tests {mod pressure_tests {\n" +
                          "\n".join(functions) + "\n}}}")
        target = self.root / "target"
        target.mkdir()
        exe = target / "fixture"
        raw = self.root / "raw"
        raw.mkdir()
        subprocess.run(["rustc", "--test", "-C", "instrument-coverage", source, "-o", exe], check=True)
        env = dict(os.environ, CARGO_TARGET_DIR=str(target), LLVM_PROFILE_FILE=str(raw / "%p-%m.profraw"))
        items = [dict(profile={"test": True}, target={"src_path": str(source), "kind": ["example"]},
                      executable=str(exe), filenames=[str(exe)])]
        gate.pressure_cases(self.root, self.root, env, items)
        receipt = json.loads((self.root / "local-pressure.json").read_text())
        self.assertEqual(receipt["cases"], list(gate.PRESSURE))
        self.assertEqual(receipt["cells"], gate.pressure_cell_roster())
        self.assertEqual((receipt["workers"], receipt["scenario_count"]), (2, 27))
        gate.check_pressure_receipt(self.root, receipt)
        self.assertEqual([row["command"][1:] for row in receipt["processes"]],
                         [["--ignored", "--exact", "--test-threads=1", name] for name in gate.PRESSURE])
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            gate.pressure_cases(self.root, self.root, env, items * 2)
        with self.assertRaisesRegex(ValueError, "identity"):
            gate.require_cases(f"test other ... ok\ntest result: ok. {len(gate.PRESSURE)} passed; 0 failed; 0 ignored;",
                               gate.PRESSURE)
        for defect in ('missing_cell', 'duplicate_cell', 'aggregate', 'timing', 'force', 'modes',
                       'workers', 'scenario_count', 'missing_process', 'duplicate_process'):
            with self.subTest(defect=defect):
                altered = json.loads(json.dumps(receipt))
                if defect == 'missing_cell': altered['cells'].pop()
                elif defect == 'duplicate_cell': altered['cells'][1] = altered['cells'][0]
                elif defect == 'aggregate':
                    altered['cases'].append('carry::tests::pressure_tests::serial_pressure_matrix_half_ms')
                    altered['processes'].append(dict(altered['processes'][0], case=altered['cases'][-1]))
                elif defect == 'timing': altered['cells'][0]['physics_us'] = 1000
                elif defect == 'force': altered['cells'][1]['pull_force_n'] = 0
                elif defect == 'modes': altered['cells'][0]['modes'] = ['observe', 'guarded', 'guarded']
                elif defect == 'workers': altered['workers'] = 3
                elif defect == 'scenario_count': altered['scenario_count'] = 26
                elif defect == 'missing_process': altered['processes'].pop()
                else: altered['processes'][1] = altered['processes'][0]
                with self.assertRaises(ValueError): gate.check_pressure_receipt(self.root, altered)

    def test_nine_pressure_cells_keep_the_exact_twenty_seven_scenario_contract(self):
        rows = [('half_ms_mu028_n0', 500, 2, 6201, 64, .28, 0),
                ('half_ms_mu028_n6', 500, 2, 6201, 64, .28, 6),
                ('half_ms_mu028_n8', 500, 2, 6201, 64, .28, 8),
                ('half_ms_mu028_n12', 500, 2, 6201, 64, .28, 12),
                ('half_ms_mu035_n8', 500, 2, 6201, 64, .35, 8),
                ('historical_mu028_n0', 1000, 1, 6200, 65, .28, 0),
                ('historical_mu028_n6', 1000, 1, 6200, 65, .28, 6),
                ('historical_mu028_n8', 1000, 1, 6200, 65, .28, 8),
                ('historical_mu028_n12', 1000, 1, 6200, 65, .28, 12)]
        expected = [dict(case='carry::tests::pressure_tests::serial_pressure_'+name,
                         physics_us=physics, control_ms=control, pull_start_ms=start,
                         pull_duration_ms=duration, friction=friction, pull_force_n=force,
                         modes=['observe', 'direct', 'guarded'])
                    for name, physics, control, start, duration, friction, force in rows]
        self.assertEqual(gate.pressure_cell_roster(), expected)
        self.assertEqual(gate.PRESSURE, tuple(row['case'] for row in expected))
        self.assertEqual(len({(row['case'], mode) for row in expected for mode in row['modes']}), 27)
        rust = (ROOT / 'crates/gz-sim-cli/examples/serial_transfer/carry/pressure_tests.rs').read_text()
        wrappers = re.findall(r'fn (serial_pressure_(?:half_ms|historical)_mu\d+_n\d+)\(\)\s*->\s*Result<\(\)>\s*'
                              r'\{\s*pressure_cell\(([^)]*)\)\s*\}', rust)
        self.assertEqual(len(wrappers), 9)
        self.assertEqual({name: tuple(float(value.strip()) for value in arguments.split(','))
                          for name, arguments in wrappers},
                         {'serial_pressure_'+name: tuple(parameters) for name, *parameters in rows})
        cell = rust.split('fn pressure_cell(', 1)[1].split('\nfn pressure_matrix(', 1)[0]
        self.assertEqual(re.findall(r'\(Trial::(\w+),\s*"(\w+)"\)', cell),
                         [('ObserveCarry', 'observe'), ('DirectCarry', 'direct'), ('GuardedCarry', 'guarded')])
        self.assertIn('repeated_clock(&xml,mode,4000,control,Some(cmd))?', re.sub(r'\s+', '', cell))
        repeated = (ROOT / 'crates/gz-sim-cli/examples/serial_transfer/carry/tests.rs').read_text()
        repeated = repeated.split('fn repeated_clock(', 1)[1].split('\n#[test]', 1)[0]
        self.assertIn('letcold=run(&mutsim)?;sim.reset()?;assert_eq!(cold,run(&mutsim)?);',
                      re.sub(r'\s+', '', repeated))

    def pressure_fixture(self, omit_second=False):
        source = self.root / gate.SERIAL
        source.parent.mkdir(parents=True, exist_ok=True)
        names = [name.rsplit('::', 1)[1] for name in gate.PRESSURE]
        body = r'''
use std::io::Write;
fn run_case(name: &str) {
    std::fs::write(format!("{name}.args"), std::env::args().skip(1).collect::<Vec<_>>().join("\n")).unwrap();
    std::fs::write(format!("{name}.ready"), "ready").unwrap();
    if std::env::var_os("PRESSURE_FIXTURE_BARRIER").is_some() {
        let until = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while !(std::path::Path::new("__FIRST__.ready").exists()
             && std::path::Path::new("__SECOND__.ready").exists()) {
            assert!(std::time::Instant::now() < until, "pressure processes did not overlap");
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    }
    writeln!(std::io::stderr(), "original stderr {name}").unwrap();
    assert_ne!(std::env::var("FAIL_PRESSURE_CASE").ok().as_deref(), Some(name));
    std::fs::write(format!("{name}.finished"), "finished").unwrap();
}
'''
        body = body.replace('__FIRST__', names[0]).replace('__SECOND__', names[1])
        functions = ['#[test] #[ignore] fn ' + name + '() { crate::run_case("' + name + '"); }'
                     for name in (names[:1] if omit_second else names)]
        source.write_text(body + '\nmod carry {mod tests {mod pressure_tests {\n' +
                          '\n'.join(functions) + '\n}}}')
        target, raw = self.root / 'target', self.root / 'raw'
        target.mkdir(); raw.mkdir()
        exe = target / 'fixture'
        subprocess.run(['rustc', '--test', '-C', 'instrument-coverage', source, '-o', exe], check=True)
        env = dict(os.environ, CARGO_TARGET_DIR=str(target), LLVM_PROFILE_FILE=str(raw / '%p-%m.profraw'))
        for key in ('PRESSURE_FIXTURE_BARRIER', 'FAIL_PRESSURE_CASE'):
            env.pop(key, None)
        items = [dict(profile={'test': True}, target={'src_path': str(source), 'kind': ['example']},
                      executable=str(exe), filenames=[str(exe)])]
        return env, items

    @unittest.skipIf(gate.profile_process._parallel_process_limit() < 2, 'overlap requires four available CPUs')
    def test_pressure_cells_overlap_two_processes_and_hold_leases_until_all_are_reaped(self):
        env, items = self.pressure_fixture()
        env['PRESSURE_FIXTURE_BARRIER'] = '1'
        processes = []; released = []; active = 0; peak = 0; lock = threading.Lock()
        original_run = gate.profile_process.run
        def observed_run(*args, **kwargs):
            nonlocal active, peak
            def started(process):
                nonlocal active, peak
                with lock:
                    processes.append(process); active += 1; peak = max(peak, active)
            kwargs.update(on_start=started, termination_grace=.05)
            try: return original_run(*args, **kwargs)
            finally:
                with lock: active -= 1
        def reaped(slot):
            self.assertEqual(len(processes), 9)
            self.assertTrue(all(process.returncode == 0 for process in processes))
            self.assertEqual(active, 0)
            released.append(slot)
        with patch.object(gate.profile_process, 'run', side_effect=observed_run):
            gate.pressure_cases(self.root, self.root, env, items, on_reaped=reaped)
        self.assertEqual(peak, 2)
        self.assertEqual(released, [0, 1])
        receipt = json.loads((self.root / 'local-pressure.json').read_text())
        gate.check_pressure_receipt(self.root, receipt)
        self.assertGreaterEqual(receipt['batch_elapsed_seconds'], 0)
        self.assertEqual([row['case'] for row in receipt['processes']], list(gate.PRESSURE))
        for index, case in enumerate(gate.PRESSURE):
            leaf = case.rsplit('::', 1)[1]
            self.assertEqual((self.root / (leaf + '.args')).read_text().splitlines(),
                             ['--ignored', '--exact', '--test-threads=1', case])
            for channel in ('stdout', 'stderr'):
                self.assertIn(case if channel == 'stdout' else 'original stderr ' + leaf,
                              (self.root / f'local-pressure-{index}.{channel}').read_text())
        for channel in ('stdout', 'stderr'):
            combined = (self.root / ('local-pressure.' + channel)).read_text()
            self.assertEqual(combined, ''.join((self.root / f'local-pressure-{i}.{channel}').read_text()
                                               for i in range(len(gate.PRESSURE))))
        original = (self.root / 'local-pressure-1.stderr').read_text()
        (self.root / 'local-pressure-1.stderr').write_text(original + 'changed')
        with self.assertRaisesRegex(ValueError, 'original channel'):
            gate.check_pressure_receipt(self.root, receipt)

    def test_failed_pressure_case_still_runs_the_other_case_and_keeps_original_channels(self):
        env, items = self.pressure_fixture()
        env['FAIL_PRESSURE_CASE'] = gate.PRESSURE[0].rsplit('::', 1)[1]
        released = []
        def reaped(slot):
            self.assertTrue(all((self.root / (case.rsplit('::', 1)[1] + '.ready')).exists() for case in gate.PRESSURE))
            released.append(slot)
        with self.assertRaises(subprocess.CalledProcessError):
            gate.pressure_cases(self.root, self.root, env, items, on_reaped=reaped)
        self.assertEqual(released, [0, 1])
        for index, case in enumerate(gate.PRESSURE):
            leaf = case.rsplit('::', 1)[1]
            self.assertTrue((self.root / (leaf + '.ready')).exists())
            for channel in ('stdout', 'stderr'):
                self.assertIn(case if channel == 'stdout' else 'original stderr ' + leaf,
                              (self.root / f'local-pressure-{index}.{channel}').read_text())
        self.assertFalse((self.root / 'local-pressure.json').exists())
        self.assertIn('test result: FAILED.', (self.root / 'local-pressure-0.stdout').read_text())
        self.assertIn('test result: ok. 1 passed;', (self.root / 'local-pressure-1.stdout').read_text())
        for channel in ('stdout', 'stderr'):
            self.assertEqual((self.root / ('local-pressure.' + channel)).read_text(),
                             ''.join((self.root / f'local-pressure-{i}.{channel}').read_text() for i in range(len(gate.PRESSURE))))

    def test_pressure_pair_refuses_a_zero_case_success_and_incomplete_process_roster(self):
        env, items = self.pressure_fixture(omit_second=True)
        with self.assertRaisesRegex(ValueError, 'summary'):
            gate.pressure_cases(self.root, self.root, env, items)
        self.assertFalse((self.root / 'local-pressure.json').exists())
        self.assertIn('test result: ok. 0 passed;', (self.root / 'local-pressure-1.stdout').read_text())
        required = gate.receipt_files(ROOT, self.root, 'headless')
        for index in range(len(gate.PRESSURE)):
            for channel in ('stdout', 'stderr'):
                self.assertIn(f'local-pressure-{index}.{channel}', required)
        with self.assertRaisesRegex(ValueError, 'roster'):
            gate.check_pressure_receipt(self.root, {'processes': []})

    def test_local_inventory_requires_every_retained_case_and_the_immutable_worker_results(self):
        baseline = json.loads((ROOT / gate.CASE_FILE).read_text())["ports"]
        original = {source: names[:] for source, names in baseline.items()}
        retained = gate.retained_port_cases(ROOT, baseline)
        self.assertEqual(original, baseline)
        self.assertEqual(set(original), set(retained))
        self.assertEqual(sum(map(len, retained.values())), 1085)
        for source, names in original.items():
            self.assertEqual(set(names) - set(retained[source]),
                             set(gate.DISTRIBUTED_CASES) if source == gate.SCENE_LIB else set())
        missing = retained[gate.SCENE_LIB][0]
        baseline[gate.SCENE_LIB].remove(missing)
        with self.assertRaisesRegex(ValueError, "integration scene cases differ"):
            gate.retained_port_cases(ROOT, baseline)
        baseline[gate.SCENE_LIB].append(missing)
        proof = self.root / gate.PORT_PROOF
        shutil.copytree(ROOT / gate.PORT_PROOF, proof)
        with (proof / "scene.stdout").open("a") as log:
            log.write("test invented ... ok\n")
        with self.assertRaisesRegex(ValueError, "integration scene output differs"):
            gate.retained_port_cases(self.root, baseline)

    def test_distributed_case_cannot_return_in_a_local_crate(self):
        source = self.root / "crates/gz-sim-core/moved.rs"
        name = gate.DISTRIBUTED_CASES[0].rsplit("::", 1)[1]
        source.write_text("mod moved { fn " + name + "() {} }")
        with self.assertRaisesRegex(ValueError, "definition returned"):
            self.check()

    def test_all_published_vulkan_cases_are_required_and_new_cases_are_allowed(self):
        reference = json.loads((ROOT / gate.GPU_REFERENCE).read_text())["hardware_targets"]
        receipt = {"targets": [dict(source=r["source"], passed=r["tests"][:]) for r in reference]}
        receipt["targets"][0]["passed"].append("new_local_case")
        gate.check_gpu_roster(ROOT, receipt)
        receipt["targets"][0]["passed"].pop(0)
        with self.assertRaisesRegex(ValueError, "missing Vulkan cases"):
            gate.check_gpu_roster(ROOT, receipt)

    def test_incomplete_stage_keeps_expected_files_and_refuses_external_local_results(self):
        required = gate.receipt_files(ROOT, self.root, "headless")
        for name in ("local-pressure.stdout", "production-coverage.json", "production-selection.json",
                     "local-scene-courses/verified-foot-contacts.json", "registered-local-cases.json",
                     "registered-gz-sim-cli-examples-humanoid_stand.stdout"):
            self.assertIn(name, required)
        (self.root / "local-pressure.stdout").symlink_to(ROOT / "Cargo.toml")
        with self.assertRaisesRegex(ValueError, "unsafe staged local result"):
            gate.receipt_files(ROOT, self.root, "headless")


    def wire_projection_fixture(self):
        historical = json.loads((ROOT / gate.CASE_FILE).read_text())["ports"]
        retained = gate.retained_port_cases(ROOT, historical)
        definitions = {}
        for _, _, name, source in gate.WIRE_PORT_RENAMES:
            definitions.setdefault(source, []).append("fn " + name.rsplit("::", 1)[-1] + "() {}")
        for source, bodies in definitions.items():
            path = self.root / source
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("\n".join(bodies) + "\n")
        return historical, retained

    def test_current_wire_port_projection_is_the_complete_closed_owner_disposition(self):
        historical, retained = self.wire_projection_fixture()
        saved = {source: names[:] for source, names in retained.items()}
        native = "crates/gz-sim-server/tests/native.rs"
        library = "crates/gz-sim-server/src/lib.rs"
        force = "tests::native_force_tests::"
        renames = {
            (native, "cpp_client_observes_light_pose_groups_owned_ids_and_loaded_reset"):
                "wire_client_observes_light_pose_groups_owned_ids_and_loaded_reset",
            (library, force + "real_cpp_publisher_controls_loaded_joint_force_on_all_dynamic_engines"):
                force + "real_wire_publisher_controls_loaded_joint_force_on_all_dynamic_engines",
            (library, force + "unread_native_force_queue_is_discarded_when_subscriptions_restart"):
                force + "unread_wire_force_queue_is_discarded_when_subscriptions_restart",
        }
        sdk = ("mismatched_or_unusable_selected_metadata_is_rejected",
               "selected_metadata_controls_runtime_without_overwriting_case_config")
        cancellations = {(native, "cpp_client_controls_a_real_sdf_world_and_observes_exact_clock_time")}
        cancellations.update((source, prefix + "zenoh_peer::tests::" + name)
                             for source, prefix in ((native, ""), (library, force)) for name in sdk)
        self.assertEqual({(s, old): new for s, old, new, _ in gate.WIRE_PORT_RENAMES}, renames)
        self.assertEqual({(s, old) for s, old, _ in gate.WIRE_PORT_CANCELLATIONS}, cancellations)
        projected = gate.current_wire_port_cases(self.root, retained)
        expected = {source: [renames.get((source, name), name) for name in names
                             if (source, name) not in cancellations]
                    for source, names in retained.items()}
        self.assertEqual(projected, expected)
        self.assertEqual(retained, saved)
        self.assertEqual(sum(map(len, historical.values())), 1087)
        self.assertEqual(sum(map(len, retained.values())), 1085)
        self.assertEqual(sum(map(len, projected.values())), 1080)
        self.assertEqual(len(projected[native]), 2)
        self.assertEqual(len(projected[library]), 494)
        self.assertEqual(gate.case_roster(ROOT, "renderer"),
                         {**json.loads((ROOT / gate.CASE_FILE).read_text())["local"],
                          **gate.current_wire_port_cases(ROOT, retained)})
        accounting = gate.port_accounting(ROOT)
        self.assertEqual(accounting["full_integration_registered"], 1087)
        self.assertEqual(accounting["historical_local_registered_passed"], 1085)
        self.assertEqual(accounting["local_registered_passed"], 1080)
        self.assertEqual(accounting["wire_renames"], [list(row[:3]) for row in gate.WIRE_PORT_RENAMES])
        self.assertEqual(accounting["cancelled_cpp_qualified_occurrences"],
                         [list(row[:2]) for row in gate.WIRE_PORT_CANCELLATIONS])
        self.assertEqual(accounting["cancelled_cpp_physical_bodies"], 3)
        self.assertFalse(accounting["cancelled_work_counted_as_passed"])

    def test_wire_port_projection_refuses_missing_duplicate_and_colliding_ids(self):
        _, retained = self.wire_projection_fixture()
        source, old, new, _ = gate.WIRE_PORT_RENAMES[0]
        for replacement, error in (("absent_historical_case", "missing historical"),
                                   (new, "missing historical")):
            broken = {path: names[:] for path, names in retained.items()}
            broken[source][broken[source].index(old)] = replacement
            with self.subTest(replacement=replacement), self.assertRaisesRegex(ValueError, error):
                gate.current_wire_port_cases(self.root, broken)
        broken = {path: names[:] for path, names in retained.items()}
        broken[source][1] = broken[source][0]
        with self.assertRaisesRegex(ValueError, "duplicate or invalid"):
            gate.current_wire_port_cases(self.root, broken)
        broken = {path: names[:] for path, names in retained.items()}
        router = "the_router_owns_its_bound_tcp_port_until_shutdown"
        broken[source][broken[source].index(router)] = new
        with self.assertRaisesRegex(ValueError, "collision"):
            gate.current_wire_port_cases(self.root, broken)
        broken = {path: names[:] for path, names in retained.items() if path != source}
        with self.assertRaisesRegex(ValueError, "historical local"):
            gate.current_wire_port_cases(self.root, broken)
        broken = {path: names[:] for path, names in retained.items()}
        broken[source] = tuple(broken[source])
        with self.assertRaisesRegex(ValueError, "duplicate or invalid"):
            gate.current_wire_port_cases(self.root, broken)

    def test_wire_port_projection_requires_current_definitions_and_retired_bodies_absent(self):
        _, retained = self.wire_projection_fixture()
        _, old, new, source = gate.WIRE_PORT_RENAMES[0]
        path = self.root / source
        good = path.read_text()
        path.unlink()
        with self.assertRaisesRegex(ValueError, "missing or duplicate current"):
            gate.current_wire_port_cases(self.root, retained)
        path.write_text(good + "fn " + new.rsplit("::", 1)[-1] + "() {}\n")
        with self.assertRaisesRegex(ValueError, "missing or duplicate current"):
            gate.current_wire_port_cases(self.root, retained)
        path.write_text(good + "fn " + old.rsplit("::", 1)[-1] + "() {}\n")
        with self.assertRaisesRegex(ValueError, "stale wire port"):
            gate.current_wire_port_cases(self.root, retained)
        path.write_text(good)
        for _, name, definition in gate.WIRE_PORT_CANCELLATIONS:
            retired = self.root / definition
            original = retired.read_text() if retired.exists() else None
            retired.parent.mkdir(parents=True, exist_ok=True)
            retired.write_text((original or "") + "fn " + name.rsplit("::", 1)[-1] + "() {}\n")
            with self.subTest(case=name), self.assertRaisesRegex(ValueError, "cancelled wire port"):
                gate.current_wire_port_cases(self.root, retained)
            if original is None:
                retired.unlink()
            else:
                retired.write_text(original)

    def test_current_wire_port_receipts_still_require_every_exact_runtime_pass(self):
        _, retained = self.wire_projection_fixture()
        names = gate.current_wire_port_cases(self.root, retained)["crates/gz-sim-server/tests/native.rs"]
        good = "\n".join("test " + name + " ... ok" for name in names)
        summary = "\ntest result: ok. 2 passed; 0 failed; 0 ignored;"
        gate.require_cases(good + summary, names)
        for transcript in ("", "test " + names[0] + " ... ok\n"
                           "test result: ok. 1 passed; 0 failed; 0 ignored;",
                           good + "\ntest result: ok. 2 passed; 0 failed; 1 ignored;"):
            with self.subTest(transcript=transcript), self.assertRaisesRegex(ValueError, "summary"):
                gate.require_cases(transcript, names)
        for body in ("test invented ... ok\ntest " + names[1] + " ... ok",
                     "\n".join("test " + names[0] + " ... ok" for _ in range(2))):
            with self.subTest(body=body), self.assertRaisesRegex(ValueError, "identity"):
                gate.require_cases(body + summary, names)

    def test_current_wire_projection_keeps_the_required_historical_runtime_proof(self):
        _, retained = self.wire_projection_fixture()
        proof = self.root / gate.PORT_PROOF
        shutil.copytree(ROOT / gate.PORT_PROOF, proof)
        original = json.loads((ROOT / gate.CASE_FILE).read_text())["ports"]
        (proof / "summary.json").unlink()
        with self.assertRaises(FileNotFoundError):
            gate.retained_port_cases(self.root, original)
        self.assertEqual(sum(map(len, retained.values())), 1085)
