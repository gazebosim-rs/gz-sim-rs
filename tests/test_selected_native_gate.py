# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Wire-only verifier input and retention controls; historical filename retained.

External compilation/instrumentation is mocked. Mutations affect only copied
Sources and synthetic records. No C++ SDK, peer or provenance is selected.
"""
from contextlib import ExitStack, redirect_stdout
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import shutil
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('selected_native_verify', ROOT / 'scripts/verify.py')
verify = importlib.util.module_from_spec(spec)
spec.loader.exec_module(verify)


def digest(data):
    return hashlib.sha256(data).hexdigest()


class SelectedNativeGate(unittest.TestCase):
    def coverage_fixture(self, mutate=False):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name) / 'workspace'
        root.mkdir()
        ignore = shutil.ignore_patterns('artifacts', 'target', '__pycache__', '.git')
        worlds = sorted(str(path.relative_to(ROOT)) for path in (ROOT / 'examples').rglob('*.sdf'))
        for name in dict.fromkeys(['Cargo.toml', 'Cargo.lock', 'rust-toolchain.toml', '.cargo',
                                   'scripts', 'planning', 'third_party', 'reference', 'LICENSE', 'NOTICE',
                                   'crates', 'python', 'tools/coverage-audit', 'tests/support',
                                   verify.local_release_scope.GPU_REFERENCE, *worlds,
                                   *verify.local_scene_courses.FIXTURES]):
            source, target = ROOT / name, root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            if source.is_dir():
                shutil.copytree(source, target, ignore=ignore)
            else:
                shutil.copyfile(source, target)
        # Synthetic Python input custody only, never host metadata or a build.
        admission = {'directory': str(root / 'artifacts/coverage/python-binding-synthetic'),
                     'inputs': {name: digest((root / name).read_bytes())
                                for name in verify.python_binding_build.INPUTS},
                     'pre': {'scope': 'synthetic prerequisite; no metadata command'}}
        python_projection = verify.python_binding_build.projection(admission)
        crates = verify.RENDER_PACKAGES | {'gz-sim-core', 'gz-sim-scene', 'gz-sim-cli',
                                          'gz-sim-proto', 'gz-sim-server'}
        sources = {}
        for name in crates:
            path = root / 'crates' / name / 'src/gate_control.rs'
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('// temporary source identity fixture, never compiled\n')
            sources[name] = [path]
        metadata = {'workspace_members': ['fixture'], 'packages': [
            {'id': 'fixture', 'manifest_path': str(root / 'crates/gz-sim-server/Cargo.toml')}]}
        version = 'rustc 1.97.1 (mocked gate control)\nrelease: 1.97.1\nhost: x86_64-unknown-linux-gnu\n'

        def run(command, **kwargs):
            if command[:2] == ['cargo', 'metadata']:
                return SimpleNamespace(stdout=json.dumps(metadata))
            if command[:2] in (['cargo', 'test'], ['cargo', 'build']):
                self.assertEqual(command[2:], [
                    '--locked', '--release', '--manifest-path', str(root / 'tools/coverage-audit/Cargo.toml'),
                    '--target-dir', str(root / 'target/production-coverage-audit'),
                ])
                return SimpleNamespace(returncode=0)
            if command == ['rustc', '--print', 'sysroot']:
                return SimpleNamespace(stdout='/not-executed/toolchain\n')
            if command == ['rustc', '-vV']:
                return SimpleNamespace(stdout=version)
            raise AssertionError('unexpected external command: ' + repr(command))

        profiles = []

        def instrumentation(name, crates, command, directory, *args, production_auditor, python_binding=None):
            self.assertEqual(production_auditor, root / 'target/production-coverage-audit/release/gz-production-coverage-audit')
            self.assertEqual(python_binding, python_projection)
            profiles.append(name)
            directory.mkdir(parents=True)
            for filename in ['test-output.log', 'evidence.json', 'summary.json']:
                (directory / filename).write_text('mocked instrumentation; no coverage result\n')
            if mutate and len(profiles) == 1:
                fixture = root / mutate
                fixture.write_bytes(fixture.read_bytes() + b'\n// copied input changed\n')
            return {}, frozenset()

        def execute():
            with ExitStack() as stack:
                stack.enter_context(patch.object(verify, 'ROOT', root))
                stack.enter_context(patch.object(verify, 'run', side_effect=run))
                stack.enter_context(patch.object(verify, 'production_sources', return_value=sources))
                stack.enter_context(patch.object(verify.local_release_scope, 'check_inventory'))
                stack.enter_context(patch.object(verify.python_binding_build, 'recheck'))
                stack.enter_context(patch.object(verify, 'validate_test_support'))
                stack.enter_context(patch.object(verify, 'check_headless_dependencies'))
                stack.enter_context(patch.object(verify, 'changed_sources', return_value={}))
                stack.enter_context(patch.object(verify, 'profile_coverage', side_effect=instrumentation))
                stack.enter_context(patch.object(verify, 'check_profile_reports', return_value={'scope': 'mocked instrumentation'}))
                stack.enter_context(patch.dict(verify.os.environ, {'RUSTC': '', 'CARGO_BUILD_RUSTC': '', 'RUSTC_WRAPPER': ''}))
                stack.enter_context(redirect_stdout(io.StringIO()))
                verify.coverage(python_admission=admission)
        return root, profiles, execute

    def test_python_admission_failure_precedes_every_workspace_cargo_command(self):
        with patch.object(verify.local_release_scope, 'check_upstream_port_history'), \
             patch.object(verify.sys, 'argv', ['verify.py']), \
             patch.object(verify.python_binding_build, 'normal_environment',
                          return_value={'PYO3_PYTHON': '/usr/bin/python3.12'}), \
             patch.object(verify.python_binding_build, 'admit',
                          side_effect=ValueError('synthetic SDK refusal')), \
             patch.object(verify, 'run') as run, \
             patch.object(verify, 'checks') as checks, \
             patch.dict(verify.os.environ):
            with self.assertRaisesRegex(ValueError, 'synthetic SDK refusal'):
                verify.main()
        run.assert_not_called()
        checks.assert_not_called()

    def test_renderer_companion_keeps_independent_python_admission_and_final_custody(self):
        admission = {'state': 'PYTHON_BINDING_ADMITTED_BUILD_INPUTS'}
        with patch.object(verify.local_release_scope, 'check_upstream_port_history'), \
             patch.object(verify.sys, 'argv', ['verify.py', '--renderer-companion']), \
             patch.object(verify.python_binding_build, 'normal_environment',
                          return_value={'PYO3_PYTHON': '/usr/bin/python3.12'}), \
             patch.object(verify.python_binding_build, 'admit', return_value=admission) as admit, \
             patch.object(verify.python_binding_build, 'finish') as finish, \
             patch.object(verify, 'coverage') as coverage, \
             patch.object(verify, 'run') as run, \
             patch.dict(verify.os.environ):
            verify.main()
        admit.assert_called_once()
        coverage.assert_called_once_with(None, renderer_companion=True, python_admission=admission)
        finish.assert_called_once_with(verify.ROOT, admission, verify.os.environ)
        run.assert_not_called()

    def test_missing_python_custody_cannot_reach_native_selection(self):
        # The historical identifier now protects the stronger no-Cargo boundary.
        with patch.object(verify, 'run') as run:
            with self.assertRaisesRegex(ValueError, 'admission must precede workspace Cargo'):
                verify.coverage()
        run.assert_not_called()

    def test_integrated_coverage_binds_all_clients_and_retains_native_metadata(self):
        # Retain the mixed case's Python/process/world assertions; its old C++
        # client/SDK assertions are cancelled, not transferred to Rust wire proof.
        root, profiles, execute = self.coverage_fixture()
        execute()
        self.assertEqual(profiles, ['headless', 'renderer'])
        index = json.loads((root / 'artifacts/coverage/profile-index.json').read_text())
        for name in ('gpu_commanded_tool_world.sdf', 'worlds/local_robot_serial_transfer.sdf',
                     'distributed_stack.sdf'):
            key = 'examples/' + name
            self.assertEqual(index['inputs'][key], digest((root / key).read_bytes()))
        for name in verify.python_binding_build.INPUTS:
            self.assertEqual(index['inputs'][name], digest((root / name).read_bytes()))
        self.assertEqual(index['python_binding']['directory'], 'python-binding-synthetic')
        for name in ('scripts/profile_process.py', 'scripts/coverage-test-runner.rs',
                     *verify.WIRE_HELPER_INPUTS):
            self.assertEqual(index['inputs'][name], digest((root / name).read_bytes()))
        self.assertEqual(index['interoperability'], 'wire-protocol')
        self.assertNotIn('zenoh_reference', index)
        self.assertNotIn('scripts/zenoh_runtime_probe.py', index['inputs'])
        self.assertFalse((root / 'artifacts/coverage' / index['run'] / 'zenoh-native-reference.json').exists())

    def test_process_helper_drift_fails_integrated_coverage(self):
        _, profiles, execute = self.coverage_fixture(mutate='scripts/profile_process.py')
        with self.assertRaisesRegex(ValueError, 'verification inputs changed between profiles'):
            execute()
        self.assertEqual(profiles, ['headless', 'renderer'])

    def test_runner_source_drift_fails_integrated_coverage(self):
        _, profiles, execute = self.coverage_fixture(mutate='scripts/coverage-test-runner.rs')
        with self.assertRaisesRegex(ValueError, 'verification inputs changed between profiles'):
            execute()
        self.assertEqual(profiles, ['headless', 'renderer'])

    def test_wire_peer_source_drift_fails_integrated_coverage(self):
        for source in verify.WIRE_HELPER_INPUTS:
            _, profiles, execute = self.coverage_fixture(mutate=source)
            with self.subTest(source=source), self.assertRaisesRegex(ValueError, 'verification inputs changed between profiles'):
                execute()
            self.assertEqual(profiles, ['headless', 'renderer'])

    def staged_fixture(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        candidate = root / 'candidate'
        coverage = candidate / 'artifacts/coverage'
        run = coverage / 'profiles-control'
        run.mkdir(parents=True)
        (candidate / 'planning').mkdir()
        shutil.copyfile(ROOT / 'planning/coverage-profiles.json', candidate / 'planning/coverage-profiles.json')
        index = {'run': run.name, 'profiles': ['headless', 'renderer'],
                 'interoperability': 'wire-protocol', 'inputs': {}}
        for name in ('scripts/profile_process.py', *verify.WIRE_HELPER_INPUTS):
            helper = candidate / name
            helper.parent.mkdir(parents=True, exist_ok=True)
            helper.write_text(('#' if helper.suffix == '.py' else '//')
                              + ' synthetic retained Source identity, never executed\n')
            index['inputs'][name] = digest(helper.read_bytes())
        (coverage / 'profile-index.json').write_text(json.dumps(index))
        required = ['test-output.log', 'coverage.json', 'coverage.lcov', 'summary.json',
                    'evidence.json', 'merged.profdata', 'proto-generated.json', 'proto-facade-audit.json',
                    'proto-facade-audit-output.log', 'proto-generated.rs', 'proto-descriptor.pb',
                    'proto-coverage.json', 'coverage-unfiltered.lcov']
        for filename in ['test-output.log', 'evidence.json', 'summary.json']:
            (coverage / filename).write_text('synthetic retention control, not coverage')
        for profile in index['profiles']:
            base = run / profile
            (base / 'raw').mkdir(parents=True)
            for filename in required + (['facade-audit.json', 'renderer-build-output.log'] if profile == 'renderer' else []):
                (base / filename).write_text('synthetic retention control, not coverage')
            (base / 'raw/control.profraw').write_text('not an LLVM profile')
        return root, candidate, coverage, run, index

    def test_missing_or_changed_process_helper_binding_cannot_qualify_retention(self):
        for source in ('scripts/profile_process.py', *verify.WIRE_HELPER_INPUTS):
            alterations = ('missing', 'changed', 'missing_file', 'dangling_symlink')
            if source in verify.WIRE_HELPER_INPUTS:
                alterations += ('missing_both',)
            for alteration in alterations:
                root, candidate, coverage, _, index = self.staged_fixture()
                helper = candidate / source
                if alteration == 'missing_both':
                    index['inputs'].pop(source)
                    helper.unlink()
                elif alteration == 'missing':
                    index['inputs'].pop(source)
                elif alteration == 'changed':
                    helper.write_text('# changed source\n')
                else:
                    helper.unlink()
                    if alteration == 'dangling_symlink':
                        helper.symlink_to(candidate / 'absent.py')
                (coverage / 'profile-index.json').write_text(json.dumps(index))
                with self.subTest(source=source, alteration=alteration), patch.object(verify, 'ROOT', root), redirect_stdout(io.StringIO()):
                    with self.assertRaisesRegex(ValueError, 'missing retained profile evidence'):
                        verify.retain_staged_evidence('a' * 40, candidate, 'passed')

    def test_current_candidate_requires_the_recorded_runner_source(self):
        root, candidate, coverage, _, index = self.staged_fixture()
        source = 'scripts/coverage-test-runner.rs'
        (candidate / source).write_text('// synthetic runner source identity\n')
        index['inputs'][source] = '0' * 64
        (coverage / 'profile-index.json').write_text(json.dumps(index))
        with patch.object(verify, 'ROOT', root), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(ValueError, 'coverage-test-runner input binding'):
                verify.retain_staged_evidence('a' * 40, candidate, 'passed')

    def test_current_stage_retains_clients_and_rejects_missing_metadata_contract(self):
        root, candidate, coverage, run, index = self.staged_fixture()
        with patch.object(verify, 'ROOT', root), redirect_stdout(io.StringIO()):
            verify.retain_staged_evidence('a' * 40, candidate, 'passed')
            output = next((root / 'artifacts/staged').iterdir())
            preparation = Path(run.name) / 'renderer/renderer-build-output.log'
            self.assertEqual((output / preparation).read_bytes(), (coverage / preparation).read_bytes())
            self.assertEqual(json.loads((output / 'profile-index.json').read_text())['interoperability'],
                             'wire-protocol')
            self.assertFalse((output / 'zenoh-native-reference.json').exists())
            index.pop('interoperability')
            (coverage / 'profile-index.json').write_text(json.dumps(index))
            with self.assertRaisesRegex(ValueError, 'missing retained profile evidence'):
                verify.retain_staged_evidence('b' * 40, candidate, 'passed')
            index['interoperability'] = 'wire-protocol'
            index['zenoh_reference'] = {'scope': 'retired C++ metadata; not a current input'}
            (coverage / 'profile-index.json').write_text(json.dumps(index))
            with self.assertRaisesRegex(ValueError, r'retired C\+\+ interoperability'):
                verify.retain_staged_evidence('c' * 40, candidate, 'passed')

    def test_current_rgb_stage_requires_the_renderer_build_output(self):
        root, candidate, _, run, _ = self.staged_fixture()
        (run / 'renderer/renderer-build-output.log').unlink()
        with patch.object(verify, 'ROOT', root), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(ValueError, 'missing retained profile evidence'):
                verify.retain_staged_evidence('a' * 40, candidate, 'passed')
        output = next((root / 'artifacts/staged').iterdir())
        result = json.loads((output / 'stage-result.json').read_text())
        self.assertEqual(result['evidence_state'], 'partial')
        self.assertIn(str(Path(run.name) / 'renderer/renderer-build-output.log'), result['missing_artifacts'])


if __name__ == '__main__':
    unittest.main()
