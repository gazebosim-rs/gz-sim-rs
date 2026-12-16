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
import subprocess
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
    def renderer_group_fixture(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name).resolve()
        target = root / 'target/coverage'
        prepared = []
        roots = {'primary': [], 'cli': [], 'scene': []}

        def artifact(package, name, kind, test):
            base = root / 'crates' / package
            source = base / ('src/main.rs' if kind == 'bin' else f'{kind}/{name}.rs')
            source.parent.mkdir(parents=True, exist_ok=True)
            source.write_text('// synthetic Cargo identity; never compiled\n')
            manifest = base / 'Cargo.toml'
            manifest.write_text(f'[package]\nname="{package}"\nversion="0.1.0"\n')
            binary = target / (package + '-' + name + ('-test' if test else ''))
            binary.parent.mkdir(parents=True, exist_ok=True)
            binary.write_bytes(b'\x7fELF' + name.encode())
            binary.chmod(0o700)
            return {'reason': 'compiler-artifact', 'package_id': 'path+' + base.as_uri() + '#0.1.0',
                    'manifest_path': str(manifest), 'target': {'name': name, 'kind': [kind],
                        'crate_types': ['bin'] if kind == 'bin' else ['lib'], 'src_path': str(source)},
                    'profile': {'test': test}, 'features': ['rgb-camera'] if package == 'gz-sim-cli' else [],
                    'executable': str(binary), 'filenames': [str(binary)], 'fresh': False}

        for package, group in (('gz-sim-cli', 'cli'), ('gz-sim-scene', 'scene')):
            library = artifact(package, package.replace('-', '_'), 'lib', True)
            prepared.append(library)
            roots['primary'].append(library)
            for kind, name in (('test', group + '_native'), ('example', group + '_demo')):
                row = artifact(package, name, kind, True)
                prepared.append(row)
                roots[group].append(row)
        for package, name in (('gz-sim-cli', 'gz-sim-rs'), ('gz-render-worker', 'gz-render-worker')):
            prepared.append(artifact(package, name, 'bin', False))
        dependency = artifact('gz-render-protocol', 'gz_render_protocol', 'lib', False)
        dependency['executable'] = None
        prepared.append(dependency)
        common = [row for row in prepared if not row['profile']['test']]
        output = root / 'profile'
        output.mkdir()
        command = ['cargo', 'test', '--locked', '--workspace', '--all-targets', '--no-fail-fast',
                   '--features', 'gz-sim-cli/rgb-camera', '--message-format=json', '--config',
                   'target.x86_64-unknown-linux-gnu.runner=["/owned/coverage-test-runner"]',
                   '--', '--nocapture']
        env = {'CARGO_TARGET_DIR': str(target), 'LLVM_PROFILE_FILE': str(output / 'raw/%p-%m.profraw'),
               'GZ_RENDER_CLI_PATH': common[0]['executable'],
               'GZ_RENDER_WORKER_PATH': common[1]['executable'],
               'GZ_RENDER_EXECUTABLES_JSON': 'unchanged prepared executable binding'}
        return root, output, target, prepared, common, roots, command, env

    def renderer_group_run(self, fixture, mutation=None, failed_group=None):
        root, output, _, prepared, common, roots, expected_command, env = fixture
        calls = []

        def run(command, **kwargs):
            group = kwargs['label'].removeprefix('tests-')
            calls.append(group)
            self.assertEqual(kwargs['cwd'], root)
            self.assertIsNot(kwargs['env'], env)
            self.assertEqual(kwargs['env'], env)
            self.assertEqual(kwargs['directory'], output)
            selectors = {'primary': ['--lib'],
                         'cli': ['--example', 'cli_demo', '--test', 'cli_native'],
                         'scene': ['--example', 'scene_demo', '--test', 'scene_native']}
            base = [arg for arg in expected_command[:-2] if arg != '--all-targets']
            self.assertEqual(command, base + selectors[group] + ['--', '--nocapture'])
            rows = json.loads(json.dumps(common + roots[group]))
            for row in rows:
                row['fresh'] = True
            if mutation is not None:
                mutation(group, rows)
            status = 7 if group == failed_group else 0
            stdout = '\n'.join(map(json.dumps, rows)) + '\n' + f'{group}: actual libtest output\n'
            stderr = f'{group}: original stderr\n'
            for stream, text in (('stdout', stdout), ('stderr', stderr)):
                (output / f'tests-{group}.{stream}').write_text(text)
            return subprocess.CompletedProcess(command, status, stdout, stderr)

        with patch.object(verify, 'ROOT', root), patch.object(verify.profile_process, 'run', side_effect=run):
            result = verify.headless_test_execution(expected_command, '\n'.join(map(json.dumps, prepared)),
                                                  output, env, profile='renderer')
        return result, calls

    def test_renderer_groups_preserve_tail_runner_and_complete_actual_artifact_union(self):
        fixture = self.renderer_group_fixture()
        root, output, target, prepared, _, roots, command, _ = fixture
        result, calls = self.renderer_group_run(fixture)
        self.assertCountEqual(calls, ['primary', 'cli', 'scene'])
        calls = ['primary', 'cli', 'scene']
        self.assertEqual(result.returncode, 0)
        plan = json.loads((output / 'renderer-test-groups.json').read_text())
        self.assertEqual([item['name'] for item in plan], calls)
        self.assertEqual([item['test_executables'] for item in plan],
                         [sorted(row['executable'] for row in roots[name]) for name in calls])
        self.assertEqual([item['command'][-2:] for item in plan], [['--', '--nocapture']] * 3)
        for stream in ('stdout', 'stderr'):
            expected = ''.join((output / f'tests-{name}.{stream}').read_text() for name in calls)
            self.assertEqual(getattr(result, stream), expected)
            self.assertEqual((output / f'tests.{stream}').read_text(), expected)
        actual = verify.cargo_build_rows(result.cargo_stdout)
        identity = lambda row: {key: value for key, value in row.items() if key != 'fresh'}
        canonical_key = lambda row: json.dumps(row, sort_keys=True)
        self.assertEqual(sorted(map(identity, actual), key=canonical_key),
                         sorted(map(identity, prepared), key=canonical_key))
        self.assertEqual(len(actual), len(prepared))
        with patch.object(verify, 'ROOT', root):
            bound = verify.renderer_executables('\n'.join(map(json.dumps, prepared)), target)
            verify.same_renderer_executables(bound, verify.renderer_executables(result.cargo_stdout, target))
            with self.assertRaisesRegex(ValueError, 'renderer executable binding'):
                verify.renderer_executables(result.stdout, target)
            binary = Path(bound['gz-sim-rs']['cargo_artifact']['executable'])
            binary.write_bytes(binary.read_bytes() + b'changed after execution')
            with self.assertRaisesRegex(ValueError, 'changed between'):
                verify.same_renderer_executables(bound, verify.renderer_executables(result.cargo_stdout, target))

    def test_renderer_groups_reject_missing_extra_drifted_and_duplicate_records(self):
        def missing_root(group, rows):
            if group == 'cli':
                rows.pop()

        def missing_dependency(group, rows):
            rows[:] = [row for row in rows if row['executable'] is not None]

        def extra(group, rows):
            if group == 'primary':
                extra_row = json.loads(json.dumps(rows[0]))
                extra_row['package_id'] += '-unprepared'
                rows.append(extra_row)

        def drift(group, rows):
            if group == 'scene':
                rows[0]['features'].append('unprepared-feature')

        def duplicate(group, rows):
            if group == 'primary':
                rows.append(json.loads(json.dumps(rows[0])))

        for mutate in (missing_root, missing_dependency, extra, drift, duplicate):
            with self.subTest(mutation=mutate.__name__), self.assertRaises(ValueError):
                self.renderer_group_run(self.renderer_group_fixture(), mutation=mutate)

    def test_renderer_groups_collect_remaining_original_channels_after_nonzero_exit(self):
        fixture = self.renderer_group_fixture()
        result, calls = self.renderer_group_run(fixture, failed_group='primary')
        self.assertEqual(result.returncode, 7)
        self.assertCountEqual(calls, ['primary', 'cli', 'scene'])
        calls = ['primary', 'cli', 'scene']
        for group in calls:
            self.assertIn(f'{group}: actual libtest output', result.stdout)
            self.assertIn(f'{group}: original stderr', result.stderr)
        self.assertFalse(getattr(result, 'cargo_stdout', ''))

    def test_renderer_groups_refuse_unreviewed_harness_tails_before_child_start(self):
        root, output, _, prepared, _, _, command, env = self.renderer_group_fixture()
        for tail in (['--', '--ignored'], ['--', '--nocapture', '--skip', 'physics']):
            with self.subTest(tail=tail), patch.object(verify, 'ROOT', root), patch.object(verify.profile_process, 'run') as child:
                with self.assertRaises(ValueError):
                    verify.headless_test_execution(command[:-2] + tail,
                                                  '\n'.join(map(json.dumps, prepared)), output, env,
                                                  profile='renderer')
                child.assert_not_called()

    def test_renderer_profile_selects_grouped_execution_with_actual_prepared_bindings(self):
        root, output, _, prepared, _, _, command, _ = self.renderer_group_fixture()
        output.rmdir()
        build = subprocess.CompletedProcess(command, 0, '\n'.join(map(json.dumps, prepared)), 'build stderr')
        failure = subprocess.CompletedProcess(command, 3, 'all three group channels', 'failed tests')
        crates = {package: [root / 'crates' / package / 'src/main.rs']
                  for package in ('gz-sim-cli', 'gz-sim-scene', 'gz-render-worker')}
        (root / 'crates/gz-sim-scene/src').mkdir()
        (root / 'crates/gz-sim-scene/src/main.rs').write_text('// synthetic scene source; never compiled\n')
        base = command[:command.index('--message-format=json')]
        admissions = []
        def compile_owned(*args, **kwargs):
            admissions.append('runner')
        def build_owned(*args, **kwargs):
            admissions.append('cold-build')
            return build
        with patch.object(verify, 'available_processors', return_value=2), patch.object(verify, 'ROOT', root), patch.object(verify, 'run', side_effect=compile_owned) as compile_runner, patch.object(
                verify.profile_process, 'run', side_effect=build_owned) as owner, patch.object(
                verify, 'headless_test_execution', return_value=failure) as grouped, patch.object(
                verify, 'qualify_profile_workloads', return_value=([], None)):
            with self.assertRaises(subprocess.CalledProcessError) as error:
                verify.profile_coverage('renderer', crates, base, output, {}, root / 'wrapper', root,
                                        'rustc\nhost: x86_64-unknown-linux-gnu\n', target=root / 'target/coverage')
        self.assertEqual(error.exception.returncode, 3)
        self.assertEqual(admissions, ['runner', 'cold-build'])
        self.assertEqual(owner.call_count, 1)
        self.assertEqual(owner.call_args.kwargs['label'], 'renderer-build')
        self.assertIn('--no-run', owner.call_args.args[0])
        self.assertEqual(grouped.call_count, 1)
        args = grouped.call_args.args
        self.assertEqual(grouped.call_args.kwargs, {'profile': 'renderer',
                          'runner': (output / 'coverage-test-runner').resolve()})
        self.assertEqual(args[0][-2:], ['--', '--nocapture'])
        self.assertIn('--all-targets', args[0])
        runner = str((output / 'coverage-test-runner').resolve())
        self.assertIn('target.x86_64-unknown-linux-gnu.runner=' + json.dumps([runner]), args[0])
        self.assertEqual(compile_runner.call_args.args[0][-2:], ['-o', runner])
        environment = args[3]
        self.assertEqual(environment['CARGO_PROFILE_TEST_OPT_LEVEL'], '1')
        self.assertEqual(environment['CARGO_PROFILE_TEST_DEBUG_ASSERTIONS'], 'true')
        self.assertEqual(environment['CARGO_PROFILE_TEST_OVERFLOW_CHECKS'], 'true')
        self.assertEqual(environment['CARGO_PROFILE_TEST_CODEGEN_UNITS'], '16')
        self.assertEqual(environment['RUSTC_WORKSPACE_WRAPPER'], str(root / 'wrapper'))
        bindings = json.loads(environment['GZ_RENDER_EXECUTABLES_JSON'])
        self.assertEqual(environment['GZ_RENDER_CLI_PATH'], bindings['gz-sim-rs']['cargo_artifact']['executable'])
        self.assertEqual(environment['GZ_RENDER_WORKER_PATH'], bindings['gz-render-worker']['cargo_artifact']['executable'])
        self.assertEqual((output / 'test-output.log').read_text(), failure.stdout + failure.stderr)

    def coverage_fixture(self, mutate=False):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name) / 'workspace'
        root.mkdir()
        # A real admitted cache is private; do not implicitly create it via
        # wrappers.mkdir(parents=True) using the caller's possibly group-write umask.
        (root / 'target').mkdir(mode=0o700)
        ignore = shutil.ignore_patterns('artifacts', 'target', '__pycache__', '.git')
        worlds = sorted(str(path.relative_to(ROOT)) for path in (ROOT / 'examples').rglob('*.sdf'))
        for name in dict.fromkeys(['Cargo.toml', 'Cargo.lock', 'rust-toolchain.toml', '.cargo',
                                   'scripts', 'planning', 'third_party', 'reference', 'LICENSE', 'NOTICE',
                                   'crates', 'tools/coverage-audit', 'tests/support',
                                   verify.local_release_scope.GPU_REFERENCE, *worlds,
                                   *verify.local_scene_courses.FIXTURES, *verify.PYTHON_WIRE_INPUTS]):
            source, target = ROOT / name, root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            if source.is_dir():
                shutil.copytree(source, target, ignore=ignore)
            else:
                shutil.copyfile(source, target)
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

        def instrumentation(name, crates, command, directory, *args, production_auditor):
            self.assertEqual(production_auditor, root / 'target/production-coverage-audit/release/gz-production-coverage-audit')
            profiles.append(name)
            directory.mkdir(parents=True)
            for filename in ['test-output.log', 'evidence.json', 'summary.json']:
                (directory / filename).write_text('mocked instrumentation; no coverage result\n')
            if mutate and name == 'headless':
                fixture = root / mutate
                fixture.write_bytes(fixture.read_bytes() + b'\n// copied input changed\n')
            return {}, frozenset()

        def execute():
            with ExitStack() as stack:
                stack.enter_context(patch.object(verify, 'ROOT', root))
                stack.enter_context(patch.object(verify, 'run', side_effect=run))
                stack.enter_context(patch.object(verify, 'production_sources', return_value=sources))
                stack.enter_context(patch.object(verify.local_release_scope, 'check_inventory'))
                stack.enter_context(patch.object(verify, 'validate_test_support'))
                stack.enter_context(patch.object(verify, 'check_headless_dependencies'))
                stack.enter_context(patch.object(verify, 'changed_sources', return_value={}))
                stack.enter_context(patch.object(verify, 'profile_coverage', side_effect=instrumentation))
                stack.enter_context(patch.object(verify, 'check_profile_reports', return_value={'scope': 'mocked instrumentation'}))
                stack.enter_context(patch.dict(verify.os.environ, {'RUSTC': '', 'CARGO_BUILD_RUSTC': '', 'RUSTC_WRAPPER': '', 'GZ_VERIFY_BUILD_CACHE': str(root / 'target')}))
                stack.enter_context(redirect_stdout(io.StringIO()))
                verify.coverage()
        return root, profiles, execute

    def test_integrated_coverage_binds_all_clients_and_retains_native_metadata(self):
        # Retain the mixed case's process/world assertions; its old C++
        # client/SDK assertions are cancelled, not transferred to Rust wire proof.
        root, profiles, execute = self.coverage_fixture()
        execute()
        self.assertCountEqual(profiles, ['headless', 'renderer'])
        index = json.loads((root / 'artifacts/coverage/profile-index.json').read_text())
        for name in ('gpu_commanded_tool_world.sdf', 'worlds/local_robot_serial_transfer.sdf',
                     'distributed_stack.sdf'):
            key = 'examples/' + name
            self.assertEqual(index['inputs'][key], digest((root / key).read_bytes()))
        for name in ('scripts/profile_process.py', 'scripts/coverage-test-runner.rs',
                     *verify.WIRE_HELPER_INPUTS, *verify.PYTHON_WIRE_INPUTS):
            self.assertEqual(index['inputs'][name], digest((root / name).read_bytes()))
        self.assertEqual(index['interoperability'], 'wire-protocol')
        self.assertNotIn('zenoh_reference', index)
        self.assertNotIn('scripts/zenoh_runtime_probe.py', index['inputs'])
        self.assertFalse((root / 'artifacts/coverage' / index['run'] / 'zenoh-native-reference.json').exists())

    def test_process_helper_drift_fails_integrated_coverage(self):
        _, profiles, execute = self.coverage_fixture(mutate='scripts/profile_process.py')
        with self.assertRaisesRegex(ValueError, 'verification inputs changed between profiles'):
            execute()
        self.assertCountEqual(profiles, ['headless', 'renderer'])

    def test_runner_source_drift_fails_integrated_coverage(self):
        _, profiles, execute = self.coverage_fixture(mutate='scripts/coverage-test-runner.rs')
        with self.assertRaisesRegex(ValueError, 'verification inputs changed between profiles'):
            execute()
        self.assertCountEqual(profiles, ['headless', 'renderer'])

    def test_wire_peer_source_drift_fails_integrated_coverage(self):
        for source in verify.WIRE_HELPER_INPUTS:
            _, profiles, execute = self.coverage_fixture(mutate=source)
            with self.subTest(source=source), self.assertRaisesRegex(ValueError, 'verification inputs changed between profiles'):
                execute()
            self.assertCountEqual(profiles, ['headless', 'renderer'])

    def test_python_wire_client_source_drift_fails_integrated_coverage(self):
        _, profiles, execute = self.coverage_fixture(
            mutate='examples/python-wire-client/client.py')
        with self.assertRaisesRegex(ValueError, 'verification inputs changed between profiles'):
            execute()
        self.assertCountEqual(profiles, ['headless', 'renderer'])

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
            (base / 'cargo-metadata.json').write_text(json.dumps({'packages': [{
                'id': 'synthetic-' + profile, 'name': 'retention-control', 'version': '0.1.0'}]}))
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
            retained = json.loads((output / 'stage-result.json').read_text())['artifacts_sha256']
            for profile in ('headless', 'renderer'):
                metadata = Path(run.name) / profile / 'cargo-metadata.json'
                blob = (coverage / metadata).read_bytes()
                self.assertEqual((output / metadata).read_bytes(), blob)
                self.assertEqual(retained[metadata.as_posix()], digest(blob))
            self.assertEqual(json.loads((output / 'profile-index.json').read_text())['interoperability'],
                             'wire-protocol')
            self.assertFalse((output / 'zenoh-native-reference.json').exists())
        # Retention deliberately hard-links completed evidence on this device.
        # Each rejection needs fresh single-owner inputs, not a second attempt
        # to retain or mutate the already preserved successful evidence.
        for defect, expected in (
                ('missing', 'missing retained profile evidence'),
                ('retired', r'retired C\+\+ interoperability')):
            root, candidate, coverage, _, index = self.staged_fixture()
            if defect == 'missing':
                index.pop('interoperability')
            else:
                index['zenoh_reference'] = {'scope': 'retired C++ metadata; not a current input'}
            (coverage / 'profile-index.json').write_text(json.dumps(index))
            with self.subTest(defect=defect), patch.object(verify, 'ROOT', root), redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(ValueError, expected):
                    verify.retain_staged_evidence('b' * 40, candidate, 'passed')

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
