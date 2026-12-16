# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
import errno
import hashlib
import io
from contextlib import nullcontext, redirect_stderr
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch

VERIFIER = Path(__file__).resolve().parents[1] / 'scripts/verify.py'


class StagedEvidence(unittest.TestCase):
    @staticmethod
    def next_evidence_generation(candidate):
        # A completed export is immutable until removed. Intentional fixture
        # corrections create new source inodes instead of changing retained links.
        for path in (candidate / 'artifacts/coverage').rglob('*'):
            if path.is_file() and not path.is_symlink() and path.stat().st_nlink > 1:
                body, mode = path.read_bytes(), path.stat().st_mode & 0o777
                path.unlink(); path.write_bytes(body); path.chmod(mode)

    def grouped_profile_fixture(self):
        temporary = tempfile.TemporaryDirectory(prefix='gz-renderer-group-retention-')
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        candidate = root / 'candidate'
        coverage = candidate / 'artifacts/coverage'
        run = coverage / 'profiles-grouped'
        run.mkdir(parents=True)
        spec = importlib.util.spec_from_file_location('grouped_retention_verifier', VERIFIER)
        verify = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(verify)
        index = {'run': run.name, 'profiles': ['headless', 'renderer'],
                 'sources': {'crates/gz-sim-cli/src/main.rs': '0' * 64,
                             'crates/gz-sim-scene/src/lib.rs': '1' * 64}}
        required = ['test-output.log', 'coverage.json', 'coverage.lcov', 'summary.json',
                    'evidence.json', 'merged.profdata', 'proto-generated.json',
                    'proto-facade-audit.json', 'proto-facade-audit-output.log',
                    'proto-generated.rs', 'proto-descriptor.pb', 'proto-coverage.json',
                    'coverage-unfiltered.lcov']
        for profile in index['profiles']:
            base = run / profile
            (base / 'raw').mkdir(parents=True)
            for name in required + (['facade-audit.json'] if profile == 'renderer' else []):
                (base / name).write_bytes((profile + ':' + name + '\n').encode())
            (base / 'raw/actual.profraw').write_bytes(b'synthetic RAW; never merged')
            index[profile + '_test_groups'] = list(verify.HEADLESS_TEST_GROUPS)
            plan = [{'name': name, 'command': ['cargo', 'test', '--' + name],
                     'test_executables': ['/not-executed/' + name]}
                    for name in verify.HEADLESS_TEST_GROUPS]
            plan_path = base / (profile + '-test-groups.json')
            plan_path.write_text(json.dumps(plan) + '\n')
            (base / 'evidence.json').write_text(json.dumps({profile + '_test_groups_sha256':
                hashlib.sha256(plan_path.read_bytes()).hexdigest()}))
            for stream in ('stdout', 'stderr'):
                combined = b''
                for group in verify.HEADLESS_TEST_GROUPS:
                    blob = f'{profile}/{group} original {stream}\n'.encode()
                    (base / f'tests-{group}.{stream}').write_bytes(blob)
                    combined += blob
                (base / f'tests.{stream}').write_bytes(combined)
        (coverage / 'profile-index.json').write_text(json.dumps(index))
        return verify, root, candidate, coverage, run, index

    def test_grouped_renderer_retains_original_plan_channels_and_combined_views(self):
        verify, root, candidate, _, run, _ = self.grouped_profile_fixture()
        output = root / 'retained'
        output.mkdir()
        hashes, missing = {}, []
        verify.retain_profile_evidence(candidate, output, hashes, missing)
        self.assertEqual(missing, [])
        for profile in ('headless', 'renderer'):
            names = [profile + '-test-groups.json', 'tests.stdout', 'tests.stderr']
            names += [f'tests-{group}.{stream}' for group in verify.HEADLESS_TEST_GROUPS
                      for stream in ('stdout', 'stderr')]
            for name in names:
                relative = f'{run.name}/{profile}/{name}'
                blob = (run / profile / name).read_bytes()
                self.assertEqual((output / relative).read_bytes(), blob)
                self.assertEqual(hashes[relative], hashlib.sha256(blob).hexdigest())

    def test_native_profile_links_survive_export_cleanup_with_one_independent_name(self):
        verify, root, candidate, coverage, run, _ = self.grouped_profile_fixture()
        output = root / 'linked'; output.mkdir()
        hashes, missing = {}, []
        verify.retain_profile_evidence(candidate, output, hashes, missing)
        self.assertEqual(missing, [])
        for relative in hashes:
            original, retained = coverage / relative, output / relative
            self.assertEqual((original.stat().st_dev, original.stat().st_ino),
                             (retained.stat().st_dev, retained.stat().st_ino))
            self.assertEqual(original.stat().st_nlink, 2)
            self.assertEqual(original.stat().st_mode, retained.stat().st_mode)
        shutil.rmtree(candidate)
        for relative, digest in hashes.items():
            retained = output / relative
            self.assertEqual(hashlib.sha256(retained.read_bytes()).hexdigest(), digest)
            self.assertEqual(retained.stat().st_nlink, 1)

    def test_native_cross_device_retention_copies_only_when_link_reports_exdev(self):
        verify, root, _, _, _, _ = self.grouped_profile_fixture()
        if not Path('/dev/shm').is_dir():
            self.skipTest('native cross-device fixture requires /dev/shm')
        with tempfile.TemporaryDirectory(prefix='gz-retention-exdev-', dir='/dev/shm') as temporary:
            destination = Path(temporary).resolve()
            if destination.stat().st_dev == root.stat().st_dev:
                self.skipTest('native fixture requires separate filesystems')
            source = root / 'completed'; body = b'actual completed raw counters\0' * 4096
            source.write_bytes(body); source.chmod(0o500)
            retained = destination / 'actual'
            digest = verify.retain_profile_file(source, retained)
            self.assertEqual(digest, hashlib.sha256(body).hexdigest())
            self.assertEqual(retained.read_bytes(), body)
            self.assertEqual(retained.stat().st_mode & 0o777, 0o500)
            self.assertEqual(source.stat().st_nlink, 1)
            self.assertEqual(retained.stat().st_nlink, 1)
            source.unlink()
            self.assertEqual(retained.read_bytes(), body)
        for code in (errno.EACCES, errno.ENOSPC):
            source = root / ('refused-' + str(code)); source.write_bytes(b'preserved')
            retained = root / ('not-created-' + str(code))
            with patch.object(verify.os, 'link', side_effect=OSError(code, 'actual link refusal')):
                with self.assertRaises(OSError) as error:
                    verify.retain_profile_file(source, retained)
            self.assertEqual(error.exception.errno, code)
            self.assertFalse(retained.exists())
            self.assertEqual(source.read_bytes(), b'preserved')

    def test_retention_refuses_aliases_overwrites_and_same_size_mutation_during_link(self):
        verify, root, _, _, _, _ = self.grouped_profile_fixture()
        source = root / 'completed'; source.write_bytes(b'original')
        destination = root / 'existing'; destination.write_bytes(b'keep')
        with self.assertRaisesRegex(ValueError, 'nonfresh'):
            verify.retain_profile_file(source, destination)
        self.assertEqual(destination.read_bytes(), b'keep')
        alias = root / 'source-alias'; alias.symlink_to(source)
        with self.assertRaisesRegex(ValueError, 'unsafe'):
            verify.retain_profile_file(alias, root / 'not-linked')
        target_alias = root / 'target-alias'; target_alias.symlink_to(destination)
        with self.assertRaisesRegex(ValueError, 'nonfresh'):
            verify.retain_profile_file(source, target_alias)
        self.assertEqual(destination.read_bytes(), b'keep')
        extra = root / 'extra-source-name'; os.link(source, extra)
        with self.assertRaisesRegex(ValueError, 'unsafe retained profile source'):
            verify.retain_profile_file(source, root / 'not-aliased')
        extra.unlink()
        stamp = source.stat(); actual_link = os.link
        def changed_during_link(original, retained, **kwargs):
            actual_link(original, retained, **kwargs)
            Path(original).write_bytes(b'mutated!')
            os.utime(original, ns=(stamp.st_atime_ns, stamp.st_mtime_ns))
        with patch.object(verify.os, 'link', side_effect=changed_during_link):
            with self.assertRaisesRegex(ValueError, 'hard-link bytes changed'):
                verify.retain_profile_file(source, root / 'rejected-mutation')

    def test_grouped_renderer_requires_each_original_member_and_keeps_other_partial_channels(self):
        names = ['renderer-test-groups.json', 'tests.stdout', 'tests.stderr']
        names += [f'tests-{group}.{stream}' for group in ('primary', 'cli', 'scene')
                  for stream in ('stdout', 'stderr')]
        for absent in names:
            verify, root, candidate, _, run, _ = self.grouped_profile_fixture()
            (run / 'renderer' / absent).unlink()
            output = root / 'partial'
            output.mkdir()
            hashes, missing = {}, []
            with self.subTest(absent=absent):
                verify.retain_profile_evidence(candidate, output, hashes, missing)
                relative = f'{run.name}/renderer/{absent}'
                self.assertIn(relative, missing)
                self.assertNotIn(relative, hashes)
                preserved = 'tests-primary.stdout' if absent != 'tests-primary.stdout' else 'tests-cli.stderr'
                self.assertEqual((output / run.name / 'renderer' / preserved).read_bytes(),
                                 (run / 'renderer' / preserved).read_bytes())

    def test_real_renderer_roster_requires_index_and_bound_plan_proof(self):
        for alteration in ('missing_index', 'wrong_index', 'missing_hash', 'wrong_hash', 'changed_plan'):
            verify, root, candidate, coverage, run, index = self.grouped_profile_fixture()
            proof = run / 'renderer/evidence.json'
            if alteration == 'missing_index':
                index.pop('renderer_test_groups')
            elif alteration == 'wrong_index':
                index['renderer_test_groups'] = ['primary', 'cli']
            elif alteration == 'missing_hash':
                proof.write_text('{}')
            elif alteration == 'wrong_hash':
                proof.write_text(json.dumps({'renderer_test_groups_sha256': '0' * 64}))
            else:
                plan = run / 'renderer/renderer-test-groups.json'
                plan.write_bytes(plan.read_bytes() + b'\n')
            (coverage / 'profile-index.json').write_text(json.dumps(index))
            output = root / 'partial'
            output.mkdir()
            hashes, missing = {}, []
            with self.subTest(alteration=alteration):
                if alteration == 'wrong_index':
                    with self.assertRaisesRegex(ValueError, 'unexpected staged renderer test groups'):
                        verify.retain_profile_evidence(candidate, output, hashes, missing)
                else:
                    verify.retain_profile_evidence(candidate, output, hashes, missing)
                    self.assertTrue(missing, 'unbound renderer grouping must remain incomplete')
                    self.assertTrue(any('renderer' in name for name in missing), missing)

    def check_run(self, mode, state, retention_failure=False):
        with tempfile.TemporaryDirectory(prefix='gz-sim-stage-evidence-') as temporary:
            root = Path(temporary)
            env = os.environ.copy()
            for key in subprocess.check_output(['git', 'rev-parse', '--local-env-vars'], text=True).splitlines():
                env.pop(key, None)
            env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM='1',
                       GZ_STAGE_REVIEW_MODE=mode, GZ_STAGE_REVIEW_PARENT=str(root))
            def git(*args):
                return subprocess.check_output(['git', '-C', str(root), *args], env=env, text=True).strip()
            git('init', '-q')
            (root / 'scripts').mkdir()
            (root / 'scripts/verify.py').write_text('''import os, pathlib, subprocess, sys
out = pathlib.Path('artifacts/coverage')
out.mkdir(parents=True)
(out / 'test-output.log').write_text('exact child result\\n')
(out / 'evidence.json').write_text('{"qualified": false}\\n')
if os.environ['GZ_STAGE_REVIEW_MODE'] != 'missing':
    (out / 'summary.json').write_text('{}\\n')
mode = os.environ['GZ_STAGE_REVIEW_MODE']
if mode == 'index':
    parent = pathlib.Path(os.environ['GZ_STAGE_REVIEW_PARENT'])
    (parent / 'late').write_text('index changed during child checks')
    subprocess.run(['git', '-C', str(parent), 'add', 'late'], check=True)
sys.exit(7 if mode == 'failure' else 0)
''')
            git('add', 'scripts/verify.py')
            tree = git('write-tree')
            spec = importlib.util.spec_from_file_location('review_verifier', VERIFIER)
            verify = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(verify)
            verify.ROOT = root
            errors = io.StringIO()
            retainer = patch.object(verify, 'retain_staged_evidence', side_effect=OSError('retention IO failure')) if retention_failure else nullcontext()
            with patch.dict(os.environ, env, clear=True), retainer, redirect_stderr(errors):
                if mode == 'failure':
                    with self.assertRaises(subprocess.CalledProcessError) as error:
                        verify.staged()
                    self.assertEqual(error.exception.returncode, 7)
                elif mode == 'index':
                    with self.assertRaisesRegex(ValueError, 'index changed during verification'):
                        verify.staged()
                elif retention_failure:
                    with self.assertRaisesRegex(OSError, 'retention IO failure'):
                        verify.staged()
                else:
                    verify.staged()
            if retention_failure:
                if mode != 'success':
                    self.assertIn('Could not retain staged evidence: retention IO failure', errors.getvalue())
                return
            retained = list((root / 'artifacts/staged').iterdir())
            self.assertEqual(len(retained), 1)
            output = retained[0]
            report = json.loads((output / 'stage-result.json').read_text())
            self.assertEqual(report['tree'], tree)
            self.assertEqual(report['checks_state'], state)
            self.assertEqual(report['evidence_state'], 'partial' if mode == 'missing' else 'complete')
            self.assertEqual(report['missing_artifacts'], ['summary.json'] if mode == 'missing' else [])
            self.assertEqual(set(report['artifacts_sha256']), {'test-output.log', 'evidence.json'} | (set() if mode == 'missing' else {'summary.json'}))
            for name, digest in report['artifacts_sha256'].items():
                self.assertEqual(hashlib.sha256((output / name).read_bytes()).hexdigest(), digest)
            self.assertEqual((output / 'test-output.log').read_text(), 'exact child result\n')
            self.assertFalse((root / 'artifacts/coverage').exists())
            self.assertEqual(git('write-tree') == tree, mode != 'index')

    def test_success_retains_exact_outputs_after_export_cleanup(self):
        self.check_run('success', 'passed')

    def test_child_failure_is_retained_without_becoming_a_pass(self):
        self.check_run('failure', 'checks_failed')

    def test_changed_index_still_fails_and_is_recorded(self):
        self.check_run('index', 'index_changed')


    def test_missing_output_is_partial_even_when_checks_succeed(self):
        self.check_run('missing', 'passed')

    def test_retention_failure_does_not_hide_failed_child(self):
        self.check_run('failure', 'checks_failed', retention_failure=True)

    def test_retention_failure_does_not_hide_changed_index(self):
        self.check_run('index', 'index_changed', retention_failure=True)

    def test_retention_failure_alone_still_fails(self):
        self.check_run('success', 'passed', retention_failure=True)

    def test_artifact_directory_symlink_cannot_copy_files_outside_export(self):
        with tempfile.TemporaryDirectory(prefix='gz-sim-stage-link-') as temporary:
            root = Path(temporary)
            candidate = root / 'candidate'
            (candidate / 'artifacts').mkdir(parents=True)
            outside = root / 'outside'
            outside.mkdir()
            (outside / 'test-output.log').write_text('outside data')
            (candidate / 'artifacts/coverage').symlink_to(outside, target_is_directory=True)
            spec = importlib.util.spec_from_file_location('review_verifier_link', VERIFIER)
            verify = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(verify)
            verify.ROOT = root
            verify.retain_staged_evidence('a' * 40, candidate, 'checks_failed')
            output = next((root / 'artifacts/staged').iterdir())
            report = json.loads((output / 'stage-result.json').read_text())
            self.assertEqual(report['artifacts_sha256'], {})
            self.assertEqual(report['missing_artifacts'], ['test-output.log', 'evidence.json', 'summary.json'])
            self.assertEqual(list(output.iterdir()), [output / 'stage-result.json'])

    def test_python_wire_proof_retains_closed_originals_without_live_venv_links(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            candidate, output = root / 'candidate', root / 'retained'
            (candidate / 'scripts').mkdir(parents=True)
            output.mkdir()
            directory = candidate / 'artifacts/coverage/python-wire-client'
            directory.mkdir(parents=True)
            # A normal venv link is not replayed or copied out of the source
            # export; the ordinary archive and decoder snapshot are retained.
            (directory / 'prefix').mkdir()
            (directory / 'prefix/python').symlink_to('/usr/bin/python3')
            (directory / 'prepare-work').mkdir()
            (directory / 'environment').mkdir()
            blobs = {'runtime-environment.tar.gz': b'original environment archive',
                     'environment/decoder.py': b'ordinary retained decoder',
                     'result.json': b'{"actual_reader_exit_code":0}\n'}
            expected = {}
            for name, blob in blobs.items():
                (directory / name).write_bytes(blob)
                expected[name] = hashlib.sha256(blob).hexdigest()
            (candidate / 'scripts/python_wire_client_evidence.py').write_text(
                'def validate_evidence(root, directory):\n'
                '    return ' + repr({'artifacts_sha256': expected}) + '\n')
            spec = importlib.util.spec_from_file_location('wire_retention_verifier', VERIFIER)
            verify = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(verify)
            hashes, missing = {}, []
            verify.retain_python_wire_evidence(candidate, output, hashes, missing)
            self.assertEqual(missing, [])
            self.assertEqual(hashes, {'python-wire-client/' + k: v for k, v in expected.items()})
            self.assertFalse((output / 'python-wire-client/prefix').exists())
            for name, blob in blobs.items():
                self.assertEqual((output / 'python-wire-client' / name).read_bytes(), blob)
            (directory / 'unexpected').write_bytes(b'unbound data')
            with self.assertRaisesRegex(ValueError, 'changed during retention'):
                verify.retain_python_wire_evidence(candidate, root / 'extra', {}, [])

    def test_failed_python_wire_proof_keeps_partial_channels_and_missing_state(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            candidate, output = root / 'candidate', root / 'retained'
            (candidate / 'scripts').mkdir(parents=True)
            (candidate / 'scripts/python_wire_client_evidence.py').write_text(
                'def validate_evidence(root, directory):\n'
                '    raise ValueError("actual course failed")\n')
            directory = candidate / 'artifacts/coverage/python-wire-client'
            (directory / 'channels').mkdir(parents=True)
            (directory / 'channels/course.stderr').write_bytes(b'actual partial failure\n')
            output.mkdir()
            spec = importlib.util.spec_from_file_location('wire_partial_verifier', VERIFIER)
            verify = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(verify)
            hashes, missing = {}, []
            verify.retain_python_wire_evidence(candidate, output, hashes, missing)
            self.assertEqual(missing, ['python-wire-client: actual course failed'])
            self.assertEqual((output / 'python-wire-client/channels/course.stderr').read_bytes(),
                             b'actual partial failure\n')
            (directory / 'channels/unsafe').symlink_to('/etc/passwd')
            with self.assertRaisesRegex(ValueError, 'unsafe Python wire-client artifact'):
                verify.retain_python_wire_evidence(candidate, root / 'unsafe', {}, [])

    def test_prepared_groups_retain_discovery_runner_each_runtime_and_partial_channels(self):
        verify, root, candidate, coverage, run, _ = self.grouped_profile_fixture()
        def channels(group):
            return ('coverage-test-runner', f'tests-{group}-discovery.stdout', f'tests-{group}-discovery.stderr',
                    f'tests-{group}-000.stdout', f'tests-{group}-1000.stdout', f'tests-{group}-1000.stderr',
                    f'tests-{group}-1023.stdout', f'tests-{group}-1023.stderr', f'{group}-discovery-raw/list.profraw')
        for profile in ("headless", "renderer"):
            base = run / profile
            plan_file = base / (profile + '-test-groups.json')
            plan = json.loads(plan_file.read_text())
            for group in ('cli', 'primary'):
                selected = next(row for row in plan if row['name'] == group)
                selected.update(execution_kind='prepared-binaries', executions=[{
                    'stdout': f'tests-{group}-{number:03d}.stdout', 'stderr': f'tests-{group}-{number:03d}.stderr',
                    'returncode': None} for number in (0, 1000, 1023)])
                if group == 'cli':
                    selected['case_discovery'] = {'physical-example': {
                        variant + '_' + channel: f'tests-cli-cases-000-{variant}.{channel}'
                        for variant in ('all', 'ignored') for channel in ('stdout', 'stderr')}}
                    for variant in ('all', 'ignored'):
                        for channel in ('stdout', 'stderr'):
                            (base / f'tests-cli-cases-000-{variant}.{channel}').write_bytes(b'actual partial exact-case listing')
                if group == 'primary':
                    selected['suite_discovery'] = {'physical-suite': {
                        variant + '_' + channel: f'tests-primary-suite-000-{variant}.{channel}'
                        for variant in ('all', 'ignored') for channel in ('stdout', 'stderr')}}
                    for variant in ('all', 'ignored'):
                        for channel in ('stdout', 'stderr'):
                            (base / f'tests-primary-suite-000-{variant}.{channel}').write_bytes(b'actual partial listing channel')
                (base / f'{group}-discovery-raw').mkdir()
                for filename in channels(group):
                    (base / filename).write_bytes(('original partial ' + filename).encode())
            plan_file.write_text(json.dumps(plan))
            (base / 'evidence.json').write_text(json.dumps({profile + '_test_groups_sha256':
                hashlib.sha256(plan_file.read_bytes()).hexdigest()}))
            for filename in ('pressure-prepared', f'{profile}-pressure-build.stdout', f'{profile}-pressure-build.stderr'):
                (base / filename).write_bytes(('original early ' + filename).encode())
            (base / 'pressure-prepared').chmod(0o500)
            if profile == 'renderer':
                (base / 'early-pressure.json').write_text('{"partial_fixture":true}\n')
        output = root / 'retained-partial'
        output.mkdir()
        hashes, missing = {}, []
        verify.retain_profile_evidence(candidate, output, hashes, missing)
        for profile in ('headless', 'renderer'):
            prefix = run.name + '/' + profile + '/'
            for filename in ('pressure-prepared', f'{profile}-pressure-build.stdout', f'{profile}-pressure-build.stderr'):
                self.assertEqual((output / prefix / filename).read_bytes(), (run / profile / filename).read_bytes())
                self.assertIn(prefix + filename, hashes)
            self.assertEqual((output / prefix / 'pressure-prepared').stat().st_mode & 0o777, 0o500)
            if profile == 'headless':
                self.assertIn(prefix + 'early-pressure.json', missing)
            else:
                self.assertIn(prefix + 'early-pressure.json', hashes)
            for variant in ('all', 'ignored'):
                for channel in ('stdout', 'stderr'):
                    case_name = f'tests-cli-cases-000-{variant}.{channel}'
                    self.assertEqual((output / prefix / case_name).read_bytes(), b'actual partial exact-case listing')
                    self.assertIn(prefix + case_name, hashes)
                    name = f'tests-primary-suite-000-{variant}.{channel}'
                    self.assertEqual((output / prefix / name).read_bytes(), b'actual partial listing channel')
                    self.assertIn(prefix + name, hashes)
            for group in ('cli', 'primary'):
                self.assertIn(prefix + f'tests-{group}-000.stderr', missing)
                for filename in channels(group):
                    self.assertEqual((output / prefix / filename).read_bytes(), (run / profile / filename).read_bytes())
                    self.assertIn(prefix + filename, hashes)

        plan_file = run / 'headless/headless-test-groups.json'
        self.next_evidence_generation(candidate)
        original = plan_file.read_text()
        incomplete = json.loads(original)
        next(row for row in incomplete if row['name'] == 'cli').pop('case_discovery')
        next(row for row in incomplete if row['name'] == 'primary').pop('suite_discovery')
        plan_file.write_text(json.dumps(incomplete))
        early = root / 'listing-admission-failed'; early.mkdir()
        early_hashes = {}
        verify.retain_profile_evidence(candidate, early, early_hashes, [])
        for family in ('cli-cases', 'primary-suite'):
            name = run.name + '/headless/' + f'tests-{family}-000-all.stdout'
            self.assertIn(name, early_hashes)
            self.assertEqual((early / name).read_bytes(), (run / 'headless' / Path(name).name).read_bytes())
        self.next_evidence_generation(candidate)
        plan_file.write_text(original)
        for number, unsafe in enumerate(('../foreign.stdout', 'tests-primary-suite-1000-all.stdout')):
            self.next_evidence_generation(candidate)
            plan = json.loads(original)
            next(row for row in plan if row['name'] == 'primary')['suite_discovery']['physical-suite']['all_stdout'] = unsafe
            plan_file.write_text(json.dumps(plan))
            rejected = root / ('invalid-suite-' + str(number)); rejected.mkdir()
            with self.assertRaisesRegex(ValueError, 'unsafe scene suite discovery channel'):
                verify.retain_profile_evidence(candidate, rejected, {}, [])
        self.next_evidence_generation(candidate)
        plan_file.write_text(original)
        for number, unsafe in enumerate(('../foreign.stdout', 'tests-cli-cases-1000-all.stdout')):
            self.next_evidence_generation(candidate)
            plan = json.loads(original)
            next(row for row in plan if row['name'] == 'cli')['case_discovery']['physical-example']['all_stdout'] = unsafe
            plan_file.write_text(json.dumps(plan))
            rejected = root / ('invalid-cases-' + str(number)); rejected.mkdir()
            with self.assertRaisesRegex(ValueError, 'unsafe CLI case discovery channel'):
                verify.retain_profile_evidence(candidate, rejected, {}, [])
        self.next_evidence_generation(candidate)
        plan_file.write_text(original)
        for group in ('cli', 'primary'):
            for number, invalid in enumerate((f'tests-{group}-1024.stdout', f'tests-{group}-01000.stdout', '../foreign.stdout')):
                self.next_evidence_generation(candidate)
                plan = json.loads(original)
                next(row for row in plan if row['name'] == group)['executions'][0]['stdout'] = invalid
                plan_file.write_text(json.dumps(plan))
                rejected = root / (group + '-invalid-' + str(number))
                rejected.mkdir()
                with self.assertRaisesRegex(ValueError, 'unsafe prepared CLI channel'):
                    verify.retain_profile_evidence(candidate, rejected, {}, [])


if __name__ == '__main__':
    unittest.main()
