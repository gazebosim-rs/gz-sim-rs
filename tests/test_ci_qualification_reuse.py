# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Authenticated API and native cache-archive controls; no hosted job or network."""
from copy import deepcopy
from datetime import datetime, timezone
import importlib.util
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('qualification_reuse', ROOT / 'scripts/ci_qualification_reuse.py')
reuse = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reuse)


class ExactReviewQualification(unittest.TestCase):
    def setUp(self):
        self.sha = 'a' * 40
        self.now = datetime(2026, 12, 15, tzinfo=timezone.utc)
        common = dict(repository={'full_name': 'owner/repo'},
                      head_repository={'full_name': 'owner/repo'}, head_sha=self.sha,
                      event='push', path='.github/workflows/ci.yml')
        self.current = dict(common, id=20, run_number=20, run_attempt=2, head_branch='main',
                            created_at='2026-12-15T00:00:00Z')
        self.run = dict(common, id=10, run_number=10, run_attempt=2,
                        head_branch='review/bounded', status='completed', conclusion='success',
                        created_at='2026-12-14T23:00:00Z', updated_at='2026-12-14T23:25:00Z')
        self.jobs = {'total_count': len(reuse.CHECKS), 'jobs': [
            dict(id=100+index, name=name, run_id=10, run_attempt=2, head_sha=self.sha, status='completed', conclusion='success',
                 started_at='2026-12-14T23:10:00Z', completed_at='2026-12-14T23:25:00Z',
                 steps=[dict(name='Run python3 scripts/verify.py', status='completed', conclusion='success')])
            for index, name in enumerate(reuse.CHECKS)]}
        self.artifacts = {'total_count': len(reuse.ARTIFACTS), 'artifacts': [
            dict(id=200+index, name=f'{prefix}-10-2', expired=False, size_in_bytes=100,
                 expires_at='2026-12-16T00:00:00Z', created_at='2026-12-14T23:20:00Z',
                 updated_at='2026-12-14T23:25:00Z', workflow_run=dict(id=10, head_sha=self.sha))
            for index, prefix in enumerate(reuse.ARTIFACTS)]}
        self.environment = dict(GITHUB_EVENT_NAME='push', GITHUB_REF='refs/heads/main',
                                GITHUB_REPOSITORY='owner/repo', GITHUB_SHA=self.sha, GITHUB_RUN_ID='20',
                                GITHUB_RUN_ATTEMPT='2', GZ_CI_RUN_NAME='profiles-ci-20-2',
                                GZ_CI_RUN_HEAD_SHA=self.sha, GZ_CI_HEAD_REPOSITORY='owner/repo')

    def valid(self, run=None, jobs=None, artifacts=None):
        run = self.run if run is None else run
        return (reuse.review_run(run, self.current, 'owner/repo', self.sha)
                and reuse.complete_proof(run, self.jobs if jobs is None else jobs,
                                        self.artifacts if artifacts is None else artifacts,
                                        self.sha, self.now, reuse.timestamp(self.current['created_at'])))

    def test_only_exact_prior_same_repository_review_push_can_qualify(self):
        self.assertTrue(self.valid())
        for key, value in [('head_sha', 'b' * 40), ('event', 'pull_request'),
                           ('path', '.github/workflows/other.yml'), ('status', 'in_progress'),
                           ('conclusion', 'cancelled'), ('head_branch', 'main'),
                           ('head_branch', 'work/other'), ('run_number', 20),
                           ('created_at', '2026-12-15T00:00:00Z'),
                           ('repository', {'full_name': 'other/repo'}),
                           ('head_repository', {'full_name': 'contributor/fork'})]:
            with self.subTest(key=key, value=value):
                changed = dict(self.run, **{key: value})
                self.assertFalse(self.valid(run=changed))

    def test_both_unique_jobs_must_have_executed_the_full_verifier(self):
        for mutation in ('missing', 'duplicate', 'failure', 'skipped', 'wrong_head', 'wrong_run', 'no_steps'):
            jobs = deepcopy(self.jobs)
            if mutation == 'missing': jobs['jobs'].pop()
            elif mutation == 'duplicate': jobs['jobs'].append(deepcopy(jobs['jobs'][0]))
            elif mutation == 'failure': jobs['jobs'][0]['conclusion'] = 'failure'
            elif mutation == 'skipped': jobs['jobs'][0]['steps'][0]['conclusion'] = 'skipped'
            elif mutation == 'wrong_head': jobs['jobs'][0]['head_sha'] = 'b' * 40
            elif mutation == 'wrong_run': jobs['jobs'][0]['run_id'] = 9
            elif mutation == 'no_steps': jobs['jobs'][0]['steps'] = []
            jobs['total_count'] = len(jobs['jobs'])
            with self.subTest(mutation=mutation): self.assertFalse(self.valid(jobs=jobs))

    def test_both_original_attempt_artifacts_must_be_unique_complete_and_unexpired(self):
        for mutation in ('missing', 'duplicate', 'expired', 'past_expiry', 'wrong_attempt',
                         'wrong_head', 'wrong_run', 'empty', 'truncated'):
            artifacts = deepcopy(self.artifacts)
            item = artifacts['artifacts'][0]
            if mutation == 'missing': artifacts['artifacts'].pop()
            elif mutation == 'duplicate': artifacts['artifacts'].append(deepcopy(item))
            elif mutation == 'expired': item['expired'] = True
            elif mutation == 'past_expiry': item['expires_at'] = '2026-12-15T00:00:00Z'
            elif mutation == 'wrong_attempt': item['name'] = 'core-headless-inputs-10-1'
            elif mutation == 'wrong_head': item['workflow_run']['head_sha'] = 'b' * 40
            elif mutation == 'wrong_run': item['workflow_run']['id'] = 9
            elif mutation == 'empty': item['size_in_bytes'] = 0
            artifacts['total_count'] = len(artifacts['artifacts']) + (mutation == 'truncated')
            with self.subTest(mutation=mutation): self.assertFalse(self.valid(artifacts=artifacts))

    def test_non_main_push_and_every_pull_request_never_query_or_reuse(self):
        for event, ref in [('push', 'refs/heads/review/bounded'), ('pull_request', 'refs/pull/1/merge'),
                           ('workflow_dispatch', 'refs/heads/main')]:
            with patch.dict(self.environment, GITHUB_EVENT_NAME=event, GITHUB_REF=ref), \
                    patch.object(reuse, 'review_run') as validation:
                result = reuse.lookup(self.environment, lambda _: self.fail('unexpected API'), self.now)
            self.assertIsNone(result)
            validation.assert_not_called()

    def test_lookup_uses_exact_attempt_and_original_run_without_transitive_main_proof(self):
        paths = []
        def fetch(path):
            paths.append(path)
            if path.endswith('/runs/20'): return self.current
            if '/workflows/ci.yml/runs?' in path:
                return {'workflow_runs': [dict(self.run, head_branch='main'), self.run]}
            if '/attempts/2/jobs?' in path: return self.jobs
            if '/runs/10/artifacts?' in path: return self.artifacts
            self.fail(path)
        self.assertEqual(reuse.lookup(self.environment, fetch, self.now), self.run)
        self.assertEqual(len(paths), 4)
        self.assertIn('head_sha=' + self.sha, paths[1])
        self.assertIn('/runs/10/attempts/2/jobs?', paths[2])

    def test_main_push_can_reuse_prior_dispatch_only_with_complete_original_proof(self):
        dispatched = dict(self.run, event='workflow_dispatch')
        calls = []
        def fetch(path):
            calls.append(path)
            if path.endswith('/runs/20'): return self.current
            if '/workflows/ci.yml/runs?' in path: return {'workflow_runs': [dispatched]}
            if '/attempts/2/jobs?' in path: return self.jobs
            if '/runs/10/artifacts?' in path: return self.artifacts
            self.fail(path)
        self.assertEqual(reuse.lookup(self.environment, fetch, self.now), dispatched)
        self.assertNotIn('event=', calls[1])
        for field, value in [('head_sha', 'b' * 40), ('conclusion', 'failure'),
                             ('head_branch', 'main'), ('head_repository', {'full_name': 'fork/repo'}),
                             ('updated_at', self.current['created_at'])]:
            with self.subTest(field=field):
                self.assertFalse(self.valid(run=dict(dispatched, **{field: value})))
        failed = deepcopy(self.jobs); failed['jobs'][0]['conclusion'] = 'failure'
        self.assertFalse(self.valid(run=dispatched, jobs=failed))
        missing = deepcopy(self.artifacts); missing['artifacts'].pop(); missing['total_count'] -= 1
        self.assertFalse(self.valid(run=dispatched, artifacts=missing))
        with patch.object(reuse, 'review_run') as review:
            self.assertIsNone(reuse.lookup(dict(self.environment, GITHUB_EVENT_NAME='workflow_dispatch'),
                                          lambda _: self.fail('dispatch must run fresh gates'), self.now))
            review.assert_not_called()

    def test_unknown_api_falls_back_to_full_gate_without_a_passing_claim(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'output'
            summary = Path(directory) / 'summary'
            environment = dict(self.environment, GH_TOKEN='not-a-real-token',
                               GITHUB_OUTPUT=str(output), GITHUB_STEP_SUMMARY=str(summary))
            with patch.dict(os.environ, environment, clear=True), \
                    patch.object(reuse, 'build_opener', side_effect=OSError('unavailable')):
                reuse.main()
            self.assertEqual(output.read_text(), 'reused=false\n')
            self.assertFalse(summary.exists())

    def test_reuse_summary_names_original_proof_and_says_no_checks_executed(self):
        with tempfile.TemporaryDirectory() as directory:
            output, summary = [Path(directory) / name for name in ('output', 'summary')]
            environment = dict(self.environment, GH_TOKEN='not-a-real-token',
                               GITHUB_OUTPUT=str(output), GITHUB_STEP_SUMMARY=str(summary))
            with patch.dict(os.environ, environment, clear=True), \
                    patch.object(reuse, 'build_opener'), patch.object(reuse, 'lookup', return_value=self.run):
                reuse.main()
            self.assertEqual(output.read_text(), 'reused=true\n')
            self.assertIn('no checks executed', summary.read_text())
            self.assertIn('/actions/runs/10/attempts/2', summary.read_text())
            self.assertIn(self.sha, summary.read_text())

    def test_build_save_accepts_completed_success_or_failed_checks_but_not_unknown_cleanup(self):
        good = dict(actual_exit_code=0, deadline=100, state='passed', passed=True, error=None,
                    invocation_returned=True, child_reaped=True)
        self.assertTrue(reuse.completed_build_report(good, 100))
        failed = dict(actual_exit_code=1, deadline=100, state='failed', passed=False,
                      invocation_returned=True, child_reaped=True,
                      error="CalledProcessError(1, ['python3', 'verify.py'])")
        self.assertTrue(reuse.completed_build_report(failed, 100))
        # Policy explicitly permits orderly inner budget expiry after guardian
        # return/reap; this is build-cache admission, never qualification.
        self.assertTrue(reuse.completed_build_report(dict(failed, inner_failure='timeout'), 100))
        for field, value in [('actual_exit_code', None), ('actual_exit_code', True),
                             ('actual_exit_code', -15), ('deadline', 99),
                             ('error', 'TimeoutExpired()'), ('error', 'CommandInterrupted(15)'),
                             ('passed', True), ('state', 'passed'), ('child_reaped', None),
                             ('invocation_returned', False)]:
            with self.subTest(field=field, value=value):
                self.assertFalse(reuse.completed_build_report(dict(failed, **{field: value}), 100))

    def current_cargo_graph(self, root, selected, paths, profile='headless'):
        import hashlib
        import json
        import subprocess
        import sys
        import time
        script = root / 'scripts/verify.py'
        script.parent.mkdir(parents=True, exist_ok=True)
        if not script.exists():
            script.write_text('fixture verifier Source')
        script.chmod(0o644)
        manifest, source = root / 'Cargo.toml', root / 'src/lib.rs'
        source.parent.mkdir(parents=True, exist_ok=True)
        manifest.write_text('[package]\nname="cache-graph-fixture"\nversion="0.0.0"\n')
        source.write_text('pub fn fixture() {}\n')
        manifest.chmod(0o644); source.chmod(0o644)
        if (root / '.git').is_dir():
            subprocess.run(['git', 'add', 'Cargo.toml', 'src/lib.rs'], cwd=root, check=True, timeout=5)
        environment = dict(CHECK_NAME='verify-core-inputs' if profile == 'headless' else 'verify-core-renderer',
            GITHUB_RUN_ID='20', GITHUB_RUN_ATTEMPT='2', GZ_CI_RUN_NAME='profiles-ci-20-2',
            GZ_VERIFY_DEADLINE=str(time.monotonic()+300), GZ_VERIFY_WORK_SECONDS='2640',
            GZ_VERIFY_CI_SHARD_INDEX='0', GZ_VERIFY_CI_SHARD_COUNT='4')
        flag = '--ci-headless-core' if profile == 'headless' else '--ci-renderer-core'
        report = dict(build_cache_namespace=str(selected),
            command=[sys.executable, str(script), flag, '--ci-run-name', 'profiles-ci-20-2',
                     '--ci-shard-index', '0', '--ci-shard-count', '4'],
            verifier_sha256=hashlib.sha256(script.read_bytes()).hexdigest())
        graph = root / 'artifacts/coverage/profiles-ci-20-2' / profile / (profile+'-build.stdout')
        graph.parent.mkdir(parents=True, exist_ok=True)
        records = [dict(reason='compiler-artifact', executable=str(path), filenames=[str(path)],
            manifest_path=str(manifest), package_id='path+fixture#cache-graph-fixture@0.0.0',
            target=dict(name=path.name, src_path=str(source), kind=['lib']),
            profile=dict(test=True, opt_level='1', debug_assertions=True, overflow_checks=True), features=[])
            for path in paths]
        graph.write_text(''.join(json.dumps(row)+'\n' for row in [*records, dict(reason='build-finished', success=True)]))
        graph.chmod(0o644)
        return environment, report, graph, records

    def test_build_save_requires_one_fresh_exact_deadline_owned_report_and_push(self):
        import subprocess
        import hashlib
        import json
        import sys
        import time
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            output = root / 'output'
            report = root / 'artifacts/verification/run-owned/result.json'
            report.parent.mkdir(parents=True)
            script = root / 'scripts/verify.py'
            script.parent.mkdir()
            script.write_text('fixture source'); script.chmod(0o644)
            subprocess.run(['git', 'init', '--quiet'], cwd=root, check=True, timeout=5)
            (root / '.git').chmod(0o700)
            subprocess.run(['git', 'add', 'scripts/verify.py'], cwd=root, check=True, timeout=5)
            base = root / 'compiler-cache'
            selected = base / ('a' * 64)
            selected.mkdir(parents=True, mode=0o700)
            base.chmod(0o700)
            (base / '.lock').write_bytes(b'')
            (base / '.lock').chmod(0o600)
            deadline = time.monotonic() + 300
            report.write_text(json.dumps(dict(actual_exit_code=1, deadline=deadline,
                state='failed', passed=False, invocation_returned=True, child_reaped=True,
                build_cache_namespace=str(selected),
                command=[sys.executable, str(script.resolve()), '--ci-headless-core', '--ci-run-name', 'profiles-ci-20-2',
                         '--ci-shard-index', '0', '--ci-shard-count', '4'],
                verifier_sha256=hashlib.sha256(script.read_bytes()).hexdigest(),
                error="CalledProcessError(1, ['python3', 'verify.py'])")))
            report.chmod(0o600)
            env = dict(self.environment, GITHUB_OUTPUT=str(output),
                       GZ_VERIFY_DEADLINE=str(deadline), GZ_VERIFY_WORK_SECONDS='2640', CHECK_NAME='verify-core-inputs',
                       GZ_VERIFY_CI_SHARD_INDEX='0', GZ_VERIFY_CI_SHARD_COUNT='4',
                       GZ_VERIFY_BUILD_CACHE=str(base), GITHUB_WORKSPACE=str(root), TAR_OPTIONS='',
                       GITHUB_ACTIONS='true', GZ_CACHE_MUTABLE_CHECKOUT='1')
            exe = selected / 'coverage-headless/debug/deps/current'
            exe.parent.mkdir(parents=True, mode=0o700)
            exe.write_bytes(b'\x7fELFcurrent'); exe.chmod(0o700)
            self.current_cargo_graph(root, selected, [exe])
            reuse.restore_source_times(env, root)
            reuse.build_cache_admission(env, root)
            self.assertTrue(output.read_text().startswith('safe=true\ntar_options=--exclude-from='))
            exclusion_file = Path(output.read_text().split('--exclude-from=', 1)[1].strip())
            self.assertEqual(exclusion_file.stat().st_mode & 0o777, 0o600)
            exclusion_file.unlink()
            output.unlink()
            reuse.build_cache_admission(dict(env, GITHUB_EVENT_NAME='workflow_dispatch'), root)
            self.assertTrue(output.read_text().startswith('safe=true\ntar_options=--exclude-from='))
            Path(output.read_text().split('--exclude-from=', 1)[1].strip()).unlink()
            output.unlink()
            reuse.build_cache_admission(dict(env, GITHUB_EVENT_NAME='pull_request'), root)
            self.assertEqual(output.read_text(), 'safe=false\n')
            output.unlink()
            original = report.read_text()
            follower = json.loads(original); follower['command'][-3] = '1'
            report.write_text(json.dumps(follower))
            reuse.build_cache_admission(dict(env, GZ_VERIFY_CI_SHARD_INDEX='1'), root)
            self.assertEqual(output.read_text(), 'safe=false\n')
            output.unlink(); report.write_text(original)
            for field, value in (('GZ_VERIFY_CI_SHARD_INDEX', '-1'),
                                 ('GZ_VERIFY_CI_SHARD_INDEX', ''),
                                 ('GZ_VERIFY_CI_SHARD_COUNT', '3')):
                reuse.build_cache_admission(dict(env, **{field: value}), root)
                self.assertEqual(output.read_text(), 'safe=false\n'); output.unlink()
            ordinary = json.loads(original)
            ordinary['command'] = [sys.executable, str(script.resolve()), '--ci-ordinary-core',
                                   '--ci-run-name', 'profiles-ci-20-2']
            report.write_text(json.dumps(ordinary))
            reuse.build_cache_admission(dict(env, CHECK_NAME='verify-ordinary'), root)
            self.assertTrue(output.read_text().startswith('safe=true\ntar_options=--exclude-from='))
            exclusion_file = Path(output.read_text().split('--exclude-from=', 1)[1].strip())
            self.assertEqual(exclusion_file.stat().st_mode & 0o777, 0o600)
            exclusion_file.unlink()
            output.unlink()
            reuse.build_cache_admission(env, root)
            self.assertEqual(output.read_text(), 'safe=false\n')
            output.unlink()
            report.write_text(original)
            for field, wrong in [('command', ['python3', 'other.py']), ('verifier_sha256', '0' * 64)]:
                payload = json.loads(original); payload[field] = wrong
                report.write_text(json.dumps(payload))
                reuse.build_cache_admission(env, root)
                self.assertEqual(output.read_text(), 'safe=false\n')
                output.unlink()
            report.write_text(original)
            extra = report.parent.parent / 'run-other/result.json'
            extra.parent.mkdir(); extra.write_text(report.read_text())
            reuse.build_cache_admission(env, root)
            self.assertEqual(output.read_text(), 'safe=false\n')

    def test_current_coverage_graph_excludes_stale_variants_without_deleting_products(self):
        import json
        with tempfile.TemporaryDirectory(prefix='gz-current-cache-') as directory:
            root = Path(directory).resolve()
            base = root / 'cache'; selected = base / ('a' * 64)
            deps = selected / 'coverage-headless/debug/deps'
            deps.mkdir(parents=True, mode=0o700)
            for parent in (base, selected, deps.parent.parent, deps.parent): parent.chmod(0o700)
            (base / '.lock').write_bytes(b''); (base / '.lock').chmod(0o600)
            current = [deps / ('current-'+str(index)) for index in range(3)]
            stale = [deps / ('local_robot_foundations-'+format(index, '016x')) for index in range(3)]
            for path in current:
                path.write_bytes(b'\x7fELFcurrent!'); path.chmod(0o700)
            for path in stale:
                path.write_bytes(b'\x7fELF'+b'x'*44); path.chmod(0o700)
            alias = deps.parent / 'current-alias'
            os.link(current[0], alias)
            script = deps.parent / 'build/fixture/build-script-build'
            script.parent.mkdir(parents=True); script.write_bytes(b'\x7fELFtool'); script.chmod(0o700)
            env, report, graph, records = self.current_cargo_graph(root, selected, current)
            env.update(GZ_VERIFY_BUILD_CACHE=str(base), GITHUB_WORKSPACE=str(root), TAR_OPTIONS='')
            original = {p: (p.read_bytes(), p.stat().st_ino, p.stat().st_mode)
                        for p in [*current, *stale, alias, script]}
            with patch.object(reuse, 'CACHE_ELF_BYTES', 64):
                options = reuse.build_cache_tar_options(env, report, root=root)
            exclusions = set(Path(options.removeprefix('--exclude-from=')).read_text().splitlines())
            member = lambda p: os.path.relpath(p, root)
            self.assertTrue(all(member(path) in exclusions for path in stale))
            self.assertTrue(all(member(path) not in exclusions for path in [*current, alias, script]))
            self.assertEqual(original, {p: (p.read_bytes(), p.stat().st_ino, p.stat().st_mode) for p in original})
            valid = graph.read_bytes()
            for change in ('missing', 'incomplete', 'failed_footer', 'wrong_run', 'foreign_path', 'wrong_source'):
                try:
                    altered_env, altered_report = dict(env), dict(report)
                    rows = json.loads(json.dumps(records))
                    if change == 'missing':
                        graph.unlink()
                    elif change == 'wrong_run':
                        altered_env['GZ_CI_RUN_NAME'] = 'profiles-ci-20-1'
                    elif change == 'wrong_source':
                        altered_report['verifier_sha256'] = '0'*64
                    else:
                        if change == 'foreign_path':
                            foreign = root / 'foreign'; foreign.write_bytes(b'\x7fELFforeign'); foreign.chmod(0o700)
                            rows[0]['executable'] = str(foreign); rows[0]['filenames'] = [str(foreign)]
                        if change != 'incomplete':
                            rows.append(dict(reason='build-finished', success=change != 'failed_footer'))
                        graph.write_text(''.join(json.dumps(row)+'\n' for row in rows))
                    with self.subTest(change=change), self.assertRaises((ValueError, FileNotFoundError)):
                        reuse.build_cache_tar_options(altered_env, altered_report, root=root)
                finally:
                    graph.write_bytes(valid); graph.chmod(0o644)
            self.assertEqual(original, {p: (p.read_bytes(), p.stat().st_ino, p.stat().st_mode) for p in original})

    def test_native_cache_tar_filter_preserves_v1_paths_current_lanes_and_all_source_bytes(self):
        import subprocess
        with tempfile.TemporaryDirectory(prefix='gz-cache-save-') as directory:
            root = Path(directory).resolve()
            workspace = root / 'workspace'
            workspace.mkdir(mode=0o700)
            archive_folder = root / 'archive-folder'
            archive_folder.mkdir(mode=0o700)
            member = lambda path: os.path.relpath(path, workspace)
            base = root / 'compiler-cache'
            base.mkdir(mode=0o700)
            (base / '.lock').write_bytes(b'original lock metadata')
            current = base / ('a' * 64)
            old = [base / (letter * 64) for letter in ('b', 'c')]
            omitted = []
            kept = []
            for namespace in [current, *old]:
                namespace.mkdir(mode=0o700)
                for lane in ('ordinary', 'coverage-headless', 'coverage-renderer'):
                    debug = namespace / lane / 'debug'
                    for relative in ('deps/compiler.rlib', 'deps/compiler.rmeta',
                                     'deps/proc_macro.so', 'deps/reusable.o',
                                     'build/fixture/build-script-build', '.fingerprint/fixture/metadata'):
                        path = debug / relative
                        path.parent.mkdir(parents=True, exist_ok=True)
                        path.write_bytes(b'\x7fELF' + relative.encode())
                        kept.append(path)
                    for relative in ('deps/simulation-test', 'examples/example-test', 'gz-preview'):
                        path = debug / relative
                        path.parent.mkdir(parents=True, exist_ok=True)
                        path.write_bytes(b'\x7fELF' + relative.encode())
                        omitted.append(path)
            chosen = current / 'ordinary/debug/deps/local_robot_foundations-0123456789abcdef'
            chosen.write_bytes(b'\x7fELFexpensive-root'); kept.append(chosen)
            fallback = current / 'coverage-headless/debug/gz-preview'
            omitted.remove(fallback); kept.append(fallback)
            alias = current / 'ordinary/debug/hardlinked-test'
            os.link(current / 'ordinary/debug/deps/simulation-test', alias)
            omitted.append(alias)
            downloads = root / 'cargo-downloads'
            downloads.mkdir()
            (downloads / 'source.crate').write_bytes(b'original registry source')
            # Establish the real owned/non-writable admission precondition,
            # independent of the caller's umask. The proc macro, reusable object
            # and build script stay cached even with their executable bits set.
            for tree in (base, downloads):
                for path in [tree, *tree.rglob('*')]:
                    path.chmod(0o700 if path.is_dir() else 0o600)
            for path in omitted + [chosen, fallback] + [p for p in kept if p.suffix in ('.so', '.o') or p.name == 'build-script-build']:
                path.chmod(0o700)
            inputs = [path for tree in (base, downloads) for path in tree.rglob('*') if path.is_file()]
            original = {path: (path.read_bytes(), path.stat().st_mode) for path in inputs}
            graph_env, graph_report, _, _ = self.current_cargo_graph(workspace, current, [fallback])
            selection_env = dict(graph_env, GZ_VERIFY_BUILD_CACHE=str(base), GITHUB_WORKSPACE=str(workspace), TAR_OPTIONS='')
            with patch.object(reuse, 'CACHE_ELF_BYTES', chosen.stat().st_size + fallback.stat().st_size):
                options = reuse.build_cache_tar_options(
                    selection_env, graph_report, root=workspace)
            exclusion_file = Path(options.removeprefix('--exclude-from='))
            self.assertLess(len(options), 1024)
            self.assertEqual(exclusion_file.stat().st_mode & 0o777, 0o600)
            self.assertEqual(set(exclusion_file.read_text().splitlines()),
                             {member(p) for p in old + [p for p in omitted if p.is_relative_to(current)] + [exclusion_file]})
            absolute_control = current / '.cache-save-excludes-absolute.txt'
            absolute_control.write_text(str(absolute_control) + '\n' + str(old[0]) + '\n')
            absolute_control.chmod(0o600)
            absolute_control_bytes = absolute_control.read_bytes()
            first_control = exclusion_file
            first_control_bytes = first_control.read_bytes()
            with patch.object(reuse, 'CACHE_ELF_BYTES', chosen.stat().st_size + fallback.stat().st_size):
                options = reuse.build_cache_tar_options(
                    selection_env, graph_report, root=workspace)
            exclusion_file = Path(options.removeprefix('--exclude-from='))
            self.assertNotEqual(first_control, exclusion_file)
            self.assertIn(member(first_control), exclusion_file.read_text().splitlines())
            self.assertEqual(first_control.read_bytes(), first_control_bytes)
            manifest = archive_folder / 'manifest.txt'
            manifest.write_text(member(base) + '\n' + member(downloads) + '\n')
            self.assertTrue(member(base).startswith('../'))
            archive = archive_folder / 'cache.tzst'
            environment = dict(os.environ, TAR_OPTIONS=options, ZSTD_CLEVEL='1')
            # Exact pinned action contract: relative manifest entries are
            # resolved by tar -C WORKSPACE, but createTar's cwd is archiveFolder.
            command = ['/usr/bin/tar', '--posix', '-cf', 'cache.tzst',
                       '--exclude', 'cache.tzst', '-P', '-C', str(workspace),
                       '--files-from', 'manifest.txt', '--use-compress-program', 'zstdmt']
            # Prove the old absolute patterns do not filter these real members.
            absolute_list = archive_folder / 'absolute-patterns.txt'
            absolute_list.write_text('\n'.join(str(p) for p in old + omitted) + '\n')
            created = subprocess.run(command, cwd=archive_folder,
                env=dict(environment, TAR_OPTIONS='--exclude-from=' + str(absolute_list)),
                capture_output=True, text=True, timeout=15)
            self.assertEqual(created.returncode, 0, created.stdout + created.stderr)
            unfiltered = subprocess.run(['/usr/bin/tar', '-tf', 'cache.tzst', '-P',
                '--use-compress-program', 'unzstd'], cwd=archive_folder,
                env=dict(environment, TAR_OPTIONS=''), capture_output=True, text=True, timeout=15)
            self.assertEqual(unfiltered.returncode, 0, unfiltered.stdout + unfiltered.stderr)
            self.assertIn(member(omitted[0]), unfiltered.stdout.splitlines())
            self.assertIn(member(old[0]) + '/', unfiltered.stdout.splitlines())
            created = subprocess.run(command, cwd=archive_folder, env=environment,
                capture_output=True, text=True, timeout=15)
            self.assertEqual(created.returncode, 0, created.stdout + created.stderr)
            # Disable exclusions during readback so a bad saved member is visible.
            listed = subprocess.run(['/usr/bin/tar', '-tf', str(archive), '-P',
                '--use-compress-program', 'unzstd'], env=dict(environment, TAR_OPTIONS=''), cwd=archive_folder,
                capture_output=True, text=True, timeout=15)
            self.assertEqual(listed.returncode, 0, listed.stdout + listed.stderr)
            members = {line.rstrip('/') for line in listed.stdout.splitlines()}
            self.assertIn(member(base / '.lock'), members)
            self.assertIn(member(downloads / 'source.crate'), members)
            for path in kept:
                if path.is_relative_to(current): self.assertIn(member(path), members)
            for path in omitted + [absolute_control, first_control, exclusion_file]: self.assertNotIn(member(path), members)
            self.assertEqual(first_control.read_bytes(), first_control_bytes)
            self.assertEqual(absolute_control.read_bytes(), absolute_control_bytes)
            for path in old:
                self.assertFalse(any(name == member(path) or name.startswith(member(path) + '/') for name in members))
            self.assertEqual(original, {path: (path.read_bytes(), path.stat().st_mode) for path in inputs})
            self.assertTrue(all(path.is_dir() for path in [current, *old]))

    def test_cache_filter_refuses_foreign_options_wrong_namespace_and_unsafe_entries(self):
        with tempfile.TemporaryDirectory(prefix='gz-cache-guard-') as directory:
            root = Path(directory).resolve()
            base = root / 'compiler-cache'
            base.mkdir(mode=0o700)
            selected = base / ('a' * 64)
            selected.mkdir(mode=0o700)
            lock = base / '.lock'; lock.write_bytes(b''); lock.chmod(0o600)
            environment = dict(CHECK_NAME='verify-ordinary', GZ_VERIFY_BUILD_CACHE=str(base), GITHUB_WORKSPACE=str(root), TAR_OPTIONS='')
            report = dict(build_cache_namespace=str(selected))
            options = reuse.build_cache_tar_options(environment, report, root=root)
            exclusion_file = Path(options.removeprefix('--exclude-from='))
            self.assertEqual(exclusion_file.read_text(), os.path.relpath(exclusion_file, root) + '\n')
            exclusion_file.unlink()
            with patch.object(reuse.time, 'monotonic', side_effect=[0, 0, 21]):
                with self.assertRaisesRegex(ValueError, 'after control write'):
                    reuse.build_cache_tar_options(environment, report, root=root)
            self.assertFalse(list(selected.glob('.cache-save-excludes-*')))
            without_workspace = {key: value for key, value in environment.items()
                                 if key != 'GITHUB_WORKSPACE'}
            with self.assertRaises(KeyError):
                reuse.build_cache_tar_options(without_workspace, report, root=root)
            for altered in (dict(environment, TAR_OPTIONS='--exclude=/anything'),
                            dict(environment, GZ_VERIFY_BUILD_CACHE=str(base / '..')),
                            dict(environment, GITHUB_WORKSPACE=str(root / 'different'))):
                with self.subTest(environment=altered), self.assertRaises(ValueError):
                    reuse.build_cache_tar_options(altered, report, root=root)
            for altered in ({}, dict(build_cache_namespace=str(root / ('a' * 64))),
                            dict(build_cache_namespace=str(base / ('b' * 64)))):
                with self.subTest(report=altered), self.assertRaises((ValueError, KeyError)):
                    reuse.build_cache_tar_options(environment, altered, root=root)
            unknown = base / 'unrecognized'; unknown.mkdir(mode=0o700)
            with self.assertRaisesRegex(ValueError, 'unknown'):
                reuse.build_cache_tar_options(environment, report, root=root)
            unknown.rmdir()
            link = base / ('b' * 64); link.symlink_to(selected, target_is_directory=True)
            with self.assertRaises(ValueError):
                reuse.build_cache_tar_options(environment, report, root=root)
            link.unlink()
            selected.chmod(0o770)
            with self.assertRaises(ValueError):
                reuse.build_cache_tar_options(environment, report, root=root)
            selected.chmod(0o700)
            unsafe = root / 'cache with space'; unsafe.mkdir(mode=0o700)
            with self.assertRaises(ValueError):
                reuse.build_cache_tar_options(dict(environment, GZ_VERIFY_BUILD_CACHE=str(unsafe)),
                                              dict(build_cache_namespace=str(unsafe / ('a' * 64))), root=root)

    def test_cache_filter_refuses_unsafe_elf_paths_and_bounds_without_changing_originals(self):
        with tempfile.TemporaryDirectory(prefix='gz-cache-elf-guard-') as directory:
            root = Path(directory).resolve()
            base = root / 'cache'
            selected = base / ('a' * 64)
            deps = selected / 'ordinary/debug/deps'
            deps.mkdir(parents=True, mode=0o700)
            for path in (base, selected, selected / 'ordinary', deps.parent): path.chmod(0o700)
            lock = base / '.lock'; lock.write_bytes(b''); lock.chmod(0o600)
            environment = dict(CHECK_NAME='verify-ordinary', GZ_VERIFY_BUILD_CACHE=str(base), GITHUB_WORKSPACE=str(root), TAR_OPTIONS='')
            report = dict(build_cache_namespace=str(selected))
            original = deps / 'test'; original.write_bytes(b'\x7fELForiginal'); original.chmod(0o700)
            for name in ('unsafe name', 'unsafe[glob]'):
                bad = deps / name; bad.write_bytes(b'\x7fELFbad'); bad.chmod(0o700)
                with self.subTest(name=name), self.assertRaises(ValueError):
                    reuse.build_cache_tar_options(environment, report, root=root)
                bad.unlink()
            control = selected / '.cache-save-excludes-abcdefgh.txt'
            control.write_bytes(b'--exclude=/anything\n'); control.chmod(0o600)
            with self.assertRaisesRegex(ValueError, 'invalid prior'):
                reuse.build_cache_tar_options(environment, report, root=root)
            control.write_text(os.path.relpath(control, root) + '\n../outside-cache\n')
            with self.assertRaisesRegex(ValueError, 'escapes base'):
                reuse.build_cache_tar_options(environment, report, root=root)
            control.unlink()
            unknown = selected / '.cache-save-excludes-not-a-control.txt'
            unknown.write_text(str(selected) + '\n'); unknown.chmod(0o600)
            with self.assertRaisesRegex(ValueError, 'unknown'):
                reuse.build_cache_tar_options(environment, report, root=root)
            unknown.unlink()
            bad = deps / 'linked'; bad.symlink_to(original)
            with self.assertRaises(ValueError): reuse.build_cache_tar_options(environment, report, root=root)
            bad.unlink()
            original.chmod(0o720)
            with self.assertRaises(ValueError): reuse.build_cache_tar_options(environment, report, root=root)
            original.chmod(0o700)
            with patch.object(reuse, 'MAX_CACHE_EXECUTABLE_BYTES', 3):
                with self.assertRaisesRegex(ValueError, 'executable bytes'):
                    reuse.build_cache_tar_options(environment, report, root=root)
            self.assertEqual(original.read_bytes(), b'\x7fELForiginal')
            for number in range(1500):
                path = deps / ('test-' + str(number)); path.write_bytes(b'\x7fELFextra'); path.chmod(0o700)
            with self.assertRaisesRegex(ValueError, 'executable inventory'):
                reuse.build_cache_tar_options(environment, report, root=root)
            self.assertEqual(original.read_bytes(), b'\x7fELForiginal')
            self.assertFalse(list(selected.glob('.cache-save-excludes-*')))

    def test_prior_completion_must_be_strictly_before_main_including_equal_second_refusal(self):
        # API timestamps do not establish ordering within an equal second.
        for stamp in ('2026-12-15T00:00:00Z', '2026-12-15T00:00:01Z'):
            with self.subTest(stamp=stamp):
                self.assertFalse(self.valid(run=dict(self.run, updated_at=stamp)))
                jobs = deepcopy(self.jobs)
                jobs['jobs'][0]['completed_at'] = stamp
                self.assertFalse(self.valid(jobs=jobs))
                for field in ('created_at', 'updated_at'):
                    artifacts = deepcopy(self.artifacts)
                    artifacts['artifacts'][0][field] = stamp
                    self.assertFalse(self.valid(artifacts=artifacts))

    def test_late_transport_response_is_never_accepted_as_reuse(self):
        class Response:
            def __enter__(self): return self
            def __exit__(self, *_): return False
            def read(self, _): return b'{}'
        with tempfile.TemporaryDirectory() as directory:
            output, summary = [Path(directory) / name for name in ('output', 'summary')]
            env = dict(self.environment, GH_TOKEN='not-a-real-token',
                       GITHUB_OUTPUT=str(output), GITHUB_STEP_SUMMARY=str(summary))
            with patch.dict(os.environ, env, clear=True), \
                    patch.object(reuse, 'build_opener') as opener, \
                    patch.object(reuse.time, 'monotonic', side_effect=[0, 0, 31]):
                opener.return_value.open.return_value = Response()
                reuse.main()
            self.assertEqual(output.read_text(), 'reused=false\n')
            self.assertFalse(summary.exists())

    def current_input_fixture(self, fork=False, cohort='core'):
        now = datetime(2026, 12, 15, 0, 10, tzinfo=timezone.utc)
        environment = dict(self.environment, CHECK_NAME='verify-core' if cohort == 'core' else 'verify-renderer',
                           GZ_CI_HEADLESS_INDEX_SHA_0='1' * 64, GZ_CI_HEADLESS_INDEX_SHA_1='4' * 64,
                           GZ_CI_HEADLESS_INDEX_SHA_2='8' * 64, GZ_CI_HEADLESS_INDEX_SHA_3='9' * 64,
                           GZ_CI_RENDERER_INDEX_SHA_0='2' * 64, GZ_CI_RENDERER_INDEX_SHA_1='5' * 64,
                           GZ_CI_RENDERER_INDEX_SHA_2='a' * 64, GZ_CI_RENDERER_INDEX_SHA_3='b' * 64,
                           GZ_CI_COMPANION_INDEX_SHA_0='6' * 64, GZ_CI_COMPANION_INDEX_SHA_1='7' * 64,
                           GZ_CI_COMPANION_INDEX_SHA_2='c' * 64, GZ_CI_COMPANION_INDEX_SHA_3='d' * 64,
                           GZ_CI_ORDINARY_RESULT_SHA='3' * 64)
        run = dict(self.current, run_attempt=2, status='in_progress')
        roles = reuse.INPUT_ROLES if cohort == 'core' else reuse.COMPANION_INPUT_ROLES
        jobs = deepcopy(self.jobs)
        jobs['jobs'] = [job for job in jobs['jobs'] if job['name'] in roles]
        jobs['total_count'] = len(roles)
        for job in jobs['jobs']:
            job.update(run_id=20, started_at='2026-12-15T00:01:00Z', completed_at='2026-12-15T00:02:00Z')
        artifacts = deepcopy(self.artifacts)
        prefixes = {reuse.ROLE_ARTIFACTS[role] + '-10-2' for role in roles}
        artifacts['artifacts'] = [row for row in artifacts['artifacts'] if row['name'] in prefixes]
        artifacts['total_count'] = len(roles)
        for artifact in artifacts['artifacts']:
            artifact.update(name=artifact['name'].replace('-10-2', '-20-2'),
                            created_at='2026-12-15T00:02:00Z', updated_at='2026-12-15T00:02:30Z',
                            workflow_run=dict(id=20, head_sha=self.sha))
        if fork:
            environment.update(GITHUB_EVENT_NAME='pull_request', GITHUB_REF='refs/pull/3/merge',
                               GITHUB_SHA='b' * 40, GZ_CI_HEAD_REPOSITORY='contributor/fork')
            run.update(event='pull_request', head_repository={'full_name': 'contributor/fork'})
        def fetch(path):
            if path.endswith('/runs/20'): return run
            if '/runs/20/attempts/2/jobs?' in path: return jobs
            if '/runs/20/artifacts?' in path: return artifacts
            self.fail('wrong authenticated endpoint: ' + path)
        return environment, run, jobs, artifacts, now, fetch

    def test_current_input_auth_binds_nine_core_parents_and_distinct_matrix_index_hashes(self):
        for event in ('push', 'pull_request', 'workflow_dispatch'):
            fork = event == 'pull_request'
            environment, run, jobs, artifacts, now, fetch = self.current_input_fixture(fork)
            environment['GITHUB_EVENT_NAME'] = run['event'] = event
            result = reuse.authenticate_current_inputs(environment, fetch, now)
            self.assertEqual((result['run_id'], result['attempt']), (20, 2))
            self.assertEqual(result['index_sha256'], {'headless': {'0': '1' * 64, '1': '4' * 64, '2': '8' * 64, '3': '9' * 64},
                                                         'renderer': {'0': '2' * 64, '1': '5' * 64, '2': 'a' * 64, '3': 'b' * 64}})
            self.assertEqual((result['cohort'], result['shard_count']), ('core', 4))
            self.assertEqual(set(result['role_artifacts']), set(reuse.INPUT_ROLES))
            self.assertEqual(result['api_head_sha'], self.sha)
            self.assertEqual(result['source_sha'], 'b' * 40 if fork else self.sha)
            # Returned API metadata is plain JSON, not a trusted decoded coverage result.
            import json
            json.dumps(result)

    def test_current_input_auth_refuses_partial_failed_wrong_attempt_or_pre_run_proofs(self):
        for mutation in ('failed-job', 'missing-job', 'wrong-attempt-artifact', 'expired-artifact',
                         'pre-run-job', 'pre-run-artifact', 'wrong-current-attempt', 'wrong-current-source',
                         'wrong-job-attempt', 'duplicate-job-id', 'duplicate-artifact-id', 'old-two-shard-cohort'):
            environment, run, jobs, artifacts, now, fetch = self.current_input_fixture()
            if mutation == 'failed-job': jobs['jobs'][0]['conclusion'] = 'failure'
            elif mutation == 'missing-job': jobs['jobs'].pop(); jobs['total_count'] -= 1
            elif mutation == 'wrong-attempt-artifact': artifacts['artifacts'][0]['name'] = 'core-headless-inputs-20-1'
            elif mutation == 'expired-artifact': artifacts['artifacts'][0]['expired'] = True
            elif mutation == 'pre-run-job': jobs['jobs'][0]['started_at'] = '2026-12-14T23:00:00Z'
            elif mutation == 'pre-run-artifact': artifacts['artifacts'][0]['created_at'] = '2026-12-14T23:00:00Z'
            elif mutation == 'wrong-current-attempt': run['run_attempt'] = 1
            elif mutation == 'wrong-current-source': run['head_sha'] = 'c' * 40
            elif mutation == 'wrong-job-attempt': jobs['jobs'][0]['run_attempt'] = 1
            elif mutation == 'duplicate-job-id': jobs['jobs'][1]['id'] = jobs['jobs'][0]['id']
            elif mutation == 'duplicate-artifact-id': artifacts['artifacts'][1]['id'] = artifacts['artifacts'][0]['id']
            elif mutation == 'old-two-shard-cohort':
                jobs['jobs'] = [row for row in jobs['jobs'] if not row['name'].endswith((' (2)', ' (3)'))]
                artifacts['artifacts'] = [row for row in artifacts['artifacts'] if '-shard2-' not in row['name'] and '-shard3-' not in row['name']]
                jobs['total_count'] = len(jobs['jobs']); artifacts['total_count'] = len(artifacts['artifacts'])
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                reuse.authenticate_current_inputs(environment, fetch, now)

    def test_cache_identity_requires_exact_four_shards_without_ordinary_namespace_change(self):
        self.assertEqual(reuse.CI_SHARD_COUNT, 4)
        for index in range(4):
            environment = dict(CHECK_NAME='verify-core-inputs', GZ_VERIFY_CI_SHARD_INDEX=str(index),
                               GZ_VERIFY_CI_SHARD_COUNT='4')
            self.assertEqual(reuse.ci_shard_arguments(environment),
                             ['--ci-shard-index', str(index), '--ci-shard-count', '4'])
        for index, count in [('4','4'), ('-1','4'), ('0','2'), ('0','8'), ('0',4), (True,'4'), (None,'4')]:
            with self.subTest(index=index,count=count), self.assertRaises(ValueError):
                reuse.ci_shard_arguments(dict(CHECK_NAME='verify-core-renderer',
                    GZ_VERIFY_CI_SHARD_INDEX=index,GZ_VERIFY_CI_SHARD_COUNT=count))
        self.assertEqual(reuse.ci_shard_arguments({'CHECK_NAME':'verify-ordinary'}), [])

    def test_original_creation_window_accepts_later_work_without_a_new_shard_clock(self):
        for completed in ('2026-12-14T23:35:00Z', '2026-12-14T23:43:59Z'):
            run, jobs, artifacts = deepcopy(self.run), deepcopy(self.jobs), deepcopy(self.artifacts)
            run['updated_at'] = completed
            for job in jobs['jobs']: job['completed_at'] = completed
            for artifact in artifacts['artifacts']: artifact['updated_at'] = completed
            with self.subTest(completed=completed):
                self.assertTrue(self.valid(run=run, jobs=jobs, artifacts=artifacts))

    def test_global_creation_deadline_cannot_be_renewed_by_a_late_successful_shard(self):
        for late in ('2026-12-14T23:44:00Z', '2026-12-14T23:45:00Z'):
            for mutation in ('job', 'artifact', 'run'):
                run, jobs, artifacts = deepcopy(self.run), deepcopy(self.jobs), deepcopy(self.artifacts)
                if mutation == 'job': jobs['jobs'][1]['completed_at'] = late
                elif mutation == 'artifact': artifacts['artifacts'][1]['updated_at'] = late
                else: run['updated_at'] = late
                with self.subTest(mutation=mutation, late=late):
                    self.assertFalse(self.valid(run=run, jobs=jobs, artifacts=artifacts))

    def test_companion_aggregate_authenticates_only_its_independent_four_shards(self):
        environment, run, jobs, artifacts, now, fetch = self.current_input_fixture(cohort='companion')
        proof = reuse.authenticate_current_inputs(environment, fetch, now)
        self.assertEqual((proof['cohort'], proof['shard_count']), ('companion', 4))
        self.assertEqual(proof['index_sha256'], {'renderer': {'0': '6'*64, '1': '7'*64, '2': 'c'*64, '3': 'd'*64}})
        self.assertIsNone(proof['ordinary_result_sha256'])
        self.assertEqual(set(proof['role_artifacts']), set(reuse.COMPANION_INPUT_ROLES))
        for mutation in ('core-jobs', 'core-artifacts', 'duplicate-shard', 'skipped-step',
                         'wrong-cohort', 'producer-role', 'missing-index', 'malformed-index'):
            env, run, rows, blobs, now, fetch = self.current_input_fixture(cohort='companion')
            if mutation == 'core-jobs':
                for index, row in enumerate(rows['jobs']): row['name'] = f'verify-core-renderer ({index})'
            elif mutation == 'core-artifacts':
                for row in blobs['artifacts']:
                    row['name'] = row['name'].replace('renderer-companion-inputs', 'core-renderer-inputs')
            elif mutation == 'duplicate-shard': rows['jobs'][1]['name'] = rows['jobs'][0]['name']
            elif mutation == 'skipped-step': rows['jobs'][0]['steps'][0]['conclusion'] = 'skipped'
            elif mutation == 'wrong-cohort': env['CHECK_NAME'] = 'verify-core'
            elif mutation == 'producer-role': env['GZ_VERIFY_CI_SHARD_INDEX'] = '0'
            elif mutation == 'missing-index': env.pop('GZ_CI_COMPANION_INDEX_SHA_3')
            elif mutation == 'malformed-index': env['GZ_CI_COMPANION_INDEX_SHA_0'] = 1
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                reuse.authenticate_current_inputs(env, fetch, now)

    def test_prior_qualification_requires_exact_fifteen_jobs_and_all_shard_artifacts(self):
        self.assertEqual(len(reuse.CHECKS), 15)
        self.assertTrue(self.valid())
        for mutation in ('missing-shard', 'duplicate-shard', 'unknown-job', 'missing-artifact',
                         'unknown-artifact', 'old-five-jobs', 'old-nine-jobs'):
            jobs, artifacts = deepcopy(self.jobs), deepcopy(self.artifacts)
            if mutation == 'missing-shard': jobs['jobs'].pop(1)
            elif mutation == 'duplicate-shard': jobs['jobs'][2]['name'] = jobs['jobs'][1]['name']
            elif mutation == 'unknown-job': jobs['jobs'].append(dict(jobs['jobs'][0], name='unreviewed-job'))
            elif mutation == 'missing-artifact': artifacts['artifacts'].pop(1)
            elif mutation == 'unknown-artifact':
                artifacts['artifacts'].append(dict(artifacts['artifacts'][0], name='unreviewed-artifact'))
            elif mutation == 'old-nine-jobs':
                jobs['jobs'] = [row for row in jobs['jobs'] if not row['name'].endswith((' (2)', ' (3)'))]
                artifacts['artifacts'] = [row for row in artifacts['artifacts'] if '-shard2-' not in row['name'] and '-shard3-' not in row['name']]
            elif mutation == 'old-five-jobs':
                jobs['jobs'] = [dict(jobs['jobs'][0], name=name) for name in (
                    'verify-ordinary', 'verify-core-inputs', 'verify-core-renderer', 'verify-core', 'verify-renderer')]
            jobs['total_count'] = len(jobs['jobs']); artifacts['total_count'] = len(artifacts['artifacts'])
            with self.subTest(mutation=mutation): self.assertFalse(self.valid(jobs=jobs, artifacts=artifacts))

    def test_dispatch_auth_refuses_other_ref_fork_merge_source_and_failed_current_jobs(self):
        for mutation in ('ref', 'branch', 'fork', 'source', 'attempt', 'failed-job'):
            environment, run, jobs, artifacts, now, fetch = self.current_input_fixture()
            environment['GITHUB_EVENT_NAME'] = run['event'] = 'workflow_dispatch'
            if mutation == 'ref': environment['GITHUB_REF'] = 'refs/tags/main'
            elif mutation == 'branch': run['head_branch'] = 'other'
            elif mutation == 'fork': environment['GZ_CI_HEAD_REPOSITORY'] = 'fork/repo'
            elif mutation == 'source': environment['GITHUB_SHA'] = 'b' * 40
            elif mutation == 'attempt': run['run_attempt'] = 1
            elif mutation == 'failed-job': jobs['jobs'][0]['conclusion'] = 'failure'
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                reuse.authenticate_current_inputs(environment, fetch, now)

    def test_current_input_auth_refuses_missing_workflow_outputs_and_api_unknown_without_fallback(self):
        environment, run, jobs, artifacts, now, fetch = self.current_input_fixture()
        for key in ('GZ_CI_RUN_NAME', 'GZ_CI_HEADLESS_INDEX_SHA_0', 'GZ_CI_HEADLESS_INDEX_SHA_1',
                    'GZ_CI_HEADLESS_INDEX_SHA_2', 'GZ_CI_HEADLESS_INDEX_SHA_3',
                    'GZ_CI_RENDERER_INDEX_SHA_0', 'GZ_CI_RENDERER_INDEX_SHA_1',
                    'GZ_CI_RENDERER_INDEX_SHA_2', 'GZ_CI_RENDERER_INDEX_SHA_3', 'GZ_CI_ORDINARY_RESULT_SHA'):
            with self.subTest(key=key), self.assertRaises(ValueError):
                reuse.authenticate_current_inputs(dict(environment, **{key: ''}), fetch, now)
        with patch.object(reuse, 'api_fetcher', side_effect=OSError('unavailable')):
            with self.assertRaisesRegex(ValueError, 'unavailable or invalid'):
                reuse.current_inputs_proof(environment)

    def test_fifteen_role_reuse_refuses_old_two_role_success_or_missing_shard_artifact(self):
        jobs = deepcopy(self.jobs)
        jobs['jobs'] = [job for job in jobs['jobs'] if job['name'] in ('verify-core', 'verify-renderer')]
        jobs['total_count'] = 2
        self.assertFalse(self.valid(jobs=jobs))
        artifacts = deepcopy(self.artifacts)
        artifacts['artifacts'].pop(0)
        artifacts['total_count'] -= 1
        self.assertFalse(self.valid(artifacts=artifacts))

    def test_ordinary_role_and_original_guardian_artifact_are_mandatory(self):
        self.assertEqual(reuse.ROLE_ARTIFACTS['verify-ordinary'], 'ordinary-verification')
        for kind in ('job', 'artifact'):
            jobs, artifacts = deepcopy(self.jobs), deepcopy(self.artifacts)
            if kind == 'job':
                jobs['jobs'] = [row for row in jobs['jobs'] if row['name'] != 'verify-ordinary']
                jobs['total_count'] = len(jobs['jobs'])
            else:
                artifacts['artifacts'] = [row for row in artifacts['artifacts']
                                          if not row['name'].startswith('ordinary-verification-')]
                artifacts['total_count'] = len(artifacts['artifacts'])
            with self.subTest(kind=kind):
                self.assertFalse(self.valid(jobs=jobs, artifacts=artifacts))
        environment, run, jobs, artifacts, now, fetch = self.current_input_fixture()
        proof = reuse.authenticate_current_inputs(environment, fetch, now)
        self.assertEqual(proof['ordinary_result_sha256'], '3' * 64)
        self.assertIn('verify-ordinary', proof['role_artifacts'])
        with self.assertRaises(ValueError):
            reuse.authenticate_current_inputs(dict(environment, GZ_CI_ORDINARY_RESULT_SHA=''), fetch, now)

    def test_optional_cache_admission_refuses_critical_tail_and_wrong_role_command(self):
        # Time guard is before filesystem traversal or optional action admission.
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'output'
            env = dict(self.environment, GITHUB_OUTPUT=str(output), GZ_VERIFY_DEADLINE='220')
            with patch.object(reuse.time, 'monotonic', return_value=100):
                reuse.build_cache_admission(env, Path(directory))
            self.assertEqual(output.read_text(), 'safe=false\n')


    def test_role_specific_executable_caps_apply_to_current_graph_without_mutation(self):
        self.assertEqual(reuse.CACHE_ELF_BYTES, 8*1024**3)
        self.assertEqual(reuse.CACHE_HEADLESS_ELF_BYTES, 6*1024**3)
        # Scale only the two raw ceilings. Exercise the real Source/run-bound
        # Cargo admission and actual archive exclusion list for every role.
        for role, profile in (("verify-core-inputs", "headless"),
                              ("verify-core-renderer", "renderer"),
                              ("verify-renderer", "renderer")):
            with self.subTest(role=role), tempfile.TemporaryDirectory(prefix='gz-role-cap-') as directory:
                root = Path(directory).resolve(); base = root / 'cache'
                selected = base / ('a' * 64); deps = selected / ('coverage-' + profile) / 'debug/deps'
                deps.mkdir(parents=True, mode=0o700)
                for parent in (base, selected, deps.parent.parent, deps.parent): parent.chmod(0o700)
                (base / '.lock').write_bytes(b''); (base / '.lock').chmod(0o600)
                outputs = []
                for index in range(4):
                    path = deps / ('serial_transfer_'+str(index))
                    path.write_bytes(b'\x7fELF'+b'x'*16); path.chmod(0o700); outputs.append(path)
                env, report, _, _ = self.current_cargo_graph(root, selected, outputs, profile=profile)
                env.update(CHECK_NAME=role, GZ_VERIFY_BUILD_CACHE=str(base), GITHUB_WORKSPACE=str(root), TAR_OPTIONS='')
                if role == 'verify-renderer':
                    report['command'][2] = '--renderer-companion'
                before = {p: (p.read_bytes(), p.stat().st_ino, p.stat().st_mode) for p in outputs}
                with patch.object(reuse, 'CACHE_ELF_BYTES', 80), \
                        patch.object(reuse, 'CACHE_HEADLESS_ELF_BYTES', 60):
                    options = reuse.build_cache_tar_options(env, report, root=root)
                excluded = set(Path(options.removeprefix('--exclude-from=')).read_text().splitlines())
                retained = [p for p in outputs if os.path.relpath(p, root) not in excluded]
                self.assertEqual(len(retained), 3 if profile == 'headless' else 4)
                self.assertEqual(before, {p: (p.read_bytes(), p.stat().st_ino, p.stat().st_mode) for p in outputs})
        # Ordinary remains256MiB even though renderer admission now allows8GiB.
        # Sparse files test the actual boundary without allocating/reading it.
        with tempfile.TemporaryDirectory(prefix='gz-ordinary-cap-') as directory:
            root = Path(directory).resolve(); base = root / 'cache'
            selected = base / ('a' * 64); deps = selected / 'ordinary/debug/deps'
            deps.mkdir(parents=True, mode=0o700)
            for parent in (base, selected, deps.parent.parent, deps.parent): parent.chmod(0o700)
            (base / '.lock').write_bytes(b''); (base / '.lock').chmod(0o600)
            exact = deps / 'serial_transfer'; extra = deps / 'other_test'
            with exact.open('wb') as stream:
                stream.write(b'\x7fELF'); stream.truncate(256*1024**2)
            extra.write_bytes(b'\x7fELFmore'); exact.chmod(0o700); extra.chmod(0o700)
            before = {p: (p.stat().st_ino, p.stat().st_size, p.stat().st_mode) for p in (exact, extra)}
            options = reuse.build_cache_tar_options(
                dict(CHECK_NAME='verify-ordinary', GZ_VERIFY_BUILD_CACHE=str(base),
                     GITHUB_WORKSPACE=str(root), TAR_OPTIONS=''),
                dict(build_cache_namespace=str(selected)), root=root)
            excluded = set(Path(options.removeprefix('--exclude-from=')).read_text().splitlines())
            self.assertNotIn(os.path.relpath(exact, root), excluded)
            self.assertIn(os.path.relpath(extra, root), excluded)
            self.assertEqual(before, {p: (p.stat().st_ino, p.stat().st_size, p.stat().st_mode) for p in before})

class ContentAuthenticatedSourceTimes(unittest.TestCase):
    def checkout(self, directory):
        import subprocess
        import time
        root = Path(directory) / 'checkout'
        root.mkdir(mode=0o700)
        subprocess.run(['git', 'init', '--quiet'], cwd=root, check=True, timeout=5)
        (root / '.git').chmod(0o700)
        (root / 'src').mkdir()
        (root / 'Cargo.toml').write_text('[package]\nname="mtime-fixture"\nversion="0.0.0"\nedition="2024"\n')
        (root / 'Cargo.lock').write_text('version = 4\n\n[[package]]\nname = "mtime-fixture"\nversion = "0.0.0"\n')
        (root / 'src/lib.rs').write_text('''pub fn answer() -> u32 { 7 }
#[test]
fn compiler_cache_does_not_cache_a_test_result() {
    let expected = std::env::var("FIXTURE_EXPECT").unwrap_or("7".into());
    assert_eq!(answer(), expected.parse::<u32>().unwrap());
    assert!(std::env::var_os("FIXTURE_FAIL").is_none());
}
''')
        for path in (root / 'Cargo.toml', root / 'Cargo.lock', root / 'src/lib.rs'):
            path.chmod(0o644)
        subprocess.run(['git', 'add', 'Cargo.toml', 'Cargo.lock', 'src/lib.rs'], cwd=root, check=True, timeout=5)
        base = Path(directory) / 'cache'; base.mkdir(mode=0o700)
        environment = dict(GITHUB_ACTIONS='true', GZ_CACHE_MUTABLE_CHECKOUT='1',
                           GITHUB_WORKSPACE=str(root), GZ_VERIFY_BUILD_CACHE=str(base),
                           GZ_VERIFY_DEADLINE=str(time.monotonic()+180))
        return root, base, environment

    def test_real_cargo_restores_identical_inputs_but_rebuilds_changed_or_missing_outputs(self):
        import hashlib
        import json
        import subprocess
        import time
        with tempfile.TemporaryDirectory(prefix='gz-source-times-') as directory:
            root, base, environment = self.checkout(directory)
            raw = Path(directory) / 'raw'; raw.mkdir()
            target = base / ('a' * 64) / 'ordinary'
            cargo_env = {k:v for k,v in os.environ.items()
                         if not k.startswith(('CARGO_', 'RUST', 'LLVM_'))}
            cargo_env.update(CARGO_TARGET_DIR=str(target), CARGO_NET_OFFLINE='true',
                             CARGO_INCREMENTAL='0', CARGO_PROFILE_TEST_DEBUG='0',
                             RUSTUP_TOOLCHAIN='1.97.1', RUSTFLAGS='-Cinstrument-coverage')
            def build():
                result = subprocess.run(['cargo', 'test', '--locked', '--offline', '--no-run', '--message-format=json'],
                    cwd=root, env=cargo_env, capture_output=True, text=True, timeout=30)
                self.assertEqual(result.returncode, 0, result.stderr)
                rows = [json.loads(line) for line in result.stdout.splitlines() if line.startswith('{')]
                self.assertEqual(rows[-1], dict(reason='build-finished', success=True))
                return next(r for r in rows if r.get('reason') == 'compiler-artifact'
                            and r.get('executable') and r['profile']['test'])
            def execute(path, label, *, fail=False, expected='7'):
                result = subprocess.run([str(path), '--exact', 'compiler_cache_does_not_cache_a_test_result'],
                    cwd=root, env=dict(cargo_env, FIXTURE_EXPECT=expected,
                        **({'FIXTURE_FAIL':'1'} if fail else {}),
                        LLVM_PROFILE_FILE=str(raw / (label+'-%p.profraw'))),
                    capture_output=True, text=True, timeout=10)
                self.assertEqual(result.returncode, 101 if fail else 0, result.stdout+result.stderr)
                self.assertTrue(list(raw.glob(label+'-*.profraw')))
            base.rmdir()  # Cold Actions checkout has no compiler directory yet.
            reuse.restore_source_times(environment, root)
            self.assertTrue(base.is_dir())
            first = build(); binary = Path(first['executable']); original = hashlib.sha256(binary.read_bytes()).hexdigest()
            execute(binary, 'first')
            reuse.save_source_times(environment, root)
            pending = root / '.git' / reuse.SOURCE_PENDING
            pending.unlink()
            # Model a later clean Actions checkout without modifying any bytes.
            for path in (root / 'Cargo.toml', root / 'Cargo.lock', root / 'src/lib.rs'):
                os.utime(path, ns=(time.time_ns(), time.time_ns()))
            reuse.restore_source_times(environment, root)
            cached = build()
            self.assertTrue(cached['fresh'])
            self.assertEqual(hashlib.sha256(binary.read_bytes()).hexdigest(), original)
            execute(binary, 'cached')
            execute(binary, 'fresh-failure', fail=True)
            # A missing compiler output is never relabeled as fresh or passing.
            binary.unlink()
            self.assertFalse(build()['fresh'])
            execute(binary, 'relinked')
            pending.unlink()
            source = root / 'src/lib.rs'; stamp = source.stat().st_mtime_ns
            changed = source.read_text().replace('u32 { 7 }', 'u32 { 8 }')
            self.assertEqual(len(changed.encode()), source.stat().st_size)
            source.write_text(changed); os.utime(source, ns=(stamp, stamp))
            subprocess.run(['git', 'add', 'src/lib.rs'], cwd=root, check=True, timeout=5)
            for changed_time in (stamp, stamp + 1):
                # Even source+1ns still predates the old completed build and
                # could otherwise fool Cargo's dep-info mtime comparison.
                os.utime(source, ns=(changed_time, changed_time))
                with self.assertRaisesRegex(ValueError, 'non-newer cached timestamp'):
                    reuse.restore_source_times(environment, root)
                self.assertEqual(source.read_text(), changed)
                self.assertFalse(pending.exists())
            # A genuine newer changed input is kept newer and Cargo rebuilds it.
            now = time.time_ns(); os.utime(source, ns=(now, now))
            reuse.restore_source_times(environment, root)
            self.assertEqual(source.stat().st_mtime_ns, now)
            self.assertFalse(build()['fresh'])
            execute(binary, 'changed', expected='8')

    def test_actual_watched_schema_directory_build_is_fresh_only_for_identical_closed_inputs(self):
        import hashlib
        import json
        import shutil
        import subprocess
        import time
        with tempfile.TemporaryDirectory(prefix='gz-watched-schema-times-') as directory:
            root, base, environment = self.checkout(directory)
            environment['GZ_VERIFY_DEADLINE'] = str(min(float(os.environ.get('GZ_VERIFY_DEADLINE', 'inf')), time.monotonic()+180))
            proto = root / 'crates/gz-sim-proto'
            proto.mkdir(parents=True)
            shutil.copytree(ROOT / reuse.SCHEMA_ROOT, proto / 'schemas')
            for name in ('schema-source.json', 'build.rs'):
                shutil.copy2(ROOT / 'crates/gz-sim-proto' / name, proto / name)
            for path in [proto, *proto.rglob('*')]:
                path.chmod(0o755 if path.is_dir() else 0o644)
            (root / 'build.rs').write_text(r'''use std::{env,fs,io::Write,path::PathBuf};
fn main() {
 let root=PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
 let schemas=root.join("crates/gz-sim-proto/schemas");
 println!("cargo:rerun-if-changed={}",schemas.display());
 assert!(schemas.join("gz/msgs/double.proto").is_file());
 assert!(!schemas.join("surprise.proto").exists());
 let out=PathBuf::from(env::var_os("OUT_DIR").unwrap());
 writeln!(fs::OpenOptions::new().create(true).append(true).open(out.join("actual-runs")).unwrap(),"run").unwrap();
 let generated=out.join("schema-value.rs");
 let bytes=b"pub fn answer() -> u32 { 7 }\n";
 if fs::read(&generated).ok().as_deref()!=Some(bytes.as_slice()) {fs::write(generated,bytes).unwrap();}
}
''')
            source = root / 'src/lib.rs'
            source.write_text(source.read_text().replace('pub fn answer() -> u32 { 7 }',
                'include!(concat!(env!("OUT_DIR"), "/schema-value.rs"));'))
            (root / 'build.rs').chmod(0o644); source.chmod(0o644)
            subprocess.run(['git', 'add', '.'], cwd=root, check=True, timeout=5)
            target = base / ('b' * 64) / 'ordinary'
            cargo_env = {k:v for k,v in os.environ.items() if not k.startswith(('CARGO_', 'RUST', 'LLVM_'))}
            cargo_env.update(CARGO_TARGET_DIR=str(target), CARGO_NET_OFFLINE='true',
                CARGO_INCREMENTAL='0', CARGO_PROFILE_TEST_DEBUG='0', RUSTUP_TOOLCHAIN='1.97.1')
            def build(passed=True):
                result = subprocess.run(['cargo','test','--locked','--offline','--no-run','--message-format=json'],
                    cwd=root, env=cargo_env, capture_output=True, text=True, timeout=30)
                self.assertEqual(result.returncode==0, passed, result.stderr)
                rows = [json.loads(l) for l in result.stdout.splitlines() if l.startswith('{')]
                if not passed: return None
                self.assertEqual(rows[-1], dict(reason='build-finished', success=True))
                return next(r for r in rows if r.get('reason')=='compiler-artifact' and r.get('executable') and r['profile']['test'])
            reuse.restore_source_times(environment, root)
            first = build(); self.assertFalse(first['fresh'])
            counter = next(target.glob('debug/build/mtime-fixture-*/out/actual-runs'))
            generated = counter.with_name('schema-value.rs')
            generated_card = (hashlib.sha256(generated.read_bytes()).hexdigest(), generated.stat().st_mtime_ns)
            self.assertEqual(counter.read_text(), 'run\n')
            reuse.save_source_times(environment, root)
            previous = reuse.source_time_read(base / reuse.SOURCE_TIMES)
            pending = root / '.git' / reuse.SOURCE_PENDING; pending.unlink()
            schema_dirs = [proto / 'schemas', proto / 'schemas/gz', proto / 'schemas/gz/msgs']
            now = time.time_ns()
            for name in previous['files']: os.utime(root/name, ns=(now,now))
            for path in schema_dirs: os.utime(path, ns=(now,now))
            reuse.restore_source_times(environment, root)
            cached = build(); self.assertTrue(cached['fresh'])
            self.assertEqual(counter.read_text(), 'run\n')
            self.assertEqual(generated_card, (hashlib.sha256(generated.read_bytes()).hexdigest(), generated.stat().st_mtime_ns))
            derived = max(c['mtime_ns'] for n,c in previous['files'].items() if n.startswith(reuse.SCHEMA_ROOT+'/'))
            self.assertEqual({p.stat().st_mtime_ns for p in schema_dirs}, {derived})
            pending.unlink()
            current = reuse.source_time_inventory(root, time.monotonic()+10)
            for guard in reuse.SCHEMA_GUARDS:
                incompatible = deepcopy(previous)
                incompatible['files'][guard]['sha256'] = '0'*64
                self.assertEqual(reuse.schema_directory_times(root,current,incompatible,time.monotonic()+10), [])
            unpublished = dict(previous, published_ns=derived-1)
            with self.assertRaisesRegex(ValueError, 'postdates'):
                reuse.schema_directory_times(root,current,unpublished,time.monotonic()+10)
            # A late untracked insertion after the last directory utime must
            # still refuse before a pending snapshot or compiler can consume it.
            import stat
            actual_utime = os.utime; directory_writes = 0
            injected = proto / 'schemas/surprise.proto'
            def insert_after_normalization(path, *args, **kwargs):
                nonlocal directory_writes
                actual_utime(path, *args, **kwargs)
                if isinstance(path, int) and stat.S_ISDIR(os.fstat(path).st_mode):
                    directory_writes += 1
                    if directory_writes == 3: injected.write_text('untracked late schema')
            with patch.object(reuse.os, 'utime', side_effect=insert_after_normalization), self.assertRaisesRegex(ValueError, 'physical schema'):
                reuse.restore_source_times(environment, root)
            self.assertFalse(pending.exists()); self.assertEqual(counter.read_text(), 'run\n')
            injected.unlink()
            changed = proto / 'schemas/gz/msgs/double.proto'; original = changed.read_bytes()
            changed.write_bytes(original+b'\n// changed canonical input\n')
            subprocess.run(['git','add','.'], cwd=root, check=True, timeout=5)
            reuse.restore_source_times(environment, root)
            build(); self.assertEqual(counter.read_text(), 'run\nrun\n')
            pending.unlink()
            changed.write_bytes(original); subprocess.run(['git','add','.'],cwd=root,check=True,timeout=5)
            for defect in ('untracked', 'empty-directory', 'symlink'):
                extra = proto / 'schemas/surprise.proto'
                if defect=='empty-directory': extra.mkdir()
                elif defect=='symlink': extra.symlink_to(changed)
                else: extra.write_text('unexpected schema')
                with self.subTest(defect=defect), self.assertRaisesRegex(ValueError, 'physical schema'):
                    reuse.restore_source_times(environment, root)
                self.assertFalse(pending.exists())
                if extra.is_dir(): extra.rmdir()
                else: extra.unlink()
            changed.unlink(); subprocess.run(['git','add','.'],cwd=root,check=True,timeout=5)
            reuse.restore_source_times(environment, root)
            build(passed=False)  # The retained whole-directory watcher sees the removed input.
            pending.unlink()
            # A legacy snapshot lacking canonical policy refuses ONLY the directory optimization.
            legacy = dict(previous, files={n:c for n,c in previous['files'].items() if n not in reuse.SCHEMA_GUARDS})
            current = reuse.source_time_inventory(root, time.monotonic()+10)
            self.assertEqual(reuse.schema_directory_times(root,current,legacy,time.monotonic()+10), [])

    def test_context_refuses_postbuild_source_changes_and_frozen_worktree_inputs(self):
        import json
        import subprocess
        with tempfile.TemporaryDirectory(prefix='gz-source-times-') as directory:
            root, base, env = self.checkout(directory)
            initial = reuse.restore_source_times(env, root)
            source = root / 'src/lib.rs'
            source.write_text(source.read_text().replace('u32 { 7 }', 'u32 { 8 }'))
            subprocess.run(['git', 'add', 'src/lib.rs'], cwd=root, check=True, timeout=5)
            with self.assertRaisesRegex(ValueError, 'changed after prebuild'):
                reuse.save_source_times(env, root)
            self.assertFalse((base / reuse.SOURCE_TIMES).exists())
            for changed in (dict(env, GZ_CACHE_MUTABLE_CHECKOUT='0'), dict(env, GITHUB_ACTIONS='false'),
                            dict(env, GITHUB_WORKSPACE=str(root.parent))):
                with self.assertRaises(ValueError): reuse.restore_source_times(changed, root)
            # A linked/frozen worktree's .git file never passes the mutable
            # Actions-checkout admission, even if a caller supplies the flag.
            other = Path(directory) / 'worktree'; other.mkdir(mode=0o700)
            (other / '.git').write_text('gitdir: '+str(root / '.git')+'\n')
            with self.assertRaises(ValueError):
                reuse.source_time_locations(dict(env, GITHUB_WORKSPACE=str(other)), other)
            context = base / reuse.SOURCE_TIMES
            reuse.source_time_write(context, initial, exclusive=True)
            (root / '.git' / reuse.SOURCE_PENDING).unlink()
            with self.assertRaisesRegex(ValueError, 'completed publication'):
                reuse.restore_source_times(env, root)
            bad = deepcopy(initial); bad['files']['src/lib.rs']['mtime_ns'] = 1.5
            context.write_text(json.dumps(bad))
            with self.assertRaisesRegex(ValueError, 'entry'): reuse.source_time_read(context)
            context.unlink(); context.symlink_to(root / '.git' / reuse.SOURCE_PENDING)
            with self.assertRaises(ValueError): reuse.source_time_read(context)


    def test_elf_cache_priorities_fit_a_byte_budget_without_removing_other_outputs(self):
        with tempfile.TemporaryDirectory(prefix='gz-selected-elf-cache-') as directory:
            root = Path(directory).resolve(); base = root / 'cache'
            selected = base / ('a' * 64); deps = selected / 'ordinary/debug/deps'
            deps.mkdir(parents=True)
            for path in (base, selected, selected / 'ordinary', deps.parent, deps): path.chmod(0o700)
            (base / '.lock').write_bytes(b''); (base / '.lock').chmod(0o600)
            inputs = {}
            for name, size in [('local_robot_foundations-0123456789abcdef', 20),
                               ('terrain_walk-0123456789abcdef', 12),
                               ('serial_transfer-0123456789abcdef', 10), ('other_test', 8)]:
                path = deps / name; path.write_bytes(b'\x7fELF'+b'x'*(size-4)); path.chmod(0o700)
                inputs[path] = path.read_bytes()
            with patch.object(reuse, 'CACHE_ELF_BYTES', 30):
                options = reuse.build_cache_tar_options(
                    dict(CHECK_NAME='verify-ordinary', GZ_VERIFY_BUILD_CACHE=str(base), GITHUB_WORKSPACE=str(root), TAR_OPTIONS=''),
                    dict(build_cache_namespace=str(selected)), root=root)
            patterns = Path(options.removeprefix('--exclude-from=')).read_text().splitlines()
            self.assertNotIn(os.path.relpath(deps / 'local_robot_foundations-0123456789abcdef', root), patterns)
            self.assertIn(os.path.relpath(deps / 'terrain_walk-0123456789abcdef', root), patterns)
            self.assertNotIn(os.path.relpath(deps / 'serial_transfer-0123456789abcdef', root), patterns)
            self.assertIn(os.path.relpath(deps / 'other_test', root), patterns)
            # All three priority roots fit first: 20 + 12 + 10 = 42 bytes.
            # The nonpriority 8-byte root fits exactly at 50, but not at 49.
            for budget, fallback_fits in ((49, False), (50, True)):
                with patch.object(reuse, 'CACHE_ELF_BYTES', budget):
                    options = reuse.build_cache_tar_options(
                        dict(CHECK_NAME='verify-ordinary', GZ_VERIFY_BUILD_CACHE=str(base), GITHUB_WORKSPACE=str(root), TAR_OPTIONS=''),
                        dict(build_cache_namespace=str(selected)), root=root)
                patterns = Path(options.removeprefix('--exclude-from=')).read_text().splitlines()
                for name in ('local_robot_foundations', 'terrain_walk', 'serial_transfer'):
                    self.assertNotIn(os.path.relpath(deps / (name+'-0123456789abcdef'), root), patterns)
                self.assertEqual(os.path.relpath(deps / 'other_test', root) not in patterns, fallback_fits)
            self.assertEqual(inputs, {path:path.read_bytes() for path in inputs})
