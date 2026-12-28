# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Authenticated API and native cache-archive controls; no hosted job or network."""
from copy import deepcopy
from contextlib import contextmanager, redirect_stderr, redirect_stdout
import ast
import io
import json
import socket
import ssl
import traceback
from urllib.error import HTTPError, URLError
from datetime import datetime, timedelta, timezone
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

    def test_job_scoped_proof_allows_queue_age_but_bounds_each_role_and_its_upload(self):
        run = dict(self.run, created_at='2026-12-14T22:44:00Z', updated_at='2026-12-14T23:55:00Z')
        jobs, artifacts = deepcopy(self.jobs), deepcopy(self.artifacts)
        for job in jobs['jobs']:
            job.update(started_at='2026-12-14T23:35:00Z', completed_at='2026-12-14T23:55:00Z')
        for artifact in artifacts['artifacts']:
            artifact.update(created_at='2026-12-14T23:50:00Z', updated_at='2026-12-14T23:55:00Z')
        self.assertFalse(reuse.review_run(run, self.current, 'owner/repo', self.sha))
        self.assertTrue(reuse.review_run(run, self.current, 'owner/repo', self.sha, per_job=True))
        before = reuse.timestamp(self.current['created_at'])
        self.assertFalse(reuse.complete_proof(run, jobs, artifacts, self.sha, self.now, before))
        self.assertTrue(reuse.complete_proof(run, jobs, artifacts, self.sha, self.now, before, per_job=True))
        for fault in ('long_job', 'future_start', 'early_artifact', 'late_artifact', 'wrong_role_time'):
            bad_jobs, bad_artifacts = deepcopy(jobs), deepcopy(artifacts)
            if fault == 'long_job': bad_jobs['jobs'][0]['started_at'] = '2026-12-14T22:50:00Z'
            elif fault == 'future_start': bad_jobs['jobs'][0]['started_at'] = '2026-12-14T23:56:00Z'
            elif fault == 'early_artifact': bad_artifacts['artifacts'][0]['created_at'] = '2026-12-14T23:34:59Z'
            elif fault == 'late_artifact': bad_artifacts['artifacts'][0]['updated_at'] = '2026-12-14T23:55:01Z'
            else: bad_jobs['jobs'][0]['completed_at'] = '2026-12-14T23:49:59Z'
            with self.subTest(fault=fault):
                self.assertFalse(reuse.complete_proof(run, bad_jobs, bad_artifacts, self.sha, self.now, before, per_job=True))

    def test_current_sixty_minute_job_and_aggregate_proof_boundaries(self):
        before = reuse.timestamp('2026-12-15T01:00:00Z')
        started = reuse.timestamp('2026-12-14T23:00:00Z')
        for seconds in (2640, 2700, 3599, 3600, 3601):
            ended = (started + timedelta(seconds=seconds)).strftime('%Y-%m-%dT%H:%M:%SZ')
            run = dict(self.run, updated_at=ended)
            jobs, artifacts = deepcopy(self.jobs), deepcopy(self.artifacts)
            for job in jobs['jobs']:
                job.update(started_at=run['created_at'], completed_at=ended)
            for artifact in artifacts['artifacts']:
                artifact.update(created_at=ended, updated_at=ended)
            with self.subTest(seconds=seconds):
                for per_job in (False, True):
                    self.assertEqual(reuse.complete_proof(run, jobs, artifacts, self.sha,
                        before, before, per_job=per_job), seconds < 3600)
                self.assertEqual(reuse.review_run(run, dict(self.current,
                    created_at='2026-12-15T01:00:00Z'), 'owner/repo', self.sha), seconds < 3600)

    def test_non_main_push_and_every_pull_request_never_query_or_reuse(self):
        for event, ref in [('push', 'refs/heads/review/bounded'), ('pull_request', 'refs/pull/1/merge')]:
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
            if '/actions/runs?' in path:
                return {'workflow_runs': [dict(self.run, head_branch='main'), self.run]}
            if '/attempts/2/jobs?' in path: return self.jobs
            if '/runs/10/artifacts?' in path: return self.artifacts
            self.fail(path)
        self.assertEqual(reuse.lookup(self.environment, fetch, self.now), self.run)
        self.assertEqual(len(paths), 4)
        self.assertEqual(paths[1], f'/repos/owner/repo/actions/runs?head_sha={self.sha}&per_page=20')
        self.assertIn('/runs/10/attempts/2/jobs?', paths[2])

    def test_main_push_can_reuse_prior_dispatch_only_with_complete_original_proof(self):
        dispatched = dict(self.run, event='workflow_dispatch')
        calls = []
        def fetch(path):
            calls.append(path)
            if path.endswith('/runs/20'): return self.current
            if '/actions/runs?' in path: return {'workflow_runs': [dispatched]}
            if '/attempts/2/jobs?' in path: return self.jobs
            if '/runs/10/artifacts?' in path: return self.artifacts
            self.fail(path)
        self.assertEqual(reuse.lookup(self.environment, fetch, self.now), dispatched)
        self.assertEqual(calls[1], f'/repos/owner/repo/actions/runs?head_sha={self.sha}&per_page=20')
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
            self.assertIsNone(reuse.lookup(dict(self.environment, GZ_CI_PRIOR_RUN_ID='10'),
                                          lambda _: self.fail('recovery input cannot claim Main reuse'), self.now))
            review.assert_not_called()

    def test_repository_discovery_filters_unrelated_rows_before_the_eligible_budget(self):
        dispatched = dict(self.run, event='workflow_dispatch')
        unrelated = [
            dict(self.run, path='.github/workflows/downstream.yml'),
            dict(self.run, head_branch='main'),
            dict(self.run, head_sha='b'*40),
            dict(self.run, repository={'full_name':'foreign/repo'}),
            dict(self.run, head_repository={'full_name':'contributor/fork'}),
            dict(self.run, status='in_progress', conclusion=None),
            dict(self.run, conclusion='failure'),
        ]
        for index, run in enumerate(unrelated):
            run['id'] = 100 + index
        calls = []
        def fetch(path):
            calls.append(path)
            if path.endswith('/runs/20'): return self.current
            if path == f'/repos/owner/repo/actions/runs?head_sha={self.sha}&per_page=20':
                return {'workflow_runs': unrelated + [dispatched]}
            if path == '/repos/owner/repo/actions/runs/10/attempts/2/jobs?per_page=100': return self.jobs
            if path == '/repos/owner/repo/actions/runs/10/artifacts?per_page=100': return self.artifacts
            self.fail('unrelated run queried or wrong discovery endpoint: ' + path)
        with patch.object(reuse, 'complete_proof', wraps=reuse.complete_proof) as proof:
            result = reuse.lookup(self.environment, fetch, self.now)
        self.assertEqual(result, dispatched)
        self.assertEqual(proof.call_count, 1)
        self.assertEqual(len(calls), 4)

    def test_repository_discovery_inspects_at_most_twenty_rows_even_if_api_overreturns(self):
        rows = [dict(self.run, id=100+i, path='.github/workflows/downstream.yml') for i in range(20)]
        rows.append(self.run)
        calls = []
        def fetch(path):
            calls.append(path)
            if path.endswith('/runs/20'): return self.current
            if path == f'/repos/owner/repo/actions/runs?head_sha={self.sha}&per_page=20':
                return {'workflow_runs': rows}
            self.fail('row beyond page budget triggered proof IO: ' + path)
        with patch.object(reuse, 'review_run', wraps=reuse.review_run) as review, \
                patch.object(reuse, 'complete_proof', wraps=reuse.complete_proof) as proof:
            self.assertIsNone(reuse.lookup(self.environment, fetch, self.now))
        self.assertEqual(review.call_count, 20)
        proof.assert_not_called()
        self.assertEqual(len(calls), 2)

    def test_only_three_eligible_runs_get_full_proof_and_incomplete_proof_never_qualifies(self):
        # A passing third eligible run is reachable through unrelated rows;
        # a passing fourth cannot extend the bounded proof search.
        for valid_position in (3, 4):
            runs = [dict(self.run, id=i, run_number=i, event='workflow_dispatch') for i in range(1,5)]
            rows = []
            for run in runs:
                rows.extend((dict(run, id=100+run['id'], head_branch='main'), run))
            paths = []
            def fetch(path):
                paths.append(path)
                if path.endswith('/runs/20'): return self.current
                if path == f'/repos/owner/repo/actions/runs?head_sha={self.sha}&per_page=20':
                    return {'workflow_runs': rows}
                for run in runs[:3]:
                    run_id = run['id']
                    if path == f'/repos/owner/repo/actions/runs/{run_id}/attempts/2/jobs?per_page=100':
                        jobs = deepcopy(self.jobs)
                        for job in jobs['jobs']: job['run_id'] = run_id
                        if run_id != valid_position:
                            jobs['jobs'].pop()
                            jobs['total_count'] -= 1
                        return jobs
                    if path == f'/repos/owner/repo/actions/runs/{run_id}/artifacts?per_page=100':
                        artifacts = deepcopy(self.artifacts)
                        for artifact, prefix in zip(artifacts['artifacts'], reuse.ARTIFACTS):
                            artifact['name'] = f'{prefix}-{run_id}-2'
                            artifact['workflow_run']['id'] = run_id
                        return artifacts
                self.fail('proof search exceeded three eligible runs: ' + path)
            with self.subTest(valid_position=valid_position), \
                    patch.object(reuse, 'complete_proof', wraps=reuse.complete_proof) as proof, \
                    patch.object(reuse, 'complete_recovery_review', side_effect=ValueError('not recovery proof')) as recovery:
                result = reuse.lookup(self.environment, fetch, self.now)
            self.assertEqual(result, runs[2] if valid_position == 3 else None)
            self.assertEqual(proof.call_count, 3)
            self.assertEqual(recovery.call_count, 2 if valid_position == 3 else 3)
            self.assertEqual(len(paths), 8)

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
        for recovered in (False,True):
            with self.subTest(recovered=recovered),tempfile.TemporaryDirectory() as directory:
                output, summary = [Path(directory) / name for name in ('output', 'summary')]
                environment = dict(self.environment, GH_TOKEN='not-a-real-token',
                                   GITHUB_OUTPUT=str(output), GITHUB_STEP_SUMMARY=str(summary))
                prior=dict(self.run,**({'producer_origin':{'run_id':9}}if recovered else{}))
                with patch.dict(os.environ, environment, clear=True), \
                        patch.object(reuse, 'build_opener'), patch.object(reuse, 'lookup', return_value=prior):
                    reuse.main()
                self.assertEqual(output.read_text(), 'reused=true\n')
                self.assertIn('no checks executed', summary.read_text())
                self.assertIn('/actions/runs/10/attempts/2', summary.read_text())
                self.assertIn(self.sha, summary.read_text())
                self.assertIn('Two recovery finalizers'if recovered else'All fifteen original jobs',summary.read_text())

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
            GZ_VERIFY_DEADLINE=str(time.monotonic()+300), GZ_VERIFY_WORK_SECONDS='3600',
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
                       GZ_VERIFY_DEADLINE=str(deadline), GZ_VERIFY_WORK_SECONDS='3600', CHECK_NAME='verify-core-inputs',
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
            # Three 12-byte bodies fit; the direct hardlink must not charge a fourth.
            with patch.object(reuse, 'CACHE_ELF_BYTES', 36):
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

    def test_cache_budget_counts_hardlink_bodies_once_and_restores_every_alias(self):
        import subprocess
        with tempfile.TemporaryDirectory(prefix='gz-cache-hardlinks-') as directory:
            root = Path(directory).resolve()
            base = root / 'cache'; selected = base / ('a' * 64)
            deps = selected / 'ordinary/debug/deps'
            deps.mkdir(parents=True)
            for path in (base, selected, deps.parent.parent, deps.parent, deps):
                path.chmod(0o700)
            (base / '.lock').write_bytes(b''); (base / '.lock').chmod(0o600)
            direct = deps.parent / 'gz-sim-rs'
            direct.write_bytes(b'\x7fELF' + b'x' * 16); direct.chmod(0o700)
            hashed = deps / 'gz_sim_rs-0123456789abcdef'
            os.link(direct, hashed)
            # Byte equality does not establish alias identity: this independent
            # inode must consume its own budget, even with identical contents.
            copy = deps / 'z_independent'
            copy.write_bytes(direct.read_bytes()); copy.chmod(0o700)
            small = deps / 'small_test'
            small.write_bytes(b'\x7fELFtiny'); small.chmod(0o700)
            environment = dict(CHECK_NAME='verify-ordinary', GZ_VERIFY_BUILD_CACHE=str(base),
                               GITHUB_WORKSPACE=str(root), TAR_OPTIONS='')
            report = dict(build_cache_namespace=str(selected))
            original = {p: (p.read_bytes(), p.stat().st_ino, p.stat().st_mode)
                        for p in (direct, hashed, copy, small)}
            # Both aliases and the 8-byte second root fit exactly in 28 bytes.
            # A 19-byte cap cannot admit either alias of the 20-byte root.
            for budget, keep_root in ((28, True), (19, False)):
                with patch.object(reuse, 'CACHE_ELF_BYTES', budget):
                    options = reuse.build_cache_tar_options(environment, report, root=root)
                exclusions = set(Path(options.removeprefix('--exclude-from=')).read_text().splitlines())
                for path in (direct, hashed):
                    self.assertEqual(os.path.relpath(path, root) not in exclusions, keep_root)
                self.assertIn(os.path.relpath(copy, root), exclusions)
                self.assertNotIn(os.path.relpath(small, root), exclusions)
                archive = root / ('cache-' + str(budget) + '.tar')
                created = subprocess.run(['/usr/bin/tar', '--posix', '-cf', str(archive),
                                          '-C', str(root), 'cache'],
                    env=dict(os.environ, TAR_OPTIONS=options), capture_output=True, text=True, timeout=15)
                self.assertEqual(created.returncode, 0, created.stdout + created.stderr)
                restored = root / ('restored-' + str(budget)); restored.mkdir()
                extracted = subprocess.run(['/usr/bin/tar', '-xf', str(archive), '-C', str(restored)],
                    env=dict(os.environ, TAR_OPTIONS=''), capture_output=True, text=True, timeout=15)
                self.assertEqual(extracted.returncode, 0, extracted.stdout + extracted.stderr)
                restored_paths = [restored / p.relative_to(root) for p in (direct, hashed)]
                self.assertTrue(all(p.exists() == keep_root for p in restored_paths))
                if keep_root:
                    self.assertEqual(restored_paths[0].read_bytes(), original[direct][0])
                    self.assertEqual(restored_paths[0].stat().st_ino, restored_paths[1].stat().st_ino)
                self.assertEqual((restored / small.relative_to(root)).read_bytes(), original[small][0])
                self.assertFalse((restored / copy.relative_to(root)).exists())
            self.assertEqual(original, {p: (p.read_bytes(), p.stat().st_ino, p.stat().st_mode)
                                        for p in original})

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
        # A producer completes only after its artifact upload (00:02–00:02:30).
        for job in jobs['jobs']:
            job.update(run_id=20, started_at='2026-12-15T00:01:00Z', completed_at='2026-12-15T00:03:00Z')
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
                         'pre-run-job', 'pre-run-artifact', 'pre-job-artifact', 'post-job-artifact',
                         'wrong-current-attempt', 'wrong-current-source',
                         'wrong-job-attempt', 'duplicate-job-id', 'duplicate-artifact-id', 'old-two-shard-cohort'):
            environment, run, jobs, artifacts, now, fetch = self.current_input_fixture()
            if mutation == 'failed-job': jobs['jobs'][0]['conclusion'] = 'failure'
            elif mutation == 'missing-job': jobs['jobs'].pop(); jobs['total_count'] -= 1
            elif mutation == 'wrong-attempt-artifact': artifacts['artifacts'][0]['name'] = 'core-headless-inputs-20-1'
            elif mutation == 'expired-artifact': artifacts['artifacts'][0]['expired'] = True
            elif mutation == 'pre-run-job': jobs['jobs'][0]['started_at'] = '2026-12-14T23:00:00Z'
            elif mutation == 'pre-run-artifact': artifacts['artifacts'][0]['created_at'] = '2026-12-14T23:00:00Z'
            elif mutation == 'pre-job-artifact': artifacts['artifacts'][0]['created_at'] = '2026-12-15T00:00:59Z'
            elif mutation == 'post-job-artifact': artifacts['artifacts'][0]['updated_at'] = '2026-12-15T00:03:01Z'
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
        for late in ('2026-12-15T00:00:00Z', '2026-12-15T00:01:00Z'):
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


class AuthenticatedProducerRecovery(unittest.TestCase):
    """Real parser/custody and API-domain controls, without hosted calls."""
    def setUp(self):
        ExactReviewQualification.setUp(self)
        import time
        self.candidate = 'b' * 40
        self.base = 'c' * 40
        self.original = dict(self.run, head_sha=reuse.RECOVERY_PRODUCER_SHA,
                             conclusion='failure')
        self.current = dict(self.current, head_sha=self.candidate, event='workflow_dispatch',
            head_branch='review/recovery', status='in_progress', conclusion=None)
        self.now = datetime(2026, 12, 15, 0, 5, tzinfo=timezone.utc)
        self.environment.update(GITHUB_SHA=self.candidate, GZ_CI_RUN_HEAD_SHA=self.candidate,
            GITHUB_EVENT_NAME='workflow_dispatch', GITHUB_REF='refs/heads/review/recovery',
            CHECK_NAME='verify-core', GZ_CI_PRIOR_RUN_ID='10', GZ_CI_PRIOR_RUN_ATTEMPT='2',
            GZ_VERIFY_DEADLINE=str(min(float(os.environ.get('GZ_VERIFY_DEADLINE', 'inf')),
                                        time.monotonic()+300)))
        self.workflow = ('jobs:\n'
            '  verify-core:\n    steps:\n'
            '      - name: Start shared verification deadline\n        run: |\n'
            '          echo deadline\n          echo original\n'
            '      - uses: actions/checkout@fixture\n'
            '      - name: Authenticate completed producer inputs for recovery\n'
            '        run: python3 scripts/ci_qualification_reuse.py --prepare-recovery\n'
            '  verify-renderer:\n    steps:\n'
            '      - name: Start shared verification deadline\n        run: |\n'
            '          echo deadline\n          echo original\n'
            '      - uses: actions/checkout@fixture\n'
            '      - name: Authenticate completed producer inputs for recovery\n'
            '        run: python3 scripts/ci_qualification_reuse.py --prepare-recovery\n'
            '  verify-ordinary:\n    steps:\n'
            '      - name: Run python3 scripts/verify.py\n        run: python3 scripts/verify.py\n')
        self.ordinary_script = '# retained ordinary snapshot\n' \
            'snapshot() {\n    echo exact\n}\nsnapshot\npython3 scripts/verify.py'
        self.workflow=self.workflow.replace('        run: python3 scripts/verify.py\n',
            '        run: |\n'+''.join('          '+line+'\n'for line in self.ordinary_script.splitlines())+
            '        env:\n          GZ_COVERAGE_BASE: ${{ github.event.before }}\n')
        self.family_expressions={}
        for family in ('verify-core-inputs','verify-renderer-inputs'):
            expression=("github.event_name == 'workflow_dispatch' && (inputs.recovery_run != '' || inputs.recovery_attempt != '') && '"
                +family+" (reused)' || format('"+family+" ({0})', matrix.shard)")
            self.family_expressions[family]=expression
            self.workflow+='  '+family+':\n    name: ${{ '+expression+' }}\n    steps: []\n'
        self.workflow+="  verify-core-renderer:\n    name: ${{ format('verify-core-renderer ({0})', matrix.shard) }}\n    steps: []\n"
        self.refresh_sha='f'*64
        self.environment['GZ_CI_RENDERER_INDEX_SHA_3']=self.refresh_sha
        names=('verify-ordinary',self.family_expressions['verify-core-inputs'],'verify-core-renderer (3)',
               self.family_expressions['verify-renderer-inputs'],'verify-core','verify-renderer')
        self.refresh_jobs={'total_count':6,'jobs':[]}
        for index,name in enumerate(names):
            fresh=name=='verify-core-renderer (3)';final=name in ('verify-core','verify-renderer')
            self.refresh_jobs['jobs'].append(dict(id=400+index,name=name,run_id=20,run_attempt=2,
                head_sha=self.candidate,status='in_progress'if final else'completed',
                conclusion=None if final else'success'if fresh else'skipped',
                started_at='2026-12-15T00:00:10Z',completed_at='2026-12-15T00:01:00Z',
                steps=[dict(name=title,number=n+1,status='completed',conclusion='success')for n,title in enumerate(
                    ('Run python3 scripts/verify.py','Bind completed producer index','Retain separate coverage profiles'))]if fresh else[]))
        self.refresh_artifacts={'total_count':1,'artifacts':[dict(id=602,
            name='core-renderer-inputs-shard3-20-2',expired=False,size_in_bytes=100,digest='sha256:'+'f'*64,
            expires_at='2026-12-16T00:00:00Z',created_at='2026-12-15T00:01:00Z',updated_at='2026-12-15T00:01:10Z',
            workflow_run=dict(id=20,head_sha=self.candidate))]}
        self.fields = dict(GZ_CI_ORDINARY_RESULT_SHA='d'*64)
        for prefix in ('HEADLESS', 'RENDERER', 'COMPANION'):
            for index in range(4):
                self.fields[f'GZ_CI_{prefix}_INDEX_SHA_{index}'] = reuse.hashlib.sha256(
                    f'{prefix}-{index}'.encode()).hexdigest()
        self.logs = {}
        for job in self.jobs['jobs']:
            job['head_sha'] = reuse.RECOVERY_PRODUCER_SHA
            job['steps'][0]['number'] = 2
            if job['name'] in ('verify-core', 'verify-renderer'):
                job['conclusion'] = 'failure'
                job['steps'] = [dict(name='Start shared verification deadline', number=1,
                                      status='completed', conclusion='success')]
                fields = {key: value for key, value in self.fields.items()
                          if ('COMPANION' in key) == (job['name']=='verify-renderer')}
                script = 'echo deadline\necho original'
            elif job['name'] == 'verify-ordinary':
                fields, script = {'GZ_COVERAGE_BASE': self.base}, self.ordinary_script
            else:
                continue
            self.logs[job['id']] = self.runner_log(script, fields)
        self.artifacts['artifacts'] = self.artifacts['artifacts'][:13]
        self.artifacts['total_count'] = 13
        for artifact in self.artifacts['artifacts']:
            artifact['workflow_run']['head_sha'] = reuse.RECOVERY_PRODUCER_SHA
            artifact['digest'] = 'sha256:' + reuse.hashlib.sha256(artifact['name'].encode()).hexdigest()
        self.paths = []
        self.policy_calls = []

    @staticmethod
    def runner_log(script, fields):
        rows = ['##[group]Run '+script.splitlines()[0], *script.splitlines(),
                'shell: /usr/bin/bash -e {0}', 'env:',
                *('  '+key+': '+value for key,value in fields.items()),
                '##[endgroup]', 'child output is not authority', 'Cleaning up orphan processes']
        return ''.join('2026-12-14T23:10:00.0000000Z '+row+'\n' for row in rows).encode()

    def fetch(self, path):
        self.paths.append(path)
        if path.endswith('/runs/20'): return self.current
        if path.endswith('/runs/10'): return self.original
        if '/runs/20/attempts/2/jobs?'in path:return self.refresh_jobs
        if '/runs/20/artifacts?'in path:return self.refresh_artifacts
        if '/runs/10/attempts/2/jobs?' in path: return self.jobs
        if '/runs/10/artifacts?' in path: return self.artifacts
        self.fail('unexpected authenticated API path '+path)

    def git(self, root, *arguments, **unused):
        if arguments == ('show', reuse.RECOVERY_PRODUCER_SHA+':'+reuse.WORKFLOW):
            return self.workflow.encode()
        if arguments == ('show', self.candidate+':'+reuse.WORKFLOW):
            return self.workflow.encode()
        if arguments == ('rev-parse', reuse.RECOVERY_PRODUCER_SHA+'^'):
            return self.base.encode()+b'\n'
        self.fail('unexpected Git read '+repr(arguments))

    def policy(self, root, original, current):
        self.policy_calls.append((original,current))
        return dict(baseline_commit=original, baseline_tree=reuse.RECOVERY_PRODUCER_TREE,
                    candidate_commit=current, candidate_tree='e'*40, changes={},
                    unchanged_git_entries=123, verifier_policy_sha256=reuse.RECOVERY_VERIFY_SHA256)

    def authenticate(self, environment=None):
        with patch.object(reuse, 'recovery_git', side_effect=self.git):
            return reuse.authenticate_recovery_inputs(self.environment if environment is None else environment,
                self.fetch, self.now, log_fetch=lambda job:self.logs[job], source_policy=self.policy)

    def test_failed_original_run_can_supply_only_its_thirteen_successful_producers(self):
        core = self.authenticate()
        companion = self.authenticate(dict(self.environment, CHECK_NAME='verify-renderer'))
        self.assertEqual((core['run_id'],core['attempt'],core['source_sha']),
                         (10,2,reuse.RECOVERY_PRODUCER_SHA))
        self.assertEqual(core['recovery']['current']['source_sha'],self.candidate)
        self.assertEqual(core['recovery']['producer']['conclusion'],'failure')
        self.assertEqual(len(core['recovery']['producer_jobs']),13)
        self.assertEqual(len(core['role_artifacts']),9)
        self.assertEqual(len(companion['role_artifacts']),4)
        refresh=core['recovery']['refresh']
        self.assertEqual((refresh['role'],refresh['run_id'],refresh['source_sha'],refresh['current_tree']),
                         ('verify-core-renderer (3)',20,self.candidate,'e'*40))
        self.assertEqual(core['index_sha256']['renderer']['3'],self.refresh_sha)
        self.assertEqual(core['role_artifacts'][refresh['role']],self.refresh_artifacts['artifacts'][0])
        self.assertNotEqual(core['role_artifacts'][refresh['role']],core['recovery']['artifact_cards'][refresh['role']])
        self.assertNotIn('refresh',companion['recovery'])
        self.assertEqual(core['ordinary_result_sha256'],self.fields['GZ_CI_ORDINARY_RESULT_SHA'])
        self.assertEqual(core['index_sha256']['headless']['0'],self.fields['GZ_CI_HEADLESS_INDEX_SHA_0'])
        self.assertEqual(companion['index_sha256']['renderer']['3'],self.fields['GZ_CI_COMPANION_INDEX_SHA_3'])
        self.assertNotEqual(core['index_sha256']['renderer'],companion['index_sha256']['renderer'])
        self.assertIsNone(companion['ordinary_result_sha256'])
        self.assertEqual(core['recovery']['producer']['coverage_base'],self.base)
        for role, card in core['recovery']['aggregate_log_cards'].items():
            self.assertEqual(card['sha256'],reuse.hashlib.sha256(self.logs[card['job_id']]).hexdigest())
            self.assertEqual(card['bytes'],len(self.logs[card['job_id']]))
            self.assertGreater(card['step_number'],0)
        self.assertEqual(self.policy_calls,[(reuse.RECOVERY_PRODUCER_SHA,self.candidate)]*2)
        self.assertTrue(any('/attempts/2/jobs?' in path for path in self.paths))

    def test_recovery_run_is_active_while_a_sibling_job_waits_for_a_runner(self):
        self.current['status'] = 'queued'
        self.assertEqual(self.authenticate()['run_id'], 10)

    def test_recovery_refuses_foreign_callers_partial_inputs_and_renewed_time(self):
        for key,value in [('GITHUB_EVENT_NAME','push'),('GITHUB_REF','refs/heads/main'),
                ('GZ_CI_PRIOR_RUN_ATTEMPT',''),('GZ_CI_PRIOR_RUN_ID','20'),
                ('GITHUB_SHA','f'*40),('GZ_CI_RUN_HEAD_SHA','f'*40),
                ('GZ_CI_HEAD_REPOSITORY','fork/repo'),('GITHUB_RUN_ATTEMPT','1'),
                ('CHECK_NAME','verify-core-inputs'),('GZ_VERIFY_CI_SHARD_INDEX','0'),
                ('GZ_VERIFY_DEADLINE','nan'),('GZ_VERIFY_DEADLINE','inf'),('GZ_VERIFY_DEADLINE','0')]:
            with self.subTest(key=key,value=value), self.assertRaises((ValueError,KeyError)):
                self.authenticate(dict(self.environment,**{key:value}))
        for item,key,value in [(self.current,'created_at','2026-12-14T23:00:00Z'),
                (self.original,'head_sha',self.candidate), (self.original,'status','in_progress'),
                (self.original,'run_attempt',1),(self.original,'head_repository',{'full_name':'fork/repo'})]:
            original=deepcopy(item)
            try:
                item[key]=value
                with self.subTest(key=key,value=value),self.assertRaises(ValueError):self.authenticate()
            finally:item.clear();item.update(original)

    def test_original_jobs_artifacts_authority_and_caps_are_not_optional(self):
        jobs,artifacts=deepcopy(self.jobs),deepcopy(self.artifacts)
        mutations = ('failed_producer','skipped_verifier','missing_producer','foreign_authority',
            'bad_authority_step','boolean_step','duplicate_job','extra_artifact','missing_artifact',
            'expired','bad_digest','oversize','duplicate_artifact','artifact_wrong_head')
        for mutation in mutations:
            self.jobs,self.artifacts=deepcopy(jobs),deepcopy(artifacts)
            job=self.jobs['jobs'][0];artifact=self.artifacts['artifacts'][0]
            authority=next(j for j in self.jobs['jobs']if j['name']=='verify-core')
            if mutation=='failed_producer':job['conclusion']='failure'
            elif mutation=='skipped_verifier':job['steps'][0]['conclusion']='skipped'
            elif mutation=='missing_producer':self.jobs['jobs'].pop(0)
            elif mutation=='foreign_authority':authority['run_id']=11
            elif mutation=='bad_authority_step':authority['steps'][0]['conclusion']='failure'
            elif mutation=='boolean_step':authority['steps'][0]['number']=True
            elif mutation=='duplicate_job':self.jobs['jobs'].append(deepcopy(job))
            elif mutation=='extra_artifact':self.artifacts['artifacts'].append(dict(artifact,id=999,name='unknown'))
            elif mutation=='missing_artifact':self.artifacts['artifacts'].pop(0)
            elif mutation=='expired':artifact['expired']=True
            elif mutation=='bad_digest':artifact['digest']='sha256:unknown'
            elif mutation=='oversize':artifact['size_in_bytes']=2*1024**3+1
            elif mutation=='duplicate_artifact':self.artifacts['artifacts'].append(dict(artifact,id=999))
            elif mutation=='artifact_wrong_head':artifact['workflow_run']['head_sha']=self.candidate
            self.jobs['total_count']=len(self.jobs['jobs']);self.artifacts['total_count']=len(self.artifacts['artifacts'])
            with self.subTest(mutation=mutation),self.assertRaises(ValueError):self.authenticate()
        self.jobs,self.artifacts=jobs,artifacts
        # Existing official-reader limits: 9GiB leaders and 2GiB all followers/ordinary.
        for artifact in self.artifacts['artifacts']:
            artifact['size_in_bytes']=(9 if '-shard0-'in artifact['name']else 2)*1024**3
        self.authenticate()

    def test_only_actual_current_renderer3_replaces_one_original_producer(self):
        jobs,artifacts=deepcopy(self.refresh_jobs),deepcopy(self.refresh_artifacts)
        for mutation in ('missing','extra','wrong_source','wrong_attempt','failed','skipped_verifier',
                'missing_index_step','missing_retention','missing_artifact','bad_digest','late','bad_index'):
            self.refresh_jobs,self.refresh_artifacts=deepcopy(jobs),deepcopy(artifacts)
            job=self.refresh_jobs['jobs'][2];env=dict(self.environment)
            if mutation=='missing':self.refresh_jobs['jobs'].pop(2)
            elif mutation=='extra':self.refresh_jobs['jobs'].append(dict(job,id=999,name='verify-core-renderer (0)'))
            elif mutation=='wrong_source':job['head_sha']=reuse.RECOVERY_PRODUCER_SHA
            elif mutation=='wrong_attempt':job['run_attempt']=1
            elif mutation=='failed':job['conclusion']='failure'
            elif mutation=='skipped_verifier':job['steps'][0]['conclusion']='skipped'
            elif mutation=='missing_index_step':job['steps'].pop(1)
            elif mutation=='missing_retention':job['steps'].pop(2)
            elif mutation=='missing_artifact':self.refresh_artifacts['artifacts']=[]
            elif mutation=='bad_digest':self.refresh_artifacts['artifacts'][0]['digest']='sha256:unknown'
            elif mutation=='late':job['completed_at']='2026-12-15T01:00:00Z'
            elif mutation=='bad_index':env['GZ_CI_RENDERER_INDEX_SHA_3']=''
            self.refresh_jobs['total_count']=len(self.refresh_jobs['jobs'])
            self.refresh_artifacts['total_count']=len(self.refresh_artifacts['artifacts'])
            with self.subTest(mutation=mutation),self.assertRaises(ValueError):self.authenticate(env)
        self.refresh_jobs,self.refresh_artifacts=jobs,artifacts
        companion=self.authenticate(dict(self.environment,CHECK_NAME='verify-renderer'))
        self.assertNotIn('refresh',companion['recovery'])

    def test_only_exact_runner_script_environment_can_authorize_old_outputs(self):
        script='echo deadline\necho original'
        good=self.runner_log(script,self.fields)
        self.assertEqual(reuse.recovery_runner_environment(good,script,self.fields),self.fields)
        self.assertEqual(reuse.recovery_workflow_step(self.workflow,'verify-core',
            name='Start shared verification deadline')[1],script)
        self.assertEqual(reuse.recovery_workflow_step(self.workflow,'verify-ordinary',
            name='Run python3 scripts/verify.py')[1],self.ordinary_script)
        bom=good.replace(b'2026-12-14T23:10:00.0000000Z ##[group]',
                         b'\xef\xbb\xbf2026-12-14T23:10:00.0000000Z ##[group]')
        self.assertEqual(reuse.recovery_runner_environment(bom,script,self.fields),self.fields)
        for malformed in (bom.replace(b'\xef\xbb\xbf',b'\xef\xbb\xbf\xef\xbb\xbf'),
                good.replace(b'Z ##[group]',b'Z \xef\xbb\xbf##[group]'),
                good.replace(b'2026-12-14T23:10:00.0000000Z Cleaning up orphan processes',
                             b'\xef\xbb\xbf2026-12-14T23:10:00.0000000Z Cleaning up orphan processes')):
            with self.assertRaises(ValueError):reuse.recovery_runner_environment(malformed,script,self.fields)
        for mutation in ('truncated','wrong_script','child_only','missing','malformed','conflicting','two_blocks'):
            raw=good
            if mutation=='truncated':raw=good.rsplit(b'Cleaning up orphan processes',1)[0]
            elif mutation=='wrong_script':raw=good.replace(b'echo original',b'echo impostor')
            elif mutation=='child_only':raw=self.runner_log('echo unrelated',{})+b'\nGZ_CI_ORDINARY_RESULT_SHA: '+b'd'*64+b'\n'
            elif mutation=='missing':raw=self.runner_log(script,{})
            elif mutation=='malformed':raw=good.replace(b'  GZ_CI_ORDINARY_RESULT_SHA:',b'not environment:')
            elif mutation=='conflicting':raw=good.replace(b'##[endgroup]',b'  GZ_CI_ORDINARY_RESULT_SHA: '+b'e'*64+b'\n2026-12-14T23:10:00.0000000Z ##[endgroup]')
            elif mutation=='two_blocks':raw=good+self.runner_log(script,dict(self.fields,GZ_CI_ORDINARY_RESULT_SHA='e'*64))
            with self.subTest(mutation=mutation),self.assertRaises(ValueError):
                reuse.recovery_runner_environment(raw,script,self.fields)
        ordinary=next(j for j in self.jobs['jobs']if j['name']=='verify-ordinary')
        original=self.logs[ordinary['id']]
        self.logs[ordinary['id']]=self.runner_log(self.ordinary_script,{'GZ_COVERAGE_BASE':'f'*40})
        with self.assertRaises(ValueError):self.authenticate()
        self.logs[ordinary['id']]=original

    def completed_recovery(self):
        run=dict(self.current,status='completed',conclusion='success',updated_at='2026-12-15T00:30:00Z')
        jobs=deepcopy(self.refresh_jobs);artifacts=deepcopy(self.refresh_artifacts)
        for index,job in enumerate(jobs['jobs']):
            name=job['name']
            if name not in ('verify-core','verify-renderer'):continue
            job.update(status='completed',conclusion='success',completed_at='2026-12-15T00:25:00Z')
            job['steps']=[dict(name='Authenticate completed producer inputs for recovery',number=2,
                              status='completed',conclusion='success'),
                          dict(name='Run python3 scripts/verify.py',number=3,
                              status='completed',conclusion='success')]
            fields={'GZ_CI_PRIOR_RUN_ID':'10','GZ_CI_PRIOR_RUN_ATTEMPT':'2'}
            if name=='verify-core':fields['GZ_CI_RENDERER_INDEX_SHA_3']=self.refresh_sha
            self.logs[job['id']]=self.runner_log('python3 scripts/ci_qualification_reuse.py --prepare-recovery',fields)
            artifacts['artifacts'].append(dict(id=600+index,name=f'{reuse.ROLE_ARTIFACTS[name]}-20-2',
                expired=False,size_in_bytes=100,digest='sha256:'+'e'*64,
                expires_at='2026-12-16T00:00:00Z',created_at='2026-12-15T00:20:00Z',
                updated_at='2026-12-15T00:25:00Z',workflow_run=dict(id=20,head_sha=self.candidate)))
        artifacts['total_count']=len(artifacts['artifacts'])
        return run,jobs,artifacts

    def completed(self,run,jobs,artifacts,environment=None):
        def fetch(path):
            if '/runs/20/attempts/2/jobs?'in path:return jobs
            if '/runs/20/artifacts?'in path:return artifacts
            return self.fetch(path)
        with patch.object(reuse,'recovery_git',side_effect=self.git):
            return reuse.complete_recovery_review(run,jobs,artifacts,self.candidate,
                self.environment if environment is None else environment,fetch,self.now,
                reuse.timestamp('2026-12-15T01:00:00Z'),log_fetch=lambda job:self.logs[job],source_policy=self.policy)

    def test_main_matrix_push_or_empty_dispatch_reuses_one_completed_recovery_level(self):
        for expanded in ('exact_mixed_source_roster',):
            run,jobs,artifacts=self.completed_recovery()
            for event in ('push','workflow_dispatch'):
                main=dict(run,id=30,run_number=30,event=event,head_branch='main',
                          status='in_progress',conclusion=None,created_at='2026-12-15T01:00:00Z')
                env=dict(self.environment,GITHUB_RUN_ID='30',GITHUB_REF='refs/heads/main',GITHUB_EVENT_NAME=event,
                         CHECK_NAME='verify-core-inputs',GZ_VERIFY_CI_SHARD_INDEX='3',GZ_VERIFY_CI_SHARD_COUNT='4',
                         GZ_CI_PRIOR_RUN_ID='',GZ_CI_PRIOR_RUN_ATTEMPT='')
                def fetch(path):
                    if path.endswith('/runs/30'):return main
                    if '/actions/runs?'in path:return {'workflow_runs':[run]}
                    if '/runs/20/attempts/2/jobs?'in path:return jobs
                    if '/runs/20/artifacts?'in path:return artifacts
                    return self.fetch(path)
                with self.subTest(expanded=expanded,event=event),patch.object(reuse,'recovery_git',side_effect=self.git):
                    result=reuse.lookup(env,fetch,datetime(2026,12,15,1,5,tzinfo=timezone.utc),
                        log_fetch=lambda job:self.logs[job],source_policy=self.policy)
                self.assertIsNotNone(result)
                self.assertEqual(result['id'],20)
                self.assertEqual(result['producer_origin']['run_id'],10)
                self.assertEqual(result['producer_origin']['source_sha'],reuse.RECOVERY_PRODUCER_SHA)
                # Every Main caller, including this producer-role caller,
                # must authenticate the actual replacement's execution/window.
                original_jobs=jobs
                for defect in ('skipped_refresh_verifier','late_refresh'):
                    jobs=deepcopy(original_jobs)
                    refreshed=next(row for row in jobs['jobs']if row['name']=='verify-core-renderer (3)')
                    if defect=='skipped_refresh_verifier':refreshed['steps'][0]['conclusion']='skipped'
                    else:refreshed['completed_at']='2026-12-15T01:00:00Z'
                    with self.subTest(event=event,defect=defect),patch.object(reuse,'recovery_git',side_effect=self.git):
                        self.assertIsNone(reuse.lookup(env,fetch,datetime(2026,12,15,1,5,tzinfo=timezone.utc),
                            log_fetch=lambda job:self.logs[job],source_policy=self.policy))
                jobs=original_jobs

    def test_completed_recovery_rejects_missing_extra_executed_or_late_jobs_and_artifacts(self):
        good=self.completed_recovery()
        for mutation in ('missing','extra','foreign_expression','executed_producer','executed_setup','failed_final','late_final','late_artifact',
                         'late_run','bad_digest','foreign_log_pair','recursive_origin'):
            run,jobs,artifacts=deepcopy(good)
            if mutation=='missing':jobs['jobs'].pop(0)
            elif mutation=='extra':jobs['jobs'].append(dict(jobs['jobs'][0],id=900,name='unknown'))
            elif mutation=='foreign_expression':jobs['jobs'][1]['name']=self.family_expressions['verify-core-inputs'].replace('matrix.shard','matrix.foreign')
            elif mutation=='executed_producer':jobs['jobs'][0]['conclusion']='success'
            elif mutation=='executed_setup':jobs['jobs'][0]['steps']=[dict(name='setup',conclusion='success')]
            elif mutation=='failed_final':jobs['jobs'][-1]['conclusion']='failure'
            elif mutation=='late_final':jobs['jobs'][-1]['completed_at']='2026-12-15T01:00:00Z'
            elif mutation=='late_artifact':artifacts['artifacts'][0]['updated_at']='2026-12-15T01:00:00Z'
            elif mutation=='late_run':run['updated_at']='2026-12-15T01:00:00Z'
            elif mutation=='bad_digest':artifacts['artifacts'][0]['digest']='sha256:unknown'
            elif mutation=='foreign_log_pair':
                self.logs[jobs['jobs'][-1]['id']]=self.runner_log('python3 scripts/ci_qualification_reuse.py --prepare-recovery',
                    {'GZ_CI_PRIOR_RUN_ID':'11','GZ_CI_PRIOR_RUN_ATTEMPT':'2'})
            elif mutation=='recursive_origin':self.original['head_sha']=self.candidate
            jobs['total_count']=len(jobs['jobs'])
            with self.subTest(mutation=mutation),self.assertRaises(ValueError):self.completed(run,jobs,artifacts)
            self.original['head_sha']=reuse.RECOVERY_PRODUCER_SHA
            self.completed_recovery()

    def test_reviewed_verifier_projection_keeps_original_test_and_coverage_gates(self):
        current=(ROOT/'scripts/verify.py').read_bytes()
        # Current verification has its own full Source pin. Historical recovery stays
        # bound to its old verifier and cannot admit this new adapter implicitly.
        self.assertEqual(reuse.RECOVERY_VERIFY_SHA256,
            'bf8be695a2cc0306d78de9c142b57465c0556ad08a1bc50faf5059bc65cbd512')
        self.assertEqual(reuse.hashlib.sha256(current).hexdigest(),
            'fa41346bb4b629b54a28138ac77c0a40fca4f856fe3e3588139dccb91944b053')
        with self.assertRaisesRegex(ValueError, 'exact reviewed Source'):
            reuse.recovery_verifier_policy(current,current)
        source=current.decode()
        policy,=[node for node in ast.parse(source).body
                 if isinstance(node,ast.FunctionDef) and node.name=='staged_reuse_policy']
        self.assertEqual(reuse.hashlib.sha256(ast.get_source_segment(source,policy).encode()).hexdigest(),
            'cedc2eae7994e420d5b553b37a43b510e2a33491aa52178d586e417ff1b3abd4')
        # No Git history exists inside a staged export. Reuse the exact admitted
        # serial kernels retained as fixture data, not the new parallel decoder.
        # The production recovery policy and original Source pin stay unchanged.
        fixture_spec = importlib.util.spec_from_file_location(
            'historical_staged_reuse_fixture', ROOT/'tests/test_staged_reuse.py')
        fixture = importlib.util.module_from_spec(fixture_spec)
        fixture_spec.loader.exec_module(fixture)
        historical = fixture.historical_verifier_source().encode()
        original=historical+b'\ndef retained_counter_gate(profile):\n    return profile["counter"] > 0\n'
        # Even bypassing only the fixture's outer hash must not admit the new
        # parallel/cleanup kernels through the historical AST normalizer.
        with patch.object(reuse,'RECOVERY_VERIFY_SHA256',reuse.hashlib.sha256(current).hexdigest()):
            with self.assertRaisesRegex(ValueError, 'reviewed streaming gate Source differs'):
                reuse.recovery_verifier_policy(historical,current)
        with patch.object(reuse,'RECOVERY_VERIFY_SHA256',reuse.hashlib.sha256(original).hexdigest()):
            reuse.recovery_verifier_policy(original,original)
            with self.assertRaises(ValueError):reuse.recovery_verifier_policy(original,original+b'\n# unreviewed\n')
        for before,after in ((b'def ci_check_profile(',b'def ci_check_profile_removed('),
                (b'profile["counter"] > 0',b'True'),
                (b'expected_verifier_sha=None',b'expected_verifier_sha="unchecked"'),
                (b"caller['attempt']",b"proof['attempt']"),
                (b'        return staged_reuse(wire_inputs)\n',b'        return True\n')):
            altered=original.replace(before,after,1)
            self.assertNotEqual(altered,original)
            with self.subTest(before=before),patch.object(reuse,'RECOVERY_VERIFY_SHA256',reuse.hashlib.sha256(altered).hexdigest()),self.assertRaises(ValueError):
                reuse.recovery_verifier_policy(original,altered)

    def test_source_equivalence_closes_real_git_bytes_modes_and_physical_source(self):
        import subprocess
        import time
        with tempfile.TemporaryDirectory()as directory:
            root=Path(directory)
            def git(*args):return subprocess.run(['git',*args],cwd=root,capture_output=True,check=True,timeout=10).stdout
            git('init','--quiet')
            git('config','user.name','fixture');git('config','user.email','fixture@example.invalid')
            for name,body in {'product.rs':'retained product','scripts/verify.py':'old verifier',
                              'docs/TESTING.md':'old tooling'}.items():
                path=root/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_text(body);path.chmod(0o644)
            git('add','.');git('commit','--quiet','-m','original')
            original=git('rev-parse','HEAD').decode().strip();tree=git('rev-parse','HEAD^{tree}').decode().strip()
            (root/'scripts/verify.py').write_text('current verifier')
            (root/'docs/TESTING.md').write_text('reviewed tooling')
            git('add','.');git('commit','--quiet','-m','pipeline')
            current=git('rev-parse','HEAD').decode().strip()
            deadline=min(float(os.environ.get('GZ_VERIFY_DEADLINE','inf')),time.monotonic()+180)
            with patch.dict(os.environ,GZ_VERIFY_DEADLINE=str(deadline)), \
                    patch.object(reuse,'RECOVERY_PRODUCER_SHA',original),patch.object(reuse,'RECOVERY_PRODUCER_TREE',tree), \
                    patch.object(reuse,'recovery_verifier_policy')as policy:
                proof=reuse.recovery_source_equivalence(root,original,current)
                self.assertEqual(set(proof['changes']),{'docs/TESTING.md','scripts/verify.py'})
                policy.assert_called_once_with(b'old verifier',b'current verifier')
                (root/'product.rs').write_text('dirty product')
                with self.assertRaises(ValueError):reuse.recovery_source_equivalence(root,original,current)
                git('checkout','--','product.rs');(root/'product.rs').chmod(0o755)
                with self.assertRaises(ValueError):reuse.recovery_source_equivalence(root,original,current)
                (root/'product.rs').chmod(0o644)
                (root/'product.rs').write_text('changed product');git('add','.');git('commit','--quiet','-m','invalid product')
                with self.assertRaises(ValueError):reuse.recovery_source_equivalence(root,original,git('rev-parse','HEAD').decode().strip())
                git('reset','--hard',current)
                (root/'extra.rs').write_text('extra input');git('add','.');git('commit','--quiet','-m','new path')
                with self.assertRaises(ValueError):reuse.recovery_source_equivalence(root,original,git('rev-parse','HEAD').decode().strip())

    def test_prepared_proof_is_exclusive_and_reauthenticated_before_use(self):
        import json
        with tempfile.TemporaryDirectory()as directory:
            root=Path(directory);module=root/'scripts/ci_qualification_reuse.py'
            module.parent.mkdir();module.write_text('fixture path only')
            output,envfile=root/'output',root/'environment'
            proof=self.authenticate()
            environment=dict(self.environment,GITHUB_OUTPUT=str(output),GITHUB_ENV=str(envfile))
            with patch.object(reuse,'__file__',str(module)),patch.object(reuse,'api_fetcher'), \
                    patch.object(reuse,'authenticate_recovery_inputs',return_value=proof):
                self.assertEqual(reuse.prepare_recovery(environment),proof)
                path=root/'artifacts/verification/recovery-input-proof.json'
                body=path.read_bytes();digest=reuse.hashlib.sha256(body).hexdigest()
                self.assertEqual(path.stat().st_mode&0o777,0o600)
                self.assertIn('producer-run-id=10\n',output.read_text())
                ids=next(line.split('=',1)[1].split(',')for line in output.read_text().splitlines()if line.startswith('producer-artifact-ids='))
                self.assertEqual(len(ids),7)
                self.assertNotIn('602',ids)
                self.assertNotIn(str(proof['recovery']['artifact_cards']['verify-core-renderer (3)']['id']),ids)
                self.assertIn('producer-run-name=profiles-ci-10-2\n',output.read_text())
                self.assertIn('GZ_CI_INPUT_RUN_ATTEMPT=2\n',envfile.read_text())
                bound=dict(environment,GZ_CI_RECOVERY_PROOF=str(path),GZ_CI_RECOVERY_PROOF_SHA256=digest)
                self.assertEqual(reuse.recovery_persisted_proof(bound,deepcopy(proof)),proof)
                with self.assertRaises(FileExistsError):reuse.prepare_recovery(environment)
                wrong=deepcopy(proof);wrong['run_id']=11
                with self.assertRaises(ValueError):reuse.recovery_persisted_proof(bound,wrong)
                with self.assertRaises(ValueError):reuse.recovery_persisted_proof(dict(bound,GZ_CI_RECOVERY_PROOF_SHA256='f'*64),proof)
                path.write_text(json.dumps(wrong));path.chmod(0o600)
                with self.assertRaises(ValueError):reuse.recovery_persisted_proof(bound,proof)

    def test_log_redirect_is_official_bounded_and_does_not_forward_bearer(self):
        import io
        from urllib.error import HTTPError
        class Response(io.BytesIO):
            def __init__(self,body,length=None):
                super().__init__(body);self.headers={'Content-Length':str(len(body)if length is None else length)}
        class Opener:
            def __init__(self,location,body=b'actual log\n',length=None):
                self.location,self.body,self.length,self.requests=location,body,length,[]
            def open(self,request,timeout):
                self.requests.append(request)
                if len(self.requests)==1:
                    raise HTTPError(request.full_url,302,'redirect',{'Location':self.location},None)
                return Response(self.body,self.length)
        environment=dict(self.environment,GH_TOKEN='private-token')
        for value in ('nan','inf','0'):
            with self.subTest(deadline=value),self.assertRaises(ValueError):
                reuse.api_log_fetcher(dict(environment,GZ_VERIFY_DEADLINE=value))
        good=Opener('https://fixture.blob.core.windows.net/log?signature=retained')
        with patch.object(reuse,'build_opener',return_value=good):
            self.assertEqual(reuse.api_log_fetcher(environment)(123),b'actual log\n')
        self.assertEqual(good.requests[0].get_header('Authorization'),'Bearer private-token')
        self.assertIsNone(good.requests[1].get_header('Authorization'))
        for opener in (Opener('https://attacker.invalid/log'),Opener('http://fixture.blob.core.windows.net/log'),
                Opener('https://fixture.blob.core.windows.net/log',length=999),
                Opener('https://fixture.blob.core.windows.net/log',body=b'x'*(4*1024**2+1))):
            with self.subTest(location=opener.location,length=opener.length),patch.object(reuse,'build_opener',return_value=opener),self.assertRaises(ValueError):
                reuse.api_log_fetcher(environment)(123)



class BoundedAuthenticationApi(unittest.TestCase):
    SECRET = 'private-token-url-body-exception-marker'
    PATH = '/repos/owner/repo/actions/runs/20?signature=' + SECRET

    @contextmanager
    def scripted(self, actions, *, inherited=999):
        clock, delays, requests = [0.0], [], []
        pending = list(actions)
        def open_request(request, timeout):
            requests.append((request, timeout))
            self.assertTrue(pending, 'unexpected extra API request')
            elapsed, result = pending.pop(0)
            clock[0] += elapsed
            if isinstance(result, BaseException): raise result
            return io.BytesIO(result)
        def sleep(delay):
            delays.append(delay)
            clock[0] += delay
        stdout, stderr = io.StringIO(), io.StringIO()
        with patch.object(reuse, 'build_opener') as build, \
                patch.object(reuse.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(reuse.time, 'sleep', side_effect=sleep), \
                redirect_stdout(stdout), redirect_stderr(stderr):
            build.return_value.open.side_effect = open_request
            fetch = reuse.api_fetcher(dict(GH_TOKEN=self.SECRET, GZ_VERIFY_DEADLINE=str(inherited)))
            yield fetch, clock, delays, requests
        self.assertNotIn(self.SECRET, stdout.getvalue()+stderr.getvalue())
        self.assertNotIn('api.github.com', stdout.getvalue()+stderr.getvalue())

    def http_error(self, code):
        return HTTPError('https://api.github.com' + self.PATH, code, self.SECRET,
                         {'Retry-After':'999999', 'X-Private':self.SECRET}, io.BytesIO(self.SECRET.encode()))

    def assert_safe(self, error, category):
        self.assertIsInstance(error, reuse.InputProofError)
        self.assertEqual(str(error), category)
        diagnostic = ''.join(traceback.format_exception(error))
        self.assertNotIn(self.SECRET, diagnostic)
        self.assertNotIn('api.github.com', diagnostic)
        self.assertNotIn('Bearer', diagnostic)

    def test_transient_service_errors_retry_then_return_only_the_valid_response(self):
        for code in (500, 502, 503, 504):
            with self.subTest(code=code), self.scripted([(0, self.http_error(code)), (0, b'{"ok":true}')]) as state:
                fetch, _, delays, requests = state
                self.assertEqual(fetch(self.PATH), {'ok':True})
                self.assertEqual(delays, [.25])
                self.assertEqual(len(requests), 2)
                self.assertTrue(all(request.get_header('Authorization') == 'Bearer '+self.SECRET
                                    for request, _ in requests))

    def test_only_selected_transient_transport_errors_retry(self):
        errors = [TimeoutError(self.SECRET), ConnectionResetError(self.SECRET),
                  ConnectionAbortedError(self.SECRET), URLError(TimeoutError(self.SECRET)),
                  URLError(ConnectionResetError(self.SECRET)),
                  URLError(ConnectionAbortedError(self.SECRET)),
                  URLError(socket.gaierror(socket.EAI_AGAIN, self.SECRET))]
        for error in errors:
            with self.subTest(error_type=type(error).__name__), self.scripted([(0,error),(0,b'{}')]) as state:
                fetch, _, delays, requests = state
                self.assertEqual(fetch(self.PATH), {})
                self.assertEqual((delays, len(requests)), ([.25], 2))

    def test_transient_exhaustion_is_bounded_and_sanitized(self):
        with self.scripted([(0,self.http_error(503)) for _ in range(3)]) as state:
            fetch, _, delays, requests = state
            with self.assertRaises(reuse.InputProofError) as raised:
                fetch(self.PATH)
            self.assert_safe(raised.exception, 'api_transient_exhausted')
            self.assertEqual(delays, [.25,.5])
            self.assertEqual(len(requests), 3)

    def test_one_original_deadline_covers_multiple_requests_retries_and_late_response(self):
        for inherited, budget in ((4,4), (999,30)):
            with self.subTest(inherited=inherited), self.scripted([
                    (budget-3,b'{}'), (1.5,TimeoutError(self.SECRET)), (1.25,b'{}')], inherited=inherited) as state:
                fetch, _, delays, requests = state
                self.assertEqual(fetch(self.PATH), {})
                with self.assertRaises(reuse.InputProofError) as raised:
                    fetch(self.PATH)
                self.assert_safe(raised.exception, 'api_deadline')
                self.assertEqual(delays, [.25])
                self.assertEqual([timeout for _,timeout in requests], [min(5,budget),3,1.25])
                with self.assertRaises(reuse.InputProofError) as again:
                    fetch(self.PATH)
                self.assert_safe(again.exception, 'api_deadline')
                self.assertEqual(len(requests), 3)

    def test_retry_backoff_cannot_cross_the_inherited_deadline(self):
        with self.scripted([(0,TimeoutError(self.SECRET))], inherited=.2) as state:
            fetch, clock, delays, requests = state
            with self.assertRaises(reuse.InputProofError) as raised:
                fetch(self.PATH)
            self.assert_safe(raised.exception, 'api_deadline')
            self.assertEqual(delays, [])
            self.assertEqual(clock[0], 0)
            self.assertEqual(len(requests), 1)

    def test_permanent_http_tls_and_unclassified_transport_failures_never_retry(self):
        errors = [(self.http_error(code),'api_http_refused') for code in (301,302,400,401,403,404,422,501)]
        errors.append((self.http_error(429), 'api_rate_limited'))
        errors += [(error,'api_transport_refused') for error in (
            ssl.SSLCertVerificationError(self.SECRET), URLError(ssl.SSLCertVerificationError(self.SECRET)),
            URLError(socket.gaierror(socket.EAI_NONAME,self.SECRET)), URLError(self.SECRET), OSError(self.SECRET))]
        for error, category in errors:
            with self.subTest(category=category,error_type=type(error).__name__), self.scripted([(0,error)]) as state:
                fetch, _, delays, requests = state
                with self.assertRaises(reuse.InputProofError) as raised:
                    fetch(self.PATH)
                self.assert_safe(raised.exception, category)
                self.assertEqual((delays,len(requests)), ([],1))

        with self.assertRaises(reuse.InputProofError) as redirected:
            reuse.NoRedirect().redirect_request(None, None, 302, self.SECRET, {}, 'https://foreign.invalid/'+self.SECRET)
        self.assert_safe(redirected.exception, 'api_redirect_refused')

    def test_malformed_or_oversized_response_never_retries_or_exposes_body(self):
        for body, category in ((self.SECRET.encode(),'api_response_invalid'),
                               (b'x'*(8*1024**2+1),'api_response_bounds')):
            with self.subTest(category=category), self.scripted([(0,body)]) as state:
                fetch, _, delays, requests = state
                with self.assertRaises(reuse.InputProofError) as raised:
                    fetch(self.PATH)
                self.assert_safe(raised.exception, category)
                self.assertEqual((delays,len(requests)), ([],1))

    def test_current_identity_and_proof_refusals_are_categorized_without_retries(self):
        fixture = ExactReviewQualification()
        fixture.setUp()
        for category in (None, 'current_source_identity', 'aggregate_role', 'trusted_outputs', 'run_identity',
                         'jobs_roster', 'job_identity', 'job_status', 'job_interval', 'job_verifier_step',
                         'artifacts_roster', 'artifact_identity', 'artifact_lifetime', 'artifact_interval'):
            environment, run, jobs, artifacts, now, _ = fixture.current_input_fixture()
            if category == 'current_source_identity': environment['GZ_CI_RUN_HEAD_SHA'] = self.SECRET
            elif category == 'aggregate_role': environment['CHECK_NAME'] = 'verify-core-inputs'
            elif category == 'trusted_outputs': environment['GZ_CI_HEADLESS_INDEX_SHA_0'] = ''
            elif category == 'run_identity': run['path'] = self.SECRET
            elif category == 'jobs_roster': jobs['total_count'] += 1
            elif category == 'job_identity': jobs['jobs'][0]['head_sha'] = self.SECRET
            elif category == 'job_status': jobs['jobs'][0]['conclusion'] = self.SECRET
            elif category == 'job_interval': jobs['jobs'][0]['completed_at'] = '2026-12-15T00:00:59Z'
            elif category == 'job_verifier_step': jobs['jobs'][0]['steps'] = []
            elif category == 'artifacts_roster': artifacts['total_count'] += 1
            elif category == 'artifact_identity': artifacts['artifacts'][0]['workflow_run']['head_sha'] = self.SECRET
            elif category == 'artifact_lifetime': artifacts['artifacts'][0]['expired'] = True
            elif category == 'artifact_interval': artifacts['artifacts'][0]['updated_at'] = '2026-12-15T00:03:01Z'
            actions = [(0,json.dumps(data).encode()) for data in (run,jobs,artifacts)]
            with self.subTest(category=category), self.scripted(actions) as state:
                fetch, _, delays, requests = state
                if category is None:
                    proof = reuse.authenticate_current_inputs(environment, fetch, now)
                    self.assertEqual(proof['run_id'], 20)
                    self.assertEqual(proof['ordinary_result_sha256'], environment['GZ_CI_ORDINARY_RESULT_SHA'])
                    self.assertEqual(len(requests), 3)
                else:
                    with self.assertRaises(reuse.InputProofError) as raised:
                        reuse.authenticate_current_inputs(environment, fetch, now)
                    self.assert_safe(raised.exception, category)
                self.assertEqual(delays, [])
                self.assertEqual(len({request.full_url for request,_ in requests}), len(requests))
                self.assertLessEqual(len(requests), 3)

    def test_current_run_is_active_while_a_sibling_job_waits_for_a_runner(self):
        fixture = ExactReviewQualification()
        fixture.setUp()
        for status, accepted in (('in_progress', True), ('queued', True), ('completed', False), ('pending', False)):
            environment, run, jobs, artifacts, now, _ = fixture.current_input_fixture()
            run['status'] = status
            actions = [(0,json.dumps(data).encode()) for data in (run,jobs,artifacts)]
            with self.subTest(status=status), self.scripted(actions) as state:
                if accepted:
                    self.assertEqual(reuse.authenticate_current_inputs(environment, state[0], now)['run_id'], 20)
                else:
                    with self.assertRaises(reuse.InputProofError) as raised:
                        reuse.authenticate_current_inputs(environment, state[0], now)
                    self.assert_safe(raised.exception, 'run_identity')

    def test_mandatory_wrapper_and_optional_main_never_leak_arbitrary_exception_text(self):
        fixture = ExactReviewQualification()
        fixture.setUp()
        environment = dict(fixture.environment, GH_TOKEN=self.SECRET)
        for error in (OSError(self.SECRET), reuse.InputProofError('job_status'), reuse.InputProofError(self.SECRET)):
            with patch.object(reuse, 'api_fetcher', side_effect=error):
                with self.assertRaisesRegex(ValueError, 'unavailable or invalid') as raised:
                    reuse.current_inputs_proof(environment)
            expected = 'job_status' if str(error) == 'job_status' else 'metadata_invalid'
            self.assertTrue(str(raised.exception).endswith(': '+expected))
            self.assertNotIn(self.SECRET, ''.join(traceback.format_exception(raised.exception)))
        with tempfile.TemporaryDirectory() as directory:
            output, summary = Path(directory)/'output', Path(directory)/'summary'
            environment.update(GITHUB_OUTPUT=str(output), GITHUB_STEP_SUMMARY=str(summary))
            stdout, stderr = io.StringIO(), io.StringIO()
            with patch.dict(os.environ, environment, clear=True), \
                    patch.object(reuse, 'api_fetcher', side_effect=OSError(self.SECRET)), \
                    redirect_stdout(stdout), redirect_stderr(stderr):
                reuse.main()
            self.assertEqual(output.read_text(), 'reused=false\n')
            self.assertFalse(summary.exists())
            self.assertNotIn(self.SECRET, stdout.getvalue()+stderr.getvalue()+output.read_text())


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


class R15FinalizerOnlyRecovery(unittest.TestCase):
    """The exact R15 producer set is reused; only current finalizers execute."""
    def setUp(self):
        self.h = AuthenticatedProducerRecovery()
        self.h.setUp()
        self.addCleanup(self.h.doCleanups)
        h = self.h
        h.original.update(id=50090190719, run_attempt=1, head_sha=reuse.RECOVERY_R15_SHA, event='workflow_dispatch')
        ordinary=next(job for job in h.jobs['jobs']if job['name']=='verify-ordinary')
        h.logs[ordinary['id']]=h.runner_log(h.ordinary_script,{'GZ_COVERAGE_BASE':''})
        h.environment.update(GZ_CI_PRIOR_RUN_ID='50090190719', GZ_CI_PRIOR_RUN_ATTEMPT='1')
        h.environment.pop('GZ_CI_RENDERER_INDEX_SHA_3')
        self.now = datetime(2026,12,15,1,5,tzinfo=timezone.utc)
        expression = ("github.event_name == 'workflow_dispatch' && inputs.recovery_run == '50090190719' "
            "&& inputs.recovery_attempt == '1' && 'verify-core-renderer (reused)' || format('verify-core-renderer ({0})', matrix.shard)")
        h.workflow = h.workflow.replace("${{ format('verify-core-renderer ({0})', matrix.shard) }}", '${{ '+expression+' }}')
        for job in h.jobs['jobs']:
            job.update(run_id=50090190719, run_attempt=1, head_sha=reuse.RECOVERY_R15_SHA)
        for card in h.artifacts['artifacts']:
            card['name'] = card['name'].replace('-10-2', '-50090190719-1')
            card['workflow_run'].update(id=50090190719, head_sha=reuse.RECOVERY_R15_SHA)
        for job in h.refresh_jobs['jobs']:
            if job['name'] == 'verify-core-renderer (3)':
                job.update(name=expression, conclusion='skipped', steps=[])
        h.refresh_artifacts = {'total_count':0, 'artifacts':[]}

    def fetch(self, path):
        h = self.h
        if path.endswith('/runs/50090190719'): return h.original
        if '/runs/50090190719/attempts/1/jobs?' in path: return h.jobs
        if '/runs/50090190719/artifacts?' in path: return h.artifacts
        return h.fetch(path)

    def git(self, root, *arguments, **unused):
        h = self.h
        if arguments in (('show', reuse.RECOVERY_R15_SHA+':'+reuse.WORKFLOW),
                         ('show', h.candidate+':'+reuse.WORKFLOW)): return h.workflow.encode()
        if arguments == ('rev-parse', reuse.RECOVERY_R15_SHA+'^'): return h.base.encode()+b'\n'
        self.fail('unexpected exact R15 Git read '+repr(arguments))

    def policy(self, root, original, current):
        self.assertEqual(original, reuse.RECOVERY_R15_SHA)
        return dict(self.h.policy(root, original, current), baseline_tree=reuse.RECOVERY_R15_TREE)

    def authenticate(self, **environment):
        h = self.h
        with patch.object(reuse,'recovery_git',side_effect=self.git):
            return reuse.authenticate_recovery_inputs(dict(h.environment, **environment), self.fetch,
                self.now, log_fetch=lambda job:h.logs[job], source_policy=self.policy)

    def test_all_thirteen_original_producers_remain_exact_and_no_current_refresh_is_required(self):
        for role, expected in (('verify-core',9), ('verify-renderer',4)):
            proof = self.authenticate(CHECK_NAME=role)
            self.assertEqual((proof['source_sha'], proof['run_id'], proof['attempt']),
                             (reuse.RECOVERY_R15_SHA,50090190719,1))
            self.assertEqual(len(proof['recovery']['producer_jobs']),13)
            self.assertEqual(len(proof['role_artifacts']),expected)
            self.assertNotIn('refresh',proof['recovery'])
            self.assertEqual(proof['recovery']['deadline_policy'],'per-job-v1')
            self.assertEqual(proof['recovery']['producer']['coverage_base'],self.h.base)
            self.assertEqual(proof['recovery']['aggregate_log_cards']['verify-ordinary']['coverage_base_origin'],
                             'authenticated-empty-dispatch-parent')
            self.assertEqual(proof['index_sha256']['renderer']['3'],
                self.h.fields['GZ_CI_'+('RENDERER' if role=='verify-core' else 'COMPANION')+'_INDEX_SHA_3'])

    def test_wrong_original_or_attempt_and_executed_skipped_roles_fail_closed(self):
        h=self.h
        for fault in ('wrong_sha','failed_producer','missing_artifact','changed_index','empty_push_base','absent_dispatch_base', 'executed_current_producer'):
            original,jobs,artifacts,logs,current=deepcopy((h.original,h.jobs,h.artifacts,h.logs,h.refresh_jobs))
            if fault=='wrong_sha':h.original['head_sha']='f'*40
            elif fault=='failed_producer':h.jobs['jobs'][1]['conclusion']='failure'
            elif fault=='missing_artifact':h.artifacts['artifacts'].pop();h.artifacts['total_count']-=1
            elif fault=='empty_push_base':h.original['event']='push'
            elif fault=='absent_dispatch_base':
                ordinary=next(job for job in h.jobs['jobs']if job['name']=='verify-ordinary')
                h.logs[ordinary['id']]=h.runner_log(h.ordinary_script,{})
            elif fault=='changed_index':
                core=next(job for job in h.jobs['jobs']if job['name']=='verify-core')
                h.logs[core['id']]=h.logs[core['id']].replace(b'GZ_CI_RENDERER_INDEX_SHA_3:', b'GZ_CI_UNKNOWN_INDEX_SHA_3:')
            else:h.refresh_jobs['jobs'][2].update(conclusion='success',steps=[{'conclusion':'success'}])
            with self.subTest(fault=fault),self.assertRaises(ValueError):self.authenticate()
            h.original,h.jobs,h.artifacts,h.logs,h.refresh_jobs=original,jobs,artifacts,logs,current
        with self.assertRaises(ValueError):self.authenticate(GZ_CI_PRIOR_RUN_ATTEMPT='2')

    def completed(self):
        h=self.h
        run=dict(h.current,status='completed',conclusion='success',updated_at='2026-12-15T01:00:10Z')
        jobs=deepcopy(h.refresh_jobs);artifacts={'total_count':2,'artifacts':[]}
        for index,job in enumerate(jobs['jobs']):
            if job['name']not in('verify-core','verify-renderer'):continue
            job.update(status='completed',conclusion='success',started_at='2026-12-15T00:30:00Z',completed_at='2026-12-15T01:00:00Z')
            job['steps']=[dict(name=name,number=i+1,status='completed',conclusion='success')for i,name in enumerate(
                ('Authenticate completed producer inputs for recovery','Run python3 scripts/verify.py'))]
            if job['name']=='verify-core':job['steps'].append(dict(name='Run fresh recovery tooling regressions',number=3,status='completed',conclusion='success'))
            h.logs[job['id']]=h.runner_log('python3 scripts/ci_qualification_reuse.py --prepare-recovery',
                {'GZ_CI_PRIOR_RUN_ID':'50090190719','GZ_CI_PRIOR_RUN_ATTEMPT':'1'})
            artifacts['artifacts'].append(dict(id=700+index,name=f'{reuse.ROLE_ARTIFACTS[job["name"]]}-20-2',
                expired=False,size_in_bytes=100,digest='sha256:'+'e'*64,expires_at='2026-12-16T00:00:00Z',
                created_at='2026-12-15T00:55:00Z',updated_at='2026-12-15T01:00:00Z',workflow_run=dict(id=20,head_sha=h.candidate)))
        return run,jobs,artifacts

    def test_completed_two_finalizers_qualify_after_goal_but_not_past_their_watchdogs(self):
        h=self.h
        def check(run,jobs,artifacts):
            def fetch(path):
                if '/runs/20/attempts/2/jobs?'in path:return jobs
                if '/runs/20/artifacts?'in path:return artifacts
                return self.fetch(path)
            with patch.object(reuse,'recovery_git',side_effect=self.git):
                return reuse.complete_recovery_review(run,jobs,artifacts,h.candidate,h.environment,fetch,self.now,
                    reuse.timestamp('2026-12-15T02:00:00Z'),log_fetch=lambda job:h.logs[job],source_policy=self.policy)
        run,jobs,artifacts=self.completed()
        proof=check(run,jobs,artifacts)
        self.assertEqual(len(proof['recovery']['producer_jobs']),13)
        self.assertNotIn('refresh',proof['recovery'])
        # Accepted Main's current per-job policy admits 45 and 59 minutes,
        # including 59:59, but refuses the exact sixty-minute boundary.
        for started, accepted in (('2026-12-15T00:15:00Z', True),
                                  ('2026-12-15T00:01:00Z', True),
                                  ('2026-12-15T00:00:01Z', True),
                                  ('2026-12-15T00:00:00Z', False)):
            for role in ('verify-core','verify-renderer'):
                r,j,a=deepcopy((run,jobs,artifacts))
                next(row for row in j['jobs']if row['name']==role)['started_at']=started
                with self.subTest(started=started,role=role,accepted=accepted):
                    if accepted:
                        self.assertEqual(len(check(r,j,a)['recovery']['producer_jobs']),13)
                    else:
                        with self.assertRaises(ValueError):check(r,j,a)
        for fault in ('long_finalizer','overlong_finalizer','late_upload','extra_refresh_artifact','failed_finalizer','missing_tooling','failed_tooling'):
            r,j,a=deepcopy((run,jobs,artifacts))
            final=next(row for row in j['jobs']if row['name']=='verify-core')
            if fault in ('long_finalizer','overlong_finalizer'):
                final.update(started_at='2026-12-15T00:16:00Z',completed_at=(
                    '2026-12-15T01:16:00Z' if fault=='long_finalizer' else '2026-12-15T01:16:01Z'))
                r['updated_at']='2026-12-15T01:16:10Z'
            elif fault=='late_upload':a['artifacts'][0]['updated_at']='2026-12-15T01:00:01Z'
            elif fault=='extra_refresh_artifact':a['artifacts'].append(dict(a['artifacts'][0],id=999,name='core-renderer-inputs-shard3-20-2'));a['total_count']+=1
            elif fault=='missing_tooling':final['steps']=[step for step in final['steps']if step['name']!='Run fresh recovery tooling regressions']
            elif fault=='failed_tooling':next(step for step in final['steps']if step['name']=='Run fresh recovery tooling regressions')['conclusion']='failure'
            else:final['conclusion']='failure'
            with self.subTest(fault=fault),self.assertRaises(ValueError):check(r,j,a)


class ReleaseAdmissionSource(unittest.TestCase):
    def setUp(self):
        import hashlib
        self.temp = tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.sha = 'a'*40
        self.before = {
            'scripts/release_guard.py': b'old guard\n',
            'tests/test_release_guard.py': b'old regression\n',
            'scripts/verify.py': b'old verifier\n',
            'scripts/ci_qualification_reuse.py': b'old adapter\n',
            '.github/workflows/ci.yml': ('        run: python3 scripts/ci_qualification_reuse.py\n'*6).encode(),
            'crates/product/src/lib.rs': b'pub fn unchanged() {}\n',
        }
        self.after = dict(self.before)
        self.after['scripts/release_guard.py'] = b'new guard\n'
        self.after['tests/test_release_guard.py'] = b'new regression\n'
        self.after['.github/workflows/ci.yml'] = self.before['.github/workflows/ci.yml'].decode().replace(
            '        run: python3 scripts/ci_qualification_reuse.py\n',
            '        run: python3 scripts/ci_qualification_reuse.py\n'+reuse.RELEASE_ADMISSION_WORKFLOW_STEP).encode()
        self.blob = lambda body: hashlib.sha1(b'blob '+str(len(body)).encode()+b'\0'+body).hexdigest()
        for name,body in self.after.items():
            path=self.root/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_bytes(body)
        self.index_override = None

    def git(self, root, *arguments):
        if arguments == ('rev-parse','HEAD'): return self.sha.encode()
        if arguments == ('rev-list','--parents','-n','1',self.sha):
            return (self.sha+' '+reuse.RELEASE_ADMISSION_BASE).encode()
        if arguments == ('rev-parse',reuse.RELEASE_ADMISSION_BASE+'^{tree}'):
            return reuse.RELEASE_ADMISSION_TREE.encode()
        if arguments == ('rev-parse',self.sha+'^{tree}'):return ('b'*40).encode()
        if arguments[0] == 'ls-tree':
            selected=self.before if arguments[2]==reuse.RELEASE_ADMISSION_BASE else self.after
            return b''.join(('100644 blob '+self.blob(body)+'\t'+name+'\0').encode()
                            for name,body in sorted(selected.items()))
        if arguments == ('ls-files','--stage','-z'):
            return self.index_override if self.index_override is not None else b''.join(
                ('100644 '+self.blob(body)+' 0\t'+name+'\0').encode()for name,body in sorted(self.after.items()))
        if arguments[0]=='show':
            revision,name=arguments[1].split(':',1)
            return (self.before if revision==reuse.RELEASE_ADMISSION_BASE else self.after)[name]
        raise AssertionError(arguments)

    def admit(self):
        with patch.object(reuse,'recovery_git',side_effect=self.git),patch.object(reuse,'release_admission_adapter_policy'):
            return reuse.release_admission_source(self.root,self.sha)

    def test_only_release_tooling_delta_reuses_unchanged_product(self):
        result=self.admit()
        self.assertTrue(result['unchanged_product_checks']);self.assertTrue(result['release_admission_only'])
        self.assertEqual(result['baseline_commit'],reuse.RELEASE_ADMISSION_BASE)
        self.after['crates/product/src/lib.rs']=b'changed product\n'
        (self.root/'crates/product/src/lib.rs').write_bytes(self.after['crates/product/src/lib.rs'])
        with self.assertRaisesRegex(ValueError,'product/build/runtime'):self.admit()

    def test_dirty_physical_source_and_index_cannot_reuse(self):
        (self.root/'scripts/release_guard.py').write_bytes(b'not the reviewed bytes\n')
        with self.assertRaisesRegex(ValueError,'physical Source'):self.admit()
        (self.root/'scripts/release_guard.py').write_bytes(self.after['scripts/release_guard.py'])
        self.index_override=b'changed index'
        with self.assertRaisesRegex(ValueError,'index differs'):self.admit()

    def test_missing_or_optional_hosted_gate_cannot_reuse(self):
        name='.github/workflows/ci.yml'
        self.after[name]=self.after[name].replace(b'        timeout-minutes: 5\n',b'        continue-on-error: true\n')
        (self.root/name).write_bytes(self.after[name])
        with self.assertRaisesRegex(ValueError,'required hosted step'):self.admit()

    def test_symlink_and_mode_changes_cannot_reuse(self):
        path=self.root/'scripts/release_guard.py';path.chmod(0o755)
        with self.assertRaisesRegex(ValueError,'unsafe'):self.admit()
        path.unlink();path.symlink_to(self.root/'tests/test_release_guard.py')
        with self.assertRaisesRegex(ValueError,'unsafe'):self.admit()

    def test_existing_adapter_and_product_gate_mutations_are_rejected(self):
        for name in ('scripts/verify.py','scripts/ci_qualification_reuse.py'):
            current=(ROOT/name).read_bytes()
            old=current  # Mutation oracle works in the Git-free staged export.
            reuse.release_admission_adapter_policy(old,current,name)
            tree=ast.parse(current)
            selected=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in reuse.RELEASE_ADMISSION_ADAPTER_HASHES[name])
            selected.body.append(ast.parse('raise ValueError("unreviewed gate mutation")').body[0])
            with self.assertRaisesRegex(ValueError,'reviewed adapter'):
                reuse.release_admission_adapter_policy(old,ast.unparse(tree),name)
            with self.assertRaisesRegex(ValueError,'existing product'):
                reuse.release_admission_adapter_policy(old,current+b'\nRELEASE_ADMISSION_UNREVIEWED = True\n',name)


    def test_new_cli_dispatch_projects_to_prior_main_body_only(self):
        current=(ROOT/'scripts/ci_qualification_reuse.py').read_text()
        dispatch="    elif sys.argv[1:] == ['--release-admission-checks']:\n        release_admission_checks(os.environ)\n"
        self.assertEqual(current.count(dispatch),1)
        prior=current.replace(dispatch,'')
        reuse.release_admission_adapter_policy(prior,current,'scripts/ci_qualification_reuse.py')
        changed=current.replace(dispatch,dispatch.replace('release_admission_checks(os.environ)', 'main()'))
        with self.assertRaisesRegex(ValueError,'CLI dispatch differs'):
            reuse.release_admission_adapter_policy(prior,changed,'scripts/ci_qualification_reuse.py')
        changed=current.replace("raise SystemExit('unsupported CI qualification arguments')",'pass')
        with self.assertRaisesRegex(ValueError,'existing product verification'):
            reuse.release_admission_adapter_policy(prior,changed,'scripts/ci_qualification_reuse.py')


class ReleaseAdmissionHosted(unittest.TestCase):
    def setUp(self):
        ExactReviewQualification.setUp(self)
        self.repository='gazebosim-rs/gz-sim-rs'
        self.environment.update(GITHUB_REPOSITORY=self.repository,GITHUB_REF='refs/heads/review/admission')
        self.current.update(head_branch='review/admission',repository={'full_name':self.repository},head_repository={'full_name':self.repository})
        self.run.update(id=reuse.RELEASE_ADMISSION_RUN,run_attempt=1,head_sha=reuse.RELEASE_ADMISSION_BASE,
                        repository={'full_name':self.repository},head_repository={'full_name':self.repository})
        for row in self.jobs['jobs']:
            row.update(run_id=reuse.RELEASE_ADMISSION_RUN,run_attempt=1,head_sha=reuse.RELEASE_ADMISSION_BASE)
        for row,prefix in zip(self.artifacts['artifacts'],reuse.ARTIFACTS):
            row.update(name=f'{prefix}-{reuse.RELEASE_ADMISSION_RUN}-1',
                       workflow_run=dict(id=reuse.RELEASE_ADMISSION_RUN,head_sha=reuse.RELEASE_ADMISSION_BASE))

    def fetch(self,endpoint):
        base='/repos/'+self.repository+'/actions/runs/'
        if endpoint==base+'20':return self.current
        if endpoint==base+str(reuse.RELEASE_ADMISSION_RUN):return self.run
        if endpoint==base+f'{reuse.RELEASE_ADMISSION_RUN}/attempts/1/jobs?per_page=100':return self.jobs
        if endpoint==base+f'{reuse.RELEASE_ADMISSION_RUN}/artifacts?per_page=100':return self.artifacts
        raise AssertionError(endpoint)

    def admit(self):
        with patch.object(reuse,'release_admission_candidate',return_value=True),patch.object(reuse,'release_admission_source',return_value={'unchanged_product_checks':True}):
            return reuse.release_admission_lookup(self.environment,self.fetch,self.now)

    def test_original_exact_full_review_required(self):
        self.assertEqual(self.admit()['id'],reuse.RELEASE_ADMISSION_RUN)
        self.jobs['jobs'][0]['conclusion']='failure'
        with self.assertRaisesRegex(ValueError,'incomplete'):self.admit()

    def test_expired_original_artifact_is_rejected(self):
        self.artifacts['artifacts'][0]['expired']=True
        with self.assertRaisesRegex(ValueError,'incomplete'):self.admit()

    def test_wrong_original_or_current_identity_is_rejected(self):
        self.run['run_attempt']=2
        with self.assertRaisesRegex(ValueError,'original full review'):self.admit()
        self.run['run_attempt']=1;self.current['head_sha']='f'*40
        with self.assertRaisesRegex(ValueError,'current hosted identity'):self.admit()

    def test_optional_selection_failure_stops_before_fresh_tests_or_product_fallback(self):
        with patch.object(reuse,'release_admission_candidate',return_value=True),patch.object(reuse,'release_admission_lookup') as lookup:
            with self.assertRaisesRegex(ValueError,'fallback refused'):
                reuse.release_admission_checks(self.environment)
            lookup.assert_not_called()

    def test_all_roles_authenticate_but_only_ordinary_runs_fresh_tooling(self):
        environment=dict(self.environment,RELEASE_TOOLING_SELECTED='true',CHECK_NAME='verify-core')
        with patch.object(reuse,'release_admission_candidate',return_value=True),patch.object(reuse,'release_admission_lookup',return_value={'id':reuse.RELEASE_ADMISSION_RUN}) as lookup,patch.object(reuse,'api_fetcher',return_value=self.fetch),redirect_stdout(io.StringIO()):
            reuse.release_admission_checks(environment)
            lookup.assert_called_once()

    def test_product_only_direct_child_is_not_selected_but_mixed_tamper_is(self):
        def git(root,*args):
            if args[0]=='rev-list':return (self.sha+' '+reuse.RELEASE_ADMISSION_BASE).encode()
            return b'crates/product/src/lib.rs\n'
        with patch.object(reuse,'recovery_git',side_effect=git):
            self.assertFalse(reuse.release_admission_candidate(self.environment))
        def mixed(root,*args):
            if args[0]=='rev-list':return (self.sha+' '+reuse.RELEASE_ADMISSION_BASE).encode()
            return b'crates/product/src/lib.rs\nscripts/release_guard.py\ntests/test_release_guard.py\n'
        with patch.object(reuse,'recovery_git',side_effect=mixed):
            self.assertTrue(reuse.release_admission_candidate(self.environment))
