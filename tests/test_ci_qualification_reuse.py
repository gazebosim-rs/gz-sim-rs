# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Pure authenticated-API payload controls; no hosted job or network is run."""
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
        self.current = dict(common, id=20, run_number=20, head_branch='main',
                            created_at='2026-12-15T00:00:00Z')
        self.run = dict(common, id=10, run_number=10, run_attempt=2,
                        head_branch='review/bounded', status='completed', conclusion='success',
                        created_at='2026-12-14T23:00:00Z', updated_at='2026-12-14T23:30:00Z')
        self.jobs = {'total_count': 2, 'jobs': [
            dict(name=name, run_id=10, head_sha=self.sha, status='completed', conclusion='success',
                 completed_at='2026-12-14T23:30:00Z',
                 steps=[dict(name='Run python3 scripts/verify.py', status='completed', conclusion='success')])
            for name in reuse.CHECKS]}
        self.artifacts = {'total_count': 2, 'artifacts': [
            dict(name=f'{prefix}-10-2', expired=False, size_in_bytes=100,
                 expires_at='2026-12-16T00:00:00Z', created_at='2026-12-14T23:20:00Z',
                 updated_at='2026-12-14T23:30:00Z', workflow_run=dict(id=10, head_sha=self.sha))
            for prefix in reuse.ARTIFACTS]}
        self.environment = dict(GITHUB_EVENT_NAME='push', GITHUB_REF='refs/heads/main',
                                GITHUB_REPOSITORY='owner/repo', GITHUB_SHA=self.sha, GITHUB_RUN_ID='20')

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
            elif mutation == 'wrong_attempt': item['name'] = 'render-coverage-10-1'
            elif mutation == 'wrong_head': item['workflow_run']['head_sha'] = 'b' * 40
            elif mutation == 'wrong_run': item['workflow_run']['id'] = 9
            elif mutation == 'empty': item['size_in_bytes'] = 0
            artifacts['total_count'] = len(artifacts['artifacts']) + (mutation == 'truncated')
            with self.subTest(mutation=mutation): self.assertFalse(self.valid(artifacts=artifacts))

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
            if '/workflows/ci.yml/runs?' in path:
                return {'workflow_runs': [dict(self.run, head_branch='main'), self.run]}
            if '/attempts/2/jobs?' in path: return self.jobs
            if '/runs/10/artifacts?' in path: return self.artifacts
            self.fail(path)
        self.assertEqual(reuse.lookup(self.environment, fetch, self.now), self.run)
        self.assertEqual(len(paths), 4)
        self.assertIn('head_sha=' + self.sha, paths[1])
        self.assertIn('/runs/10/attempts/2/jobs?', paths[2])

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

    def test_build_save_requires_one_fresh_exact_deadline_owned_report_and_push(self):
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
            script.write_text('fixture source')
            deadline = time.monotonic() + 100
            report.write_text(json.dumps(dict(actual_exit_code=1, deadline=deadline,
                state='failed', passed=False, invocation_returned=True, child_reaped=True,
                command=[sys.executable, str(script.resolve())],
                verifier_sha256=hashlib.sha256(script.read_bytes()).hexdigest(),
                error="CalledProcessError(1, ['python3', 'verify.py'])")))
            report.chmod(0o600)
            env = dict(self.environment, GITHUB_OUTPUT=str(output),
                       GZ_VERIFY_DEADLINE=str(deadline), GZ_VERIFY_WORK_SECONDS='1440', CHECK_NAME='verify-core')
            reuse.build_cache_admission(env, root)
            self.assertEqual(output.read_text(), 'safe=true\n')
            output.unlink()
            reuse.build_cache_admission(dict(env, GITHUB_EVENT_NAME='pull_request'), root)
            self.assertEqual(output.read_text(), 'safe=false\n')
            output.unlink()
            original = report.read_text()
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
