# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Source and tiny metadata controls; never invoke Rust/GPU or hosted jobs."""
import ast
from contextlib import chdir
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import sys
import subprocess
import tempfile
import textwrap
import time
import unittest
from unittest.mock import patch
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
WORKFLOW = ROOT / '.github/workflows/ci.yml'
CACHE_PIN = '0057852bfaa89a56745cba8c7296529d2fc39830'
DOWNLOAD_PIN = 'd3f86a106a0bac45b974a628896c90dbdf5c8093'
INPUTS = ('verify-ordinary', 'verify-core-inputs', 'verify-core-renderer', 'verify-renderer-inputs')
PROFILE_INPUTS = INPUTS[1:]
CACHE_SAVERS = INPUTS[:3]
ROLES = (*INPUTS, 'verify-core', 'verify-renderer')


def jobs(source):
    body = source.split('\njobs:\n', 1)[1]
    starts = list(re.finditer(r'^  ([a-z][a-z0-9-]+):\n', body, re.MULTILINE))
    return {match.group(1): body[match.start():end] for match, end in
            zip(starts, [row.start() for row in starts[1:]] + [len(body)])}


def steps(source):
    starts = [match.start() for match in re.finditer(r'^      - ', source, re.MULTILINE)]
    return [source[start:end] for start, end in zip(starts, starts[1:] + [len(source)])]


def named_step(source, name):
    found = [step for step in steps(source) if step.startswith('      - name: ' + name + '\n')]
    if len(found) != 1:
        raise ValueError('missing or duplicate step: ' + name)
    return found[0]


def inline_python(step):
    body = textwrap.dedent(step.split('        run: |\n', 1)[1]).strip()
    first, body = body.split('\n', 1)
    if first != "python3 - <<'PYTHON'" or not body.endswith('\nPYTHON'):
        raise ValueError('not the owned inline Python step')
    return body[:-len('\nPYTHON')]


def trigger_allowed(source, event, head_repository, repository='owner/simulator', event_repository=None, recovery_run='', recovery_attempt=''):
    guard = re.search(r'^    if: >-\n((?:      .*\n)+)', source, re.MULTILINE).group(1)
    expression = ' '.join(guard.split())
    for variable, value in [('github.event.pull_request.head.repo.full_name', head_repository),
                            ('github.event.repository.full_name', repository if event_repository is None else event_repository),
                            ('github.event_name', event), ('github.repository', repository),
                            ('inputs.recovery_run', recovery_run), ('inputs.recovery_attempt', recovery_attempt)]:
        expression = expression.replace(variable, repr(value))
    tree = ast.parse(expression.replace('||', ' or ').replace('&&', ' and ').replace('!(', 'not ('), mode='eval')
    def evaluate(node):
        if isinstance(node, ast.Constant) and isinstance(node.value, str): return node.value
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == 'always' and not node.args and not node.keywords: return True
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.Not): return not evaluate(node.operand)
        if isinstance(node, ast.BoolOp):
            values = [bool(evaluate(child)) for child in node.values]
            if isinstance(node.op, ast.Or): return any(values)
            if isinstance(node.op, ast.And): return all(values)
        if isinstance(node, ast.Compare) and len(node.ops) == len(node.comparators) == 1:
            left, right = evaluate(node.left), evaluate(node.comparators[0])
            if isinstance(node.ops[0], ast.Eq): return left == right
            if isinstance(node.ops[0], ast.NotEq): return left != right
        raise ValueError('unsupported trigger expression')
    return bool(evaluate(tree.body))


class BoundedVerificationWorkflow(unittest.TestCase):
    def setUp(self):
        self.source = WORKFLOW.read_text()
        self.jobs = jobs(self.source)

    def test_fifteen_job_dag_preserves_independent_companion_and_strict_final_aggregates(self):
        self.assertEqual(tuple(self.jobs), ROLES)
        self.assertEqual(sum(4 if role in PROFILE_INPUTS else 1 for role in self.jobs), 15)
        self.assertIn('needs: [verify-ordinary, verify-core-inputs, verify-core-renderer]', self.jobs['verify-core'])
        flags = {'verify-ordinary': '--ci-ordinary-core', 'verify-core-inputs': '--ci-headless-core', 'verify-core-renderer': '--ci-renderer-core',
                 'verify-renderer-inputs': '--renderer-companion', 'verify-core': '--ci-aggregate-core',
                 'verify-renderer': '--ci-aggregate-renderer'}
        for role, flag in flags.items():
            job = self.jobs[role]
            run = named_step(job, 'Run python3 scripts/verify.py')
            self.assertIn('python3 scripts/verify.py ' + flag + ' --ci-run-name "$GZ_CI_RUN_NAME"', run)
            self.assertNotIn('continue-on-error', run)
            self.assertIn('GZ_COVERAGE_BASE: ${{ github.event.pull_request.base.sha || github.event.before }}', run)
            self.assertNotIn('--coverage-only', job)
            if role in INPUTS:
                self.assertIn('exit "$status"', run)
        self.assertIn('--ci-inputs artifacts/ci-inputs', self.jobs['verify-core'])
        final = named_step(self.jobs['verify-core'], 'Require all nine upstream shard job conclusions')
        self.assertIn('success/success/success', final)
        for role in INPUTS[:3]:
            self.assertIn("needs['" + role + "'].result", final)
        self.assertNotIn('continue-on-error', final)

    def test_standard_runner_matrix_preserves_all_cohorts_and_independent_finalizers(self):
        self.assertNotIn('vars.GZ_VERIFY_HEAVY_RUNNER', self.source)
        for role, job in self.jobs.items():
            self.assertEqual(re.findall(r'^    runs-on: .+$', job, re.MULTILINE),
                             ['    runs-on: ubuntu-24.04'])
            self.assertIn('    timeout-minutes: 60', job)
            if role in PROFILE_INPUTS:
                self.assertIn('fail-fast: false', job)
                if role=='verify-core-renderer':
                    self.assertIn("fromJSON(github.event_name == 'workflow_dispatch' && (inputs.recovery_run != '' || inputs.recovery_attempt != '') && '[3]' || '[0,1,2,3]')",job)
                else:self.assertIn('shard: [0, 1, 2, 3]', job)
                self.assertIn("GZ_VERIFY_CI_SHARD_COUNT: '4'", job)
                self.assertIn('--ci-shard-index "$GZ_VERIFY_CI_SHARD_INDEX"', job)
                self.assertIn('--ci-shard-count "$GZ_VERIFY_CI_SHARD_COUNT"', job)
            else:
                self.assertNotIn('matrix:', job)
        companion = self.jobs['verify-renderer']
        self.assertIn('needs: [verify-renderer-inputs]', companion)
        guard = named_step(companion, 'Require all four companion shard job conclusions')
        self.assertIn("needs['verify-renderer-inputs'].result", guard)
        self.assertIn('test "$COMPANION" = success', guard)
        self.assertNotIn('continue-on-error', guard)

    def test_pushes_and_fork_prs_keep_all_inputs_without_duplicate_same_repo_pr(self):
        self.assertRegex(self.source, r'^name: simulator\non:\n  push:\n    branches-ignore:\n      - review/r15-job-deadlines-20261217\n  pull_request:\n  workflow_dispatch:')
        for role in ROLES:
            for event, head, expected in [('push', '', True), ('push', 'owner/simulator', True),
                    ('pull_request', 'owner/simulator', False), ('pull_request', 'fork/repo', True),
                    ('pull_request', '', False), ('workflow_dispatch', '', True), ('repository_dispatch', '', False)]:
                with self.subTest(role=role, event=event, head=head):
                    self.assertEqual(trigger_allowed(self.jobs[role], event, head), expected)
            self.assertFalse(trigger_allowed(self.jobs[role], 'workflow_dispatch', '', event_repository='fork/repo'))
        self.assertIn('always() && (github.event_name', self.jobs['verify-core'])
        self.assertIn('github.event.pull_request.head.sha || github.sha', self.source)
        for job in self.jobs.values():
            self.assertNotIn('ref:', next(block for block in steps(job) if 'uses: actions/checkout@' in block))

    def test_only_exact_recovery_branch_uses_explicit_dispatch_instead_of_push(self):
        push = self.source.split('on:\n  push:\n',1)[1].split('  pull_request:',1)[0]
        self.assertEqual(push, '    branches-ignore:\n      - review/r15-job-deadlines-20261217\n')
        ignored = [line.removeprefix('      - ') for line in push.splitlines() if line.startswith('      - ')]
        self.assertEqual(ignored, ['review/r15-job-deadlines-20261217'])
        for branch in ('main','review/another','review/r15-job-deadlines-20261218'):
            self.assertNotIn(branch, ignored)
        self.assertIn('  workflow_dispatch:\n    inputs:',self.source)
        self.assertIn('  pull_request:',self.source)

    def test_explicit_recovery_skips_producers_but_requires_authenticated_finalizers(self):
        for run_id, attempt in (("11", "1"), ("11", ""), ("", "1")):
            for role in INPUTS:
                self.assertEqual(trigger_allowed(self.jobs[role], 'workflow_dispatch', '',
                    recovery_run=run_id, recovery_attempt=attempt),role=='verify-core-renderer')
                self.assertTrue(trigger_allowed(self.jobs[role], 'push', '',
                    recovery_run=run_id, recovery_attempt=attempt))
            for role in ('verify-core', 'verify-renderer'):
                self.assertTrue(trigger_allowed(self.jobs[role], 'workflow_dispatch', '',
                    recovery_run=run_id, recovery_attempt=attempt))
        for role in PROFILE_INPUTS:
            if role!='verify-core-renderer':self.assertIn("'"+role+" (reused)'", self.jobs[role])
            self.assertIn("format('"+role+" ({0})', matrix.shard)", self.jobs[role])
        for role in ('verify-core', 'verify-renderer'):
            job = self.jobs[role]
            recovery = named_step(job, 'Authenticate completed producer inputs for recovery')
            self.assertIn('--prepare-recovery', recovery)
            self.assertIn('GZ_CI_PRIOR_RUN_ID: ${{ inputs.recovery_run }}', recovery)
            self.assertIn('GZ_CI_PRIOR_RUN_ATTEMPT: ${{ inputs.recovery_attempt }}', recovery)
            self.assertNotIn('continue-on-error', recovery)
            final_guard = named_step(job, 'Require all '+('nine upstream' if role == 'verify-core' else 'four companion')+' shard job conclusions')
            self.assertIn("if: steps.recovery.outcome == 'skipped'", final_guard)
            for block in steps(job):
                if 'uses: actions/download-artifact@' in block:
                    self.assertLess(job.index(recovery), job.index(block))
                    self.assertIn('run-id: ${{ github.run_id }}'if 'name: Download refreshed renderer shard3'in block else
                        'run-id: ${{ steps.recovery.outputs.producer-run-id || github.run_id }}', block)
                    self.assertIn('github-token: ${{ github.token }}', block)
            placement = named_step(job, 'Place exact '+('core' if role == 'verify-core' else 'companion')+' shard batch')
            self.assertIn("os.environ.get('GZ_CI_INPUT_RUN_ID',os.environ['GITHUB_RUN_ID'])", placement)
            self.assertIn("os.environ.get('GZ_CI_INPUT_RUN_ATTEMPT',os.environ['GITHUB_RUN_ATTEMPT'])", placement)
            run = named_step(job, 'Run python3 scripts/verify.py')
            self.assertIn('GZ_CI_PRIOR_RUN_ID: ${{ inputs.recovery_run }}', run)
            self.assertIn('GZ_CI_PRIOR_RUN_ATTEMPT: ${{ inputs.recovery_attempt }}', run)

    def test_exact_r15_recovery_skips_all_thirteen_original_producers(self):
        for role in INPUTS:
            self.assertFalse(trigger_allowed(self.jobs[role], 'workflow_dispatch', '',
                recovery_run='50090190719', recovery_attempt='1'))
        for role in ('verify-core', 'verify-renderer'):
            self.assertTrue(trigger_allowed(self.jobs[role], 'workflow_dispatch', '',
                recovery_run='50090190719', recovery_attempt='1'))
        for name in ('Admit original window for refreshed renderer shard3',
                     'Download refreshed renderer shard3'):
            block = named_step(self.jobs['verify-core'], name)
            self.assertIn("!(inputs.recovery_run == '50090190719' && inputs.recovery_attempt == '1')", block)
        self.assertTrue(trigger_allowed(self.jobs['verify-core-renderer'], 'workflow_dispatch', '',
            recovery_run='50090190719', recovery_attempt='2'), 'unknown pair cannot skip the historical required refresh')

    def test_r15_recovery_executes_fresh_bounded_tooling_before_aggregation(self):
        core=self.jobs['verify-core']
        block=named_step(core,'Run fresh recovery tooling regressions')
        self.assertIn("inputs.recovery_run == '50090190719' && inputs.recovery_attempt == '1'",block)
        self.assertIn('timeout-minutes: 10',block)
        self.assertNotIn('continue-on-error',block)
        self.assertEqual(steps(core).index(named_step(core,'Install pinned Rust toolchain'))+1,
                         steps(core).index(block))
        self.assertLess(core.index('Run fresh recovery tooling regressions'),core.index('Place exact core shard batch'))
        self.assertNotIn('Run fresh recovery tooling regressions',self.jobs['verify-renderer'])
        script=inline_python(block)
        self.assertIn("names = ('test_ci_qualification_reuse.py', 'test_verification_workflow.py', 'test_staged_reuse.py')",script)
        self.assertIn('timeout=180, output_limit=8*1024**2, termination_grace=10',script)
        self.assertIn("Path('artifacts/verification/recovery-tooling')",script)
        self.assertIn("source_sha=os.environ['GITHUB_SHA']",script)
        self.assertIn("actual_exit_code=result.returncode",script)
        self.assertIn("raise SystemExit(0 if record['passed'] else 1)",script)

    def test_fresh_tooling_retains_actual_status_and_batches_completed_failures(self):
        script=inline_python(named_step(self.jobs['verify-core'],'Run fresh recovery tooling regressions'))
        with patch.object(sys,'path',[str(ROOT/'scripts'),*sys.path]):
            import profile_process
        names=('test_ci_qualification_reuse.py','test_verification_workflow.py','test_staged_reuse.py')
        for fault in (None,'nonzero','timeout'):
            with self.subTest(fault=fault),tempfile.TemporaryDirectory(prefix='gz-recovery-tooling-')as temporary:
                directory=Path(temporary)
                inputs=('.github/workflows/ci.yml','scripts/ci_qualification_reuse.py','scripts/verify.py',
                        *('tests/'+name for name in names))
                for name in inputs:
                    path=directory/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_text('retained fixture '+name)
                calls=[]
                def command(argv,**kwargs):
                    calls.append((argv,kwargs))
                    for channel in ('stdout','stderr'):
                        (kwargs['directory']/(kwargs['label']+'.'+channel)).write_text('actual fixture '+channel)
                    if len(calls)==2 and fault=='timeout':raise subprocess.TimeoutExpired(argv,180)
                    return subprocess.CompletedProcess(argv,1 if len(calls)==2 and fault=='nonzero' else 0,
                                                       'actual fixture stdout','actual fixture stderr')
                with chdir(directory),patch.dict(os.environ,{'GITHUB_SHA':'a'*40}), \
                        patch.object(profile_process,'remaining_budget',return_value=1000), \
                        patch.object(profile_process,'run',side_effect=command):
                    if fault=='timeout':
                        with self.assertRaises(subprocess.TimeoutExpired):exec(compile(script,'<fresh tooling>','exec'),{})
                    else:
                        with self.assertRaises(SystemExit)as ended:exec(compile(script,'<fresh tooling>','exec'),{})
                        self.assertEqual(ended.exception.code,0 if fault is None else 1)
                record=json.loads((directory/'artifacts/verification/recovery-tooling/result.json').read_text())
                self.assertEqual(record['passed'],fault is None)
                self.assertEqual(record['source_sha'],'a'*40)
                self.assertEqual(len(record['tests']),1 if fault=='timeout' else 3)
                self.assertEqual(len(calls),2 if fault=='timeout' else 3)
                for index,(argv,kwargs)in enumerate(calls):
                    self.assertEqual(argv,['python3','-m','unittest','discover','-s','tests','-p',names[index]])
                    self.assertEqual((kwargs['timeout'],kwargs['termination_grace'],kwargs['output_limit']),(180,10,8*1024**2))
                    self.assertEqual((directory/kwargs['directory']/(kwargs['label']+'.stdout')).read_text(),'actual fixture stdout')
                if fault=='nonzero':self.assertEqual([row['actual_exit_code']for row in record['tests']],[0,1,0])
                if fault=='timeout':self.assertIn('TimeoutExpired',record['error'])

    def test_source_timestamp_restore_precedes_all_verification_snapshots(self):
        for role in INPUTS:
            job = self.jobs[role]
            restore = named_step(job, 'Restore authenticated compiler source timestamps')
            self.assertIn("GZ_CACHE_MUTABLE_CHECKOUT: '1'", restore)
            self.assertIn('--restore-source-times', restore)
            self.assertNotIn('continue-on-error', restore)
            self.assertLess(job.index('id: cache_restore'), job.index(restore))
            self.assertLess(job.index(restore), job.index('      - name: Run python3 scripts/verify.py'))
        for role in CACHE_SAVERS:
            admission = named_step(self.jobs[role], 'Admit optional build-only cache')
            self.assertIn("GZ_CACHE_MUTABLE_CHECKOUT: '1'", admission)

    def test_workflow_level_cancellation_does_not_cancel_sibling_jobs(self):
        group = self.source.split('\nconcurrency:\n', 1)[1].split('\nenv:', 1)[0]
        self.assertIn('group: ${{ github.workflow }}-${{ github.ref }}', group)
        self.assertIn('cancel-in-progress: true', group)
        self.assertIsNone(re.search(r'^    concurrency:', self.source, re.MULTILINE))
        self.assertEqual(self.source.count('      fail-fast: false'), 3)

    def test_each_job_has_finite_watchdog_without_deducting_prerequisite_age(self):
        self.assertIn("GZ_VERIFY_WORK_SECONDS: '3600'", self.source)
        snippets = []
        for role, job in self.jobs.items():
            ordered = steps(job)
            first = named_step(job, 'Start shared verification deadline')
            self.assertEqual(first, ordered[0]); self.assertIn('actions/checkout@', ordered[1])
            self.assertIn('    timeout-minutes: 60', job)
            self.assertNotIn('continue-on-error', first)
            snippets.append(inline_python(first))
        self.assertEqual(len(set(snippets)), 1)
        created = '2026-12-15T00:00:00Z'
        epoch = datetime.fromisoformat(created.replace('Z', '+00:00')).timestamp()
        payload = dict(id=20, run_attempt=2, repository={'full_name': 'owner/simulator'},
                       head_repository={'full_name': 'owner/simulator'}, event='push',
                       head_sha='a' * 40, head_branch='review/current', path='.github/workflows/ci.yml', created_at=created)
        class Response:
            def __enter__(self): return self
            def __exit__(self, *_): return False
            def read(self, _): return json.dumps(payload).encode()
        for event, queued in ((event, queued) for event in ('push', 'workflow_dispatch') for queued in (0, 600, 1800, 2100, 2639, 2640, 2700, 3599, 3600, 3660, 4200)):
            payload['event'] = event
            with self.subTest(event=event, queued=queued), tempfile.TemporaryDirectory() as directory:
                output = Path(directory) / 'env'
                environment = dict(GITHUB_REPOSITORY='owner/simulator', GITHUB_RUN_ID='20',
                    GITHUB_RUN_ATTEMPT='2', GZ_CI_RUN_HEAD_SHA='a' * 40, GH_TOKEN='fixture-only',
                    GITHUB_EVENT_NAME=event, GITHUB_SHA='a' * 40, GITHUB_REF='refs/heads/review/current', GZ_CI_HEAD_REPOSITORY='owner/simulator',
                    GITHUB_ENV=str(output), RUNNER_TEMP=directory)
                with patch.dict(os.environ, environment, clear=True), \
                        patch.object(urllib.request, 'build_opener') as opener, \
                        patch.object(time, 'time', return_value=epoch + queued), \
                        patch.object(time, 'monotonic', return_value=100):
                    opener.return_value.open.return_value = Response()
                    exec(compile(snippets[0], '<owned deadline>', 'exec'), {})
                    values = dict(line.split('=', 1) for line in output.read_text().splitlines())
                    self.assertEqual(float(values['GZ_VERIFY_DEADLINE']), 100 + 3600)
                    expected = datetime.fromtimestamp(epoch + queued + 3600, timezone.utc).isoformat()
                    self.assertEqual(values['GZ_CI_DEADLINE_UTC'], expected)
                    self.assertEqual(float(values['GZ_CI_PREREQUISITE_SECONDS']), queued)
                    self.assertEqual(values['GZ_VERIFY_BUILD_CACHE'], directory + '/gz-sim-verification-build')

    def test_manual_run_authentication_rejects_forged_identity_and_future_creation(self):
        snippet = inline_python(named_step(self.jobs['verify-core'], 'Start shared verification deadline'))
        created = '2026-12-15T00:00:00Z'
        epoch = datetime.fromisoformat(created.replace('Z', '+00:00')).timestamp()
        base = dict(id=20, run_attempt=2, repository={'full_name': 'owner/simulator'},
                    head_repository={'full_name': 'owner/simulator'}, event='workflow_dispatch',
                    head_sha='a' * 40, head_branch='review/current',
                    path='.github/workflows/ci.yml', created_at=created)
        mutations = [dict(head_repository={'full_name': 'fork/repo'}),
                     dict(repository={'full_name': 'fork/repo'}), dict(head_branch='review/other'),
                     dict(head_sha='b' * 40), dict(run_attempt=3), dict(event='push'),
                     dict(path='.github/workflows/unrelated.yml')]
        mutations.append(dict(created_at='2026-12-15T00:02:00Z'))
        for mutation in mutations:
            payload = dict(base, **{key: value for key, value in mutation.items() if key != 'expired'})
            class Response:
                def __enter__(self): return self
                def __exit__(self, *_): return False
                def read(self, _): return json.dumps(payload).encode()
            with self.subTest(mutation=mutation), tempfile.TemporaryDirectory() as directory:
                output = Path(directory) / 'env'
                environment = dict(GITHUB_REPOSITORY='owner/simulator', GITHUB_RUN_ID='20',
                    GITHUB_RUN_ATTEMPT='3' if mutation.get('expired') else '2',
                    GZ_CI_RUN_HEAD_SHA='a' * 40, GH_TOKEN='fixture-only',
                    GITHUB_EVENT_NAME='workflow_dispatch', GITHUB_SHA='a' * 40,
                    GITHUB_REF='refs/heads/review/current', GZ_CI_HEAD_REPOSITORY='owner/simulator',
                    GITHUB_ENV=str(output), RUNNER_TEMP=directory)
                with patch.dict(os.environ, environment, clear=True), \
                        patch.object(urllib.request, 'build_opener') as opener, \
                        patch.object(time, 'time', return_value=epoch + (3660 if mutation.get('expired') else 60)), \
                        patch.object(time, 'monotonic', return_value=100):
                    opener.return_value.open.return_value = Response()
                    with self.assertRaisesRegex(ValueError, 'identity differs|run timestamp differs'):
                        exec(compile(snippet, '<owned manual deadline>', 'exec'), {})
                    self.assertFalse(output.exists())

    def test_cache_is_pinned_build_only_and_optional_only_after_admission(self):
        for role in INPUTS:
            job = self.jobs[role]
            restore = named_step(job, 'Restore build-only cache')
            save = named_step(job, 'Save completed build-only cache') if role in CACHE_SAVERS else None
            selected = [(restore, 'restore')] + ([(save, 'save')] if save is not None else [])
            for block, action in selected:
                self.assertIn('actions/cache/' + action + '@' + CACHE_PIN, block)
                paths = block.split('          path: |\n', 1)[1].split('          key:', 1)[0]
                self.assertEqual({line.strip() for line in paths.splitlines()},
                                 {'~/.cargo/registry', '~/.cargo/git', '${{ env.GZ_VERIFY_BUILD_CACHE }}'})
            for key in ('runner.os', 'runner.arch', 'rust1971',
                        'steps.cache_inputs.outputs.fingerprint', 'github.sha', '**/Cargo.toml',
                        '**/Cargo.lock', '.cargo/config.toml', 'scripts/rustc-coverage.py',
                        'scripts/profile_process.py', 'planning/coverage-profiles.json'):
                self.assertIn(key, restore)
            fingerprint = inline_python(named_step(job, 'Fingerprint compiler and native build environment'))
            for actual_environment in ("['rustc', '-vV']", 'dpkg-query', 'mesa-vulkan-drivers',
                                       'libssl-dev', 'ImageOS', 'ImageVersion', 'sha256'):
                self.assertIn(actual_environment, fingerprint)
            self.assertIn('        timeout-minutes: 10\n', restore)
            self.assertIn("SEGMENT_DOWNLOAD_TIMEOUT_MINS: '1'", restore)
            self.assertNotIn('continue-on-error', restore)
            self.assertNotIn('TAR_OPTIONS', restore)
            self.assertNotIn('ZSTD_CLEVEL', restore)
            if save is None:
                self.assertNotIn('name: Admit optional build-only cache', job)
                self.assertNotIn('actions/cache/save@', job)
                continue
            if role in PROFILE_INPUTS:
                self.assertIn('if: matrix.shard == 0 &&', save)
                self.assertIn('if: matrix.shard == 0 &&', named_step(job, 'Admit optional build-only cache'))
            self.assertIn('continue-on-error: true', save)
            self.assertIn("!cancelled() && (github.event_name == 'push' || github.event_name == 'workflow_dispatch')", save)
            self.assertIn("steps.cache_admission.outputs.safe == 'true'", save)
            self.assertIn('cache-primary-key', save)
            self.assertIn('TAR_OPTIONS: ${{ steps.cache_admission.outputs.tar_options }}', save)
            self.assertIn("ZSTD_CLEVEL: '1'", save)
            self.assertNotIn('TAR_OPTIONS', restore)
            self.assertNotIn('ZSTD_CLEVEL', restore)
            self.assertIn('--build-cache-admission', named_step(job, 'Admit optional build-only cache'))

    def test_compiler_cache_fallback_keeps_abi_boundaries_and_only_shares_renderer_products(self):
        prefix = ('gz-sim-build-v1-${{ runner.os }}-${{ runner.arch }}-${{ env.CHECK_NAME }}'
                  '-rust1971-${{ steps.cache_inputs.outputs.fingerprint }}-')
        for role in INPUTS:
            restore = named_step(self.jobs[role], 'Restore build-only cache')
            key = restore.split('          key: ', 1)[1].splitlines()[0]
            fallback = [line.strip() for line in restore.split('          restore-keys: |\n', 1)[1].splitlines()]
            expected_prefix = prefix.replace('${{ env.CHECK_NAME }}', 'verify-core-renderer') if role == 'verify-renderer-inputs' else prefix
            self.assertTrue(key.startswith(expected_prefix))
            self.assertEqual(fallback[0], key.removesuffix('${{ github.sha }}'))
            self.assertEqual(fallback[1], expected_prefix)
            legacy = [prefix.replace('${{ env.CHECK_NAME }}', 'verify-renderer')] if role in ('verify-core-renderer', 'verify-renderer-inputs') else []
            self.assertEqual(fallback[2:], legacy)
            if role in CACHE_SAVERS:
                save = named_step(self.jobs[role], 'Save completed build-only cache')
                self.assertIn('        timeout-minutes: 2\n', save)
                self.assertIn("steps.cache_admission.outputs.safe == 'true'", save)
                # Upload original verification data before any optional save.
                self.assertLess(self.jobs[role].index('name: Retain separate coverage profiles'),
                                self.jobs[role].index('name: Admit optional build-only cache'))
        companion = self.jobs['verify-renderer-inputs']
        self.assertIn('CHECK_NAME: verify-renderer\n', companion)
        self.assertIn('--renderer-companion', named_step(companion, 'Run python3 scripts/verify.py'))
        self.assertNotIn('name: Admit optional build-only cache', companion)
        self.assertNotIn('name: Save completed build-only cache', companion)
        self.assertNotIn('name: Restore build-only cache', self.jobs['verify-core'])

    def test_equivalent_renderer_keys_share_one_writer_without_crossing_other_profiles(self):
        resolved = {}
        for role in INPUTS:
            job = self.jobs[role]
            check_name = re.search(r'^      CHECK_NAME: (.+)$', job, re.MULTILINE).group(1)
            block = named_step(job, 'Restore build-only cache')
            key = block.split('          key: ', 1)[1].splitlines()[0]
            fallback = [line.strip() for line in block.split('          restore-keys: |\n', 1)[1].splitlines()]
            resolved[role] = tuple(line.replace('${{ env.CHECK_NAME }}', check_name) for line in [key, *fallback])
        self.assertEqual(resolved['verify-core-renderer'], resolved['verify-renderer-inputs'])
        self.assertEqual(len({value[0] for value in resolved.values()}), 3)
        for role in ('verify-ordinary', 'verify-core-inputs'):
            self.assertTrue(set(resolved[role]).isdisjoint(resolved['verify-core-renderer']))
            self.assertEqual(len(resolved[role]), 3)
        for keys in resolved.values():
            for key in keys:
                for boundary in ('${{ runner.os }}', '${{ runner.arch }}', '-rust1971-',
                                 '${{ steps.cache_inputs.outputs.fingerprint }}'):
                    self.assertIn(boundary, key)
            self.assertIn("hashFiles('rust-toolchain.toml'", keys[0])
            self.assertTrue(keys[0].endswith('${{ github.sha }}'))
        writers = [role for role, job in self.jobs.items() if 'actions/cache/save@' in job]
        self.assertEqual(writers, list(CACHE_SAVERS))
        renderer_save = named_step(self.jobs['verify-core-renderer'], 'Save completed build-only cache')
        self.assertIn('if: matrix.shard == 0 &&', renderer_save)
        self.assertIn("steps.cache_restore.outputs.cache-hit != 'true'", renderer_save)
        self.assertIn("steps.qualification.outputs.reused != 'true'", renderer_save)

    def test_shared_cache_fingerprint_changes_with_compiler_native_packages_or_runner_image(self):
        snippets = [inline_python(named_step(self.jobs[role], 'Fingerprint compiler and native build environment'))
                    for role in INPUTS]
        self.assertEqual(len(set(snippets)), 1)
        with patch.object(sys, 'path', [str(ROOT/'scripts'), *sys.path]):
            import profile_process
        values = []
        for compiler, native, image_os, image_version in (
                (b'rustc stable', b'native v1', 'ubuntu24', '1'),
                (b'rustc next', b'native v1', 'ubuntu24', '1'),
                (b'rustc stable', b'native v2', 'ubuntu24', '1'),
                (b'rustc stable', b'native v1', 'ubuntu26', '1'),
                (b'rustc stable', b'native v1', 'ubuntu24', '2')):
            with tempfile.TemporaryDirectory() as directory:
                output = Path(directory)/'fingerprint'
                def command(argv):
                    if argv == ['rustc', '-vV']: return compiler
                    self.assertEqual(argv[:3], ['dpkg-query', '-W', '-f=${binary:Package}=${Version}\n'])
                    self.assertTrue({'libssl-dev', 'mesa-vulkan-drivers', 'libvulkan1'} <= set(argv[3:]))
                    return native
                with patch.dict(os.environ, dict(GITHUB_OUTPUT=str(output), ImageOS=image_os,
                                                ImageVersion=image_version), clear=True), \
                        patch.object(sys, 'path', list(sys.path)), \
                        patch.object(subprocess, 'check_output', side_effect=command), \
                        patch.object(profile_process, 'remaining_budget', return_value=1000) as budget:
                    exec(compile(snippets[0], '<cache fingerprint>', 'exec'), {})
                budget.assert_called_once_with(os.environ, reserve=120)
                # The environment passed to the guard is restored now; its
                # identity is what matters, not its temporary key contents.
                value = output.read_text().strip().removeprefix('fingerprint=')
                self.assertRegex(value, r'^[0-9a-f]{64}$')
                values.append(value)
        self.assertEqual(len(set(values)), len(values))

    def test_index_outputs_and_exact_named_downloads_bind_both_original_component_bytes(self):
        for role in PROFILE_INPUTS:
            job = self.jobs[role]
            for index in range(4):
                self.assertIn("index-sha256-%d: ${{ steps.index.outputs['sha256-%d'] }}" % (index, index), job)
            step = named_step(job, 'Bind completed producer index')
            self.assertIn("if: success() && steps.qualification.outputs.reused != 'true'", step)
            self.assertIn("Path('artifacts/coverage/profile-index.json')", step)
            self.assertIn('hashlib.sha256(path.read_bytes())', step)
        final = self.jobs['verify-core']
        ordinary = self.jobs['verify-ordinary']
        self.assertIn("guardian-sha256: ${{ steps.index.outputs.sha256 }}", ordinary)
        binding = named_step(ordinary, 'Bind completed ordinary guardian')
        self.assertIn("glob('run-*/result.json')", binding)
        self.assertIn('len(records) != 1', binding)
        self.assertIn("needs['verify-ordinary'].outputs['guardian-sha256']", final)
        self.assertIn('GZ_CI_ORDINARY_RESULT_SHA:', final)
        block = named_step(final, 'Download ordinary core inputs')
        admission = named_step(final, 'Admit original window for ordinary core inputs')
        self.assertIn('remaining_budget(os.environ, reserve=240)', admission)
        self.assertEqual(steps(final).index(admission)+1, steps(final).index(block))
        self.assertIn('name: ordinary-verification-${{ steps.recovery.outputs.producer-run-id || github.run_id }}-${{ steps.recovery.outputs.producer-attempt || github.run_attempt }}', block)
        self.assertIn('path: artifacts/ci-inputs/ordinary', block)
        self.assertNotIn('pattern:', block)
        for final_role, cohort, pattern, bucket, number in (
                ('verify-core', 'core shard', 'core-*-inputs-shard[0-3]', '.core-shard-downloads', 8),
                ('verify-renderer', 'companion shard', 'renderer-companion-inputs-shard[0-3]', '.companion-shard-downloads', 4)):
            final = self.jobs[final_role]
            block = named_step(final, 'Download '+cohort+' batch')
            admission = named_step(final, 'Admit original window for '+cohort+' batch')
            placement = named_step(final, 'Place exact '+cohort+' batch')
            self.assertIn('remaining_budget(os.environ, reserve=720)', admission)
            self.assertEqual(steps(final).index(admission)+1, steps(final).index(block))
            if final_role=='verify-core':
                refreshed=named_step(final,'Download refreshed renderer shard3')
                refresh_admission=named_step(final,'Admit original window for refreshed renderer shard3')
                self.assertEqual(steps(final).index(block)+1,steps(final).index(refresh_admission))
                self.assertEqual(steps(final).index(refresh_admission)+1,steps(final).index(refreshed))
                self.assertEqual(steps(final).index(refreshed)+1,steps(final).index(placement))
                self.assertIn('artifact-ids: ${{ steps.recovery.outputs.producer-artifact-ids }}',block)
                self.assertIn('pattern: core-renderer-inputs-shard3-${{ github.run_id }}-${{ github.run_attempt }}',refreshed)
                self.assertIn('timeout-minutes: 10',refreshed)
                self.assertIn('remaining_budget(os.environ, reserve=720)',refresh_admission)
            else:self.assertEqual(steps(final).index(block)+1, steps(final).index(placement))
            self.assertIn('actions/download-artifact@'+DOWNLOAD_PIN, block)
            self.assertIn('timeout-minutes: 10', block)
            self.assertIn('pattern: '+pattern+'-${{ steps.recovery.outputs.producer-run-id || github.run_id }}-${{ steps.recovery.outputs.producer-attempt || github.run_attempt }}', block)
            self.assertIn('merge-multiple: false', block)
            self.assertIn('path: artifacts/ci-inputs/'+bucket, block)
            self.assertNotIn('continue-on-error', block+admission+placement)
            code = ast.parse(inline_python(placement))
            expected = next(node for node in code.body if isinstance(node, ast.Assign)
                            and any(isinstance(target, ast.Name) and target.id == 'expected' for target in node.targets))
            mapping = ast.literal_eval(expected.value.generators[0].iter.func.value)
            self.assertEqual(len(mapping), number)
            self.assertEqual(mapping, {
                (('core-'+profile+'-inputs') if number == 8 else 'renderer-companion-inputs')
                +'-shard'+str(shard)+'-{run_id}-{attempt}':profile+'/shard'+str(shard)
                for profile in (('headless', 'renderer') if number == 8 else ('renderer',)) for shard in range(4)})
            roles = ('verify-core-inputs','verify-core-renderer') if number == 8 else ('verify-renderer-inputs',)
            for role in roles:
                for index in range(4):
                    self.assertIn("needs['"+role+"'].outputs['index-sha256-"+str(index)+"']", final)

    def test_native_artifact_admissions_require_original_deadline_and_preserve_failure_gating(self):
        # Execute the actual inline scripts with the actual maintained budget
        # helper. A deterministic clock makes the native transfer boundary testable
        # without creating a new real verification deadline or sleeping.
        with patch.object(sys, 'path', [str(ROOT/'scripts'), *sys.path]):
            import profile_process
        self.assertEqual(Path(profile_process.__file__).resolve(), ROOT/'scripts/profile_process.py')
        admissions = []
        for role in ROLES:
            job = self.jobs[role]
            admission = named_step(job, 'Admit original window for coverage retention')
            upload = named_step(job, 'Retain separate coverage profiles')
            self.assertIn('id: coverage_retention_admission', admission)
            self.assertIn("if: always() && steps.qualification.outputs.reused != 'true'", admission)
            self.assertIn("if: always() && steps.qualification.outputs.reused != 'true' && steps.coverage_retention_admission.outcome == 'success'", upload)
            self.assertIn('timeout-minutes: 5', upload)
            self.assertEqual(steps(job).index(admission)+1, steps(job).index(upload))
            self.assertNotIn('continue-on-error', admission+upload)
            admissions.append((role, inline_python(admission), None))
        for role, cohort, bucket in (('verify-core', 'core shard', '.core-shard-downloads'),
                                     ('verify-renderer', 'companion shard', '.companion-shard-downloads')):
            admission = named_step(self.jobs[role], 'Admit original window for '+cohort+' batch')
            admissions.append((role, inline_python(admission), bucket))
        refresh=named_step(self.jobs['verify-core'],'Admit original window for refreshed renderer shard3')
        admissions.append(('verify-core-refresh',inline_python(refresh),''))
        self.assertEqual(len(admissions), 9)
        for role, script, bucket in admissions:
            boundary = 1720 if bucket is not None else 1420
            for deadline in (str(boundary+1), str(boundary), '999', None, 'nan'):
                with self.subTest(role=role, bucket=bucket, deadline=deadline), tempfile.TemporaryDirectory(prefix='gz-native-artifact-admission-') as temporary:
                    directory = Path(temporary)
                    environment = {} if deadline is None else {'GZ_VERIFY_DEADLINE': deadline}
                    with patch.dict(os.environ, environment, clear=True), patch.object(sys, 'path', [str(ROOT/'scripts'), *sys.path]), patch.object(profile_process.time, 'monotonic', return_value=1000), patch.object(Path, 'cwd', return_value=directory):
                        if deadline == str(boundary+1):
                            exec(compile(script, '<actual artifact admission>', 'exec'), {})
                            if bucket:
                                self.assertTrue((directory/'artifacts/ci-inputs'/bucket).is_dir())
                        else:
                            with self.assertRaises((SystemExit, ValueError, subprocess.TimeoutExpired)):
                                exec(compile(script, '<actual artifact admission>', 'exec'), {})
                            self.assertEqual(list(directory.iterdir()), [], 'failed admission must precede artifact state mutation')

    def test_native_batch_placement_moves_exact_inputs_and_refuses_unsafe_layouts_before_mutation(self):
        functions = []
        for role, label in (('verify-core', 'core shard'), ('verify-renderer', 'companion shard')):
            tree = ast.parse(inline_python(named_step(self.jobs[role], 'Place exact '+label+' batch')))
            functions.append(next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == 'place_downloads'))
        self.assertEqual(ast.dump(functions[0]), ast.dump(functions[1]))
        namespace = {}
        with patch.object(sys, 'path', [str(ROOT/'scripts'), *sys.path]):
            exec(compile(ast.Module(body=[node for node in tree.body if isinstance(node, (ast.Import, ast.ImportFrom))]+[functions[0]], type_ignores=[]),
                         str(WORKFLOW), 'exec'), namespace)
        place = namespace['place_downloads']
        for defect in (None, 'missing', 'extra', 'symlink', 'hardlink', 'destination', 'foreign-run', 'unexpected-payload', 'expired'):
            with self.subTest(defect=defect), tempfile.TemporaryDirectory(prefix='gz-native-download-placement-') as temporary:
                base = Path(temporary)/'inputs'; base.mkdir(mode=0o700)
                bucket = base/'.batch'; bucket.mkdir(mode=0o700)
                expected = {'core-'+profile+'-inputs-shard'+str(shard)+'-42-3':profile+'/shard'+str(shard)
                            for profile in ('headless','renderer') for shard in range(4)}
                bodies = {}
                for name in expected:
                    source=bucket/name;source.mkdir(mode=0o700)
                    coverage=source/'coverage';coverage.mkdir(mode=0o700)
                    payload=coverage/'profile-index.json';payload.write_text(json.dumps({'source':name}));payload.chmod(0o644)
                    bodies[name] = (payload.read_bytes(), payload.stat().st_ino)
                first = bucket/next(iter(expected)); original = first/'coverage/profile-index.json'
                if defect == 'missing': original.unlink(); (first/'coverage').rmdir(); first.rmdir()
                elif defect == 'extra': (bucket/'unselected-artifact').mkdir(mode=0o700)
                elif defect == 'symlink': original.unlink(); original.symlink_to(WORKFLOW)
                elif defect == 'hardlink': os.link(original, first/'coverage/second-index.json')
                elif defect == 'destination':
                    destination=base/expected[first.name];destination.parent.mkdir(mode=0o700);destination.mkdir(mode=0o700)
                elif defect == 'foreign-run': first.rename(first.with_name(first.name.replace('-42-3','-43-3')))
                elif defect == 'unexpected-payload': (first/'unexpected.txt').write_text('not a producer payload')
                until = time.monotonic()-1 if defect == 'expired' else min(float(os.environ.get('GZ_VERIFY_DEADLINE','inf')),time.monotonic()+300)
                with patch.dict(os.environ, GZ_VERIFY_DEADLINE=str(until)):
                    if defect is None:
                        place(base,bucket,expected)
                        self.assertFalse(bucket.exists())
                        for name,relative in expected.items():
                            retained=base/relative/'coverage/profile-index.json'
                            self.assertEqual((retained.read_bytes(),retained.stat().st_ino),bodies[name])
                    else:
                        with self.assertRaises((ValueError, subprocess.TimeoutExpired)):
                            place(base,bucket,expected)
                        # Admission is complete before any original input moves.
                        self.assertTrue(bucket.is_dir())
                        for name in expected:
                            if defect not in ('missing','foreign-run') or name != first.name:
                                self.assertTrue((bucket/name).is_dir())

    def test_native_mixed_recovery_placement_requires_seven_original_and_one_current_input(self):
        script=inline_python(named_step(self.jobs['verify-core'],'Place exact core shard batch'))
        for defect in (None,'old_renderer3','foreign_current_run','extra_original','missing_original'):
            with self.subTest(defect=defect),tempfile.TemporaryDirectory(prefix='gz-mixed-shard-placement-')as temporary:
                directory=Path(temporary);base=directory/'artifacts/ci-inputs';bucket=base/'.core-shard-downloads'
                bucket.mkdir(mode=0o700,parents=True)
                names={f'core-headless-inputs-shard{i}-10-2':f'headless/shard{i}'for i in range(4)}
                names.update({f'core-renderer-inputs-shard{i}-10-2':f'renderer/shard{i}'for i in range(3)})
                names['core-renderer-inputs-shard3-20-2']='renderer/shard3'
                if defect=='old_renderer3':names['core-renderer-inputs-shard3-10-2']=names.pop('core-renderer-inputs-shard3-20-2')
                elif defect=='foreign_current_run':names['core-renderer-inputs-shard3-21-2']=names.pop('core-renderer-inputs-shard3-20-2')
                elif defect=='extra_original':names['core-renderer-inputs-shard3-10-2']='unused'
                elif defect=='missing_original':names.pop('core-headless-inputs-shard0-10-2')
                bodies={}
                for name in names:
                    target=bucket/name/'coverage/profile-index.json';target.parent.mkdir(mode=0o700,parents=True)
                    target.write_text(name);target.chmod(0o644);bodies[name]=(target.read_bytes(),target.stat().st_ino)
                until=min(float(os.environ.get('GZ_VERIFY_DEADLINE','inf')),time.monotonic()+180)
                environment=dict(GZ_VERIFY_DEADLINE=str(until),GZ_CI_INPUT_RUN_ID='10',GZ_CI_INPUT_RUN_ATTEMPT='2',
                                 GITHUB_RUN_ID='20',GITHUB_RUN_ATTEMPT='2')
                with patch.dict(os.environ,environment,clear=True),patch.object(Path,'cwd',return_value=directory), \
                        patch.object(sys,'path',[str(ROOT/'scripts'),*sys.path]):
                    if defect is None:
                        exec(compile(script,'<actual mixed placement>','exec'),{})
                        self.assertFalse(bucket.exists())
                        for name,relative in names.items():
                            target=base/relative/'coverage/profile-index.json'
                            self.assertEqual((target.read_bytes(),target.stat().st_ino),bodies[name])
                    else:
                        with self.assertRaises(ValueError):exec(compile(script,'<actual mixed placement>','exec'),{})
                        self.assertEqual({p.name for p in bucket.iterdir()},set(names))

    def test_r15_recovery_placement_requires_all_eight_original_core_inputs(self):
        script=inline_python(named_step(self.jobs['verify-core'],'Place exact core shard batch'))
        for defect in (None,'current_renderer3','extra_current','missing'):
            with self.subTest(defect=defect),tempfile.TemporaryDirectory(prefix='gz-r15-shard-placement-')as temporary:
                directory=Path(temporary);base=directory/'artifacts/ci-inputs';bucket=base/'.core-shard-downloads'
                bucket.mkdir(mode=0o700,parents=True)
                names={f'core-{profile}-inputs-shard{i}-50090190719-1':f'{profile}/shard{i}'
                       for profile in ('headless','renderer')for i in range(4)}
                if defect=='current_renderer3':names['core-renderer-inputs-shard3-20-2']=names.pop('core-renderer-inputs-shard3-50090190719-1')
                elif defect=='extra_current':names['core-renderer-inputs-shard3-20-2']='unused'
                elif defect=='missing':names.pop('core-headless-inputs-shard0-50090190719-1')
                bodies={}
                for name in names:
                    target=bucket/name/'coverage/profile-index.json';target.parent.mkdir(mode=0o700,parents=True)
                    target.write_text(name);target.chmod(0o644);bodies[name]=(target.read_bytes(),target.stat().st_ino)
                until=min(float(os.environ.get('GZ_VERIFY_DEADLINE','inf')),time.monotonic()+180)
                environment=dict(GZ_VERIFY_DEADLINE=str(until),GZ_CI_INPUT_RUN_ID='50090190719',GZ_CI_INPUT_RUN_ATTEMPT='1',
                                 GITHUB_RUN_ID='20',GITHUB_RUN_ATTEMPT='2')
                with patch.dict(os.environ,environment,clear=True),patch.object(Path,'cwd',return_value=directory), \
                        patch.object(sys,'path',[str(ROOT/'scripts'),*sys.path]):
                    if defect is None:
                        exec(compile(script,'<actual R15 placement>','exec'),{})
                        self.assertFalse(bucket.exists())
                        for name,relative in names.items():
                            target=base/relative/'coverage/profile-index.json'
                            self.assertEqual((target.read_bytes(),target.stat().st_ino),bodies[name])
                    else:
                        with self.assertRaises(ValueError):exec(compile(script,'<actual R15 placement>','exec'),{})
                        self.assertEqual({p.name for p in bucket.iterdir()},set(names))

    def test_all_fifteen_original_artifacts_and_kernel_cleanup_remain_strict_and_low_compression(self):
        expected = dict(zip(ROLES, ('ordinary-verification', 'core-headless-inputs-shard${{ matrix.shard }}',
                                   'core-renderer-inputs-shard${{ matrix.shard }}',
                                   'renderer-companion-inputs-shard${{ matrix.shard }}',
                                   'render-coverage', 'renderer-companion-coverage')))
        for role, job in self.jobs.items():
            self.assertIn('COVERAGE_ARTIFACT: ' + expected[role], job)
            block = named_step(job, 'Retain separate coverage profiles')
            self.assertIn('if: always()', block)
            self.assertIn('compression-level: 1', block)
            self.assertIn('include-hidden-files: true', block)
            self.assertIn('if-no-files-found: error', block)
            self.assertIn('artifacts/coverage/', block)
            self.assertIn('artifacts/verification/', block)
            self.assertIn('!artifacts/coverage/python-wire-client/prefix/**', block)
            self.assertNotIn('continue-on-error', block)
            if role in INPUTS:
                cleanup = named_step(job, 'Restore the hosted runner user-namespace policy')
                self.assertIn('if: always()', cleanup)
                self.assertIn('kernel.apparmor_restrict_unprivileged_userns=$ORIGINAL_USERNS_POLICY', cleanup)

    def test_only_optional_metadata_and_build_save_can_continue_after_failure(self):
        allowed = {'Find prior exact review qualification for Main',
                   'Admit optional build-only cache', 'Save completed build-only cache'}
        for role, job in self.jobs.items():
            lookup = named_step(job, 'Find prior exact review qualification for Main')
            self.assertIn('continue-on-error: true', lookup)
            self.assertIn('timeout-minutes: 1', lookup)
            for step in steps(job):
                if 'continue-on-error' in step:
                    name = step.split('      - name: ', 1)[1].splitlines()[0]
                    self.assertIn(name, allowed)
                if 'uses: actions/checkout@' not in step and 'Start shared verification deadline' not in step:
                    if not step.startswith(('      - name: Require all nine upstream shard job conclusions',
                                            '      - name: Require all four companion shard job conclusions',
                                            '      - name: Verify bounded release admission qualification')):
                        self.assertIn("steps.qualification.outputs.reused != 'true'", step) if 'Find prior' not in step else None
