# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Source policy for bounded CI; no Rust, GPU or hosted workflow is invoked."""
import ast
import os
from pathlib import Path
import re
import tempfile
import textwrap
import time
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
WORKFLOW = ROOT / '.github/workflows/ci.yml'
CACHE_PIN = '0057852bfaa89a56745cba8c7296529d2fc39830'


def steps(source):
    starts = [match.start() for match in re.finditer(r'^      - ', source, re.MULTILINE)]
    return [source[start:end] for start, end in zip(starts, starts[1:] + [len(source)])]


def named_step(source, name):
    matches = [step for step in steps(source) if step.startswith('      - name: ' + name + '\n')]
    if len(matches) != 1:
        raise ValueError('missing or duplicate workflow step: ' + name)
    return matches[0]


def inline_python(step):
    body = textwrap.dedent(step.split('        run: |\n', 1)[1]).strip()
    first, body = body.split('\n', 1)
    if first != "python3 - <<'PYTHON'" or not body.endswith('\nPYTHON'):
        raise ValueError('not the owned inline Python step')
    return body[:-len('\nPYTHON')]


def trigger_allowed(source, event, head_repository, repository='owner/simulator'):
    guard = re.search(r'^    if: >-\n((?:      .*\n)+)', source, re.MULTILINE).group(1)
    expression = ' '.join(guard.split())
    values = {
        'github.event.pull_request.head.repo.full_name': head_repository,
        'github.event_name': event,
        'github.repository': repository,
    }
    for variable in sorted(values, key=len, reverse=True):
        expression = expression.replace(variable, repr(values[variable]))
    tree = ast.parse(expression.replace('||', ' or ').replace('&&', ' and '), mode='eval')

    # Interpret only the three comparisons/boolean operators used by the job
    # guard, so a future condition change is exercised instead of mirrored.
    def value(node):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            return node.value
        if isinstance(node, ast.BoolOp):
            operands = [bool(value(child)) for child in node.values]
            if isinstance(node.op, ast.Or):
                return any(operands)
            if isinstance(node.op, ast.And):
                return all(operands)
        if (isinstance(node, ast.Compare) and len(node.ops) == len(node.comparators) == 1):
            left, right = value(node.left), value(node.comparators[0])
            if isinstance(node.ops[0], ast.Eq):
                return left == right
            if isinstance(node.ops[0], ast.NotEq):
                return left != right
        raise ValueError('unsupported trigger condition')
    return bool(value(tree.body))


class BoundedVerificationWorkflow(unittest.TestCase):
    def setUp(self):
        self.source = WORKFLOW.read_text()

    def test_pushes_and_fork_prs_keep_the_gate_without_duplicate_same_repo_pr(self):
        self.assertRegex(self.source, r'^name: simulator\non: \[push, pull_request\]')
        for event, head, expected in [
            ('push', '', True),
            ('push', 'owner/simulator', True),
            ('pull_request', 'owner/simulator', False),
            ('pull_request', 'contributor/fork', True),
            ('pull_request', '', False),
            ('workflow_dispatch', 'contributor/fork', False),
        ]:
            with self.subTest(event=event, head=head):
                self.assertEqual(trigger_allowed(self.source, event, head), expected)

    def test_stale_ref_cancellation_does_not_make_matrix_siblings_cancel_each_other(self):
        concurrency = self.source.split('\nconcurrency:\n', 1)[1].split('\nenv:', 1)[0]
        self.assertIn('group: ${{ github.workflow }}-${{ github.ref }}', concurrency)
        self.assertIn('cancel-in-progress: true', concurrency)
        self.assertNotIn('matrix.', concurrency)
        self.assertIsNone(re.search(r'^    concurrency:', self.source, re.MULTILINE),
                          'concurrency must be workflow-level')
        self.assertIn('fail-fast: false', self.source)

    def test_common_deadline_begins_before_checkout_and_preserves_tail_reserve(self):
        ordered = steps(self.source)
        first = named_step(self.source, 'Start shared verification deadline')
        self.assertEqual(ordered[0], first)
        self.assertIn('actions/checkout@', ordered[1])
        job_minutes = int(re.search(r'^    timeout-minutes: (\d+)$', self.source, re.MULTILINE).group(1))
        seconds = int(re.search(r"GZ_VERIFY_WORK_SECONDS: '(\d+)'", self.source).group(1))
        cleanup = int(re.search(r'timeout-minutes: (\d+)', named_step(
            self.source, 'Restore the hosted runner user-namespace policy')).group(1))
        artifact = int(re.search(r'timeout-minutes: (\d+)', named_step(
            self.source, 'Retain separate coverage profiles')).group(1))
        cache = int(re.search(r'timeout-minutes: (\d+)', named_step(
            self.source, 'Save completed build-only cache')).group(1))
        self.assertEqual(job_minutes, 28)
        self.assertEqual(seconds, 24 * 60)
        self.assertLessEqual(seconds + 60 * (cleanup + artifact + cache), job_minutes * 60)
        with tempfile.TemporaryDirectory() as directory:
            env_file = Path(directory) / 'job.env'
            with patch.dict(os.environ, {
                'GITHUB_ENV': str(env_file), 'RUNNER_TEMP': directory,
                'GZ_VERIFY_WORK_SECONDS': str(seconds),
            }, clear=True), patch.object(time, 'monotonic', return_value=42.0) as monotonic:
                exec(compile(inline_python(first), '<owned workflow deadline>', 'exec'), {})
            exported = dict(line.split('=', 1) for line in env_file.read_text().splitlines())
            self.assertEqual(float(exported['GZ_VERIFY_DEADLINE']), 42.0 + seconds)
            self.assertEqual(exported['GZ_VERIFY_BUILD_CACHE'], str(Path(directory) / 'gz-sim-verification-build'))
            monotonic.assert_called_once_with()
        self.assertEqual(self.source.count('GZ_VERIFY_DEADLINE='), 1)
        verifier = named_step(self.source, 'Run python3 scripts/verify.py')
        self.assertNotIn('GZ_VERIFY_DEADLINE=', verifier)

    def test_cache_is_pinned_build_only_and_exact_input_prefix_keyed(self):
        expected = {'~/.cargo/registry', '~/.cargo/git', '${{ env.GZ_VERIFY_BUILD_CACHE }}'}
        for name, action in [('Restore build-only cache', 'restore'),
                             ('Save completed build-only cache', 'save')]:
            block = named_step(self.source, name)
            self.assertIn(f'uses: actions/cache/{action}@{CACHE_PIN}', block)
            paths = block.split('          path: |\n', 1)[1].split('          key:', 1)[0]
            self.assertEqual({row.strip() for row in paths.splitlines()}, expected)
            for forbidden in ['artifacts/coverage', '.profraw', '.profdata', 'venv', 'status.json']:
                self.assertNotIn(forbidden, paths)
            self.assertNotIn('continue-on-error', block)
        restore = named_step(self.source, 'Restore build-only cache')
        for key in ['runner.os', 'runner.arch', 'matrix.check', 'rust1971',
                    'steps.cache_inputs.outputs.fingerprint', 'github.sha',
                    'rust-toolchain.toml', '**/Cargo.lock', '**/Cargo.toml', '.cargo/config.toml',
                    'scripts/rustc-coverage.py', 'scripts/coverage-test-runner.rs',
                    'scripts/profile_process.py', 'planning/coverage-profiles.json']:
            self.assertIn(key, restore)
        self.assertIn("SEGMENT_DOWNLOAD_TIMEOUT_MINS: '1'", restore)
        fingerprint = inline_python(named_step(self.source, 'Fingerprint compiler and native build environment'))
        for actual_environment in ["['rustc', '-vV']", 'dpkg-query', 'mesa-vulkan-drivers',
                                   'libssl-dev', 'ImageOS', 'ImageVersion', 'sha256']:
            self.assertIn(actual_environment, fingerprint)
        save = named_step(self.source, 'Save completed build-only cache')
        self.assertIn("!cancelled() && github.event_name == 'push'", save)
        self.assertIn("steps.cache_admission.outputs.safe == 'true'", save)
        self.assertIn("steps.cache_restore.outputs.cache-hit != 'true'", save)
        self.assertIn('key: ${{ steps.cache_restore.outputs.cache-primary-key }}', save)

    def test_both_full_required_profiles_and_original_evidence_are_retained(self):
        checks = re.findall(r'^          - check: (.+)$', self.source, re.MULTILINE)
        self.assertEqual(checks, ['verify-core', 'verify-renderer'])
        self.assertIn('artifact: render-coverage', self.source)
        self.assertIn('artifact: renderer-companion-coverage', self.source)
        run = named_step(self.source, 'Run python3 scripts/verify.py')
        self.assertIn('python3 scripts/verify.py --renderer-companion || status=$?', run)
        self.assertIn('python3 scripts/verify.py || status=$?', run)
        self.assertIn('exit "$status"', run)
        self.assertNotIn('--coverage-only', run)
        self.assertNotIn('continue-on-error', run)
        self.assertEqual(self.source.count('continue-on-error: true'), 1)
        cleanup = named_step(self.source, 'Restore the hosted runner user-namespace policy')
        artifact = named_step(self.source, 'Retain separate coverage profiles')
        self.assertIn('if: always()', cleanup)
        self.assertIn('ORIGINAL_USERNS_POLICY', cleanup)
        self.assertIn('kernel.apparmor_restrict_unprivileged_userns=$ORIGINAL_USERNS_POLICY', cleanup)
        self.assertIn('if: always()', artifact)
        self.assertIn('actions/upload-artifact@ea165f8d65b6e75b540449e92b4886f43607fa02', artifact)
        self.assertIn('name: ${{ matrix.artifact }}-${{ github.run_id }}-${{ github.run_attempt }}', artifact)
        self.assertIn('if-no-files-found: error', artifact)
        self.assertIn('artifacts/coverage/', artifact)

    def test_main_reuse_gates_every_workload_and_never_hides_missing_proof(self):
        self.assertIn('  actions: read', self.source)
        lookup = named_step(self.source, 'Find prior exact review qualification for Main')
        self.assertIn('GH_TOKEN: ${{ github.token }}', lookup)
        self.assertIn('continue-on-error: true', lookup)
        self.assertIn('timeout-minutes: 1', lookup)
        self.assertIn('python3 scripts/ci_qualification_reuse.py', lookup)
        names = ['Install pinned Rust toolchain',
                 'Install Rust, Python and Vulkan build dependencies',
                 'Fingerprint compiler and native build environment',
                 'Restore build-only cache',
                 'Enable isolated process-limit controls on the hosted runner',
                 'Select the software Vulkan adapter', 'Run python3 scripts/verify.py',
                 'Restore the hosted runner user-namespace policy',
                 'Retain separate coverage profiles', 'Save completed build-only cache']
        for name in names:
            with self.subTest(step=name):
                self.assertIn("steps.qualification.outputs.reused != 'true'", named_step(self.source, name))
        self.assertIn('artifacts/verification/', named_step(self.source, 'Retain separate coverage profiles'))
