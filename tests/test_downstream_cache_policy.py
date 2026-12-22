# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Downstream compiler storage never replaces fresh consumer qualification."""
import ast
import hashlib
import os
from pathlib import Path
import re
import subprocess
import tempfile
import textwrap
import unittest

ROOT = Path(__file__).resolve().parents[1]
WORKFLOW = ROOT/'.github/workflows/downstream.yml'
CACHE_PIN = '0057852bfaa89a56745cba8c7296529d2fc39830'


class DownstreamCachePolicy(unittest.TestCase):
    def setUp(self):
        self.source = WORKFLOW.read_text()
        self.steps = {}
        for block in re.split(r'(?m)^      - ', self.source)[1:]:
            if block.startswith('name: '):
                self.steps[block.splitlines()[0][6:]] = block
        self.restore = self.steps['Restore downstream build-only cache']
        self.save = self.steps['Save downstream build-only cache from the default branch']

    @staticmethod
    def field(block, name):
        match = re.search(r'(?m)^          '+re.escape(name)+r': (.+)$', block)
        if match is None:
            raise AssertionError('missing cache input '+name)
        return match[1]

    def test_four_fresh_consumer_jobs_and_resolution_remain_independent_of_cache_hit(self):
        self.assertEqual(re.findall(r'^  ([a-z_-]+):$', self.source, re.M), ['push','pull_request','embedder'])
        self.assertIn('toolchain: [msrv, stable]', self.source)
        self.assertIn('runner: [ubuntu-24.04, ubuntu-24.04-arm]', self.source)
        matrix = re.search(r'(?ms)^      matrix:\n(.*?)^    runs-on:', self.source)[1]
        self.assertEqual([line.strip() for line in matrix.splitlines()],
                         ['toolchain: [msrv, stable]','runner: [ubuntu-24.04, ubuntu-24.04-arm]'])
        self.assertIn('fail-fast: false', self.source)
        self.assertIn('timeout-minutes: 60', self.source)
        self.assertIn("github.event_name == 'push' ||", self.source)
        self.assertIn('github.event.pull_request.head.repo.full_name != github.repository', self.source)
        build = self.steps['Build and run the embedder as a consumer']
        self.assertIn('working-directory: ${{ runner.temp }}/consumer', build)
        self.assertIn('CARGO_TARGET_DIR: ${{ runner.temp }}/embedder', build)
        self.assertIn('run: cargo "+$TOOLCHAIN" run', build)
        self.assertIn('# No lockfile: resolve as a new consumer would.', build)
        self.assertNotRegex(build, r'(?m)^\s+(?:if|continue-on-error):')
        self.assertNotIn('--locked', build)
        self.assertIn('rustup toolchain install "$TOOLCHAIN" --profile minimal', self.source)
        self.assertIn('cp -r examples/embedder "$consumer"', self.source)
        self.assertIn('name: Remove protoc', self.source)
        self.assertLess(self.source.index('name: Restore downstream'), self.source.index('name: Build and run'))
        self.assertLess(self.source.index('name: Build and run'), self.source.index('name: Save downstream'))

    def test_only_successful_default_push_cache_miss_can_write(self):
        match = re.search(r'(?ms)^        if: >-\n(.*?)^        uses:', self.save)
        self.assertIsNotNone(match)
        expression = ' '.join(line.strip() for line in match[1].splitlines())
        # Evaluate the actual small Actions predicate with explicit context
        # substitution; reject any new executable expression in this fixture.
        def eligible(event='push', ref='refs/heads/main', default='main', success=True, hit='false'):
            projected = expression.replace(
                "format('refs/heads/{0}', github.event.repository.default_branch)", repr('refs/heads/'+default))
            for token, value in (('success()',success), ('github.event_name',event), ('github.ref',ref),
                                 ('steps.embedder_cache.outputs.cache-hit',hit)):
                projected = projected.replace(token, repr(value))
            tree = ast.parse(projected.replace('&&','and'), mode='eval')
            self.assertTrue(all(isinstance(node, (ast.Expression,ast.BoolOp,ast.And,ast.Compare,
                                                 ast.Eq,ast.NotEq,ast.Constant)) for node in ast.walk(tree)))
            return eval(compile(tree, '<actual downstream cache predicate>', 'eval'), {'__builtins__':{}})
        self.assertTrue(eligible())
        self.assertTrue(eligible(hit=''))
        self.assertTrue(eligible(ref='refs/heads/Main', default='Main'))
        for ref in ('refs/heads/feature', 'refs/heads/review/r25', 'refs/heads/fuel-work',
                    'refs/pull/1/merge', 'refs/tags/v2.1.0', 'refs/heads/main-extra'):
            with self.subTest(ref=ref):
                self.assertFalse(eligible(ref=ref))
        self.assertFalse(eligible(event='pull_request'))
        self.assertFalse(eligible(event='workflow_dispatch'))
        self.assertFalse(eligible(hit='true'))
        self.assertFalse(eligible(success=False))
        self.assertNotRegex(self.restore, r'(?m)^\s+if:')

    def test_compiler_dependency_and_platform_keys_are_commit_independent_and_storage_only(self):
        self.assertIn('actions/cache/restore@'+CACHE_PIN, self.restore)
        self.assertIn('actions/cache/save@'+CACHE_PIN, self.save)
        self.assertNotIn('uses: actions/cache@', self.source)
        key = self.field(self.restore, 'key')
        prefix = ('embedder-v2-${{ runner.os }}-${{ runner.arch }}-${{ matrix.toolchain }}-'
                  '${{ steps.cache_inputs.outputs.compiler }}-')
        self.assertEqual(key, prefix+"${{ hashFiles('Cargo.lock', '**/Cargo.toml') }}")
        self.assertEqual(self.field(self.restore,'restore-keys'), prefix)
        self.assertEqual(self.field(self.save,'key'), '${{ steps.embedder_cache.outputs.cache-primary-key }}')
        for token in ('github.sha','github.ref','github.run_id','github.run_attempt'):
            self.assertNotIn(token, key)
        values = {'runner.os':'Linux', 'runner.arch':'X64', 'matrix.toolchain':'msrv',
                  'steps.cache_inputs.outputs.compiler':'a'*64,
                  "hashFiles('Cargo.lock', '**/Cargo.toml')":'b'*64, 'github.sha':'first'}
        def render(context):
            return re.sub(r'\$\{\{ (.*?) \}\}', lambda match:context[match[1]], key)
        original = render(values)
        self.assertEqual(original, render(dict(values, **{'github.sha':'unrelated-next-commit'})))
        for token in ('runner.os','runner.arch','matrix.toolchain','steps.cache_inputs.outputs.compiler',
                      "hashFiles('Cargo.lock', '**/Cargo.toml')"):
            with self.subTest(token=token):
                self.assertNotEqual(original, render(dict(values, **{token:'changed'})))
        for block in (self.restore,self.save):
            paths = re.search(r'(?ms)^          path: \|\n(.*?)^          key:', block)[1]
            self.assertEqual([line.strip() for line in paths.splitlines()],
                             ['~/.cargo/registry','~/.cargo/git','${{ runner.temp }}/embedder'])
            self.assertNotIn('artifacts', paths)
            self.assertNotIn('/consumer', paths)
            self.assertIn('timeout-minutes: 5', block)

    def test_actual_installed_compiler_fingerprint_changes_and_failures_do_not_publish(self):
        step = self.steps['Identify the installed compiler for build-only caching']
        self.assertIn('shell: bash', step)  # Actions uses -e -o pipefail for explicit bash.
        self.assertIn('timeout-minutes: 1', step)
        script = textwrap.dedent(step.split('        run: |\n',1)[1])
        self.assertLess(self.source.index('name: Install the toolchain'),
                        self.source.index('name: Identify the installed compiler'))
        with tempfile.TemporaryDirectory(prefix='downstream compiler identity ') as temporary:
            root = Path(temporary)
            compiler = root/'rustc'
            compiler.write_text('#!/bin/sh\nprintf "%s\\n" "$*" > "$ARGS_FILE"\n'
                                'if [ "${FAIL_COMPILER:-0}" = 1 ]; then exit 7; fi\n'
                                'printf "%s\\n" "$COMPILER_DETAILS"\n')
            compiler.chmod(0o700)
            output, arguments = root/'output', root/'args'
            env = dict(os.environ, PATH=str(root)+os.pathsep+os.environ['PATH'],
                       TOOLCHAIN='stable', GITHUB_OUTPUT=str(output), ARGS_FILE=str(arguments))
            observed = []
            for details in ('rustc 1.97.1\nhost: x86_64-unknown-linux-gnu',
                            'rustc 1.98.0\nhost: x86_64-unknown-linux-gnu'):
                env['COMPILER_DETAILS'] = details
                output.unlink(missing_ok=True)
                result = subprocess.run(['bash','--noprofile','--norc','-e','-o','pipefail','-c',script],
                                        env=env, capture_output=True, text=True, timeout=5)
                self.assertEqual(result.returncode, 0, result.stderr)
                expected = 'compiler='+hashlib.sha256((details+'\n').encode()).hexdigest()+'\n'
                self.assertEqual(output.read_text(), expected)
                self.assertEqual(arguments.read_text(), '+stable -vV\n')
                observed.append(expected)
            self.assertNotEqual(observed[0], observed[1])
            output.unlink()
            result = subprocess.run(['bash','--noprofile','--norc','-e','-o','pipefail','-c',script],
                                    env=dict(env,FAIL_COMPILER='1'), capture_output=True, text=True, timeout=5)
            self.assertNotEqual(result.returncode,0)
            self.assertFalse(output.exists())
