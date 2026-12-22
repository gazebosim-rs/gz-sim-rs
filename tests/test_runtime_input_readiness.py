# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Cold pinned local Git inputs, without a coverage build or external network."""
import hashlib
import importlib.util
import io
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('runtime_ready_verify', ROOT / 'scripts/verify.py')
verify = importlib.util.module_from_spec(spec)
spec.loader.exec_module(verify)


class RuntimeInputReadiness(unittest.TestCase):
    def fixture(self):
        temporary = tempfile.TemporaryDirectory(prefix='cold pinned Git ')
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name).resolve()
        repository = root / 'dependency'
        (repository / 'src').mkdir(parents=True)
        (repository / 'Cargo.toml').write_text('[package]\nname="cold-pinned-dependency"\nversion="1.0.0"\nedition="2024"\n')
        (repository / 'src/lib.rs').write_text('pub fn value() -> u8 { 7 }\n')
        env = {key: value for key, value in os.environ.items() if not key.startswith(('GIT_', 'CARGO_'))
               and key not in ('RUSTFLAGS', 'RUSTC_WRAPPER', 'RUSTC_WORKSPACE_WRAPPER', 'GZ_CI_RUN_NAME', 'GZ_PYTHON_WIRE_INPUTS')}
        env.update(RUSTC_WRAPPER='', RUSTC_WORKSPACE_WRAPPER='')
        channels = root / 'channels'; channels.mkdir()
        self.sequence = 0
        def actual(command, cwd, environment):
            self.sequence += 1
            return verify.profile_process.run(command, cwd=cwd, env=environment, directory=channels,
                label=f'local-input-{self.sequence}', timeout=30, termination_grace=.02, output_limit=1024**2)
        def git(*args):
            result = actual(['git', '-c', 'core.hooksPath=/dev/null', *args], repository, env)
            result.check_returncode()
            return result.stdout.strip()
        git('init', '--quiet'); git('add', 'Cargo.toml', 'src/lib.rs')
        git('-c', 'user.name=Fixture', '-c', 'user.email=fixture@example.invalid', 'commit', '--quiet', '-m', 'pinned local input')
        revision = git('rev-parse', 'HEAD')
        workspace = root / 'workspace'; (workspace / 'src').mkdir(parents=True)
        (workspace / 'Cargo.toml').write_text('[package]\nname="cold-client"\nversion="1.0.0"\nedition="2024"\n'
            '[dependencies]\ncold-pinned-dependency={git="' + repository.as_uri() + '",rev="' + revision + '"}\n')
        (workspace / 'src/lib.rs').write_text('pub fn value() -> u8 { cold_pinned_dependency::value() }\n')
        seed = root / 'seed-home'; seed.mkdir(mode=0o700)
        seeded = dict(env, CARGO_HOME=str(seed), CARGO_TARGET_DIR=str(root / 'seed-target'))
        actual(['cargo', 'generate-lockfile'], workspace, seeded).check_returncode()
        cold = root / 'cold-home'; cold.mkdir(mode=0o700)
        env.update(CARGO_HOME=str(cold), CARGO_TARGET_DIR=str(root / 'cold-target'))
        return root, workspace, env, actual

    def test_locked_fetch_makes_real_cold_pinned_input_ready_without_a_coverage_warmer(self):
        root, workspace, env, actual = self.fixture()
        command = ['cargo', 'check', '--locked', '--offline']
        missing = actual(command, workspace, env)
        self.assertNotEqual(missing.returncode, 0)
        self.assertIn('offline', missing.stderr)
        lock = (workspace / 'Cargo.lock').read_bytes()
        with patch.object(verify, 'ROOT', workspace), patch.dict(os.environ, env, clear=True), \
                redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            verify.ensure_runtime_inputs()
        self.assertFalse(list((root / 'cold-target').rglob('*.rlib')))
        self.assertFalse(list((root / 'cold-target').rglob('*.rmeta')))
        ready = actual(command, workspace, env)
        self.assertEqual(ready.returncode, 0, ready.stderr)
        self.assertEqual((workspace / 'Cargo.lock').read_bytes(), lock)
        self.assertTrue(list((root / 'cold-home/git/checkouts').iterdir()))

    def test_inherited_offline_fetch_failure_prevents_parallel_qualification_without_fallback(self):
        root, workspace, env, _actual = self.fixture()
        # Exercise real early admission before reaching the intentionally cold
        # offline fetch; this small Cargo fixture also needs the owned scopes.
        for name in ('scripts', 'tests'):
            scope = workspace / name; scope.mkdir()
            (scope / 'fixture.py').write_text('# Valid owned Python fixture.\n')
        env['CARGO_NET_OFFLINE'] = 'true'
        lock_hash = hashlib.sha256((workspace / 'Cargo.lock').read_bytes()).hexdigest()
        with patch.object(verify, 'ROOT', workspace), patch.dict(os.environ, env, clear=True), \
                patch.object(sys, 'argv', ['verify.py', '--ci-headless-core', '--ci-run-name', 'profiles-ci-7-2']), \
                patch.object(verify.local_release_scope, 'check_upstream_port_history'), \
                patch.object(verify.profile_process, 'run_many') as parallel, patch.object(verify, 'coverage') as coverage, \
                redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            with self.assertRaises(subprocess.CalledProcessError) as caught:
                verify.main()
            self.assertEqual(caught.exception.cmd, ['cargo', 'fetch', '--locked'])
            self.assertEqual(os.environ['CARGO_NET_OFFLINE'], 'true')
        parallel.assert_not_called(); coverage.assert_not_called()
        self.assertEqual(hashlib.sha256((workspace / 'Cargo.lock').read_bytes()).hexdigest(), lock_hash)
        self.assertFalse(list((root / 'cold-target').rglob('*.rlib')))
        self.assertFalse(list((root / 'cold-target').rglob('*.rmeta')))
