# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
import json
import importlib.util
import io
import os
from contextlib import redirect_stderr
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

VERIFIER = Path(__file__).resolve().parents[1] / 'scripts/verify.py'


def load_verifier():
    spec = importlib.util.spec_from_file_location('wire_input_verify', VERIFIER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class StagedEnvironment(unittest.TestCase):
    def test_wire_input_paths_fail_before_any_verifier_command(self):
        verify = load_verifier()
        with tempfile.TemporaryDirectory(prefix='gz-wire-input-selection-') as directory:
            root = Path(directory)
            valid = root / 'originals'
            valid.mkdir()
            (valid / 'child').mkdir()
            ordinary_file = root / 'file'
            ordinary_file.write_text('not a directory')
            linked = root / 'linked'
            linked.symlink_to(valid, target_is_directory=True)
            invalid = ['relative', str(root / 'missing'), str(ordinary_file), str(linked),
                       str(linked / 'child'), str(valid / '..' / 'originals')]
            for selected in invalid:
                with self.subTest(selected=selected), \
                        patch.dict(os.environ, {'GZ_PYTHON_WIRE_INPUTS': str(valid)}, clear=True), \
                        patch.object(sys, 'argv', [str(VERIFIER), '--python-wire-inputs', selected]), \
                        patch.object(verify, 'run') as run, \
                        patch.object(verify.local_release_scope, 'check_upstream_port_history') as history, \
                        redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit) as error:
                        verify.main()
                    self.assertEqual(error.exception.code, 2)
                    run.assert_not_called()
                    history.assert_not_called()
            with patch.object(verify, 'run') as run:
                with self.assertRaises(verify.argparse.ArgumentTypeError):
                    verify.staged(root / 'missing')
                run.assert_not_called()

    def test_invalid_environment_default_cannot_fall_back_to_acquisition(self):
        verify = load_verifier()
        with tempfile.TemporaryDirectory(prefix='gz-wire-input-default-') as directory:
            for value in ('', 'relative', str(Path(directory) / 'missing')):
                with self.subTest(value=value), \
                        patch.dict(os.environ, {'GZ_PYTHON_WIRE_INPUTS': value}, clear=True), \
                        patch.object(sys, 'argv', [str(VERIFIER)]), \
                        patch.object(verify, 'run') as run, \
                        patch.object(verify.local_release_scope, 'check_upstream_port_history') as history, \
                        redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit) as error:
                        verify.main()
                    self.assertEqual(error.exception.code, 2)
                    run.assert_not_called()
                    history.assert_not_called()

    def test_staged_cli_forwards_selected_originals_to_exported_verifier(self):
        verify = load_verifier()
        with tempfile.TemporaryDirectory(prefix='gz-wire-staged-inputs-') as directory:
            root = Path(directory)
            inputs = root / 'original wheels and compiler'
            inputs.mkdir()
            source = root / 'source'
            source.mkdir()
            tree = 'a' * 40

            def git(command, **kwargs):
                self.assertIn(command, (['git', 'write-tree'], ['git', 'rev-parse', '--local-env-vars']))
                stdout = tree if command[1] == 'write-tree' else 'GIT_DIR\nGIT_INDEX_FILE\n'
                return subprocess.CompletedProcess(command, 0, stdout=stdout)

            def export(actual_tree, candidate):
                self.assertEqual(actual_tree, tree)
                (candidate / 'scripts').mkdir(parents=True)
                (candidate / 'scripts/verify.py').write_text('owned exported fixture; not executed\n')

            with patch.dict(os.environ, {'GZ_PYTHON_WIRE_INPUTS': 'bad-default',
                                        'GIT_DIR': 'caller-git', 'GIT_INDEX_FILE': 'caller-index'}, clear=True), \
                    patch.object(sys, 'argv', [str(VERIFIER), '--staged', '--python-wire-inputs', str(inputs)]), \
                    patch.object(verify, 'ROOT', source), patch.object(verify, 'run', side_effect=git), \
                    patch.object(verify.local_release_scope, 'check_upstream_port_history'), \
                    patch.object(verify, 'export_snapshot', side_effect=export), \
                    patch.object(verify, 'changed_sources', return_value={}), \
                    patch.object(verify, 'retain_staged_evidence') as retain, \
                    patch.object(verify.profile_process, 'call') as child:
                verify.main()
            child.assert_called_once()
            command = child.call_args.args[0]
            candidate = child.call_args.kwargs['cwd']
            self.assertEqual(command, [sys.executable, str(candidate / 'scripts/verify.py'),
                                      '--changed-lines', str(candidate.parent / 'changed-lines.json'),
                                      '--python-wire-inputs', str(inputs)])
            self.assertTrue(child.call_args.kwargs['check'])
            self.assertNotIn('GIT_DIR', child.call_args.kwargs['env'])
            self.assertNotIn('GIT_INDEX_FILE', child.call_args.kwargs['env'])
            self.assertEqual(retain.call_args.args, (tree, candidate, 'passed'))

    def test_normal_input_selection_keeps_native_client_and_coverage_mandatory(self):
        verify = load_verifier()
        with tempfile.TemporaryDirectory(prefix='gz-wire-normal-inputs-') as directory:
            inputs = Path(directory) / 'originals'
            inputs.mkdir()
            cases = [([], {}, None), ([], {'GZ_PYTHON_WIRE_INPUTS': str(inputs)}, inputs),
                     (['--python-wire-inputs', str(inputs)], {'GZ_PYTHON_WIRE_INPUTS': 'bad-default'}, inputs)]
            for arguments, environment, expected in cases:
                calls = []
                def full_coverage(changed, *, before_headless):
                    self.assertTrue(callable(before_headless))
                    before_headless()
                    calls.append(('coverage', changed))
                with self.subTest(arguments=arguments, environment=environment), \
                        patch.dict(os.environ, environment, clear=True), \
                        patch.object(sys, 'argv', [str(VERIFIER), *arguments]), \
                        patch.object(verify.local_release_scope, 'check_upstream_port_history'), \
                        patch.object(verify, 'run', side_effect=lambda command, **kwargs: calls.append(command)), \
                        patch.object(verify, 'coverage', side_effect=full_coverage):
                    verify.main()
                client_command = [sys.executable, 'scripts/qualify-python-wire-client.py']
                if expected is not None:
                    client_command += ['--offline-inputs', str(expected)]
                runtime = [sys.executable, 'scripts/qualify-rapier-runtime.py']
                self.assertEqual(calls.count(runtime), 1)
                self.assertEqual(calls.count(client_command), 1)
                self.assertEqual(calls.count(('coverage', None)), 1)
                self.assertLess(calls.index(runtime), calls.index(client_command))
                self.assertLess(calls.index(client_command), calls.index(('coverage', None)))
                fetch = ['cargo', 'fetch', '--locked']
                self.assertEqual(calls.count(fetch), 1)
                self.assertLess(calls.index(fetch), calls.index(runtime))
                self.assertLess(calls.index(fetch), calls.index(('coverage', None)))
                self.assertIn(['cargo', 'fmt', '--all', '--', '--check'], calls)
                self.assertIn([sys.executable, '-m', 'unittest', 'discover', '-s', 'tests', '-p', 'test_*.py'], calls)

    def test_worktree_hook_preserves_alternate_index_and_isolates_child_git(self):
        with tempfile.TemporaryDirectory(prefix='gz-sim-hook-') as directory:
            root = Path(directory)
            env = os.environ.copy()
            keys = subprocess.check_output(['git', 'rev-parse', '--local-env-vars'], text=True).splitlines()
            for key in keys:
                env.pop(key, None)
            global_config = root / 'global-config'
            global_config.write_text('[user]\nname = Fixture User\nemail = fixture@example.invalid\n')
            env.update(GIT_CONFIG_GLOBAL=str(global_config), GIT_CONFIG_NOSYSTEM='1')

            def git(cwd, *args, extra=None):
                result = subprocess.run(['git', '-C', str(cwd), *args], env=env | (extra or {}),
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                return result.stdout.strip()

            repository = root / 'main'
            repository.mkdir()
            git(repository, 'init', '-q')
            git(repository, 'config', 'commit.gpgsign', 'false')
            (repository / 'scripts').mkdir()
            probe = repository / 'scripts/verify.py'
            probe.write_text('''import json, os, pathlib, subprocess
report = pathlib.Path(os.environ['GZ_ENV_REPORT'])
assert pathlib.Path('staged.txt').read_text() == 'intended staged bytes\\n'
assert pathlib.Path('changed-lines.json').read_text() == 'owned source manifest'
keys = subprocess.check_output(['git', 'rev-parse', '--local-env-vars'], text=True).splitlines()
assert not any(key in os.environ for key in keys), sorted(key for key in keys if key in os.environ)
assert os.environ['GZ_REFERENCE_PREFIX'] == 'preserved-reference'
assert os.environ['GZ_COVERAGE_BASE'] == 'a' * 40
assert os.environ['GIT_CONFIG_GLOBAL'] == os.environ['GZ_EXPECT_GLOBAL']
fixtures = report.parent / 'child-fixtures'
fixtures.mkdir()
for name, bare in [('normal', False), ('bare', True)]:
    command = ['git', 'init', '-q'] + (['--bare'] if bare else []) + [str(fixtures / name)]
    subprocess.run(command, check=True)
    actual = subprocess.check_output(['git', '-C', str(fixtures / name), 'rev-parse', '--is-bare-repository'], text=True).strip()
    assert actual == str(bare).lower()
report.write_text(json.dumps({'isolated': True}))
''')
            git(repository, 'add', 'scripts/verify.py')
            git(repository, 'commit', '-qm', 'initial fixture')
            parent = git(repository, 'rev-parse', 'HEAD')
            worktree = root / 'worktree with spaces'
            git(repository, 'worktree', 'add', '-qb', 'candidate', str(worktree))
            ordinary_index = Path(git(worktree, 'rev-parse', '--path-format=absolute', '--git-path', 'index'))
            ordinary_before = ordinary_index.read_bytes()
            alternate = root / 'alternate-index'
            alternate_env = {'GIT_INDEX_FILE': str(alternate)}
            git(worktree, 'read-tree', 'HEAD', extra=alternate_env)
            (worktree / 'staged.txt').write_text('intended staged bytes\n')
            (worktree / '.gitattributes').write_text('staged.txt export-ignore\n')
            (worktree / 'changed-lines.json').write_text('owned source manifest')
            git(worktree, 'add', 'staged.txt', '.gitattributes', 'changed-lines.json', extra=alternate_env)
            intended = git(worktree, 'write-tree', extra=alternate_env)
            (worktree / 'staged.txt').write_text('unstaged bytes\n')
            hooks = root / 'hooks'
            hooks.mkdir()
            hook = hooks / 'pre-commit'
            code = f'''import importlib.util, os, pathlib
assert pathlib.Path(os.environ['GIT_DIR']).is_absolute()
spec = importlib.util.spec_from_file_location('actual_verify', {str(VERIFIER)!r})
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
module.ROOT = pathlib.Path.cwd()
module.staged()
'''
            hook.write_text('#!/bin/sh\nexec ' + shlex.quote(sys.executable) + ' -c ' + shlex.quote(code) + '\n')
            hook.chmod(0o755)
            git(worktree, 'config', 'core.hooksPath', str(hooks))
            report = root / 'report.json'
            git(worktree, 'commit', '-qm', 'intended alternate index', extra=alternate_env | {
                'GZ_ENV_REPORT': str(report), 'GZ_EXPECT_GLOBAL': str(global_config),
                'GZ_REFERENCE_PREFIX': 'preserved-reference', 'GZ_COVERAGE_BASE': 'a' * 40})
            self.assertEqual(json.loads(report.read_text()), {'isolated': True})
            self.assertEqual(git(worktree, 'rev-parse', 'HEAD^'), parent)
            self.assertEqual(git(worktree, 'rev-parse', 'HEAD^{tree}'), intended)
            self.assertEqual(git(repository, 'rev-parse', 'HEAD'), parent)
            self.assertEqual(git(repository, 'config', 'core.bare'), 'false')
            self.assertEqual(ordinary_index.read_bytes(), ordinary_before)
            self.assertEqual((worktree / 'staged.txt').read_text(), 'unstaged bytes\n')


if __name__ == '__main__':
    unittest.main()
