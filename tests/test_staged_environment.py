# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
import json
import importlib.util
import io
import os
import hashlib
import shutil
from contextlib import redirect_stderr
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import time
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


class StableStagedCompilerInputs(unittest.TestCase):
    def environment(self, root):
        environment = {key: value for key, value in os.environ.items()
                       if not key.startswith(('GIT_', 'CARGO_', 'RUST', 'LLVM_', 'GITHUB_', 'GZ_VERIFY_'))}
        environment.update(GZ_VERIFY_BUILD_CACHE=str(root / 'compiler-cache'),
            GZ_VERIFY_DEADLINE=str(min(float(os.environ.get('GZ_VERIFY_DEADLINE', 'inf')),
                                       time.monotonic() + 240)),
            CARGO_INCREMENTAL='0', CARGO_NET_OFFLINE='true', RUSTUP_TOOLCHAIN='1.97.1',
            RUSTFLAGS='-C instrument-coverage')
        return environment

    def checkout(self, root, environment):
        repository = root / 'source'; repository.mkdir()
        files = {
            'Cargo.toml': '[package]\nname="staged-input-fixture"\nversion="0.0.0"\nedition="2024"\n',
            'Cargo.lock': 'version = 4\n\n[[package]]\nname = "staged-input-fixture"\nversion = "0.0.0"\n',
            'rust-toolchain.toml': '[toolchain]\nchannel="1.97.1"\n',
            '.cargo/config.toml': '', 'planning/coverage-profiles.json': '{}\n',
            '.gitignore': '/artifacts/\n',
            'scripts/rustc-coverage.py': '# fixture compiler input\n',
            'value.txt': 'first',
            'build.rs': r'''use std::{env,fs,io::Write,path::PathBuf};
fn main() {
 let root=PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
 let schemas=root.join("crates/gz-sim-proto/schemas");
 let schema=schemas.join("gz/msgs/double.proto");
 println!("cargo:rerun-if-changed={}",schemas.display());
 println!("cargo:rerun-if-changed={}",schema.display());
 println!("cargo:rerun-if-changed={}",root.join("value.txt").display());
 assert!(schema.is_file());
 let out=PathBuf::from(env::var_os("OUT_DIR").unwrap());
 writeln!(fs::OpenOptions::new().create(true).append(true).open(out.join("actual-runs")).unwrap(),"run").unwrap();
 let count=fs::read_dir(schemas.join("gz/msgs")).unwrap().count();
 let value=fs::read_to_string(root.join("value.txt")).unwrap();
 fs::write(out.join("generated.rs"),format!("const GENERATED: &str = {:?};",format!("{}|{}|{}",schema.display(),value,count))).unwrap();
}
''',
            'src/main.rs': r'''include!(concat!(env!("OUT_DIR"), "/generated.rs"));
fn main() {
 std::fs::write(std::env::var_os("ACTUAL_INVOCATION").unwrap(),b"executed").unwrap();
 println!("{}|{}",env!("CARGO_MANIFEST_DIR"),GENERATED);
 assert!(std::env::var_os("INTENTIONAL_FAILURE").is_none(),"fresh failure control");
}
''',
        }
        for name, body in files.items():
            path = repository / name; path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(body); path.chmod(0o644)
        original = VERIFIER.parents[1]
        shutil.copyfile(original / 'scripts/ci_qualification_reuse.py',
                        repository / 'scripts/ci_qualification_reuse.py')
        proto = repository / 'crates/gz-sim-proto'; proto.mkdir(parents=True)
        shutil.copytree(original / 'crates/gz-sim-proto/schemas', proto / 'schemas')
        for name in ('schema-source.json', 'build.rs'):
            shutil.copyfile(original / 'crates/gz-sim-proto' / name, proto / name)
        for path in repository.rglob('*'):
            path.chmod(0o755 if path.is_dir() else 0o644)
        self.command(['git', 'init', '--quiet'], repository, environment)
        self.command(['git', 'add', '.'], repository, environment)
        return repository

    def command(self, command, cwd, environment, *, passed=True):
        # The real maintained owner reaps each command within the inherited
        # final-pass deadline. No fixture installs a CI flag or mocks Cargo.
        verify = self.verify
        result = verify.profile_process.call(command, cwd=cwd, env=environment,
            capture_output=True, text=True, timeout=30)
        if passed is not None:
            self.assertEqual(result.returncode == 0, passed, result.stdout + result.stderr)
        return result

    def tree(self, repository, environment):
        self.command(['git', 'add', '--all'], repository, environment)
        return self.command(['git', 'write-tree'], repository, environment).stdout.strip()

    def test_actual_two_exports_reuse_absolute_build_inputs_but_execute_fresh_and_rebuild_changes(self):
        self.verify = verify = load_verifier()
        with tempfile.TemporaryDirectory(prefix='gz-stable-staged-native-') as temporary:
            root = Path(temporary); environment = self.environment(root)
            repository = self.checkout(root, environment)
            with patch.dict(os.environ, environment, clear=True), patch.object(verify, 'ROOT', repository):
                with verify.build_cache() as namespace:
                    staged_path = namespace / 'staged-source/repo'
                    target = namespace / 'ordinary'
                    cached = namespace / '.local-source-times.json'

                    def build(label, *, fresh, fail_runtime=False, selected_tree=None):
                        selected = selected_tree or self.tree(repository, os.environ)
                        with verify.staged_workspace(selected) as (candidate, directory, lifecycle):
                            self.assertEqual(candidate, staged_path)
                            self.assertEqual(directory, namespace / 'staged-source')
                            self.assertEqual(lifecycle, dict(child_started=False, child_returned=False, retained=False))
                            lifecycle['child_started'] = True
                            compile_raw = root / ('compile-raw-' + label); compile_raw.mkdir()
                            compile_environment = dict(os.environ, LLVM_PROFILE_FILE=str(compile_raw / '%p-%m.profraw'))
                            result = self.command(['cargo', 'build', '--locked', '--offline', '--message-format=json'],
                                                  candidate, compile_environment, passed=None)
                            lifecycle['child_returned'] = True
                            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                            rows = [json.loads(line) for line in result.stdout.splitlines() if line.startswith('{')]
                            self.assertEqual(rows[-1], dict(reason='build-finished', success=True))
                            artifact, = [row for row in rows if row.get('reason') == 'compiler-artifact' and row.get('executable')]
                            self.assertIs(artifact['fresh'], fresh)
                            executable = Path(artifact['executable'])
                            raw = root / ('raw-' + label); raw.mkdir()
                            witness = root / ('executed-' + label)
                            runtime = dict(os.environ, LLVM_PROFILE_FILE=str(raw / '%p-%m.profraw'),
                                           ACTUAL_INVOCATION=str(witness))
                            if fail_runtime: runtime['INTENTIONAL_FAILURE'] = '1'
                            lifecycle['child_returned'] = False
                            executed = self.command([str(executable)], candidate, runtime, passed=None)
                            lifecycle['child_returned'] = True
                            self.assertEqual(executed.returncode, 101 if fail_runtime else 0,
                                             executed.stdout + executed.stderr)
                            self.assertEqual(witness.read_bytes(), b'executed')
                            self.assertIn(str(candidate) + '|', executed.stdout)
                            self.assertIn(str(candidate / 'crates/gz-sim-proto/schemas/gz/msgs/double.proto'), executed.stdout)
                            profiles = list(raw.glob('*.profraw'))
                            self.assertTrue(profiles)
                            self.assertTrue(all(path.stat().st_size > 0 for path in profiles))
                            verify.validate_snapshot(selected, candidate, outputs=True)
                            lifecycle['retained'] = True
                            identity = (executable.stat().st_ino, hashlib.sha256(executable.read_bytes()).hexdigest())
                        self.assertFalse(directory.exists())
                        self.assertTrue(cached.is_file())
                        return executable, identity, executed.stdout

                    binary, first_identity, first_output = build('cold', fresh=False)
                    counter, = list(target.glob('debug/build/staged-input-fixture-*/out/actual-runs'))
                    generated = counter.with_name('generated.rs')
                    generated_before = (generated.read_bytes(), generated.stat().st_mtime_ns)
                    self.assertEqual(counter.read_text(), 'run\n')
                    # The indexed helper is authoritative even if the working
                    # helper has different unstaged executable Python bytes.
                    selected = self.tree(repository, os.environ)
                    helper = repository / 'scripts/ci_qualification_reuse.py'
                    indexed_helper = helper.read_bytes()
                    helper.write_text('raise AssertionError("unstaged helper was executed")\n')
                    try:
                        _, warm_identity, warm_output = build('warm-fresh-failure', fresh=True,
                                                              fail_runtime=True, selected_tree=selected)
                    finally:
                        helper.write_bytes(indexed_helper)
                    self.assertEqual(first_identity, warm_identity)
                    self.assertEqual(first_output, warm_output)
                    self.assertEqual(counter.read_text(), 'run\n')
                    self.assertEqual((generated.read_bytes(), generated.stat().st_mtime_ns), generated_before)

                    # Equal-sized changed bytes are deliberately backdated into
                    # the old build interval; content admission must refuse.
                    previous = json.loads(cached.read_text())
                    (repository / 'value.txt').write_text('other')
                    selected = self.tree(repository, os.environ)
                    original_export = verify.export_snapshot
                    def backdated_export(tree, candidate):
                        original_export(tree, candidate)
                        stamp = previous['files']['value.txt']['mtime_ns'] + 1
                        os.utime(candidate / 'value.txt', ns=(stamp, stamp))
                    with patch.object(verify, 'export_snapshot', side_effect=backdated_export), \
                            self.assertRaisesRegex(ValueError, 'non-newer cached timestamp'):
                        with verify.staged_workspace(selected):
                            self.fail('backdated changed bytes reached Cargo')
                    self.assertFalse((namespace / 'staged-source').exists())
                    self.assertEqual(json.loads(cached.read_text()), previous)
                    self.assertEqual(counter.read_text(), 'run\n')
                    _, changed_identity, changed_output = build('changed', fresh=False)
                    self.assertNotEqual(changed_identity[1], first_identity[1])
                    self.assertIn('|other|', changed_output)
                    self.assertEqual(counter.read_text(), 'run\nrun\n')

                    added = repository / 'crates/gz-sim-proto/schemas/gz/msgs/extra.proto'
                    added.write_text('syntax = "proto3";\n'); added.chmod(0o644)
                    build('added-schema', fresh=False)
                    added.unlink()
                    build('removed-schema', fresh=False)
                    self.assertEqual(counter.read_text(), 'run\n' * 4)
                    # Missing cached outputs must relink even with identical
                    # source times; cached passing status is never consulted.
                    binary_inode = (binary.stat().st_dev, binary.stat().st_ino)
                    for alias in (target / 'debug/deps').glob('staged_input_fixture-*'):
                        if alias.is_file() and (alias.stat().st_dev, alias.stat().st_ino) == binary_inode:
                            alias.unlink()
                    if binary.exists(): binary.unlink()
                    build('missing-output', fresh=False)
                    self.assertEqual(counter.read_text(), 'run\n' * 4)

    def test_owned_export_refuses_leftovers_and_unreturned_children_and_unadmitted_path_stays_temporary(self):
        self.verify = verify = load_verifier()
        with tempfile.TemporaryDirectory(prefix='gz-stable-staged-admission-') as temporary:
            root = Path(temporary); environment = self.environment(root)
            repository = self.checkout(root, environment)
            with patch.dict(os.environ, environment, clear=True), patch.object(verify, 'ROOT', repository):
                selected = self.tree(repository, environment)
                with verify.staged_workspace(selected) as (candidate, directory, lifecycle):
                    self.assertNotEqual(directory.name, 'staged-source')
                    self.assertIsNone(verify.STAGED_CACHE_ROOT)
                self.assertFalse(directory.exists())
                with verify.build_cache() as namespace:
                    directory = namespace / 'staged-source'; directory.mkdir(mode=0o700)
                    with self.assertRaises(FileExistsError):
                        with verify.staged_workspace(selected): self.fail('leftover was reused')
                    self.assertTrue(directory.is_dir()); directory.rmdir()
                    directory.symlink_to(repository, target_is_directory=True)
                    with self.assertRaises(FileExistsError):
                        with verify.staged_workspace(selected): self.fail('symlink was reused')
                    self.assertTrue(directory.is_symlink()); directory.unlink()
                    original_export = verify.export_snapshot
                    def extra_source(tree, candidate):
                        original_export(tree, candidate)
                        (candidate / 'unexpected.txt').write_text('not in the Git tree')
                    with patch.object(verify, 'export_snapshot', side_effect=extra_source), \
                            self.assertRaisesRegex(ValueError, 'exported paths differ'):
                        with verify.staged_workspace(selected): self.fail('untracked input reached the child')
                    self.assertFalse(directory.exists())
                    self.assertFalse((namespace / '.local-source-times.json').exists())
                    with self.assertRaisesRegex(ValueError, 'unreturned staged child'):
                        with verify.staged_workspace(selected) as (candidate, _, lifecycle):
                            lifecycle['child_started'] = True
                    self.assertTrue(candidate.is_dir())
                    self.assertFalse((namespace / '.local-source-times.json').exists())


if __name__ == '__main__':
    unittest.main()
