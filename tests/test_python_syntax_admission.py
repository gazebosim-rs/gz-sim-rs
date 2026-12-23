# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Early syntax admission uses bounded Source bytes, never imported tests."""
from contextlib import ExitStack
import builtins
import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

VERIFIER = Path(__file__).resolve().parents[1]/'scripts/verify.py'
spec = importlib.util.spec_from_file_location('syntax_admission_verify', VERIFIER)
verify = importlib.util.module_from_spec(spec)
spec.loader.exec_module(verify)


class PythonSyntaxAdmission(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='owned Python syntax ')
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve()
        (self.root/'scripts').mkdir()
        (self.root/'tests').mkdir()
        self.context = ExitStack()
        self.addCleanup(self.context.close)
        self.context.enter_context(patch.object(verify, 'ROOT', self.root))
        self.context.enter_context(patch.object(verify, 'ACTIVE_CI_SHARD', None))
        self.context.enter_context(patch.object(verify, 'STAGED_CACHE_ROOT', None))
        self.context.enter_context(patch.object(verify.profile_process, 'MAX_OWNED_COMMANDS', 4))
        self.context.enter_context(patch.dict(os.environ))
        for key in ('GZ_VERIFY_STAGED_REUSE_PROOF', 'GZ_VERIFY_STAGED_REUSE_SHA256',
                    'GZ_VERIFY_CI_SHARD_INDEX', 'GZ_VERIFY_CI_SHARD_COUNT', 'GZ_CI_RUN_NAME',
                    'GZ_PYTHON_WIRE_INPUTS'):
            os.environ.pop(key, None)
        self.deadline = min(time.monotonic()+120, float(os.environ.get('GZ_VERIFY_DEADLINE', 'inf')))
        os.environ['GZ_VERIFY_DEADLINE'] = str(self.deadline)

    def write(self, relative, raw):
        path = self.root/relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(raw if isinstance(raw, bytes) else raw.encode())
        return path

    def invoke(self, *arguments):
        with patch.object(sys, 'argv', ['verify.py', *arguments]):
            return verify.main()

    def test_nested_bytes_encoding_and_no_execution_or_source_mutation(self):
        sentinel = self.root/'must-not-exist'
        self.write('scripts/nested/side_effect.py',
                   f'from pathlib import Path\nPath({str(sentinel)!r}).write_text("executed")\nraise RuntimeError("imported")\n')
        self.write('tests/test_encoding.py', b'# coding: latin-1\nlabel = "caf\xe9"\n')
        self.write('scripts/__pycache__/ignored.py', 'not Python syntax !')
        self.write('artifacts/ignored.py', 'not Python syntax !')
        self.write('third_party/ignored.py', 'not Python syntax !')
        before = {str(path.relative_to(self.root)):(path.read_bytes(), path.stat().st_mtime_ns)
                  for path in self.root.rglob('*') if path.is_file()}
        verify.admit_python_syntax()
        after = {str(path.relative_to(self.root)):(path.read_bytes(), path.stat().st_mtime_ns)
                 for path in self.root.rglob('*') if path.is_file()}
        self.assertEqual(after, before)
        self.assertFalse(sentinel.exists())
        self.assertFalse(list(self.root.rglob('*.pyc')))
        self.assertFalse((self.root/'tests/__pycache__').exists())

    def test_compile_checks_context_and_bounds_diagnostics_without_source_text(self):
        path = self.write('tests/nested/private_fixture.py', '')
        cases = (b'for group, cycle in (("cli",(1,2,3,0)), ("scene",(3,1,2,0)):\n    pass\n',
                 b'return "PRIVATE_TOKEN"\n', b'break\n', b'value = "PRIVATE_TOKEN\n',
                 b'# coding: unknown-private-encoding\npass\n', b'value = "\x00"\n')
        for raw in cases:
            with self.subTest(raw=raw):
                path.write_bytes(raw)
                with self.assertRaises(ValueError) as caught:
                    verify.admit_python_syntax()
                text = str(caught.exception)
                self.assertIn('tests/nested/private_fixture.py', text)
                self.assertNotIn(str(self.root), text)
                self.assertNotIn('PRIVATE_TOKEN', text)
                self.assertNotIn('unknown-private-encoding', text)
                self.assertLess(len(text), 160)

    def test_symlink_roots_directories_files_and_nonregular_entries_refuse(self):
        outside = self.root/'outside'
        outside.mkdir()
        (outside/'valid.py').write_text('pass\n')
        for relative, target in (('scripts/link', outside), ('tests/link.py', outside/'valid.py'),
                                 ('scripts/__pycache__', outside)):
            path = self.root/relative
            with self.subTest(relative=relative):
                path.symlink_to(target)
                with self.assertRaises((ValueError, OSError)):
                    verify.admit_python_syntax()
                path.unlink()
        fifo = self.root/'tests/blocked.py'
        os.mkfifo(fifo)
        with self.assertRaisesRegex(ValueError, 'not regular'):
            verify.admit_python_syntax()
        fifo.unlink()
        (self.root/'scripts').rmdir()
        (self.root/'scripts').symlink_to(outside, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, 'real directory'):
            verify.admit_python_syntax()
        link = self.root/'root-link'
        link.symlink_to(self.root, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, 'root is not canonical'):
            verify.admit_python_syntax(link)

    def test_missing_scope_and_entry_file_byte_depth_caps_fail_closed(self):
        path = self.write('tests/nested/example.py', 'value = 1\n')
        for name, value in (('PYTHON_SYNTAX_MAX_ENTRIES', 1), ('PYTHON_SYNTAX_MAX_FILES', 0),
                            ('PYTHON_SYNTAX_MAX_FILE_BYTES', 1), ('PYTHON_SYNTAX_MAX_TOTAL_BYTES', 1),
                            ('PYTHON_SYNTAX_MAX_DEPTH', 0)):
            with self.subTest(bound=name), patch.object(verify, name, value), \
                    patch.object(builtins, 'compile', side_effect=AssertionError('inadmissible bytes compiled')):
                with self.assertRaisesRegex(ValueError, 'bounds'):
                    verify.admit_python_syntax()
        path.unlink(); path.parent.rmdir(); (self.root/'tests').rmdir()
        with self.assertRaises(FileNotFoundError):
            verify.admit_python_syntax()

    def test_original_deadline_and_cancellation_are_checked_before_and_after_compile(self):
        self.write('tests/valid.py', 'pass\n')
        with patch.object(builtins, 'compile', side_effect=AssertionError('expired bytes compiled')):
            with self.assertRaises(subprocess.TimeoutExpired):
                verify.admit_python_syntax(env={'GZ_VERIFY_DEADLINE':str(time.monotonic()-1)})
        original_compile = builtins.compile
        env = {'GZ_VERIFY_DEADLINE':str(self.deadline)}
        def expired_after_compile(*args, **kwargs):
            result = original_compile(*args, **kwargs)
            env['GZ_VERIFY_DEADLINE'] = str(time.monotonic()-1)
            return result
        with patch.object(builtins, 'compile', side_effect=expired_after_compile):
            with self.assertRaises(subprocess.TimeoutExpired):
                verify.admit_python_syntax(env=env)
        sentinel = RuntimeError('owned batch cancelled')
        with patch.object(verify.profile_process, 'check_budget', side_effect=sentinel):
            with self.assertRaises(RuntimeError) as caught:
                verify.admit_python_syntax()
        self.assertIs(caught.exception, sentinel)

    def test_file_replacement_during_read_fails_before_compile(self):
        path = self.write('tests/replaced.py', 'pass\n')
        original_fdopen = os.fdopen
        class ChangedReader:
            def __init__(self, stream):
                self.stream = stream
            def __enter__(self):
                self.stream.__enter__()
                return self
            def __exit__(self, *args):
                return self.stream.__exit__(*args)
            def fileno(self):
                return self.stream.fileno()
            def read(self, size):
                data = self.stream.read(size)
                path.unlink(); path.write_text('fail = True\n')
                return data
        with patch.object(verify.os, 'fdopen', side_effect=lambda *a, **k:ChangedReader(original_fdopen(*a, **k))), \
                patch.object(builtins, 'compile', side_effect=AssertionError('replaced bytes compiled')):
            with self.assertRaisesRegex(ValueError, 'file changed'):
                verify.admit_python_syntax()

    def test_r24_missing_parenthesis_prevents_every_expensive_mode(self):
        self.write('tests/test_prepared_cli_execution.py',
                   "for group, cycle in (('cli',(1,2,3,0)), ('primary',(2,3,1,0)), ('scene',(3,1,2,0)):\n    pass\n")
        modes = ((), ('--coverage-only',), ('--renderer-companion',),
                 ('--ci-ordinary-core','--ci-run-name','profiles-ci-1-1'),
                 ('--ci-headless-core','--ci-run-name','profiles-ci-1-1'),
                 ('--ci-renderer-core','--ci-run-name','profiles-ci-1-1'),
                 ('--ci-aggregate-core','--ci-run-name','profiles-ci-1-1','--ci-inputs','inputs'),
                 ('--ci-aggregate-renderer','--ci-run-name','profiles-ci-1-1','--ci-inputs','inputs'))
        with ExitStack() as stack:
            work = [stack.enter_context(patch.object(owner, name)) for owner, name in (
                (verify, 'run'), (verify, 'coverage'), (verify, 'aggregate_ci_profiles'),
                (verify, 'ensure_runtime_inputs'), (verify.profile_process, 'run_many'),
                (verify.local_release_scope, 'check_upstream_port_history'))]
            for mode in modes:
                os.environ.pop('GZ_CI_RUN_NAME', None)
                with self.subTest(mode=mode), self.assertRaisesRegex(ValueError, 'owned Python syntax invalid'):
                    self.invoke(*mode)
            for operation in work:
                operation.assert_not_called()

    def test_valid_admission_preserves_existing_full_verification_sequence(self):
        self.write('tests/valid.py', 'raise RuntimeError("must not be imported by admission")\n')
        events = []
        original = verify.admit_python_syntax
        def admit():
            original(); events.append('syntax')
        def command(argv, **kwargs):
            events.append(tuple(argv))
        def coverage(*args, **kwargs):
            events.append('coverage')
            kwargs['before_headless']()
        with patch.object(verify,'admit_python_syntax',side_effect=admit), \
                patch.object(verify.local_release_scope,'check_upstream_port_history'), \
                patch.object(verify,'run',side_effect=command), \
                patch.object(verify,'coverage',side_effect=coverage), \
                patch.object(verify.profile_process,'run_many',side_effect=lambda jobs, **kwargs:[job() for job in jobs]):
            self.invoke()
        self.assertEqual(events[:2], ['syntax', ('cargo','fetch','--locked')])
        self.assertEqual(events.count('syntax'), 1)
        self.assertIn((sys.executable,'-m','unittest','discover','-s','tests','-p','test_*.py'), events)
        self.assertEqual(sum(isinstance(event,tuple) and event[:2]==('cargo','clippy') for event in events), 2)
        self.assertIn((sys.executable,'scripts/qualify-rapier-runtime.py'), events)
        self.assertIn((sys.executable,'scripts/qualify-python-wire-client.py'), events)
        self.assertIn('coverage', events)

    def test_invalid_context_refuses_before_syntax_and_work(self):
        with patch.object(verify,'admit_python_syntax') as admit, patch.object(verify,'run') as work:
            with self.assertRaises(SystemExit):
                self.invoke('--ci-shard-index','1')
        admit.assert_not_called(); work.assert_not_called()

    def test_staged_parent_exports_before_checking_exact_index_not_working_bytes(self):
        def git(*args, **kwargs):
            return subprocess.run(['git', *args], cwd=self.root, check=True, capture_output=True,
                                  text=True, timeout=10, **kwargs)
        git('init','-q')
        source = self.write('tests/staged.py', 'pass\n')
        self.write('scripts/verify.py', '# exported verifier fixture\n')
        git('add','.')
        def run(command, **kwargs):
            self.assertEqual(command[0], 'git')
            return subprocess.run(command, cwd=self.root, check=True, timeout=10, **kwargs)
        valid_reached = RuntimeError('valid staged syntax reached unchanged work')
        observed = []
        def child(command, *, cwd, **kwargs):
            observed.append((cwd/'tests/staged.py').read_bytes())
            self.assertFalse((cwd/'.git').exists())
            with patch.object(verify,'ROOT',cwd), patch.object(sys,'argv',command[1:]), \
                    patch.object(verify,'ensure_runtime_inputs',side_effect=valid_reached):
                verify.main()
        with patch.object(verify,'run',side_effect=run), \
                patch.object(verify.local_release_scope,'check_upstream_port_history'), \
                patch.object(verify,'changed_sources',return_value={}), \
                patch.object(verify,'retain_staged_evidence'), \
                patch.object(verify.profile_process,'call',side_effect=child):
            source.write_text('for value in (:\n')
            with self.assertRaises(RuntimeError) as caught:
                self.invoke('--staged')
            self.assertIs(caught.exception, valid_reached)
            self.assertEqual(observed, [b'pass\n'])
            git('add','tests/staged.py')
            source.write_text('pass\n')
            with self.assertRaisesRegex(ValueError, 'owned Python syntax invalid'):
                self.invoke('--staged')
            self.assertEqual(observed[-1], b'for value in (:\n')

