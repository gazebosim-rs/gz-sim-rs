# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Real Git/export/Python controls for the explicitly admitted staged fast path."""
import ast
from contextlib import ExitStack
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest
from unittest.mock import patch

VERIFIER = Path(__file__).resolve().parents[1]/'scripts/verify.py'
HELPERS = {'staged_reuse_read', 'staged_reuse_tree', 'staged_reuse_policy',
           'validate_staged_reuse', 'retain_staged_reuse', 'staged_reuse'}


class StagedReuse(unittest.TestCase):
    def setUp(self):
        spec = importlib.util.spec_from_file_location('reuse_fixture_verify', VERIFIER)
        self.verify = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.verify)
        self.temporary = tempfile.TemporaryDirectory(prefix='gz-staged-reuse-')
        self.addCleanup(self.temporary.cleanup)
        base = Path(self.temporary.name)
        self.root, self.originals = base/'repo', base/'originals'
        self.root.mkdir(); self.originals.mkdir()
        self.git('init', '-q'); self.git('config', 'user.name', 'Fixture')
        self.git('config', 'user.email', 'fixture@example.invalid')
        self.write('README.md', 'Seed\n'); self.git('add', '.'); self.git('commit', '-qm', 'seed')
        seed = self.git('rev-parse', 'HEAD').strip()
        current = VERIFIER.read_text()
        old = ast.parse(current)
        nodes = []
        for node in old.body:
            if isinstance(node, ast.FunctionDef) and node.name in HELPERS:
                continue
            if isinstance(node, ast.Import) and len(node.names) == 1 and node.names[0].name == 'ast':
                continue
            if isinstance(node, ast.FunctionDef) and node.name == 'staged':
                node.body = node.body[1:]
            nodes.append(node)
        self.write('scripts/verify.py', ast.unparse(ast.Module(body=nodes, type_ignores=[]))+'\n')
        self.write('Cargo.lock', '# retained lock\n')
        self.write('crates/product/src/lib.rs', 'pub fn retained() {}\n')
        self.write('docs/TESTING.md', 'Prior qualification\n')
        self.write('.github/workflows/ci.yml', 'name: prior\n')
        for name in ('test_ci_ubuntu_sources.py', 'test_verification_workflow.py'):
            self.write('tests/'+name, self.python_test(name))
        self.git('add', '.'); self.git('commit', '-qm', 'qualified baseline')
        self.parent = self.git('rev-parse', 'HEAD').strip()
        self.before = self.git('rev-parse', 'HEAD^{tree}').strip()
        self.packet = self.originals/'artifacts/staged'/self.before
        self.packet.mkdir(parents=True)
        retained = self.packet/'original.profraw'; retained.write_bytes(b'original RAW; not executed or merged')
        normal = dict(passed=True, actual_exit_code=0, invocation_returned=True,
                      child_reaped=True, faults=[], commit=self.parent, tree=self.before)
        self.artifacts = {}
        self.card('normal', normal)
        self.card('stage', dict(tree=self.before, checks_state='passed', evidence_state='complete',
            missing_artifacts=[], artifacts_sha256={'original.profraw': self.sha(retained.read_bytes())}),
            self.packet/'stage-result.json')
        command = dict(invocation_returned=True, reaped=True, actual_exit_code=0)
        self.card('local_data', dict(state='NEXT_MAJOR_INTEGRATED_PRODUCTION_RETAINED_AUDIT_CLEAR',
            commit=self.parent, tree=self.before, parent=seed, packet=str(self.packet), errors=[], signal=None,
            post_RAW_Source_index_evidence_target_resource_closure=True,
            Source_state=dict(tree=self.before), RAW_comparisons=[dict(byte_exact=True) for _ in range(4)],
            commands=[command for _ in range(32)], normal=dict(result=self.artifacts['normal'],
                parent=seed, commit=self.parent, tree=self.before)))
        self.card('package_spec', dict(repositories={'gz-sim-rs': self.parent}))
        self.card('manifest', dict(repositories={'gz-sim-rs': self.parent}))
        self.card('package_data', dict(state='CURRENT_PACKAGE_COMPONENT_DATA_CLEAR',
            commit=self.parent, tree=self.before,
            actual_component_exits={k: 0 for k in ('package','assembly','safe_extract','relocated_manifest')},
            spec=self.artifacts['package_spec'], manifest=self.artifacts['manifest']))
        self.card('application_result', dict(commit=self.parent, actual_exit=0, invocation_returned=True,
            child_reaped=True, caller_guards_passed=True, faults=[]))
        self.card('application_data', dict(state='CURRENT_APPLICATION_COMPONENT_DATA_CLEAR',
            commit=self.parent, tree=self.before, actual_exit=0, returned_reaped=True,
            caller_guards_passed=True, faults=[], cards={self.artifacts['application_result']['path']:
                self.artifacts['application_result']}))
        self.write('scripts/verify.py', current)
        self.write('.github/workflows/ci.yml', 'name: bounded-current\n')
        self.write('tests/test_staged_reuse.py', self.python_test('test_staged_reuse.py'))
        self.git('add', '.')
        self.proof = base/'admission.json'
        deadline = min(time.monotonic()+180, float(os.environ.get('GZ_VERIFY_DEADLINE', 'inf')))
        self.context = ExitStack(); self.addCleanup(self.context.close)
        self.context.enter_context(patch.object(self.verify, 'ROOT', self.root))
        self.context.enter_context(patch.object(self.verify, '__file__', str(self.root/'scripts/verify.py')))
        self.context.enter_context(patch.dict(os.environ, {'GZ_VERIFY_DEADLINE': str(deadline)}, clear=True))
        self.refresh()

    @staticmethod
    def sha(body):
        return hashlib.sha256(body).hexdigest()

    def git(self, *args):
        return subprocess.check_output(['git', '-c', 'core.hooksPath=/dev/null', *args],
            cwd=self.root, text=True, stderr=subprocess.PIPE, timeout=10)

    def write(self, name, body):
        p = self.root/name; p.parent.mkdir(parents=True, exist_ok=True); p.write_text(body)

    @staticmethod
    def python_test(name, fail=False):
        return ('import unittest\nprint('+repr('ACTUAL_FRESH_'+name)+')\n'
                'class Current(unittest.TestCase):\n    def test_current(self):\n'
                '        self.assertTrue('+repr(not fail)+')\n')

    def card(self, label, value, path=None):
        p = path or self.originals/(label+'.json')
        p.write_text(json.dumps(value)+'\n')
        self.artifacts[label] = dict(path=str(p), sha256=self.sha(p.read_bytes()),
            bytes=p.stat().st_size, mode=p.stat().st_mode & 0o777)

    def refresh(self):
        self.tree = self.git('write-tree').strip()
        before, after = self.verify.staged_reuse_tree(self.before), self.verify.staged_reuse_tree(self.tree)
        self.value = dict(schema_version=1, candidate_tree=self.tree, baseline_commit=self.parent,
            baseline_tree=self.before, baseline_root=str(self.originals), baseline_stage=str(self.packet),
            changes={p: dict(before=before.get(p), after=after.get(p)) for p in before.keys() | after.keys()
                     if before.get(p) != after.get(p)}, artifacts=self.artifacts)
        self.sign()

    def sign(self):
        self.proof.write_text(json.dumps(self.value)+'\n')
        self.digest = self.sha(self.proof.read_bytes())
        os.environ.update(GZ_VERIFY_STAGED_REUSE_PROOF=str(self.proof),
                          GZ_VERIFY_STAGED_REUSE_SHA256=self.digest)

    def validate(self):
        return self.verify.validate_staged_reuse(self.proof, self.digest, self.tree)

    def test_actual_export_executes_fresh_python_and_retains_only_explicit_references(self):
        original = (self.packet/'original.profraw').read_bytes()
        self.verify.staged()
        output = next((self.root/'artifacts/staged').iterdir())
        stage = json.loads((output/'stage-result.json').read_text())
        receipt = json.loads((output/'staged-reuse.json').read_text())
        self.assertEqual(stage['checks_state'], 'passed')
        self.assertEqual(stage['qualification_mode'], 'authenticated-check-reuse')
        self.assertEqual(receipt['baseline']['commit'], self.parent)
        self.assertEqual(len(receipt['fresh_commands']), 4)
        self.assertTrue(all(c['actual_exit_code'] == 0 and c['invocation_returned'] and c['child_reaped']
                            for c in receipt['fresh_commands']))
        for command in receipt['fresh_commands']:
            for channel in ('stdout', 'stderr'):
                body = (output/command[channel]).read_bytes()
                self.assertEqual(self.sha(body), command[channel+'_sha256'])
        self.assertIn(b'ACTUAL_FRESH_test_ci_ubuntu_sources.py',
                      (output/'staged-reuse/python-apt.stdout').read_bytes())
        self.assertEqual((self.packet/'original.profraw').read_bytes(), original)
        self.assertFalse(list(output.rglob('*.profraw')))
        self.assertFalse((output/'profile-index.json').exists())
        self.assertTrue(receipt['source_equivalence']['verifier_ast_unchanged'])

    def test_independent_fresh_failures_are_all_collected_without_rust_or_false_pass(self):
        self.write('tests/test_ci_ubuntu_sources.py', self.python_test('test_ci_ubuntu_sources.py', True))
        self.git('add', '.'); self.refresh()
        with self.assertRaisesRegex(ValueError, 'fresh staged reuse checks failed'):
            self.verify.staged()
        output = next((self.root/'artifacts/staged').iterdir())
        receipt = json.loads((output/'staged-reuse.json').read_text())
        self.assertEqual(receipt['state'], 'checks_failed')
        self.assertEqual([c['actual_exit_code'] for c in receipt['fresh_commands']], [1, 0, 0, 0])
        self.assertEqual(json.loads((output/'stage-result.json').read_text())['evidence_state'], 'partial')

    def test_product_lock_mode_and_existing_gate_changes_refuse_before_export(self):
        for name, body, chmod in [('crates/product/src/lib.rs', 'pub fn altered() {}\n', None),
                ('Cargo.lock', '# changed\n', None), ('README.md', 'Seed\n', 0o755),
                ('scripts/verify.py', VERIFIER.read_text().replace('TEST_CODEGEN_UNITS = 16',
                                                               'TEST_CODEGEN_UNITS = 8'), None)]:
            with self.subTest(name=name):
                p = self.root/name; original, mode = p.read_bytes(), p.stat().st_mode & 0o777
                p.write_text(body)
                if chmod: p.chmod(chmod)
                self.git('add', '.'); self.refresh()
                with patch.object(self.verify, 'staged_workspace') as export:
                    with self.assertRaises(ValueError): self.verify.staged()
                    export.assert_not_called()
                p.write_bytes(original); p.chmod(mode); self.git('add', '.'); self.refresh()

    def test_wrong_parent_tree_digest_old_data_and_missing_evidence_fail_closed(self):
        for change in ('parent', 'tree', 'digest', 'foreign_packet', 'failed_normal',
                       'boolean_exit', 'partial_stage', 'bad_DATA_command', 'late_stop', 'missing_RAW'):
            with self.subTest(change=change):
                self.refresh(); backups = {p: p.read_bytes() for p in map(lambda c: Path(c['path']), self.artifacts.values())}
                if change == 'parent': self.value['baseline_commit'] = '0'*40
                elif change == 'tree': self.value['candidate_tree'] = '0'*40
                elif change == 'digest': self.digest = '0'*64
                elif change == 'late_stop': Path(self.artifacts['local_data']['path']).with_suffix('.stopped.json').touch()
                elif change == 'missing_RAW': (self.packet/'original.profraw').unlink()
                else:
                    label = {'foreign_packet':'local_data', 'failed_normal':'normal', 'boolean_exit':'normal',
                             'partial_stage':'stage', 'bad_DATA_command':'local_data'}[change]
                    value = json.loads(Path(self.artifacts[label]['path']).read_text())
                    if change == 'foreign_packet': value['packet'] = str(self.originals/'foreign')
                    elif change == 'failed_normal': value['passed'] = False
                    elif change == 'boolean_exit': value['actual_exit_code'] = False
                    elif change == 'partial_stage': value['evidence_state'] = 'partial'
                    else: value['commands'][0]['actual_exit_code'] = 1
                    self.card(label, value, Path(self.artifacts[label]['path']))
                if change != 'digest': self.sign()
                with self.assertRaises((ValueError, FileNotFoundError)): self.validate()
                for p, body in backups.items(): p.write_bytes(body)
                Path(self.artifacts['local_data']['path']).with_suffix('.stopped.json').unlink(missing_ok=True)
                (self.packet/'original.profraw').write_bytes(b'original RAW; not executed or merged')
                for label, card in list(self.artifacts.items()):
                    p = Path(card['path']); self.card(label, json.loads(p.read_text()), p)

    def test_expired_admission_and_half_selected_environment_cannot_fall_back(self):
        with patch.dict(os.environ, {'GZ_VERIFY_DEADLINE': str(time.monotonic()-1)}):
            with self.assertRaises(Exception): self.validate()
        os.environ.pop('GZ_VERIFY_STAGED_REUSE_SHA256')
        with patch.object(self.verify, 'staged_workspace') as export:
            with self.assertRaisesRegex(ValueError, 'both explicit Root proof inputs'): self.verify.staged()
            export.assert_not_called()

    def test_unstaged_verifier_tamper_and_malformed_self_ast_are_refused(self):
        p = self.root/'scripts/verify.py'; original = p.read_text()
        p.write_text(original+'\nraise RuntimeError("unstaged")\n')
        with self.assertRaisesRegex(ValueError, 'executing verifier differs'): self.validate()
        p.write_text(original)
        old = self.git('show', self.parent+':scripts/verify.py')
        with self.assertRaisesRegex(ValueError, 'existing verification gates changed'):
            self.verify.staged_reuse_policy(old, original+'\nALTERED_GATE = True\n')
