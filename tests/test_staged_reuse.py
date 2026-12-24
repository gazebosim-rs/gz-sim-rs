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
           'staged_reuse_data', 'staged_reuse_package', 'staged_reuse_source_baseline',
           'validate_staged_reuse', 'retain_staged_reuse', 'staged_reuse'}


# Keep the admitted serial kernels as historical fixture data. Production policy
# pins are deliberately unchanged: the new parallel kernels require fresh checks.
HISTORICAL_SERIAL_KERNELS = r'''
@contextmanager
def ci_object_directory(prefix):
    directory=Path(tempfile.mkdtemp(prefix=prefix)).resolve();owner=ci_file_identity(directory.lstat());failure=None
    try:
        yield directory
    except BaseException as error:
        failure=error;raise
    finally:
        try:
            if ci_file_identity(directory.lstat())[:6]!=owner[:6]or directory.is_symlink():
                raise ValueError("CI object workspace identity changed; cleanup refused")
            if failure is not None and getattr(failure,"preserve_profile_workspace",None)==directory:
                raise ValueError("CI binary consumer still owns workspace; cleanup refused")
            paths=list(directory.iterdir())
            if len(paths)>SHARD_OBJECT_LIMIT+8:raise ValueError("CI object workspace member bound exceeded")
            for path in paths:
                info=path.lstat()
                if (path.is_symlink()or not stat.S_ISREG(info.st_mode)or info.st_uid!=os.getuid()or info.st_nlink!=1
                        or re.fullmatch(r'(object-[0-9]{4}\.elf|members\.txt|objects\.tar|object-expand\.(stdout|stderr))',path.name)is None):
                    raise ValueError("CI object workspace member changed; cleanup refused")
            for path in paths:path.unlink()
            directory.rmdir()
        except BaseException as error:
            if failure is None:raise
            failure.add_note("CI object cleanup refused: "+repr(error))

@contextmanager
def ci_selected_object_mapping(directories, payloads, owners, selected_objects):
    from contextlib import ExitStack
    with ExitStack() as stack:
        mappings = {}
        with ci_stage_timing("selected_object_decode", selected_owners=len(set(owners.values()) | {0})):
            for shard in sorted(set(owners.values()) | {0}):
                temporary = stack.enter_context(ci_object_directory("gz-ci-export-"))
                mappings[shard] = ci_unpack_objects(directories[shard], payloads[shard], temporary)
        mapping = dict(mappings[0])
        for row in selected_objects:
            mapping[row["path"]] = mappings[owners[row["path"]]][row["original_path"]]
        yield mapping
'''


def historical_verifier_source():
    current = VERIFIER.read_text()
    lines = current.splitlines(keepends=True)
    replacements = {node.name: node for node in ast.parse(HISTORICAL_SERIAL_KERNELS).body}
    for node in reversed(ast.parse(current).body):
        if isinstance(node, ast.FunctionDef) and node.name in replacements:
            first = min([node.lineno] + [item.lineno for item in node.decorator_list])
            lines[first-1:node.end_lineno] = [ast.unparse(replacements[node.name]) + '\n']
    return ''.join(lines)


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
        current = historical_verifier_source()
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
        for name in ('test_ci_ubuntu_sources.py', 'test_verification_workflow.py',
                     'test_ci_qualification_reuse.py', 'test_ci_profile_shards.py', 'test_prepared_cli_execution.py'):
            self.write('tests/'+name, self.python_test(name))
        self.write('scripts/ci_qualification_reuse.py', '# unchanged cache fixture\n')
        self.write('tests/test_rapier_runtime_retention.py', '# original fixture\n')
        self.write('crates/gz-sim-scene/tests/gpu_automatic.rs', '// original fixture\n')
        self.git('add', '.'); self.git('commit', '-qm', 'package baseline')
        self.package_commit = self.git('rev-parse', 'HEAD').strip()
        self.package_tree = self.git('rev-parse', 'HEAD^{tree}').strip()
        seed = self.package_commit
        self.write('tests/test_rapier_runtime_retention.py', '# qualified fixture correction\n')
        self.write('crates/gz-sim-scene/tests/gpu_automatic.rs', '// qualified fixture correction\n')
        self.write('.github/workflows/ci.yml', 'name: qualified baseline\n')
        self.write('tests/test_verification_workflow.py', self.python_test('test_verification_workflow.py')+'# qualified correction\n')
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
            Source_state=dict(tree=self.before), RAW_comparisons=[dict(group=group, byte_exact=True) for group in
                ('headless','renderer','rapier-runtime','rgb-camera')],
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

    def enable_source_only(self):
        self.artifacts = {label: self.artifacts[label] for label in ('normal', 'stage', 'local_data')}
        self.refresh()
        self.source_pins = dict(commit=self.parent, tree=self.before, stage=self.packet.name,
            sha256={label: card['sha256'] for label, card in self.artifacts.items()})
        # Real Git/packet/fresh-check tests use synthetic commits; production pins
        # are tested separately and cannot select this fixture in the product.
        self.context.enter_context(patch.object(self.verify, 'staged_reuse_source_baseline',
                                               return_value=self.source_pins))

    def test_source_only_is_pinned_and_cannot_drop_package_cards_from_other_baselines(self):
        pinned = self.verify.staged_reuse_source_baseline()
        self.assertEqual(pinned['commit'], '9dd3e4cc83db3622e46433ba860d02bb6b7e05de')
        self.assertEqual(pinned['tree'], '89a1404d19a50968134ec1253755d1107e1e7457')
        self.assertEqual(set(pinned['sha256']), {'normal', 'stage', 'local_data'})
        self.artifacts = {label: self.artifacts[label] for label in pinned['sha256']}
        self.refresh()
        with self.assertRaisesRegex(ValueError, 'exact audited baseline'):
            self.validate()

    def test_source_only_executes_fresh_checks_without_package_or_application_claim(self):
        self.enable_source_only()
        self.test_actual_export_executes_fresh_python_and_retains_only_explicit_references()
        output = next((self.root/'artifacts/staged').iterdir())
        receipt = json.loads((output/'staged-reuse.json').read_text())
        self.assertEqual(receipt['qualification_scope'], 'source-only')
        self.assertFalse(receipt['package_or_application_reused'])
        self.assertEqual(set(receipt['baseline']['artifact_cards']), {'normal', 'stage', 'local_data'})

    def test_source_only_pin_and_card_domain_changes_refuse_before_export(self):
        self.enable_source_only()
        for field in ('commit', 'tree', 'stage', 'normal', 'stage_digest', 'local_data', 'extra_card'):
            with self.subTest(field=field):
                saved = json.loads(json.dumps(self.source_pins))
                if field in ('commit', 'tree', 'stage'):
                    self.source_pins[field] = '0'*40
                elif field == 'extra_card':
                    self.artifacts['package_data'] = dict(self.artifacts['normal'])
                    self.refresh()
                else:
                    key = 'stage' if field == 'stage_digest' else field
                    self.source_pins['sha256'][key] = '0'*64
                with patch.object(self.verify, 'staged_workspace') as export:
                    with self.assertRaises(ValueError): self.verify.staged()
                    export.assert_not_called()
                self.source_pins.clear(); self.source_pins.update(saved)
                self.artifacts.pop('package_data', None); self.refresh()

    def test_source_only_preserves_product_and_existing_gate_closure(self):
        self.enable_source_only()
        self.test_product_lock_mode_and_existing_gate_changes_refuse_before_export()

    def test_source_only_fresh_failures_remain_failed(self):
        self.enable_source_only()
        self.test_independent_fresh_failures_are_all_collected_without_rust_or_false_pass()

    def test_source_only_still_requires_original_raw_and_no_late_stop(self):
        self.enable_source_only()
        marker = Path(self.artifacts['local_data']['path']).with_suffix('.stopped.json')
        marker.touch()
        with self.assertRaisesRegex(ValueError, 'late stop marker'): self.validate()
        marker.unlink()
        (self.packet/'original.profraw').unlink()
        with self.assertRaisesRegex(ValueError, 'no longer available'): self.validate()

    def enable_main_coverage(self):
        local = json.loads(Path(self.artifacts['local_data']['path']).read_text())
        commands = [dict(c, command=['original-audit', str(i)]) for i, c in enumerate(local['commands'])]
        profiles = {}
        for name, index in [('headless', 10), ('renderer', 15)]:
            directory = self.packet/name; directory.mkdir()
            select = self.originals/(name+'-main-selection.json')
            report = self.originals/(name+'-main-report.json')
            selection = dict(profile=name, files=['crates/product/src/lib.rs'], changed={})
            production = dict(workspace=dict(regions=[2, 2], lines=[2, 2], changed_lines=[0, 0]),
                              crates={'product': dict(regions=[2, 2], lines=[2, 2], changed_lines=[0, 0])})
            report_body = dict(profile=name, workspace={'production': production['workspace']},
                               crates={'product': {'production': production['crates']['product']}})
            select.write_text(json.dumps(selection)); report.write_text(json.dumps(report_body))
            card = lambda p: dict(path=str(p), sha256=self.sha(p.read_bytes()), bytes=p.stat().st_size,
                                  mode=p.stat().st_mode & 0o777)
            profiles[name] = dict(state='passed', profile=name, selection=card(select),
                                  production_report=card(report), production=production)
            commands[index]['command'] = ['/retained/auditor', '--check', '--current', str(self.originals),
                name, str(directory/'proto.json'), str(directory/'coverage.json'),
                str(directory/'coverage.lcov'), str(directory/'original-selection.json')]
        base = self.package_commit
        extra = [dict(invocation_returned=True, reaped=True, actual_exit_code=0,
                      command=['git','--no-optional-locks','-c','core.fsmonitor=false',
                               'merge-base','--is-ancestor',base,self.parent]),
                 dict(invocation_returned=True, reaped=True, actual_exit_code=0,
                      command=['git','--no-optional-locks','-c','core.fsmonitor=false',
                               'diff','--no-ext-diff','--no-renames','--unified=0',base,self.parent,'--','*.rs'])]
        rebuilt = []
        for index, command in enumerate(commands):
            rebuilt.append(command)
            if index == 10: rebuilt.extend(extra)
            if index in (10, 15):
                name = 'headless' if index == 10 else 'renderer'
                row = profiles[name]
                rebuilt.append(dict(invocation_returned=True, reaped=True, actual_exit_code=0,
                    command=command['command'][:-1]+[row['selection']['path']], stdout=row['production_report']))
        local.update(commands=rebuilt, accepted_Main_baseline_coverage=dict(base=base,
            current_commit=self.parent, current_tree=self.before, profiles=profiles))
        self.card('local_data', local, Path(self.artifacts['local_data']['path']))
        self.refresh()

    def enable_retained_package(self):
        origin = Path(self.temporary.name)/'package-originals'; origin.mkdir()
        def original(name, value):
            path = origin/(name+'.json'); path.write_text(json.dumps(value)+'\n')
            return dict(path=str(path), sha256=self.sha(path.read_bytes()), bytes=path.stat().st_size,
                        mode=path.stat().st_mode & 0o777)
        spec = original('spec', dict(repositories={'gz-sim-rs': self.package_commit}))
        roles = {}; files = {}; binary_roles = {}
        for role in ('simulator','drive_command','joint_command','camera_worker','control'):
            installed = 'bin/'+role; elf = dict(path=str(origin/role),sha256=self.sha(role.encode()),bytes=4,mode=0o755)
            roles[role] = dict(installed_path=installed,ELF=elf)
            files[installed] = {k:elf[k] for k in ('sha256','bytes','mode')}
            binary_roles[role] = dict(path=installed)
        manifest = original('manifest', dict(repositories={'gz-sim-rs': self.package_commit},
            files=files,binary_roles=binary_roles))
        exits = {k:0 for k in ('package','assembly','safe_extract','relocated_manifest')}
        old = original('package',dict(state='CURRENT_PACKAGE_COMPONENT_DATA_CLEAR',
            commit=self.package_commit,tree=self.package_tree,actual_component_exits=exits,
            spec=spec,manifest=manifest,five_ELF_roles=roles,prefixes=[dict(files=5,manifest=manifest)]))
        failed = original('failed',dict(state='FAILED',tentative_unqualified_commit=self.package_commit,
            source_tree=self.package_tree,**{k:dict(actual_exit=0)for k in exits}))
        approved = {name:self.sha(self.git('show',self.parent+':'+name).encode())for name in
            ('crates/gz-sim-scene/tests/gpu_automatic.rs','tests/test_rapier_runtime_retention.py',
             '.github/workflows/ci.yml','tests/test_verification_workflow.py')}
        chain = dict(package_DATA=old,original_failed_window=failed,spec=spec,manifest=manifest)
        auth = dict(state='RETAINED_PACKAGE_COMPONENT_AUTHENTICATED',current_candidate_commit=self.parent,
            current_source_tree=self.before,package_commit=self.package_commit,package_tree=self.package_tree,
            package_root=str(origin),current_package_build_executed=False,original_normal_stays_failed=True,
            changed_paths=sorted(approved),reviewed_nonproduct_sha256=approved,**chain)
        package = dict(state='CURRENT_RETAINED_PACKAGE_COMPONENT_DATA_CLEAR',current_candidate_commit=self.parent,
            current_tree=self.before,package_root=str(origin),package_commit=self.package_commit,
            package_tree=self.package_tree,original_failed_normal_remains_failed=True,
            full_Git_blob_mode_equivalence=True,retained_cards=chain,package_authentication=auth,
            exact_nonproduct_changes=approved,retained_ELF_roles=roles,retained_payload_files=5)
        self.artifacts.update(package_spec=spec,manifest=manifest)
        self.card('package_data',package)
        app = json.loads(Path(self.artifacts['application_data']['path']).read_text())
        app.update(package_commit=self.package_commit,package_component=self.artifacts['package_data'])
        self.card('application_data',app,Path(self.artifacts['application_data']['path']))
        result = json.loads(Path(self.artifacts['application_result']['path']).read_text())
        result['package_commit']=self.package_commit
        self.card('application_result',result,Path(self.artifacts['application_result']['path']))
        app['cards']={self.artifacts['application_result']['path']:self.artifacts['application_result']}
        self.card('application_data',app,Path(self.artifacts['application_data']['path']))
        self.refresh()

    def test_current_36_command_main_coverage_extension_has_exact_native_joins(self):
        self.enable_main_coverage()
        self.validate()
        path = Path(self.artifacts['local_data']['path']); original = json.loads(path.read_text())
        for change in ('missing', 'command', 'report', 'profile', 'group'):
            with self.subTest(change=change):
                value = json.loads(json.dumps(original))
                if change=='missing': value['commands'].pop(13)
                elif change=='command': value['commands'][12]['command'][-1]='*.py'
                elif change=='report': value['commands'][13]['stdout']['sha256']='0'*64
                elif change=='profile': value['accepted_Main_baseline_coverage']['profiles']['renderer']['state']='failed'
                else: value['RAW_comparisons'][3]['group']='headless'
                self.card('local_data',value,path); self.refresh()
                with self.assertRaises(ValueError): self.validate()
        self.card('local_data',original,path); self.refresh()

    def test_retained_package_chain_keeps_original_identity_and_rejects_forged_links(self):
        self.enable_main_coverage(); self.enable_retained_package(); admission=self.validate()
        self.assertEqual(admission['original_results']['package_spec']['repositories']['gz-sim-rs'],self.package_commit)
        local_path=Path(self.artifacts['local_data']['path']);local=json.loads(local_path.read_text())
        downgraded=json.loads(json.dumps(local));downgraded.pop('accepted_Main_baseline_coverage')
        downgraded['commands']=[row for index,row in enumerate(downgraded['commands'])if index not in(11,12,13,19)]
        self.card('local_data',downgraded,local_path);self.refresh()
        with self.assertRaises(ValueError):self.validate()
        self.card('local_data',local,local_path);self.refresh()
        path=Path(self.artifacts['package_data']['path']);original=json.loads(path.read_text())
        for change in ('old_normal','component','source','manifest','ELF'):
            with self.subTest(change=change):
                value=json.loads(json.dumps(original))
                if change=='old_normal':value['original_failed_normal_remains_failed']=False
                elif change=='component':value['package_authentication']['current_candidate_commit']='0'*40
                elif change=='source':value['exact_nonproduct_changes']['tests/test_rapier_runtime_retention.py']='0'*64
                elif change=='manifest':value['retained_cards']['manifest']['sha256']='0'*64
                else:value['retained_ELF_roles']['control']['ELF']['mode']=0o644
                self.card('package_data',value,path)
                app=json.loads(Path(self.artifacts['application_data']['path']).read_text());app['package_component']=self.artifacts['package_data']
                self.card('application_data',app,Path(self.artifacts['application_data']['path']));self.refresh()
                with self.assertRaises(ValueError):self.validate()
        self.card('package_data',original,path);self.refresh()

    def test_existing_reuse_baseline_and_recovery_ast_do_not_exempt_old_gates(self):
        current=historical_verifier_source(); baseline=ast.parse(current)
        for node in baseline.body:
            if isinstance(node,ast.FunctionDef)and node.name in HELPERS:
                node.body=ast.parse("raise ValueError('previous admission implementation')").body
        old=ast.unparse(baseline)
        self.verify.staged_reuse_policy(old,current)
        for before,after in [('TEST_CODEGEN_UNITS = 16','TEST_CODEGEN_UNITS = 8'),
                ('index.get("rustc")!=compiler','index.get("rustc")!=None'),
                ('expected_verifier_sha or hashlib.sha256','True or hashlib.sha256')]:
            with self.subTest(before=before):
                self.assertIn(before,current)
                with self.assertRaises(ValueError):self.verify.staged_reuse_policy(old,current.replace(before,after,1))
        # These invoke the AST policy directly: an enclosing verifier file hash
        # cannot exempt altered timing helpers or the gates inside their spans.
        for defect in ('helper_semantics', 'roster_semantics', 'wrapped_gate', 'missing_helper', 'missing_roster',
                       'duplicate_helper', 'duplicate_roster', 'duplicate_kernel',
                       'missing_wrapper', 'unknown_wrapper'):
            with self.subTest(timing_defect=defect):
                candidate = ast.parse(current)
                helper = next(node for node in candidate.body if isinstance(node, ast.FunctionDef)
                              and node.name == 'ci_stage_timing')
                roster = next(node for node in candidate.body if isinstance(node, ast.Assign)
                              and any(isinstance(target, ast.Name) and target.id == 'CI_TIMING_STAGES'
                                      for target in node.targets))
                kernel = next(node for node in candidate.body if isinstance(node, ast.FunctionDef)
                              and node.name == 'finish_profile_coverage')
                wrapper = next(node for node in kernel.body if isinstance(node, ast.With)
                               and isinstance(node.items[0].context_expr, ast.Call)
                               and isinstance(node.items[0].context_expr.func, ast.Name)
                               and node.items[0].context_expr.func.id == 'ci_stage_timing')
                if defect == 'helper_semantics':
                    returned = next(node for node in ast.walk(helper) if isinstance(node, ast.Constant)
                                    and node.value == 'returned')
                    returned.value = 'qualified'
                elif defect == 'roster_semantics':
                    label = next(node for node in ast.walk(roster) if isinstance(node, ast.Constant)
                                 and node.value == 'raw_merge')
                    label.value = 'unreviewed_stage'
                elif defect == 'wrapped_gate':
                    gate = next(node for node in ast.walk(kernel) if isinstance(node, ast.Call)
                                and isinstance(node.func, ast.Name) and node.func.id == 'check_coverage')
                    gate.func.id = 'bypass_coverage'
                elif defect == 'missing_helper': candidate.body.remove(helper)
                elif defect == 'missing_roster': candidate.body.remove(roster)
                elif defect == 'duplicate_helper': candidate.body.append(helper)
                elif defect == 'duplicate_roster': candidate.body.append(roster)
                elif defect == 'duplicate_kernel': candidate.body.append(kernel)
                elif defect == 'missing_wrapper':
                    index = kernel.body.index(wrapper)
                    kernel.body[index:index+1] = wrapper.body
                else: wrapper.items[0].context_expr.func.id = 'unreviewed_timer'
                with self.assertRaises(ValueError):
                    self.verify.staged_reuse_policy(old, ast.unparse(candidate))
        for defect in ('reader_semantics', 'missing_reader', 'duplicate_reader',
                       'extractor_semantics', 'missing_extractor', 'duplicate_extractor', 'stream_guard', 'cleanup_guard'):
            with self.subTest(streaming_defect=defect):
                candidate = ast.parse(current)
                reader = next(node for node in candidate.body if isinstance(node, ast.ClassDef)
                              and node.name == 'CiStreamTarInfo')
                extractor = next(node for node in candidate.body if isinstance(node, ast.FunctionDef)
                                 and node.name == 'ci_unpack_objects')
                if defect == 'reader_semantics': reader.bases = []
                elif defect == 'missing_reader': candidate.body.remove(reader)
                elif defect == 'duplicate_reader': candidate.body.append(reader)
                elif defect == 'missing_extractor': candidate.body.remove(extractor)
                elif defect == 'duplicate_extractor': candidate.body.append(extractor)
                elif defect == 'extractor_semantics':
                    extractor.body = ast.parse('return {}').body
                else:
                    name = 'ci_object_guard' if defect == 'stream_guard' else 'ci_object_directory'
                    gate = next(node for node in candidate.body if isinstance(node, ast.FunctionDef) and node.name == name)
                    gate.body = ast.parse('return None').body
                with self.assertRaises(ValueError):
                    self.verify.staged_reuse_policy(old, ast.unparse(candidate))

    def test_parallel_decoder_and_cleanup_are_not_historical_reuse(self):
        historical = historical_verifier_source()
        self.verify.staged_reuse_policy(historical, historical)
        actual = VERIFIER.read_text()
        # Reject each changed kernel independently, as well as their integration.
        for name in ('ci_selected_object_mapping', 'ci_object_directory', None):
            with self.subTest(kernel=name):
                candidate = ast.parse(historical)
                if name is None:
                    changed = actual
                else:
                    replacement = next(node for node in ast.parse(actual).body
                                       if isinstance(node, ast.FunctionDef) and node.name == name)
                    candidate.body = [replacement if isinstance(node, ast.FunctionDef)
                                      and node.name == name else node for node in candidate.body]
                    changed = ast.unparse(candidate)
                with self.assertRaisesRegex(ValueError, 'reviewed (streaming|shard provenance) gate Source differs'):
                    self.verify.staged_reuse_policy(historical, changed)

    def test_actual_export_executes_fresh_python_and_retains_only_explicit_references(self):
        original = (self.packet/'original.profraw').read_bytes()
        self.verify.staged()
        output = next((self.root/'artifacts/staged').iterdir())
        stage = json.loads((output/'stage-result.json').read_text())
        receipt = json.loads((output/'staged-reuse.json').read_text())
        self.assertEqual(stage['checks_state'], 'passed')
        self.assertEqual(stage['qualification_mode'], 'authenticated-check-reuse')
        self.assertEqual(receipt['baseline']['commit'], self.parent)
        self.assertEqual(len(receipt['fresh_commands']), 6)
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
        self.assertFalse(receipt['source_equivalence']['verifier_ast_unchanged'])
        self.assertTrue(receipt['source_equivalence']['reviewed_shard_provenance_correction'])
        self.assertTrue(receipt['source_equivalence']['unchanged_product_checks'])

    def test_invalid_exported_python_is_retained_before_any_fresh_command(self):
        self.write('tests/test_prepared_cli_execution.py',
                   "for group, cycle in (('cli',(1,2,3,0)), ('scene',(3,1,2,0)):\n    pass\n")
        self.git('add', '.'); self.refresh()
        # The staged defect must win even though the working copy is repaired.
        self.write('tests/test_prepared_cli_execution.py', self.python_test('test_prepared_cli_execution.py'))
        original_run = self.verify.profile_process.run
        def only_export_commands(command, **kwargs):
            self.assertEqual(command[0], 'git', 'fresh checks started before syntax admission')
            return original_run(command, **kwargs)
        with patch.object(self.verify.profile_process, 'run', side_effect=only_export_commands):
            with self.assertRaisesRegex(ValueError, 'owned Python syntax invalid'):
                self.verify.staged()
        output = next((self.root/'artifacts/staged').iterdir())
        receipt = json.loads((output/'staged-reuse.json').read_text())
        stage = json.loads((output/'stage-result.json').read_text())
        self.assertEqual(receipt['state'], 'checks_failed')
        self.assertEqual(receipt['fresh_commands'], [])
        self.assertEqual(stage['checks_state'], 'checks_failed')
        self.assertEqual(stage['evidence_state'], 'partial')

    def test_independent_fresh_failures_are_all_collected_without_rust_or_false_pass(self):
        self.write('tests/test_ci_ubuntu_sources.py', self.python_test('test_ci_ubuntu_sources.py', True))
        self.git('add', '.'); self.refresh()
        with self.assertRaisesRegex(ValueError, 'fresh staged reuse checks failed'):
            self.verify.staged()
        output = next((self.root/'artifacts/staged').iterdir())
        receipt = json.loads((output/'staged-reuse.json').read_text())
        self.assertEqual(receipt['state'], 'checks_failed')
        self.assertEqual([c['actual_exit_code'] for c in receipt['fresh_commands']], [1, 0, 0, 0, 0, 0])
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


class ReleaseAdmissionLocal(unittest.TestCase):
    def setUp(self):
        spec=importlib.util.spec_from_file_location('admission_verify_fixture',VERIFIER)
        self.verify=importlib.util.module_from_spec(spec);spec.loader.exec_module(self.verify)

    def test_exact_accepted_merge_pins_normal_stage_local_and_official_results(self):
        baseline=self.verify.staged_reuse_source_baseline('75ba30f8e69c0b64982e1b214e85859797da22d2')
        self.assertEqual(baseline['tree'],'611728916ffeddf88d0984ec2d468fcca6b64962')
        self.assertEqual(set(baseline['sha256']),{'normal','stage','local_data','official_data'})
        self.assertEqual(baseline['sha256']['official_data'],'fd28afa7573790b2a7ec47fb31784229883e17a7b73165e7f09c6951a6dfe220')
        historical=self.verify.staged_reuse_source_baseline()
        self.assertEqual(historical['commit'],'9dd3e4cc83db3622e46433ba860d02bb6b7e05de')
        self.assertNotEqual(historical['commit'],baseline['commit'])

    def test_product_gate_mutation_is_not_an_admission_adapter(self):
        import ci_qualification_reuse
        current=VERIFIER.read_text()
        # Compare a precise product-kernel mutation without depending on Git
        # history, which is intentionally absent in the staged export.
        ci_qualification_reuse.release_admission_adapter_policy(current,current,'scripts/verify.py')
        changed=ast.parse(current)
        gate=next(node for node in changed.body if isinstance(node,ast.FunctionDef) and node.name=='check_changed_coverage')
        gate.body=[ast.Return(value=ast.Dict(keys=[],values=[]))]
        with self.assertRaisesRegex(ValueError,'existing product verification'):
            ci_qualification_reuse.release_admission_adapter_policy(current,ast.unparse(changed),'scripts/verify.py')
