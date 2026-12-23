# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Real tiny Git histories plus bounded mocked GitHub API; no hosted actions."""
import importlib.util
import io
from contextlib import redirect_stderr
from urllib.error import HTTPError, URLError
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('release_guard',ROOT/'scripts/release_guard.py')
release=importlib.util.module_from_spec(spec);spec.loader.exec_module(release)


def git(root,*args):
    return subprocess.run(['git','-c','user.name=Fixture','-c','user.email=fixture@example.invalid',*args],
                          cwd=root,check=True,capture_output=True,timeout=10).stdout.decode().strip()


class LocalGuard(release.Guard):
    def __init__(self,root,remote,commit):
        super().__init__(root)
        self.remote=remote
        self.commands=[]
        self.published=False
        self.network_failure=False
        self.origin_url='https://github.com/'+release.REPOSITORY+'.git'
        self.tag_checkout=True
        self.run_record=dict(id=7,event='push',status='completed',conclusion='success',head_sha=commit,
                            head_branch='v2.2.0',path='.github/workflows/downstream.yml',
                            head_repository={'full_name':release.REPOSITORY},run_attempt=2)
        self.job_rows=[dict(id=i+100,name=name,run_id=7,head_sha=commit,status='completed',conclusion='success',
                            steps=[dict(name=n,status='completed',conclusion='success') for n in
                                   ('Run actions/checkout@11bd71901bbe5b1630ceea73d27597364c9af683',
                                    'Build and run the embedder as a consumer')])
                       for i,name in enumerate(sorted(release.JOBS))]

    def run(self,command,cap=2*1024**2):
        self.commands.append(command)
        if command[0]=='gh':
            if command[1:3]==['release','create']:
                self.published=True;return b''
            if command[-1].endswith('/logs'):
                ref='refs/tags/v2.2.0' if self.tag_checkout else 'refs/remotes/origin/v2.2.0'
                return ('2026-01-01T00:00:00Z [command]/usr/bin/git checkout --progress --force '+ref+'\n').encode()
            raise AssertionError('unexpected gh route')
        if command[-3:]==['remote','get-url','origin']:
            return (self.origin_url+'\n').encode()
        if 'fetch' in command or 'ls-remote' in command:
            if self.network_failure:
                raise subprocess.CalledProcessError(128,command)
            command=[str(self.remote) if value=='origin' else value for value in command]
        return super().run(command,cap)

    def job_log(self, job):
        ref='refs/tags/v2.2.0' if self.tag_checkout else 'refs/remotes/origin/v2.2.0'
        return '2026-01-01T00:00:00Z [command]/usr/bin/git checkout --progress --force '+ref+'\n'

    def api(self,endpoint):
        if endpoint=='actions/runs/7':return self.run_record
        if endpoint=='actions/runs/7/attempts/2/jobs?per_page=100':
            return dict(total_count=len(self.job_rows),jobs=self.job_rows)
        raise AssertionError(endpoint)


class ReleaseAncestry(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)/'checkout';self.root.mkdir()
        self.remote=Path(self.temp.name)/'remote.git'
        git(self.root,'init','-b','main')
        (self.root/'Cargo.toml').write_text('[workspace.package]\nversion = "2.2.0"\n')
        git(self.root,'add','.');git(self.root,'commit','-m','release')
        self.commit=git(self.root,'rev-parse','HEAD')
        git(self.root,'tag','-a','v2.2.0','-m','source tag')
        (self.root/'next.txt').write_text('newer Main\n');git(self.root,'add','.');git(self.root,'commit','-m','newer Main')
        self.main=git(self.root,'rev-parse','HEAD')
        git(self.root,'init','--bare',str(self.remote))
        git(self.root,'push',str(self.remote),'main','refs/tags/v2.2.0')
        self.guard=LocalGuard(self.root,self.remote,self.commit)
        self.addCleanup(self.guard.close)

    def test_annotated_tag_and_legitimate_older_main_ancestor_admit(self):
        result=self.guard.admit_tag('v2.2.0',7)
        self.assertFalse(result['publication_authorized']);self.assertEqual(result['commit'],self.commit)
        self.assertEqual(result['authoritative_main'],self.main)
        self.assertNotEqual(result['tag_object'],result['commit'])
        self.assertTrue(any('fetch' in c and 'origin' in c for c in self.guard.commands))

    def test_checkout_action_https_origin_without_git_suffix_is_canonical(self):
        self.guard.origin_url='https://github.com/'+release.REPOSITORY
        self.assertEqual(self.guard.admit_tag('v2.2.0',7)['commit'],self.commit)
        self.guard.origin_url='https://github.com/foreign/gz-sim-rs'
        with self.assertRaisesRegex(ValueError,'canonical repository'):
            self.guard.admit_tag('v2.2.0',7)

    def test_lightweight_tag_is_also_admitted(self):
        git(self.root,'tag','-d','v2.2.0');git(self.root,'tag','v2.2.0',self.commit)
        git(self.root,'push','--force',str(self.remote),'refs/tags/v2.2.0')
        result=self.guard.admit_tag('v2.2.0',7)
        self.assertEqual(result['tag_object'],self.commit);self.assertFalse(self.guard.published)

    def test_live_remote_rejects_off_main_despite_local_main_and_stale_tracking_ref(self):
        git(self.root,'checkout','--orphan','foreign')
        git(self.root,'rm','-rf','.')
        (self.root/'Cargo.toml').write_text('[workspace.package]\nversion = "2.2.0"\n')
        git(self.root,'add','.');git(self.root,'commit','-m','unrelated authoritative Main')
        foreign=git(self.root,'rev-parse','HEAD')
        git(self.root,'push','--force',str(self.remote),'HEAD:refs/heads/main')
        git(self.root,'checkout','main');git(self.root,'update-ref','refs/remotes/origin/main',self.main)
        with self.assertRaises(subprocess.CalledProcessError):self.guard.admit_tag('v2.2.0',7)
        self.assertFalse(self.guard.published);self.assertNotEqual(foreign,self.main)

    def test_network_failure_cannot_fall_back_to_local_main(self):
        self.guard.network_failure=True
        with self.assertRaises(subprocess.CalledProcessError):self.guard.admit_tag('v2.2.0',7)
        self.assertFalse(self.guard.published)

    def test_api_network_failure_does_not_admit_a_release(self):
        with patch.object(self.guard,'api',side_effect=subprocess.CalledProcessError(1,['gh','api'])):
            with self.assertRaises(subprocess.CalledProcessError):self.guard.admit_tag('v2.2.0',7)
        self.assertFalse(self.guard.published)

    def test_tag_version_and_remote_movement_fail_closed(self):
        with self.assertRaises(ValueError):self.guard.admit_tag('v02.2.0',7)
        with patch.object(self.guard,'live_refs',return_value={'refs/heads/main':'f'*40}):
            with self.assertRaises(ValueError):self.guard.admit_tag('v2.2.0',7)
        git(self.root,'tag','v2.3.0',self.commit);git(self.root,'push',str(self.remote),'refs/tags/v2.3.0')
        with self.assertRaisesRegex(ValueError,'workspace version'):self.guard.admit_tag('v2.3.0',7)
        self.assertFalse(self.guard.published)

    def test_downstream_requires_all_four_exact_tagged_successes(self):
        for field,value in [('conclusion','failure'),('status','in_progress'),('head_sha','f'*40),
                            ('head_branch','main'),('event','workflow_dispatch'),('path','.github/workflows/other.yml')]:
            with self.subTest(field=field),patch.dict(self.guard.run_record,{field:value}):
                with self.assertRaises(ValueError):self.guard.admit_tag('v2.2.0',7)
        self.guard.tag_checkout=False
        with self.assertRaisesRegex(ValueError,'exact tag ref'):self.guard.admit_tag('v2.2.0',7)
        self.guard.tag_checkout=True
        with patch.dict(self.guard.job_rows[0],{'conclusion':'skipped'}):
            with self.assertRaises(ValueError):self.guard.admit_tag('v2.2.0',7)
        self.guard.job_rows.pop()
        with self.assertRaises(ValueError):self.guard.admit_tag('v2.2.0',7)
        self.assertFalse(self.guard.published)

    def test_missing_skipped_or_duplicate_required_steps_fail(self):
        original=self.guard.job_rows[0]['steps']
        for steps in ([], original[:1], original[1:], original+original[:1],
                      [dict(step,conclusion='skipped') for step in original]):
            with self.subTest(steps=steps),patch.dict(self.guard.job_rows[0],{'steps':steps}):
                with self.assertRaisesRegex(ValueError,'consumer steps'):
                    self.guard.downstream('v2.2.0',self.commit,7)

    def test_inherited_deadline_cannot_be_renewed(self):
        earlier=release.time.monotonic()+20
        with patch.dict(os.environ,{'GZ_VERIFY_DEADLINE':str(earlier)}):
            self.assertEqual(release.Guard(self.root).deadline,earlier)
        for invalid in ('nan','inf','-1','bad'):
            with self.subTest(invalid=invalid),patch.dict(os.environ,{'GZ_VERIFY_DEADLINE':invalid}):
                with self.assertRaises(ValueError):release.Guard(self.root)

    def test_output_limit_uses_owned_supervisor_and_shared_deadline(self):
        guard=release.Guard(self.root)
        with self.assertRaises(RuntimeError):
            guard.run(['python3','-c','import os; os.write(1,b"x"*65536)'],cap=1024)
        self.assertGreater(guard.deadline,release.time.monotonic())

    def test_certificate_fails_on_nonmain_context_instead_of_skipping(self):
        environment={'GITHUB_REF':'refs/heads/main','GITHUB_REPOSITORY':release.REPOSITORY,'GITHUB_SHA':self.main}
        with patch.dict(os.environ,environment):
            self.assertTrue(self.guard.certify_main(self.main)['main_ancestor'])
            for ref in ['refs/heads/review/test','refs/tags/v2.2.0']:
                with patch.dict(os.environ,{'GITHUB_REF':ref}):
                    with self.assertRaisesRegex(ValueError,'must run on Main'):self.guard.certify_main(self.main)

    def test_workflows_use_main_code_and_no_skipped_ancestry_certificate(self):
        certificate=(ROOT/'.github/workflows/release-main-ancestry.yml').read_text()
        workflow=(ROOT/'.github/workflows/release.yml').read_text()
        self.assertIn('branches: [main]',certificate)
        self.assertNotIn('if:',certificate)
        self.assertIn('--certify-main "$GITHUB_SHA"',certificate)
        self.assertIn('ref: main',workflow)
        self.assertNotIn('ref: ${{ inputs.tag }}',workflow)
        self.assertIn('test "$DISPATCH_REF" = refs/heads/main',workflow)
        self.assertNotIn('contents: write',workflow)
        self.assertNotIn('--publish',workflow)
        self.assertIn('--downstream-run "$DOWNSTREAM_RUN"',workflow)


class ReleaseRulesets(unittest.TestCase):
    def test_version_tags_require_actions_ancestry_on_creation_and_are_immutable(self):
        rules=json.loads((ROOT/'.github/rulesets/release-tags.json').read_text())
        self.assertEqual(rules['target'],'tag')
        self.assertEqual(rules['enforcement'],'active')
        self.assertEqual(rules['bypass_actors'],[])
        self.assertEqual(rules['conditions']['ref_name'],{'include':['~ALL'],'exclude':[]})
        self.assertEqual({rule['type'] for rule in rules['rules']},{'required_status_checks','update','deletion'})
        policy=next(rule['parameters'] for rule in rules['rules'] if rule['type']=='required_status_checks')
        self.assertEqual(policy['required_status_checks'],[{'context':'release-main-ancestry','integration_id':15368}])
        self.assertIs(policy['do_not_enforce_on_create'],False)

    def test_main_history_keeps_certified_ancestors(self):
        rules=json.loads((ROOT/'.github/rulesets/main-history.json').read_text())
        self.assertEqual(rules['target'],'branch')
        self.assertEqual(rules['enforcement'],'active')
        self.assertEqual(rules['bypass_actors'],[])
        self.assertEqual(rules['conditions']['ref_name'],{'include':['refs/heads/main'],'exclude':[]})
        self.assertEqual(rules['rules'],[{'type':'non_fast_forward'},{'type':'deletion'}])


class HostedJobLogs(unittest.TestCase):
    def test_reuses_bounded_reader_with_original_deadline_and_token(self):
        guard=release.Guard(ROOT)
        guard.environment['GH_TOKEN']='private-test-token'
        reader=unittest.mock.Mock(return_value=b'actual log\n')
        with patch.object(release.ci_reuse,'api_log_fetcher',return_value=reader) as factory, \
                patch.object(guard,'run',side_effect=AssertionError('unexpected CLI')):
            self.assertEqual(guard.job_log(123),'actual log\n')
        reader.assert_called_once_with(123)
        environment=factory.call_args.args[0]
        self.assertEqual(environment['GITHUB_REPOSITORY'],release.REPOSITORY)
        self.assertEqual(float(environment['GZ_VERIFY_DEADLINE']),guard.deadline)
        self.assertEqual(factory.call_args.kwargs,dict(cleanup_seconds=10,output_limit=16*1024**2))

    def test_local_auth_fallback_is_not_used_when_workflow_token_exists(self):
        guard=release.Guard(ROOT)
        for key in ('GH_TOKEN','GITHUB_TOKEN'):guard.environment.pop(key,None)
        with patch.object(guard,'run',return_value=b'local-token\n') as command, \
                patch.object(release.ci_reuse,'api_log_fetcher',return_value=lambda job:b'log') as factory:
            self.assertEqual(guard.job_log(123),'log')
        command.assert_called_once_with(['gh','auth','token','--hostname','github.com'],cap=4096)
        self.assertEqual(factory.call_args.args[0]['GH_TOKEN'],'local-token')

    def test_http_and_transport_errors_do_not_expose_signed_urls_or_credentials(self):
        guard=release.Guard(ROOT);guard.environment['GH_TOKEN']='private-test-token'
        for error,expected in ((HTTPError('https://storage.invalid/?secret',403,'private-test-token',{},None),'job log HTTP 403'),
                               (URLError('private-test-token'),'job log transport failed'),
                               (ValueError('private-signed-url'),'job log response rejected'),
                               (TimeoutError('private-signed-url'),'job log deadline exhausted')):
            with self.subTest(expected=expected), \
                    patch.object(release.ci_reuse,'api_log_fetcher',return_value=unittest.mock.Mock(side_effect=error)):
                with self.assertRaisesRegex(ValueError,expected) as raised:guard.job_log(123)
                self.assertEqual(str(raised.exception),expected)
                self.assertTrue(raised.exception.__suppress_context__)

    def test_failed_command_emits_only_exit_and_http_status(self):
        guard=release.Guard(ROOT);diagnostic=io.StringIO()
        result=subprocess.CompletedProcess(['gh','api'],1,'secret-body','gh: secret-url (HTTP 403)')
        with patch.object(release.profile_process,'run',return_value=result),redirect_stderr(diagnostic):
            with self.assertRaises(subprocess.CalledProcessError):guard.run(['gh','api'])
        self.assertEqual(diagnostic.getvalue(),'release command failed: exit 1, HTTP 403\n')

    def test_reader_admission_bounds_reject_invalid_parameters(self):
        environment=dict(GZ_VERIFY_DEADLINE=str(release.time.monotonic()+180),GH_TOKEN='test',GITHUB_REPOSITORY=release.REPOSITORY)
        for kwargs in (dict(cleanup_seconds=0),dict(cleanup_seconds=True),dict(output_limit=0),dict(output_limit=16*1024**2+1)):
            with self.subTest(kwargs=kwargs),self.assertRaisesRegex(ValueError,'invalid job log bounds'):
                release.ci_reuse.api_log_fetcher(environment,**kwargs)

    def test_reader_reserves_cleanup_and_enforces_selected_output_bound(self):
        class Response(io.BytesIO):
            headers={}
        environment=dict(GZ_VERIFY_DEADLINE=str(release.time.monotonic()+40),GH_TOKEN='test',GITHUB_REPOSITORY=release.REPOSITORY)
        opener=unittest.mock.Mock()
        opener.open.return_value=Response(b'four')
        with patch.object(release.ci_reuse,'build_opener',return_value=opener):
            with self.assertRaisesRegex(ValueError,'exceeds bound'):
                release.ci_reuse.api_log_fetcher(environment,cleanup_seconds=10,output_limit=3)(123)
        with self.assertRaisesRegex(ValueError,'deadline is unavailable'):
            release.ci_reuse.api_log_fetcher(environment)
