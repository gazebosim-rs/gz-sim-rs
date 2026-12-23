#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Admit Main ancestry and source releases against the live canonical remote."""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
import tempfile
import tomllib
import uuid
from urllib.error import HTTPError, URLError

_process_spec = importlib.util.spec_from_file_location(
    'release_profile_process', Path(__file__).with_name('profile_process.py'))
profile_process = importlib.util.module_from_spec(_process_spec)
_process_spec.loader.exec_module(profile_process)
_log_spec = importlib.util.spec_from_file_location(
    'release_ci_reuse', Path(__file__).with_name('ci_qualification_reuse.py'))
ci_reuse = importlib.util.module_from_spec(_log_spec)
_log_spec.loader.exec_module(ci_reuse)

REPOSITORY = 'gazebosim-rs/gz-sim-rs'
ORIGINS = {'https://github.com/'+REPOSITORY, 'https://github.com/'+REPOSITORY+'.git',
           'git@github.com:'+REPOSITORY+'.git'}
JOBS = {f'embedder ({toolchain}, {runner})' for toolchain in ('msrv', 'stable')
        for runner in ('ubuntu-24.04', 'ubuntu-24.04-arm')}
TAG = re.compile(r'v(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)')
SHA = re.compile(r'[0-9a-f]{40}')


def require(value, message):
    if not value:
        raise ValueError(message)


class Guard:
    def __init__(self, root, seconds=180):
        self.root = Path(root)
        self.deadline = time.monotonic()+seconds
        self.deadline = min(self.deadline, profile_process.start_budget(dict(os.environ)))
        self.refs = 'refs/release-guard/'+uuid.uuid4().hex
        self.cleaning = False
        self.environment = {k: v for k, v in os.environ.items() if not k.startswith('GIT_')}
        self.environment.update(GIT_NO_REPLACE_OBJECTS='1', GIT_TERMINAL_PROMPT='0', GH_PROMPT_DISABLED='1')

    def run(self, command, cap=2*1024**2):
        remaining = self.deadline-time.monotonic()-(0 if self.cleaning else 10)
        require(remaining > 0, 'release admission deadline expired')
        used = {'stdout': 0, 'stderr': 0}
        limits = {'stdout': cap, 'stderr': 2*1024**2}
        def channel_budget(name, requested):
            granted = min(requested, limits[name]-used[name])
            used[name] += granted
            return granted
        with tempfile.TemporaryDirectory(prefix='gz-release-guard-') as directory:
            result = profile_process.run(command, cwd=self.root, env=self.environment,
                directory=directory, label='command', timeout=min(30, remaining),
                output_limit=cap+2*1024**2, termination_grace=2,
                supervisor_deadline=self.deadline, channel_budget=channel_budget)
            if result.returncode:
                # Do not expose command stderr: URLs may carry signed credentials.
                # Preserve the exception type used by ancestry rejection callers.
                status = re.search(r'\bHTTP ([1-5][0-9]{2})\b', result.stderr or '')
                diagnostic = 'release command failed: exit '+str(result.returncode)
                if status:
                    diagnostic += ', HTTP '+status[1]
                print(diagnostic, file=sys.stderr)
                result.check_returncode()
            return (Path(directory)/'command.stdout').read_bytes()

    def git(self, *arguments):
        return self.run(['git', '--no-optional-locks', '-c', 'core.fsmonitor=false', *arguments]).decode().strip()

    def api(self, endpoint):
        return json.loads(self.run(['gh', 'api', '--hostname', 'github.com', '--method', 'GET',
                                    'repos/'+REPOSITORY+'/'+endpoint]))

    def job_log(self, job):
        # Reuse the maintained API/storage reader. GitHub returns a signed 302;
        # its storage request must not receive GitHub bearer credentials.
        token = self.environment.get('GH_TOKEN') or self.environment.get('GITHUB_TOKEN')
        if not token:
            token = self.run(['gh', 'auth', 'token', '--hostname', 'github.com'], cap=4096).decode().strip()
        require(bool(token), 'job log authentication is unavailable')
        environment = dict(self.environment, GH_TOKEN=token, GITHUB_REPOSITORY=REPOSITORY,
                           GZ_VERIFY_DEADLINE=str(self.deadline))
        try:
            return ci_reuse.api_log_fetcher(environment, cleanup_seconds=10,
                                            output_limit=16*1024**2)(job).decode()
        except HTTPError as error:
            raise ValueError('job log HTTP '+str(error.code)) from None
        except URLError:
            raise ValueError('job log transport failed') from None
        except TimeoutError:
            raise ValueError('job log deadline exhausted') from None
        except (ValueError, OSError):
            raise ValueError('job log response rejected') from None

    def canonical_origin(self):
        require(self.git('remote', 'get-url', 'origin') in ORIGINS, 'origin is not the canonical repository')
        require(self.git('rev-parse', '--is-shallow-repository')=='false', 'complete history is required')

    def fetch(self, tag=None):
        self.canonical_origin()
        specs=['refs/heads/main:'+self.refs+'/main']
        if tag is not None:
            require(TAG.fullmatch(tag), 'expected a stable vMAJOR.MINOR.PATCH tag')
            specs.append('refs/tags/'+tag+':'+self.refs+'/tag')
        self.git('fetch', '--no-tags', '--no-recurse-submodules', 'origin', *specs)
        main=self.git('rev-parse', self.refs+'/main^{commit}')
        require(SHA.fullmatch(main), 'remote Main is not a commit')
        return main

    def live_refs(self, tag=None):
        names=['refs/heads/main']+(['refs/tags/'+tag, 'refs/tags/'+tag+'^{}'] if tag else [])
        rows={}
        for row in self.git('ls-remote', '--exit-code', 'origin', *names).splitlines():
            sha, name=row.split('\t')
            require(name in names and name not in rows and SHA.fullmatch(sha), 'unexpected remote reference')
            rows[name]=sha
        require('refs/heads/main' in rows, 'authoritative Main missing')
        return rows

    def certify_main(self, sha):
        require(os.environ.get('GITHUB_REF')=='refs/heads/main', 'ancestry certificate must run on Main')
        require(os.environ.get('GITHUB_REPOSITORY')==REPOSITORY, 'certificate repository differs')
        require(SHA.fullmatch(sha) and os.environ.get('GITHUB_SHA')==sha, 'certificate SHA differs')
        require(self.git('rev-parse', 'HEAD')==sha, 'checkout differs from certificate SHA')
        main=self.fetch()
        self.git('merge-base', '--is-ancestor', sha, main)
        require(self.live_refs()['refs/heads/main']==main, 'Main moved during admission; retry')
        return dict(commit=sha, authoritative_main=main, main_ancestor=True)

    def downstream(self, tag, commit, run_id):
        require(type(run_id) is int and run_id>0, 'downstream run ID required')
        run=self.api(f'actions/runs/{run_id}')
        require(run.get('id')==run_id and run.get('event')=='push'
                and run.get('status')=='completed' and run.get('conclusion')=='success'
                and run.get('head_sha')==commit and run.get('head_branch')==tag
                and run.get('path')=='.github/workflows/downstream.yml'
                and run.get('head_repository', {}).get('full_name')==REPOSITORY,
                'exact successful tagged downstream run required')
        attempt=run.get('run_attempt')
        require(type(attempt) is int and attempt>0, 'downstream attempt absent')
        jobs=self.api(f'actions/runs/{run_id}/attempts/{attempt}/jobs?per_page=100')
        rows=jobs.get('jobs', [])
        require(jobs.get('total_count')==4 and len(rows)==4 and {r.get('name') for r in rows}==JOBS,
                'four exact downstream matrix jobs required')
        for row in rows:
            require(row.get('run_id')==run_id and row.get('head_sha')==commit
                    and row.get('status')=='completed' and row.get('conclusion')=='success'
                    and type(row.get('id')) is int, 'downstream job did not pass')
            for name in ('Run actions/checkout@11bd71901bbe5b1630ceea73d27597364c9af683',
                         'Build and run the embedder as a consumer'):
                matches = [step for step in row.get('steps', []) if step.get('name')==name]
                require(len(matches)==1 and matches[0].get('status')=='completed'
                        and matches[0].get('conclusion')=='success',
                        'successful checkout and consumer steps required')
            # head_branch alone cannot distinguish a same-named branch. The
            # pinned checkout action's actual command must select the tag ref.
            logs=self.job_log(row["id"])
            require(re.search(r'(?m)^.*\[command\][^\r\n]*\bgit checkout --progress --force refs/tags/'+re.escape(tag)+r'\r?$',logs),
                    'downstream checkout did not prove the exact tag ref')
        return dict(run=run_id, attempt=attempt, jobs=sorted(r['id'] for r in rows))

    def admit_tag(self, tag, run_id):
        require(TAG.fullmatch(tag), 'expected a stable vMAJOR.MINOR.PATCH tag')
        main=self.fetch(tag)
        tag_object=self.git('rev-parse', self.refs+'/tag')
        commit=self.git('rev-parse', self.refs+'/tag^{commit}')
        self.git('merge-base', '--is-ancestor', commit, main)
        version=tomllib.loads(self.git('show', commit+':Cargo.toml'))['workspace']['package']['version']
        require(tag=='v'+version, 'tag and tagged workspace version differ')
        downstream=self.downstream(tag,commit,run_id)
        refs=self.live_refs(tag)
        require(refs.get('refs/heads/main')==main and refs.get('refs/tags/'+tag)==tag_object
                and refs.get('refs/tags/'+tag+'^{}',tag_object)==commit,
                'authoritative Main/tag moved during admission; retry')
        result=dict(tag=tag, commit=commit, tag_object=tag_object, authoritative_main=main,
                    downstream=downstream, publication_authorized=False)
        return result

    def close(self):
        # Only this invocation's uniquely named temporary references are removed.
        self.cleaning = True
        for suffix in ('main','tag'):
            self.git('update-ref','-d',self.refs+'/'+suffix)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=Path.cwd())
    choice=parser.add_mutually_exclusive_group(required=True)
    choice.add_argument('--certify-main',metavar='SHA')
    choice.add_argument('--tag')
    parser.add_argument('--downstream-run',type=int)
    args=parser.parse_args()
    require(not args.certify_main or args.downstream_run is None, 'certificate does not use downstream admission')
    guard=Guard(args.root)
    try:
        result=guard.certify_main(args.certify_main) if args.certify_main else guard.admit_tag(args.tag,args.downstream_run)
    finally:
        guard.close()
    print(json.dumps(result,sort_keys=True))


if __name__=='__main__':
    main()
