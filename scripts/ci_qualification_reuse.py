#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Reuse an authenticated, exact-commit review qualification on Main only."""
from datetime import datetime, timedelta, timezone
import json
import math
import hashlib
import ast
import copy
import subprocess
import textwrap
import os
from pathlib import Path
import re
import stat
import sys
import time
import tempfile
import socket
from urllib.parse import urlencode, urlsplit
from urllib.request import HTTPRedirectHandler, Request, build_opener
from urllib.error import HTTPError, URLError


WORKFLOW = '.github/workflows/ci.yml'
CI_SHARD_COUNT = 4
ROLE_ARTIFACTS = {
    'verify-ordinary': 'ordinary-verification',
    'verify-core-inputs (0)': 'core-headless-inputs-shard0',
    'verify-core-inputs (1)': 'core-headless-inputs-shard1',
    'verify-core-inputs (2)': 'core-headless-inputs-shard2',
    'verify-core-inputs (3)': 'core-headless-inputs-shard3',
    'verify-core-renderer (0)': 'core-renderer-inputs-shard0',
    'verify-core-renderer (1)': 'core-renderer-inputs-shard1',
    'verify-core-renderer (2)': 'core-renderer-inputs-shard2',
    'verify-core-renderer (3)': 'core-renderer-inputs-shard3',
    'verify-renderer-inputs (0)': 'renderer-companion-inputs-shard0',
    'verify-renderer-inputs (1)': 'renderer-companion-inputs-shard1',
    'verify-renderer-inputs (2)': 'renderer-companion-inputs-shard2',
    'verify-renderer-inputs (3)': 'renderer-companion-inputs-shard3',
    'verify-core': 'render-coverage',
    'verify-renderer': 'renderer-companion-coverage',
}
CHECKS = tuple(ROLE_ARTIFACTS)
ARTIFACTS = tuple(ROLE_ARTIFACTS.values())
INPUT_ROLES = CHECKS[:9]
COMPANION_INPUT_ROLES = CHECKS[9:13]

# GitHub calls a run queued while any of its jobs waits for a runner, also when
# others already run.
ACTIVE_RUN = ('in_progress', 'queued')

# Only these literal categories may enter an authentication diagnostic. Never
# interpolate request URLs, credentials, response bodies or exception strings.
INPUT_PROOF_CATEGORIES = frozenset((
    'current_source_identity', 'aggregate_role', 'trusted_outputs', 'run_identity',
    'jobs_roster', 'job_identity', 'job_status', 'job_interval', 'job_verifier_step',
    'artifacts_roster', 'artifact_identity', 'artifact_lifetime', 'artifact_interval',
    'metadata_invalid', 'api_deadline', 'api_transient_exhausted', 'api_http_refused',
    'api_transport_refused', 'api_response_invalid', 'api_response_bounds',
    'api_rate_limited', 'api_redirect_refused',
))


class InputProofError(ValueError):
    def __init__(self, category):
        self.category = category if isinstance(category, str) and category in INPUT_PROOF_CATEGORIES else 'metadata_invalid'
        super().__init__(self.category)


def ci_shard_arguments(environment):
    """One explicit native matrix identity; ordinary remains unsharded."""
    if environment.get('CHECK_NAME') == 'verify-ordinary':
        return []
    index, count = (environment.get('GZ_VERIFY_CI_SHARD_INDEX'),
                    environment.get('GZ_VERIFY_CI_SHARD_COUNT'))
    if index not in ('0', '1', '2', '3') or count != '4':
        raise ValueError('coverage cache requires its exact four-shard identity')
    return ['--ci-shard-index', index, '--ci-shard-count', count]



def timestamp(value):
    result = datetime.fromisoformat(value.replace('Z', '+00:00'))
    if result.tzinfo is None:
        raise ValueError('timestamp has no timezone')
    return result


def review_run(run, current, repository, sha, *, per_job=False):
    """Only a completed prior review push/dispatch supplies proof; Main cannot recurse."""
    return (type(run.get('id')) is int and run['id'] != current['id']
            and type(run.get('run_attempt')) is int and run['run_attempt'] > 0
            and type(run.get('run_number')) is int
            and run['run_number'] < current['run_number']
            and run.get('repository', {}).get('full_name') == repository
            and run.get('head_repository', {}).get('full_name') == repository
            and run.get('head_sha') == sha and run.get('path') == WORKFLOW
            and run.get('event') in ('push', 'workflow_dispatch') and run.get('status') == 'completed'
            and run.get('conclusion') == 'success'
            and isinstance(run.get('head_branch'), str)
            and run['head_branch'].startswith('review/')
            and timestamp(run['created_at']) < timestamp(current['created_at'])
            and timestamp(run['updated_at']) < timestamp(current['created_at'])
            and (per_job or timestamp(run['updated_at']) < timestamp(run['created_at']) + timedelta(minutes=60)))


def complete_proof(run, jobs, artifacts, sha, now, before, roles=CHECKS, after=None, *, per_job=False, diagnostic=None):
    """All jobs come from the explicit attempt endpoint; never mix attempts.

    The optional diagnostic names the first refused predicate without exposing
    any metadata values. Default callers retain the same boolean proof contract.
    """
    def refuse(category):
        if diagnostic is not None:
            diagnostic.append(category)
        return False

    window_end = timestamp(run['created_at']) + timedelta(minutes=60)
    if jobs.get('total_count') != len(jobs.get('jobs', [])):
        return refuse('jobs_roster')
    names = [job.get('name') for job in jobs['jobs']]
    ids = [job.get('id') for job in jobs['jobs']]
    if any(type(value) is not int or value <= 0 for value in ids) or len(ids) != len(set(ids)):
        return refuse('jobs_roster')
    if len(names) != len(set(names)) or not set(names) <= set(CHECKS):
        return refuse('jobs_roster')
    if tuple(roles) == CHECKS and set(names) != set(CHECKS):
        return refuse('jobs_roster')
    for name in roles:
        selected = [job for job in jobs['jobs'] if job.get('name') == name]
        if len(selected) != 1:
            return refuse('jobs_roster')
        job = selected[0]
        job_start = timestamp(job['started_at'])
        job_end = timestamp(job['completed_at'])
        limit = job_start + timedelta(minutes=60) if per_job else window_end
        executed = [step for step in job.get('steps', [])
                    if step.get('name') == 'Run python3 scripts/verify.py']
        if (job.get('run_id') != run['id'] or job.get('run_attempt') != run['run_attempt']
                or job.get('head_sha') != sha):
            return refuse('job_identity')
        if job.get('status') != 'completed' or job.get('conclusion') != 'success':
            return refuse('job_status')
        if (not timestamp(run['created_at']) <= job_start <= job_end < min(before, limit)
                or (after is not None and timestamp(job['started_at']) < after)):
            return refuse('job_interval')
        if (len(executed) != 1 or executed[0].get('status') != 'completed'
                or executed[0].get('conclusion') != 'success'):
            return refuse('job_verifier_step')
    if artifacts.get('total_count') != len(artifacts.get('artifacts', [])):
        return refuse('artifacts_roster')
    if tuple(roles) == CHECKS:
        expected = {f"{prefix}-{run['id']}-{run['run_attempt']}" for prefix in ARTIFACTS}
        names = [artifact.get('name') for artifact in artifacts['artifacts']]
        if len(names) != len(expected) or set(names) != expected:
            return refuse('artifacts_roster')
    selected_ids = set()
    for role in roles:
        prefix = ROLE_ARTIFACTS[role]
        job = next(job for job in jobs['jobs'] if job['name'] == role)
        artifact_end = timestamp(job['completed_at']) if per_job else min(before, window_end)
        artifact_start = timestamp(job['started_at']) if per_job else after
        name = f"{prefix}-{run['id']}-{run['run_attempt']}"
        selected = [a for a in artifacts['artifacts'] if a.get('name') == name]
        if len(selected) != 1:
            return refuse('artifacts_roster')
        artifact = selected[0]
        if type(artifact.get('id')) is not int or artifact['id'] <= 0 or artifact['id'] in selected_ids:
            return refuse('artifact_identity')
        selected_ids.add(artifact['id'])
        if (artifact.get('expired') is not False or artifact.get('size_in_bytes', 0) <= 0
                or timestamp(artifact['expires_at']) <= now):
            return refuse('artifact_lifetime')
        if ((timestamp(artifact['created_at']) > artifact_end if per_job else timestamp(artifact['created_at']) >= artifact_end)
                or (timestamp(artifact['updated_at']) > artifact_end if per_job else timestamp(artifact['updated_at']) >= artifact_end)
                or (artifact_start is not None and timestamp(artifact['created_at']) < artifact_start)
                or timestamp(artifact['updated_at']) < timestamp(artifact['created_at'])):
            return refuse('artifact_interval')
        if (artifact.get('workflow_run', {}).get('id') != run['id']
                or artifact.get('workflow_run', {}).get('head_sha') != sha):
            return refuse('artifact_identity')
    return True


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise InputProofError('api_redirect_refused')


def lookup(environment, fetch, now, *, log_fetch=None, root=None, source_policy=None, per_job=False):
    admission = release_admission_lookup(environment, fetch, now, root=root)
    if admission is not None:
        return admission
    if (environment.get('GITHUB_EVENT_NAME') not in ('push','workflow_dispatch')
            or environment.get('GITHUB_REF') != 'refs/heads/main'
            or any(environment.get(key)for key in('GZ_CI_PRIOR_RUN_ID','GZ_CI_PRIOR_RUN_ATTEMPT'))):
        return None
    repository, sha = environment['GITHUB_REPOSITORY'], environment['GITHUB_SHA']
    if not re.fullmatch(r'[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+', repository):
        raise ValueError('invalid repository')
    if not re.fullmatch(r'[0-9a-f]{40}', sha):
        raise ValueError('invalid commit')
    run_id = int(environment['GITHUB_RUN_ID'])
    base = '/repos/' + repository + '/actions'
    current = fetch(f'{base}/runs/{run_id}')
    if (current.get('id') != run_id or current.get('head_sha') != sha
            or current.get('run_attempt') != int(environment['GITHUB_RUN_ATTEMPT'])
            or current.get('repository', {}).get('full_name') != repository
            or current.get('head_repository', {}).get('full_name') != repository
            or current.get('event') != environment['GITHUB_EVENT_NAME'] or current.get('head_branch') != 'main'
            or current.get('path') != WORKFLOW or type(current.get('run_number')) is not int):
        return None
    query = urlencode(dict(head_sha=sha, per_page=20))
    candidates = fetch(f'{base}/runs?{query}').get('workflow_runs', [])
    # Discover across the repository, then apply the exact workflow/review proof.
    # Unrelated or unfinished runs must not consume the three-candidate budget.
    eligible = [run for run in candidates[:20]
                if review_run(run, current, repository, sha, per_job=per_job)]
    for run in eligible[:3]:
        jobs = fetch(f"{base}/runs/{run['id']}/attempts/{run['run_attempt']}/jobs?per_page=100")
        artifacts = fetch(f"{base}/runs/{run['id']}/artifacts?per_page=100")
        if complete_proof(run, jobs, artifacts, sha, now() if callable(now) else now,
                          timestamp(current['created_at']), per_job=per_job):
            return run
        try:
            proof=complete_recovery_review(run,jobs,artifacts,sha,environment,fetch,
                now()if callable(now)else now,timestamp(current['created_at']),
                log_fetch=log_fetch,root=root,source_policy=source_policy)
        except Exception:
            continue
        return dict(run,producer_origin=proof['recovery']['producer'],refreshed_producer='refresh' in proof['recovery'])
    return None



# One bounded release-admission correction of accepted Main; not a generic
# product qualification cache. The old Source and its actual checks stay named.
RELEASE_ADMISSION_BASE = '75ba30f8e69c0b64982e1b214e85859797da22d2'
RELEASE_ADMISSION_TREE = '611728916ffeddf88d0984ec2d468fcca6b64962'
RELEASE_ADMISSION_RUN = 51268423587
RELEASE_ADMISSION_PATHS = frozenset({
    'scripts/release_guard.py', 'tests/test_release_guard.py',
    '.github/workflows/release.yml', '.github/workflows/ci.yml', 'docs/RELEASE_POLICY.md',
    'scripts/verify.py', 'scripts/ci_qualification_reuse.py',
    'tests/test_staged_reuse.py', 'tests/test_ci_qualification_reuse.py',
})


RELEASE_ADMISSION_ADAPTER_HASHES = {'scripts/verify.py': {'staged_reuse_policy': 'c56b282d4c7b80e5ae44c3fa27219d1be4b33fb89dc90a6e0f0f73ab4b846c85', 'staged_reuse_source_baseline': 'a52b6ba0c0454889560f1ff525b39b27c29faf91a19b2bbe5b23dff2cb9cd88c', 'validate_staged_reuse': '9bee3de2d6796863de5f7d13e98391879210e81f8d14c09594a9f422a51b649a', 'retain_staged_reuse': 'f4a42798d60bba1ffe97b6a3749089db7d4a7befe1ffb78220deeab265e6e112', 'staged_reuse': '6bca75a46bcf52e5752b2aac2d1d0d582c85b6d88e186fa3078eb0960fcaa171'}, 'scripts/ci_qualification_reuse.py': {'lookup': '1dd911c043a2769959340517ffde4d346ca2f6e634a6036c65b897a7bd979df7', 'api_log_fetcher': '80dced9f77fbfe65a5752cb09d6670f6fb232254e50ddd65980a5f1d26c8a9dd', 'main': '488a28824f6fdde0cb97fc8e9e0e25a0241e3aff55148a1a775f0b42b49ff5a0'}}
RELEASE_ADMISSION_WORKFLOW_STEP = '      - name: Verify bounded release admission qualification\n        timeout-minutes: 5\n        env:\n          GH_TOKEN: ${{ github.token }}\n          RELEASE_TOOLING_SELECTED: ${{ steps.qualification.outputs.release_tooling }}\n        run: python3 scripts/ci_qualification_reuse.py --release-admission-checks\n'


def release_admission_adapter_policy(before, after, name):
    """All product verification kernels remain byte-equivalent as Python AST."""
    selected = RELEASE_ADMISSION_ADAPTER_HASHES[name]
    helpers = {'release_admission_adapter_policy', 'release_admission_source',
               'release_admission_lookup', 'release_admission_candidate', 'release_admission_checks'}
    constants = {'RELEASE_ADMISSION_BASE', 'RELEASE_ADMISSION_TREE', 'RELEASE_ADMISSION_RUN',
                 'RELEASE_ADMISSION_PATHS', 'RELEASE_ADMISSION_WORKFLOW_STEP',
                 'RELEASE_ADMISSION_ADAPTER_HASHES'}
    def nodes(raw, current=False):
        result, seen = [], set()
        for node in ast.parse(raw).body:
            label = (node.name if isinstance(node, (ast.FunctionDef, ast.ClassDef)) else
                     node.targets[0].id if isinstance(node, ast.Assign)
                     and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name) else '')
            if label in selected:
                if label in seen:
                    raise ValueError('duplicate release admission adapter')
                seen.add(label)
                if current and hashlib.sha256(ast.dump(node).encode()).hexdigest() != selected[label]:
                    raise ValueError('release admission reviewed adapter function differs')
                continue
            if name == 'scripts/ci_qualification_reuse.py' and label in helpers | constants:
                continue
            # The single new CLI selector invokes only the bounded tooling pass.
            if (name == 'scripts/ci_qualification_reuse.py' and isinstance(node, ast.If)
                    and ast.dump(node.test) == ast.dump(ast.parse("__name__ == '__main__'", mode='eval').body)
                    and len(node.body) == 1 and isinstance(node.body[0], ast.If)):
                node = copy.deepcopy(node)
                branch = node.body[0]
                while len(branch.orelse) == 1 and isinstance(branch.orelse[0], ast.If):
                    child = branch.orelse[0]
                    expected = ast.parse("sys.argv[1:] == ['--release-admission-checks']", mode='eval').body
                    if ast.dump(child.test) == ast.dump(expected):
                        required = ast.parse('release_admission_checks(os.environ)').body
                        if ast.dump(ast.Module(body=child.body, type_ignores=[])) != ast.dump(ast.Module(body=required, type_ignores=[])):
                            raise ValueError('release admission CLI dispatch differs')
                        branch.orelse = child.orelse
                        break
                    branch = child
            result.append(node)
        if seen != set(selected):
            raise ValueError('missing release admission adapter')
        return ast.dump(ast.Module(body=result, type_ignores=[]))
    if nodes(before) != nodes(after, current=True):
        raise ValueError('release admission changed existing product verification gates')


def release_admission_source(root, current, *, staged=False):
    """Close every Git blob/mode against the single accepted direct parent."""
    root = Path(root).resolve()
    head = recovery_git(root, 'rev-parse', 'HEAD').decode().strip()
    if staged:
        parent = head
    else:
        lineage = recovery_git(root, 'rev-list', '--parents', '-n', '1', current).decode().split()
        if len(lineage) != 2 or lineage[0] != head:
            raise ValueError('release admission correction must have one direct parent')
        parent = lineage[1]
    if parent != RELEASE_ADMISSION_BASE:
        raise ValueError('release admission correction has a different baseline')
    if recovery_git(root, 'rev-parse', parent+'^{tree}').decode().strip() != RELEASE_ADMISSION_TREE:
        raise ValueError('release admission baseline tree differs')
    def entries(tree):
        result = {}
        for row in recovery_git(root, 'ls-tree', '-rz', tree).split(b'\0'):
            if not row:
                continue
            meta, name = row.split(b'\t', 1)
            mode, kind, blob = meta.decode().split()
            name = name.decode()
            if kind != 'blob' or mode not in ('100644', '100755') or name in result:
                raise ValueError('unsupported release admission Source entry')
            result[name] = [mode, blob]
        return result
    before, after = entries(parent), entries(current)
    changed = {name for name in before.keys() | after.keys() if before.get(name) != after.get(name)}
    if (not changed or not {'scripts/release_guard.py', 'tests/test_release_guard.py'} <= changed
            or changed - RELEASE_ADMISSION_PATHS or set(before) != set(after)
            or any(before[name][0] != after[name][0] for name in changed)):
        raise ValueError('release admission changed product/build/runtime inputs')
    # The executing helper, guard and tests must be the selected index bytes,
    # not merely files with matching names in an otherwise qualified commit.
    index = recovery_git(root, 'ls-files', '--stage', '-z')
    expected = b''.join((mode+' '+blob+' 0\t'+name+'\0').encode()
                        for name,(mode,blob) in after.items())
    if index != expected:
        raise ValueError('release admission index differs from selected Source')
    total = 0
    deadline = min(float(os.environ.get('GZ_VERIFY_DEADLINE', time.monotonic()+30)), time.monotonic()+30)
    for name,(mode,blob) in after.items():
        if time.monotonic() >= deadline:
            raise ValueError('release admission Source closure deadline expired')
        path = root/name
        info = path.lstat()
        if (path.resolve() != path or not stat.S_ISREG(info.st_mode)
                or bool(info.st_mode & 0o111) != (mode == '100755') or info.st_size > 64*1024**2):
            raise ValueError('unsafe release admission physical Source')
        stamp = lambda st: (st.st_dev, st.st_ino, st.st_mode, st.st_size, st.st_mtime_ns, st.st_ctime_ns)
        with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW), 'rb') as stream:
            if stamp(os.fstat(stream.fileno())) != stamp(info):
                raise ValueError('release admission Source descriptor differs')
            body = stream.read(64*1024**2+1)
            if stamp(os.fstat(stream.fileno())) != stamp(info):
                raise ValueError('release admission Source changed during read')
        if stamp(path.lstat()) != stamp(info):
            raise ValueError('release admission Source replaced during read')
        total += len(body)
        if total > 256*1024**2 or hashlib.sha1(b'blob '+str(len(body)).encode()+b'\0'+body).hexdigest() != blob:
            raise ValueError('release admission physical Source differs')
    for name in ('scripts/verify.py', 'scripts/ci_qualification_reuse.py'):
        release_admission_adapter_policy(recovery_git(root, 'show', parent+':'+name),
                                         recovery_git(root, 'show', current+':'+name), name)
    workflow_before = recovery_git(root, 'show', parent+':.github/workflows/ci.yml').decode()
    workflow_after = recovery_git(root, 'show', current+':.github/workflows/ci.yml').decode()
    anchor = '        run: python3 scripts/ci_qualification_reuse.py\n'
    if workflow_before.count(anchor) != 6 or workflow_after != workflow_before.replace(anchor, anchor+RELEASE_ADMISSION_WORKFLOW_STEP):
        raise ValueError('release admission required hosted step differs')
    return dict(baseline_commit=parent, baseline_tree=RELEASE_ADMISSION_TREE,
                candidate_tree=recovery_git(root, 'rev-parse', current+'^{tree}').decode().strip(),
                changes={name:dict(before=before[name],after=after[name]) for name in sorted(changed)},
                unchanged_git_entries=len(after)-len(changed), unchanged_product_checks=True,
                source_only_baseline=True, release_admission_only=True)


def release_admission_candidate(environment, root=None):
    """Select the correction, not qualification; the required step must pass."""
    reference = environment.get('GITHUB_REF', '')
    sha = environment.get('GITHUB_SHA', '')
    if (environment.get('GITHUB_REPOSITORY') != 'gazebosim-rs/gz-sim-rs'
            or environment.get('GITHUB_EVENT_NAME') != 'push'
            or not (reference == 'refs/heads/main' or reference.startswith('refs/heads/review/'))
            or not re.fullmatch('[0-9a-f]{40}', sha)):
        return False
    lineage = recovery_git(Path(root or Path.cwd()), 'rev-list', '--parents', '-n', '1', sha).decode().split()
    if lineage != [sha, RELEASE_ADMISSION_BASE]:
        return False
    changed = set(recovery_git(Path(root or Path.cwd()), 'diff-tree', '--no-commit-id',
                               '--name-only', '-r', sha).decode().splitlines())
    return {'scripts/release_guard.py', 'tests/test_release_guard.py'} <= changed


def release_admission_lookup(environment, fetch, now, *, root=None):
    repository = environment.get('GITHUB_REPOSITORY')
    reference = environment.get('GITHUB_REF', '')
    if (repository != 'gazebosim-rs/gz-sim-rs' or environment.get('GITHUB_EVENT_NAME') != 'push'
            or not (reference == 'refs/heads/main' or reference.startswith('refs/heads/review/'))
            or any(environment.get(key) for key in ('GZ_CI_PRIOR_RUN_ID', 'GZ_CI_PRIOR_RUN_ATTEMPT'))):
        return None
    root = Path(root or Path.cwd())
    sha = environment.get('GITHUB_SHA', '')
    if not re.fullmatch('[0-9a-f]{40}', sha):
        return None
    # Ordinary product development remains on the normal exact-SHA route.
    if not release_admission_candidate(environment, root):
        return None
    equivalence = release_admission_source(root, sha)
    base = '/repos/'+repository+'/actions'
    current = fetch(base+'/runs/'+environment['GITHUB_RUN_ID'])
    if (current.get('id') != int(environment['GITHUB_RUN_ID'])
            or current.get('run_attempt') != int(environment['GITHUB_RUN_ATTEMPT'])
            or current.get('head_sha') != sha or current.get('path') != WORKFLOW
            or current.get('event') != 'push' or current.get('head_branch') != reference.removeprefix('refs/heads/')
            or current.get('repository', {}).get('full_name') != repository
            or current.get('head_repository', {}).get('full_name') != repository):
        raise ValueError('release admission current hosted identity differs')
    original = fetch(base+'/runs/'+str(RELEASE_ADMISSION_RUN))
    if (original.get('id') != RELEASE_ADMISSION_RUN or original.get('run_attempt') != 1
            or not review_run(original, current, repository, RELEASE_ADMISSION_BASE, per_job=True)):
        raise ValueError('release admission original full review differs')
    jobs = fetch(base+f'/runs/{RELEASE_ADMISSION_RUN}/attempts/1/jobs?per_page=100')
    artifacts = fetch(base+f'/runs/{RELEASE_ADMISSION_RUN}/artifacts?per_page=100')
    if not complete_proof(original, jobs, artifacts, RELEASE_ADMISSION_BASE,
                          now() if callable(now) else now, timestamp(current['created_at']), per_job=True):
        raise ValueError('release admission original qualification is incomplete')
    return dict(original, release_admission=equivalence)


def release_admission_checks(environment):
    """Fresh tooling regressions and real hosted admission, never product tests."""
    root = Path(__file__).resolve().parents[1]
    if not release_admission_candidate(environment, root):
        return
    if environment.get('RELEASE_TOOLING_SELECTED') != 'true':
        raise ValueError('bounded release admission selection failed; full product fallback refused')
    proof = release_admission_lookup(environment, api_fetcher(environment), lambda: datetime.now(timezone.utc), root=root)
    if proof is None:
        raise ValueError('bounded release admission qualification absent')
    print('Authenticated unchanged product qualification at '+RELEASE_ADMISSION_BASE+' from run '+str(RELEASE_ADMISSION_RUN)+'/1', flush=True)
    if environment.get('CHECK_NAME') != 'verify-ordinary':
        return
    import profile_process
    deadline = min(profile_process.start_budget(environment), time.monotonic()+150)
    env = dict(environment, GZ_VERIFY_DEADLINE=str(deadline))
    commands = [
        [sys.executable, '-m', 'unittest', 'discover', '-s', 'tests', '-p', 'test_release_guard.py'],
        [sys.executable, '-m', 'unittest', 'discover', '-s', 'tests', '-p', 'test_staged_reuse.py', '-k', 'ReleaseAdmission'],
        [sys.executable, '-m', 'unittest', 'discover', '-s', 'tests', '-p', 'test_ci_qualification_reuse.py', '-k', 'ReleaseAdmission'],
        [sys.executable, 'scripts/release_guard.py', '--tag', 'v2.2.0', '--downstream-run', '51246213244'],
    ]
    with tempfile.TemporaryDirectory(prefix='gz-admission-checks-') as directory:
        for index, command in enumerate(commands):
            result = profile_process.run(command, cwd=root, env=env, directory=directory,
                label='check-'+str(index), timeout=min(60, profile_process.remaining_budget(env, 10)),
                termination_grace=2, output_limit=16*1024**2, supervisor_deadline=deadline)
            print(result.stdout, end='', flush=True)
            print(result.stderr, end='', file=sys.stderr, flush=True)
            result.check_returncode()
    print('Fresh release admission regressions and hosted tag admission passed; product checks retained at '+RELEASE_ADMISSION_BASE)


def completed_build_report(report, deadline):
    """Only a returned/reaped guardian child permits saving compiler products.

    Exit1 can include an orderly internal budget failure; it is NOT a pass.
    An outer guardian timeout/signal never supplies this completed exit receipt.
    """
    code = report.get('actual_exit_code')
    if (type(code) is not int or code not in (0, 1) or report.get('deadline') != deadline
            or report.get('invocation_returned') is not True
            or report.get('child_reaped') is not True):
        return False
    if code == 0:
        return (report.get('state') == 'passed' and report.get('passed') is True
                and report.get('error') is None)
    error = report.get('error')
    return (report.get('state') == 'failed' and report.get('passed') is False
            and isinstance(error, str) and error.startswith('CalledProcessError(1, '))


MAX_CACHE_EXECUTABLE_BYTES = 32*1024**3
# Raw archive-selection ceilings, not compressed repository quota guarantees.
# Current suite graphs fit H6GiB; R8GiB retains more current roots than the old3GiB.
CACHE_ELF_BYTES = 8*1024**3
CACHE_HEADLESS_ELF_BYTES = 6*1024**3
CACHE_ELF_PRIORITY = (r'local_robot_foundations', r'terrain_walk', r'serial.*',
                      r'gz_physics.*', r'gz_sim_cli', r'gz-sim-rs', r'gz-render-worker',
                      r'no_native_backends', r'rgb_camera')
SOURCE_TIMES = '.source-times.json'
SOURCE_PENDING = 'gz-cache-source-times.json'
SCHEMA_ROOT = 'crates/gz-sim-proto/schemas'
SCHEMA_GUARDS = ('crates/gz-sim-proto/build.rs', 'crates/gz-sim-proto/schema-source.json',
                 SCHEMA_ROOT + '/manifest.json')


def source_time_locations(environment, root):
    """This hook applies only to a new mutable Actions checkout, never a worktree."""
    root = Path(root).resolve()
    base = Path(environment['GZ_VERIFY_BUILD_CACHE'])
    git = root / '.git'
    if (environment.get('GITHUB_ACTIONS') != 'true'
            or environment.get('GZ_CACHE_MUTABLE_CHECKOUT') != '1'
            or Path(environment['GITHUB_WORKSPACE']) != root
            or not base.is_absolute() or base.resolve() != base):
        raise ValueError('source times require the explicitly mutable CI checkout')
    parent = base.parent
    info = parent.lstat()
    if (parent.resolve() != parent or not stat.S_ISDIR(info.st_mode)
            or info.st_uid != os.getuid() or info.st_mode & 0o022):
        raise ValueError('unsafe compiler-cache parent')
    base.mkdir(mode=0o700, exist_ok=True)
    for path in (root, git, base):
        info = path.lstat()
        if (path.resolve() != path or not stat.S_ISDIR(info.st_mode)
                or info.st_uid != os.getuid() or info.st_mode & 0o022):
            raise ValueError('unsafe mutable checkout or compiler cache')
    return root, base / SOURCE_TIMES, git / SOURCE_PENDING


def source_time_read(path):
    before = path.lstat()
    stamp = lambda s: (s.st_dev, s.st_ino, s.st_uid, s.st_mode, s.st_nlink,
                       s.st_size, s.st_mtime_ns, s.st_ctime_ns)
    if (path.resolve() != path or not stat.S_ISREG(before.st_mode)
            or before.st_uid != os.getuid() or before.st_nlink != 1
            or stat.S_IMODE(before.st_mode) != 0o600 or before.st_size > 8*1024**2):
        raise ValueError('unsafe source timestamp context')
    with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW), 'rb') as stream:
        if stamp(os.fstat(stream.fileno())) != stamp(before):
            raise ValueError('source timestamp context descriptor changed')
        raw = stream.read(8*1024**2 + 1)
        if stamp(os.fstat(stream.fileno())) != stamp(before) or stamp(path.lstat()) != stamp(before):
            raise ValueError('source timestamp context changed')
    result = json.loads(raw)
    if (not isinstance(result, dict) or set(result) != {'schema', 'root', 'files', 'published_ns'} or result['schema'] != 1
            or not isinstance(result['files'], dict) or not 0 < len(result['files']) <= 100000):
        raise ValueError('invalid source timestamp context')
    published = result['published_ns']
    if published is not None and (type(published) is not int or not 0 < published <= time.time_ns()):
        raise ValueError('invalid source timestamp publication')
    for name, card in result['files'].items():
        if (not isinstance(name, str) or not name or Path(name).is_absolute()
                or '..' in Path(name).parts or str(Path(name)) != name
                or not isinstance(card, dict) or set(card) != {'sha256', 'bytes', 'mode', 'mtime_ns'}
                or not isinstance(card.get('sha256'), str)
                or not re.fullmatch('[0-9a-f]{64}', card['sha256'])
                or type(card.get('bytes')) is not int or not 0 <= card['bytes'] <= 512*1024**2
                or type(card.get('mtime_ns')) is not int or not 0 < card['mtime_ns'] <= time.time_ns()
                or type(card.get('mode')) is not int or card['mode'] not in (0o644, 0o755)):
            raise ValueError('invalid source timestamp entry')
    return result


def source_time_write(path, value, *, exclusive):
    body = (json.dumps(value, sort_keys=True) + '\n').encode()
    if len(body) > 8*1024**2:
        raise ValueError('source timestamp context exceeds bound')
    if exclusive:
        descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
        with os.fdopen(descriptor, 'wb') as stream:
            stream.write(body)
    else:
        descriptor, temporary = tempfile.mkstemp(prefix='.source-times-', dir=path.parent)
        try:
            with os.fdopen(descriptor, 'wb') as stream:
                stream.write(body)
            os.replace(temporary, path)
        finally:
            if os.path.lexists(temporary):
                os.unlink(temporary)


def source_time_inventory(root, deadline, *, entries=None, algorithm="sha1"):
    # Git supplies the exact clean input set; ignored output, .git and caches
    # cannot become source inputs. No package fingerprint or output is edited.
    import subprocess
    if time.monotonic() >= deadline:
        raise ValueError('source timestamp scan exhausted budget')
    if entries is None:
        if (root / '.git/index').stat().st_size > 16*1024**2:
            raise ValueError('source index exceeds bound')
        result = subprocess.run(['git', 'ls-files', '--stage', '-z'], cwd=root,
                                check=True, capture_output=True, timeout=max(.1, min(10, deadline-time.monotonic())))
        if result.stderr:
            raise ValueError('source index output exceeds bound')
        entries = result.stdout
    if not isinstance(entries, bytes) or len(entries) > 16*1024**2 or algorithm not in ('sha1', 'sha256'):
        raise ValueError('source index output exceeds bound')
    cards = {}; total = 0
    for entry in entries.split(b'\0'):
        if time.monotonic() >= deadline:
            raise ValueError('source timestamp scan exhausted budget')
        if not entry:
            continue
        header, encoded = entry.split(b'\t', 1)
        mode, blob, stage = header.split()
        name = encoded.decode('utf8'); relative = Path(name)
        if (mode not in (b'100644', b'100755') or stage != b'0'
                or relative.is_absolute() or '..' in relative.parts or str(relative) != name
                or len(cards) >= 100000 or name in cards):
            raise ValueError('unsupported source index entry')
        path = root / name; before = path.lstat()
        if (path.resolve() != path or not stat.S_ISREG(before.st_mode)
                or before.st_uid != os.getuid() or before.st_nlink != 1
                or stat.S_IMODE(before.st_mode) != int(mode, 8) & 0o777
                or before.st_size > 512*1024**2):
            raise ValueError('unsafe indexed source')
        stamp = lambda s: (s.st_dev, s.st_ino, s.st_uid, s.st_mode, s.st_nlink,
                           s.st_size, s.st_mtime_ns, s.st_ctime_ns)
        digest = hashlib.sha256(); git_blob = hashlib.new(algorithm, b'blob '+str(before.st_size).encode()+b'\0')
        with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW), 'rb') as stream:
            if stamp(os.fstat(stream.fileno())) != stamp(before):
                raise ValueError('source descriptor changed')
            while chunk := stream.read(1024**2):
                total += len(chunk)
                if total > 1024**3 or time.monotonic() >= deadline:
                    raise ValueError('source timestamp scan exceeded bound')
                digest.update(chunk); git_blob.update(chunk)
            if stamp(os.fstat(stream.fileno())) != stamp(before) or stamp(path.lstat()) != stamp(before):
                raise ValueError('source changed during timestamp inventory')
        if git_blob.hexdigest().encode() != blob:
            raise ValueError('mutable checkout differs from Git index')
        cards[name] = dict(sha256=digest.hexdigest(), bytes=before.st_size,
                           mode=stat.S_IMODE(before.st_mode), mtime_ns=before.st_mtime_ns)
    if not cards:
        raise ValueError('empty source timestamp inventory')
    return dict(schema=1, root=str(root), files=cards, published_ns=None)


def schema_directory_times(root, current, previous, deadline):
    """Derive times for unchanged canonical inputs, never claim old directory modes."""
    if previous is None:
        return []
    same = lambda a, b: a is not None and b is not None and all(
        a[key] == b[key] for key in ('sha256', 'bytes', 'mode'))
    if any(not same(current['files'].get(name), previous['files'].get(name)) for name in SCHEMA_GUARDS):
        return []  # Legacy/changed generator or policy keeps the new directory times.
    selected = {n: c for n, c in current['files'].items() if n.startswith(SCHEMA_ROOT + '/')}
    old = {n: c for n, c in previous['files'].items() if n.startswith(SCHEMA_ROOT + '/')}
    if not selected or set(selected) != set(old) or any(not same(c, old[n]) for n, c in selected.items()):
        return []
    derived = max(c['mtime_ns'] for c in old.values())
    if not 0 < derived <= previous['published_ns']:
        raise ValueError('schema input time postdates authenticated cache publication')

    def checked_bytes(name):
        if time.monotonic() >= deadline:
            raise ValueError('schema directory scan exhausted budget')
        path = root / name; before = path.lstat(); expected = current['files'][name]
        identity = lambda s: (s.st_dev, s.st_ino, s.st_uid, s.st_mode, s.st_nlink,
                              s.st_size, s.st_mtime_ns, s.st_ctime_ns)
        if (path.resolve() != path or not stat.S_ISREG(before.st_mode) or before.st_uid != os.getuid()
                or before.st_nlink != 1 or before.st_size != expected['bytes']
                or before.st_size > 2*1024**2 or stat.S_IMODE(before.st_mode) != expected['mode']):
            raise ValueError('unsafe canonical schema input')
        with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW), 'rb') as stream:
            if identity(os.fstat(stream.fileno())) != identity(before):
                raise ValueError('schema input descriptor changed')
            raw = stream.read(2*1024**2 + 1)
            if (identity(os.fstat(stream.fileno())) != identity(before)
                    or identity(path.lstat()) != identity(before)
                    or hashlib.sha256(raw).hexdigest() != expected['sha256']):
                raise ValueError('canonical schema input changed')
        return raw

    policy = json.loads(checked_bytes(SCHEMA_GUARDS[1]))
    manifest_raw = checked_bytes(SCHEMA_GUARDS[2]); manifest = json.loads(manifest_raw)
    if (policy.get('schema_count') != 216 or len(manifest.get('schemas', [])) != 216
            or hashlib.sha256(manifest_raw).hexdigest() != policy.get('manifest_sha256')):
        return []
    canonical = {SCHEMA_GUARDS[2]}
    for row in manifest['schemas']:
        name = row.get('path', '')
        if not isinstance(name, str):
            return []
        relative = Path(name)
        if (not name.startswith('schemas/gz/msgs/')
                or relative.suffix != '.proto' or '..' in relative.parts or relative.is_absolute()
                or '\\' in name or relative.as_posix() != name or 'crates/gz-sim-proto/' + name in canonical):
            return []
        full = 'crates/gz-sim-proto/' + name
        if full not in selected or selected[full]['sha256'] != row.get('sha256'):
            return []
        canonical.add(full)
    if canonical != set(selected):
        return []
    directories = {SCHEMA_ROOT}
    for name in canonical:
        parent = Path(name).parent
        while parent.as_posix().startswith(SCHEMA_ROOT):
            directories.add(parent.as_posix()); parent = parent.parent
    found = set(); plan = []
    def walk(name):
        if time.monotonic() >= deadline or len(found) >= 4096:
            raise ValueError('schema directory scan exceeded bound')
        path = root / name; before = path.lstat()
        if (name not in directories or path.resolve() != path or not stat.S_ISDIR(before.st_mode)
                or before.st_uid != os.getuid() or stat.S_IMODE(before.st_mode) not in (0o700, 0o755)):
            raise ValueError('unsafe or undeclared schema directory')
        found.add(name); plan.append((path, before, derived))
        with os.scandir(path) as entries:
            ordered = []
            for entry in entries:
                if len(ordered) >= 4096 or time.monotonic() >= deadline:
                    raise ValueError('schema directory entry bound exceeded')
                ordered.append(entry.name)
            for entry_name in sorted(ordered):
                child = name + '/' + entry_name
                if child in directories:
                    walk(child)
                elif child in canonical:
                    checked_bytes(child); found.add(child)
                else:
                    raise ValueError('unknown physical schema entry')
        after = path.lstat()
        if (before.st_dev, before.st_ino, before.st_mode, before.st_mtime_ns, before.st_ctime_ns) != (
                after.st_dev, after.st_ino, after.st_mode, after.st_mtime_ns, after.st_ctime_ns):
            raise ValueError('schema directory changed during inventory')
    walk(SCHEMA_ROOT)
    if found != directories | canonical:
        raise ValueError('physical canonical schema closure differs')
    return plan


def restore_source_times(environment, root=Path('.')):
    root, cached, pending = source_time_locations(environment, root)
    outer = float(environment['GZ_VERIFY_DEADLINE'])
    if not math.isfinite(outer) or time.monotonic() >= outer-120:
        raise ValueError('source timestamp work has no budget')
    deadline = min(time.monotonic()+30, outer-120)
    return _restore_source_times(root, cached, pending, deadline, source_time_inventory)


def _restore_source_times(root, cached, pending, deadline, inventory):
    """Internal input-time primitive; callers authenticate their own filesystem admission."""
    if os.path.lexists(pending):
        raise ValueError('prebuild source timestamp snapshot already exists')
    current = inventory(root, deadline)
    previous = source_time_read(cached) if os.path.lexists(cached) else None
    if previous is not None and (previous['root'] != str(root) or type(previous['published_ns']) is not int):
        raise ValueError('cached source root or completed publication differs')
    directories = schema_directory_times(root, current, previous, deadline)
    # Validate the complete plan before changing any time. Equal-size content
    # changes with an old timestamp must never masquerade as fresh Cargo input.
    restore = []
    for name, card in current['files'].items():
        old = previous['files'].get(name) if previous else None
        if old is not None and all(card[key] == old[key] for key in ('sha256', 'bytes', 'mode')):
            restore.append((name, old['mtime_ns']))
        elif previous is not None and card['mtime_ns'] <= previous['published_ns']:
            # Cargo compares inputs with dep-info/build completion, not merely
            # with their old source time. A changed input must postdate the
            # completed cache publication or refuse this optimization entirely.
            raise ValueError('changed source has a non-newer cached timestamp/publication')
    for name, mtime in restore:
        path = root / name; before = path.lstat(); card = current['files'][name]
        stamp = lambda value: (value.st_dev, value.st_ino, value.st_uid, value.st_mode,
                               value.st_nlink, value.st_size, value.st_mtime_ns, value.st_ctime_ns)
        descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
        with os.fdopen(descriptor, 'rb') as stream:
            if (stamp(os.fstat(stream.fileno())) != stamp(before)
                    or before.st_mtime_ns != card['mtime_ns']):
                raise ValueError('source changed before timestamp restore')
            digest = hashlib.sha256()
            while chunk := stream.read(1024**2):
                if time.monotonic() >= deadline:
                    raise ValueError('source timestamp restore exhausted budget')
                digest.update(chunk)
            if (digest.hexdigest() != card['sha256']
                    or stamp(os.fstat(stream.fileno())) != stamp(before)
                    or stamp(path.lstat()) != stamp(before)):
                raise ValueError('source changed before timestamp restore')
            os.utime(stream.fileno(), ns=(before.st_atime_ns, mtime))
            if os.fstat(stream.fileno()).st_mtime_ns != mtime:
                raise ValueError('restored source timestamp was not retained exactly')
            if (path.lstat().st_dev, path.lstat().st_ino) != (before.st_dev, before.st_ino):
                raise ValueError('source replaced during timestamp restore')
        current['files'][name]['mtime_ns'] = mtime
    for path, before, derived in directories:
        if time.monotonic() >= deadline:
            raise ValueError('schema directory normalization exhausted budget')
        identity = lambda s: (s.st_dev, s.st_ino, s.st_uid, s.st_mode, s.st_mtime_ns, s.st_ctime_ns)
        descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        try:
            if identity(os.fstat(descriptor)) != identity(before) or identity(path.lstat()) != identity(before):
                raise ValueError('schema directory changed before normalization')
            os.utime(descriptor, ns=(before.st_atime_ns, derived))
            after = os.fstat(descriptor)
            if after.st_mtime_ns != derived or (after.st_dev, after.st_ino) != (before.st_dev, before.st_ino):
                raise ValueError('derived schema directory time was not retained')
        finally:
            os.close(descriptor)
    closed_directories = schema_directory_times(root, current, previous, deadline)
    if ([p for p, _, _ in closed_directories] != [p for p, _, _ in directories]
            or any(info.st_mtime_ns != derived for _, info, derived in closed_directories)):
        raise ValueError('schema directory closure changed during normalization')
    if inventory(root, deadline) != current or time.monotonic() >= deadline:
        raise ValueError('source changed while restoring timestamps')
    source_time_write(pending, current, exclusive=True)
    print(f'Compiler source times: authenticated {len(restore)} unchanged inputs; fresh checks and RAW still required.')
    print(f'Canonical schema directories: {len(directories)} derived times; no historical directory modes claimed.')
    return current


def _source_times_after_build(root, pending, deadline, inventory):
    initial = source_time_read(pending)
    current = inventory(root, deadline)
    if current != initial or time.monotonic() >= deadline:
        raise ValueError('source changed after prebuild timestamp snapshot')
    return current


def save_source_times(environment, root):
    root, cached, pending = source_time_locations(environment, root)
    outer = float(environment['GZ_VERIFY_DEADLINE'])
    if not math.isfinite(outer) or time.monotonic() >= outer-120:
        raise ValueError('source timestamp save has no budget')
    deadline = min(time.monotonic()+30, outer-120)
    current = _source_times_after_build(root, pending, deadline, source_time_inventory)
    current['published_ns'] = time.time_ns()  # Publication follows the completed guardian/build.
    source_time_write(cached, current, exclusive=False)


def current_coverage_executables(environment, report, root, selected, scan_deadline):
    """Bind archive eligibility to the current completed coverage Cargo graph."""
    check = environment.get('CHECK_NAME')
    if check == 'verify-ordinary':
        return None
    roles = {'verify-core-inputs': ('headless', '--ci-headless-core'),
             'verify-core-renderer': ('renderer', '--ci-renderer-core'),
             'verify-renderer': ('renderer', '--renderer-companion')}
    if check not in roles:
        raise ValueError('unknown compiler-cache role')
    profile, flag = roles[check]
    run, attempt = environment.get('GITHUB_RUN_ID', ''), environment.get('GITHUB_RUN_ATTEMPT', '')
    if not all(re.fullmatch(r'[1-9][0-9]*', value) for value in (run, attempt)):
        raise ValueError('invalid current compiler-cache run identity')
    run_name = f'profiles-ci-{run}-{attempt}'
    script = root / 'scripts/verify.py'
    if (environment.get('GZ_CI_RUN_NAME') != run_name
            or report.get('command') != [sys.executable, str(script), flag, '--ci-run-name', run_name,
                                      *ci_shard_arguments(environment)]
            or report.get('verifier_sha256') != hashlib.sha256(script.read_bytes()).hexdigest()):
        raise ValueError('compiler-cache graph differs from current Source/role/run')
    path = root / 'artifacts/coverage' / run_name / profile / (profile + '-build.stdout')
    before = path.lstat()
    stamp = lambda v: (v.st_dev, v.st_ino, v.st_uid, v.st_mode, v.st_nlink,
                       v.st_size, v.st_mtime_ns, v.st_ctime_ns)
    deadline = float(environment['GZ_VERIFY_DEADLINE'])
    began = deadline - int(environment['GZ_VERIFY_WORK_SECONDS'])
    earliest = time.time() - max(0, time.monotonic() - began)
    if (path.resolve() != path or not stat.S_ISREG(before.st_mode)
            or before.st_uid != os.getuid() or before.st_nlink != 1
            or before.st_mode & 0o022 or not 0 < before.st_size <= 32*1024**2
            or not math.isfinite(deadline) or before.st_mtime < earliest - 1):
        raise ValueError('unsafe or stale current Cargo graph')
    with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW), 'rb') as source:
        if stamp(os.fstat(source.fileno())) != stamp(before):
            raise ValueError('current Cargo graph descriptor changed')
        raw = source.read(32*1024**2 + 1)
        if (len(raw) != before.st_size or stamp(os.fstat(source.fileno())) != stamp(before)
                or stamp(path.lstat()) != stamp(before) or time.monotonic() >= scan_deadline):
            raise ValueError('current Cargo graph changed or exceeded bound')
    events = []
    for line in raw.splitlines():
        if line.startswith(b'{'):
            if len(events) >= 20000 or time.monotonic() >= scan_deadline:
                raise ValueError('current Cargo graph event budget exceeded')
            events.append(json.loads(line))
    terminal = {'reason': 'build-finished', 'success': True}
    if (not events or len(events) > 20000 or events[-1] != terminal
            or [row for row in events if isinstance(row, dict) and row.get('reason') == 'build-finished'] != [terminal]):
        raise ValueError('current Cargo graph has no unique successful footer')
    lane = selected / ('coverage-' + profile)
    paths, inodes = set(), set()
    owned_source = False
    for row in events:
        if time.monotonic() >= scan_deadline:
            raise ValueError('current Cargo graph admission exhausted budget')
        if not isinstance(row, dict) or row.get('reason') != 'compiler-artifact' or not row.get('executable'):
            continue
        executable = Path(row['executable'])
        filenames = row.get('filenames', [])
        if (not executable.is_absolute() or executable.resolve() != executable
                or not executable.is_relative_to(lane) or str(executable) not in filenames):
            raise ValueError('foreign current Cargo executable')
        for name in [str(executable), *filenames]:
            output = Path(name)
            if not output.is_absolute() or output.resolve() != output or not output.is_relative_to(lane):
                raise ValueError('foreign current Cargo output')
            info = output.lstat()
            if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o022:
                raise ValueError('unsafe current Cargo output')
            paths.add(output)
            # A direct Cargo binary may hardlink its deps output. Keep aliases
            # of this exact current inode, never a guessed target-name match.
            inodes.add((info.st_dev, info.st_ino))
        manifest = Path(row.get('manifest_path', ''))
        source = Path(row.get('target', {}).get('src_path', ''))
        if (manifest.is_absolute() and manifest.is_relative_to(root)
                and source.is_absolute() and source.is_relative_to(root)):
            owned_source = True
    if not paths or not owned_source:
        raise ValueError('current Cargo graph lacks checkout-owned outputs')
    return lane, paths, inodes


def build_cache_tar_options(environment, report, root=Path('.')):
    """Filter save contents without changing cache paths/version or moving bytes."""
    if environment.get('TAR_OPTIONS'):
        raise ValueError('foreign TAR_OPTIONS refused')
    workspace = Path(environment['GITHUB_WORKSPACE'])
    if (not workspace.is_absolute() or workspace.resolve() != workspace
            or workspace != Path(root).resolve()
            or not re.fullmatch(r'/[A-Za-z0-9_./-]+', str(workspace))):
        raise ValueError('compiler-cache workspace differs from trusted Source root')
    base = Path(environment['GZ_VERIFY_BUILD_CACHE'])
    selected = Path(report['build_cache_namespace'])
    # GNU tar treats exclusions as patterns and TAR_OPTIONS as option words.
    # Reject ambiguous paths instead of adding quoting or glob interpretation.
    if (not base.is_absolute() or base.resolve() != base
            or not re.fullmatch(r'/[A-Za-z0-9_./-]+', str(base))
            or selected.parent != base or selected.resolve() != selected
            or not re.fullmatch(r'[0-9a-f]{64}', selected.name)):
        raise ValueError('unsafe or mismatched compiler-cache namespace')
    def owned(info, directory):
        return ((stat.S_ISDIR(info.st_mode) if directory else stat.S_ISREG(info.st_mode))
                and info.st_uid == os.getuid() and not info.st_mode & 0o022
                and (directory or info.st_nlink == 1))
    if not owned(base.lstat(), True):
        raise ValueError('unsafe compiler-cache base')
    # The pinned action's resolvePaths writes workspace-relative tar members,
    # even when createTar executes in a separate archive directory. Keep the
    # exclusion-list filename absolute; its patterns use that member namespace.
    def member(path):
        return os.path.relpath(path, workspace)

    def control_path(line):
        if (not re.fullmatch(r'[A-Za-z0-9_./-]+', line)
                or os.path.normpath(line) != line):
            raise ValueError('invalid prior compiler-cache exclusion control')
        path = Path(line) if Path(line).is_absolute() else workspace / line
        path = Path(os.path.abspath(path))
        if path.resolve() != path or not path.is_relative_to(base):
            raise ValueError('prior compiler-cache exclusion control escapes base')
        return path

    excluded = []
    selected_seen = lock_seen = False
    for count, entry in enumerate(base.iterdir(), 1):
        if count > 128:
            raise ValueError('compiler-cache namespace inventory exceeds bound')
        info = entry.lstat()
        if entry.name == SOURCE_TIMES:
            source_time_read(entry)
            continue
        if entry.name == '.lock':
            if not owned(info, False):
                raise ValueError('unsafe compiler-cache lock')
            lock_seen = True
            continue
        if (not re.fullmatch(r'[0-9a-f]{64}', entry.name)
                or not owned(info, True) or entry.resolve() != entry):
            raise ValueError('unknown or unsafe compiler-cache entry')
        if entry == selected:
            selected_seen = True
        else:
            excluded.append(member(entry))
    if not selected_seen or not lock_seen:
        raise ValueError('admitted compiler namespace or base lock is absent')

    # Retain only the expensive CLI/physics ELF roots within a deterministic
    # byte budget. Other final outputs may relink; all libraries remain cached.
    # Nothing is removed from the physical target or from retained evidence.
    # Only the three Cargo output directories below are inspected; debug/build
    # is deliberately retained, including its executable build scripts.
    scan_started = time.monotonic()
    scan_deadline = min(scan_started + 20,
                        float(environment.get('GZ_VERIFY_DEADLINE', scan_started + 141)) - 120)
    current_graph = current_coverage_executables(environment, report, workspace, selected, scan_deadline)
    entries = executable_count = executable_bytes = 0
    executables = {}
    def inventory(directory):
        nonlocal entries
        if directory.resolve() != directory or not owned(directory.lstat(), True):
            raise ValueError('unsafe compiler-cache output directory')
        with os.scandir(directory) as scan:
            for count, item in enumerate(scan, 1):
                entries += 1
                if time.monotonic() >= scan_deadline:
                    raise ValueError('compiler-cache scan exhausted save headroom')
                if count > 50000 or entries > 200000:
                    raise ValueError('compiler-cache output inventory exceeds bound')
                path = Path(item.path)
                info = path.lstat()
                if (not re.fullmatch(r'/[A-Za-z0-9_./-]+', str(path))
                        or path.resolve() != path
                        or not (owned(info, True)
                                or (stat.S_ISREG(info.st_mode) and info.st_uid == os.getuid()
                                    and not info.st_mode & 0o022 and info.st_nlink >= 1))):
                    raise ValueError('unknown or unsafe compiler-cache output entry')
                yield path, info

    for lane, lane_info in inventory(selected):
        if re.fullmatch(r'\.cache-save-excludes-[a-z0-9_]{8}\.txt', lane.name):
            if (not owned(lane_info, False) or stat.S_IMODE(lane_info.st_mode) != 0o600
                    or not 0 < lane_info.st_size <= 512 * 1024):
                raise ValueError('unsafe prior compiler-cache exclusion control')
            identity = lambda value: (value.st_dev, value.st_ino, value.st_uid,
                                      value.st_mode, value.st_nlink, value.st_size,
                                      value.st_mtime_ns, value.st_ctime_ns)
            with os.fdopen(os.open(lane, os.O_RDONLY | os.O_NOFOLLOW), 'rb') as stream:
                if identity(os.fstat(stream.fileno())) != identity(lane_info):
                    raise ValueError('compiler-cache control descriptor changed')
                body = stream.read(512 * 1024 + 1)
                if (identity(os.fstat(stream.fileno())) != identity(lane_info)
                        or identity(lane.lstat()) != identity(lane_info)):
                    raise ValueError('compiler-cache control changed')
            lines = body.decode('ascii').splitlines()
            if len(body) != lane_info.st_size or not body.endswith(b'\n') or not lines:
                raise ValueError('invalid prior compiler-cache exclusion control')
            paths = [control_path(line) for line in lines]
            if lane not in paths:
                raise ValueError('invalid prior compiler-cache exclusion control identity')
            # Old absolute and new relative lists are authenticated as controls;
            # neither one's contents are applied to this freshly computed save.
            excluded.append(member(lane))
            continue
        if not re.fullmatch(r'[a-z][a-z0-9-]*', lane.name) or not stat.S_ISDIR(lane_info.st_mode):
            raise ValueError('unknown compiler-cache lane')
        debug = lane / 'debug'
        if not debug.exists() and not debug.is_symlink():
            continue
        directories = [debug]
        for name in ('deps', 'examples'):
            child = debug / name
            if child.exists() or child.is_symlink():
                directories.append(child)
        for directory in directories:
            for path, info in inventory(directory):
                if (stat.S_ISDIR(info.st_mode) or path.suffix in ('.so', '.o', '.rlib', '.rmeta')
                        or not info.st_mode & 0o111):
                    continue
                fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
                identity = lambda value: (value.st_dev, value.st_ino, value.st_uid,
                                          value.st_mode, value.st_nlink, value.st_size,
                                          value.st_mtime_ns, value.st_ctime_ns)
                with os.fdopen(fd, 'rb') as stream:
                    if identity(os.fstat(stream.fileno())) != identity(info):
                        raise ValueError('compiler-cache executable descriptor changed')
                    magic = stream.read(4)
                    if (identity(os.fstat(stream.fileno())) != identity(info)
                            or identity(path.lstat()) != identity(info)):
                        raise ValueError('compiler-cache executable changed')
                if magic == b'\x7fELF':
                    executable_count += 1
                    executable_bytes += info.st_size
                    if (info.st_size > 512*1024**2 or executable_bytes > MAX_CACHE_EXECUTABLE_BYTES):
                        raise ValueError('compiler-cache executable bytes exceed bound')
                    if executable_count > 1500:
                        raise ValueError('compiler-cache executable inventory exceeds bound')
                    if (current_graph is not None and path.is_relative_to(current_graph[0])
                            and path not in current_graph[1]
                            and (info.st_dev, info.st_ino) not in current_graph[2]):
                        excluded.append(member(path))
                        continue
                    name = re.sub(r'-[0-9a-f]{16}$', '', path.name)
                    priority = next((i for i, pattern in enumerate(CACHE_ELF_PRIORITY)
                                     if re.fullmatch(pattern, name)), None)
                    # Cargo hardlinks direct binaries/examples to their hashed
                    # outputs. GNU tar stores one body for that inode. Select
                    # all eligible aliases together and charge the body once;
                    # dropping either alias can force Cargo to relink it.
                    key = (info.st_dev, info.st_ino)
                    rank = (priority is None, priority or 0, info.st_size, str(path))
                    group = executables.setdefault(key, [rank, info.st_size, []])
                    if group[1] != info.st_size:
                        raise ValueError('compiler-cache hardlink size changed')
                    group[0] = min(group[0], rank)
                    group[2].append(path)

    retained_bytes = 0
    budget = CACHE_ELF_BYTES
    if environment.get('CHECK_NAME') == 'verify-ordinary':
        budget = min(budget, 256*1024**2)
    elif environment.get('CHECK_NAME') == 'verify-core-inputs':
        budget = min(budget, CACHE_HEADLESS_ELF_BYTES)
    for _, size, paths in sorted(executables.values(), key=lambda row: row[0]):
        if retained_bytes + size > budget:
            excluded.extend(member(path) for path in paths)
        else:
            retained_bytes += size

    # Keep TAR_OPTIONS short even for 1500 long absolute executable names.
    # Exclusive0600 creation refuses pre-existing content; the list excludes
    # itself so it cannot accumulate or alter the v1 archive path contract.
    descriptor, filename = tempfile.mkstemp(prefix='.cache-save-excludes-', suffix='.txt', dir=selected)
    exclusion_file = Path(filename)
    try:
        options = '--exclude-from=' + str(exclusion_file)
        if len(options.encode()) > 32768 or time.monotonic() >= scan_deadline:
            raise ValueError('compiler-cache exclusion option or scan exceeds bound')
        lines = sorted([*excluded, member(exclusion_file)])
        body = ('\n'.join(lines) + '\n').encode('ascii')
        if len(body) > 512 * 1024:
            raise ValueError('compiler-cache exclusions exceed bound')
        with os.fdopen(descriptor, 'wb') as stream:
            descriptor = None
            stream.write(body)
        if time.monotonic() >= scan_deadline:
            raise ValueError('compiler-cache scan exhausted save headroom after control write')
        return options
    except BaseException:
        if descriptor is not None:
            os.close(descriptor)
        exclusion_file.unlink()
        raise


def build_cache_admission(environment, root=Path('.')):
    safe = False
    tar_options = ''
    try:
        if (environment.get('GITHUB_EVENT_NAME') in ('push', 'workflow_dispatch')
                and environment.get('GITHUB_REPOSITORY')
                and environment.get('GITHUB_REF', '').startswith('refs/heads/')
                and float(environment['GZ_VERIFY_DEADLINE']) - time.monotonic() > 120):
            deadline = float(environment['GZ_VERIFY_DEADLINE'])
            reports = list((root / 'artifacts/verification').glob('run-*/result.json'))
            if len(reports) == 1:
                path = reports[0].absolute()
                info = path.lstat()
                # Checkout starts clean; artifacts/evidence are never restored.
                # Bind the sole fresh guardian report to this job's deadline.
                began = deadline - int(environment['GZ_VERIFY_WORK_SECONDS'])
                age_limit = time.time() - max(0, time.monotonic() - began)
                if (path.resolve() == path and stat.S_ISREG(info.st_mode)
                        and info.st_uid == os.getuid() and not info.st_mode & 0o022
                        and info.st_size <= 65536 and info.st_mtime >= age_limit - 1):
                    report = json.loads(path.read_text())
                    script = (root / 'scripts/verify.py').resolve()
                    check = environment.get('CHECK_NAME')
                    run_name = environment.get('GZ_CI_RUN_NAME')
                    expected_name = f"profiles-ci-{environment['GITHUB_RUN_ID']}-{environment['GITHUB_RUN_ATTEMPT']}"
                    flags = {'verify-ordinary': '--ci-ordinary-core',
                             'verify-core-inputs': '--ci-headless-core',
                             'verify-core-renderer': '--ci-renderer-core',
                             'verify-renderer': '--renderer-companion'}
                    arguments = [flags.get(check, ''), '--ci-run-name', run_name,
                                 *ci_shard_arguments(environment)]
                    expected = [sys.executable, str(script), *arguments]
                    leader = check == 'verify-ordinary' or environment.get('GZ_VERIFY_CI_SHARD_INDEX') == '0'
                    safe = (leader and check in flags and run_name == expected_name and report.get('command') == expected
                            and report.get('verifier_sha256') == hashlib.sha256(script.read_bytes()).hexdigest()
                            and completed_build_report(report, deadline))
                    if safe:
                        save_source_times(environment, root)
                        tar_options = build_cache_tar_options(environment, report, root)
    except Exception:
        safe = False
    with open(environment['GITHUB_OUTPUT'], 'a') as output:
        output.write('safe=' + ('true' if safe else 'false') + '\n')
        if safe:
            output.write('tar_options=' + tar_options + '\n')
    print('Build cache only; failed checks remain failed. ' +
          ('Guardian child returned/reaped; compiler products may be saved.' if safe
           else 'No completed trusted guardian receipt; compiler cache save refused.'))


def api_fetcher(environment):
    """Bound transient GET retries by one lookup clock and the enclosing owner.

    Socket timeouts remain idle limits; the existing outer workflow/process
    watchdog is still responsible for a hard elapsed bound on a stalled read.
    """
    deadline = min(time.monotonic() + 30, float(environment.get('GZ_VERIFY_DEADLINE', 'inf')))
    token = environment['GH_TOKEN']
    opener = build_opener(NoRedirect())

    def transient(error):
        if isinstance(error, URLError):
            error = error.reason
        return (isinstance(error, (TimeoutError, ConnectionResetError, ConnectionAbortedError))
                or isinstance(error, socket.gaierror) and error.errno == socket.EAI_AGAIN)

    def fetch(path):
        request = Request('https://api.github.com' + path, headers={
            'Authorization': 'Bearer ' + token, 'Accept': 'application/vnd.github+json',
            'X-GitHub-Api-Version': '2022-11-28'})
        for attempt in range(3):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise InputProofError('api_deadline')
            try:
                with opener.open(request, timeout=min(5, remaining)) as response:
                    data = response.read(8 * 1024**2 + 1)
            except HTTPError as error:
                retryable = error.code in (500, 502, 503, 504)
                rate_limited = error.code == 429
                error.close()
                if rate_limited:
                    raise InputProofError('api_rate_limited') from None
                if not retryable:
                    raise InputProofError('api_http_refused') from None
            except (OSError, URLError) as error:
                if not transient(error):
                    raise InputProofError('api_transport_refused') from None
            else:
                if len(data) > 8 * 1024**2:
                    raise InputProofError('api_response_bounds')
                if time.monotonic() >= deadline:
                    raise InputProofError('api_deadline')
                try:
                    return json.loads(data)
                except (ValueError, UnicodeError):
                    raise InputProofError('api_response_invalid') from None
            # Retry only an explicit transport/service failure, never returned
            # JSON, a proof predicate, a redirect or any authentication refusal.
            if time.monotonic() >= deadline:
                raise InputProofError('api_deadline') from None
            if attempt == 2:
                raise InputProofError('api_transient_exhausted') from None
            delay = .25 * (attempt + 1)
            if deadline - time.monotonic() <= delay:
                raise InputProofError('api_deadline') from None
            time.sleep(delay)
    return fetch


RECOVERY_PRODUCER_SHA = '1c3a5564df3aa042ec684b8326e0446e12a13d03'
RECOVERY_PRODUCER_TREE = 'b053b12f973318ce3a8056d819758fe9edb6f043'
RECOVERY_R15_SHA = '9dd3e4cc83db3622e46433ba860d02bb6b7e05de'
RECOVERY_R15_TREE = '89a1404d19a50968134ec1253755d1107e1e7457'
RECOVERY_R15_INPUTS = ('50090190719', '1')
RECOVERY_VERIFY_SHA256 = 'bf8be695a2cc0306d78de9c142b57465c0556ad08a1bc50faf5059bc65cbd512'
RECOVERY_ALLOWED_FILES = frozenset(('.github/workflows/ci.yml',
    'scripts/ci_qualification_reuse.py', 'scripts/verify.py',
    'tests/test_ci_qualification_reuse.py', 'tests/test_staged_reuse.py', 'tests/test_ci_profile_shards.py',
    'tests/test_prepared_cli_execution.py',
    'tests/test_verification_workflow.py', 'docs/TESTING.md',
    'docs/DELIVERY_PLAN.md', 'docs/HANDOFF.md', 'planning/delivery-phases.json'))


def recovery_git(root, *arguments, data=None):
    deadline = float(os.environ['GZ_VERIFY_DEADLINE'])
    remaining = deadline - time.monotonic() - 120
    if not math.isfinite(deadline) or remaining <= 0:
        raise ValueError('recovery Git read exceeded original deadline')
    result = subprocess.run(['git', *arguments], cwd=root, input=data,
        capture_output=True, timeout=min(30, remaining))
    if result.returncode or len(result.stdout)>256*1024**2 or len(result.stderr)>1024**2:
        raise ValueError('bounded recovery Git read failed')
    return result.stdout


def recovery_verifier_policy(original, current):
    if (not isinstance(RECOVERY_VERIFY_SHA256, str)
            or hashlib.sha256(current).hexdigest()!=RECOVERY_VERIFY_SHA256):
        raise ValueError('HELD: recovery verifier is not the exact reviewed Source')
    nodes=[node for node in ast.parse(current).body
           if isinstance(node,ast.FunctionDef)and node.name=='staged_reuse_policy']
    if len(nodes)!=1:raise ValueError('maintained recovery AST policy is absent')
    namespace={'ast':ast,'copy':copy,'hashlib':hashlib}
    exec(compile(ast.Module(body=nodes,type_ignores=[]),'<reviewed recovery AST policy>','exec'),namespace)
    namespace['staged_reuse_policy'](original,current)


def recovery_source_equivalence(root, original, current):
    """Close every Git blob/mode; only reviewed pipeline changes may differ."""
    root=Path(root).resolve()
    if (recovery_git(root,'rev-parse','HEAD').decode().strip()!=current
            or recovery_git(root,'rev-parse','--show-object-format').strip()!=b'sha1'):
        raise ValueError('recovery checkout does not match the authenticated caller')
    def entries(commit):
        rows={}
        for row in recovery_git(root,'ls-tree','-rz',commit).split(b'\0'):
            if not row:continue
            meta,name=row.split(b'\t',1);mode,kind,oid=meta.split()
            path=Path(os.fsdecode(name))
            if (kind!=b'blob' or mode not in (b'100644',b'100755') or name in rows
                    or path.is_absolute() or '..'in path.parts):
                raise ValueError('unsafe recovery Git entry')
            rows[name]=(mode,oid)
        if not rows or len(rows)>50000:raise ValueError('recovery Git roster exceeds bound')
        return rows
    before,after=entries(original),entries(current)
    if set(before)!=set(after):raise ValueError('recovery added or removed Source files')
    changes={os.fsdecode(name):dict(before=[v.decode()for v in before[name]],
        after=[v.decode()for v in after[name]])for name in before if before[name]!=after[name]}
    if not changes or set(changes)-RECOVERY_ALLOWED_FILES:
        raise ValueError('recovery changed product/compiler/coverage inputs')
    old_tree=recovery_git(root,'rev-parse',original+'^{tree}').decode().strip()
    expected_tree = {RECOVERY_PRODUCER_SHA:RECOVERY_PRODUCER_TREE, RECOVERY_R15_SHA:RECOVERY_R15_TREE}.get(original)
    if expected_tree is None or old_tree!=expected_tree:
        raise ValueError('recovery producer Source is not the reviewed original')
    current_tree=recovery_git(root,'rev-parse',current+'^{tree}').decode().strip()
    # Actual bytes and executable modes must close the current committed index.
    index=recovery_git(root,'ls-files','--stage','-z')
    expected=b''.join(mode+b' '+oid+b' 0\t'+name+b'\0'for name,(mode,oid)in after.items())
    if index!=expected:raise ValueError('recovery index differs from current HEAD')
    total_bytes=0
    for name,(mode,oid)in after.items():
        if time.monotonic()>=float(os.environ['GZ_VERIFY_DEADLINE'])-120:
            raise ValueError('physical recovery closure exceeded deadline')
        path=root/os.fsdecode(name);info=path.lstat()
        if (path.resolve()!=path or not stat.S_ISREG(info.st_mode) or info.st_uid!=os.getuid()
                or bool(info.st_mode&0o111)!=(mode==b'100755') or info.st_size>64*1024**2):
            raise ValueError('unsafe physical recovery Source')
        with os.fdopen(os.open(path,os.O_RDONLY|os.O_NOFOLLOW),'rb')as stream:
            opened=os.fstat(stream.fileno())
            if (opened.st_dev,opened.st_ino,opened.st_size,opened.st_mtime_ns,opened.st_ctime_ns)!=(info.st_dev,info.st_ino,info.st_size,info.st_mtime_ns,info.st_ctime_ns):
                raise ValueError('physical recovery Source descriptor differs')
            body=stream.read(64*1024**2+1)
            if (opened.st_dev,opened.st_ino,opened.st_size,opened.st_mtime_ns,opened.st_ctime_ns)!=(
                    (ending:=os.fstat(stream.fileno())).st_dev,ending.st_ino,ending.st_size,ending.st_mtime_ns,ending.st_ctime_ns):
                raise ValueError('physical recovery Source changed through descriptor')
        total_bytes+=len(body)
        if total_bytes>256*1024**2:raise ValueError('recovery physical Source byte bound exceeded')
        closed=path.lstat()
        if (info.st_dev,info.st_ino,info.st_size,info.st_mtime_ns,info.st_ctime_ns)!=(closed.st_dev,closed.st_ino,closed.st_size,closed.st_mtime_ns,closed.st_ctime_ns):
            raise ValueError('recovery Source changed while reading')
        if hashlib.sha1(b'blob '+str(len(body)).encode()+b'\0'+body).hexdigest()!=oid.decode():
            raise ValueError('physical recovery Source differs from Git')
    old_verifier=recovery_git(root,'show',original+':scripts/verify.py')
    current_verifier=recovery_git(root,'show',current+':scripts/verify.py')
    recovery_verifier_policy(old_verifier,current_verifier)
    return dict(baseline_commit=original,baseline_tree=old_tree,candidate_commit=current,
        candidate_tree=current_tree,changes=changes,unchanged_git_entries=len(after)-len(changes),
        verifier_policy_sha256=RECOVERY_VERIFY_SHA256)


def recovery_workflow_step(source, job, name=None, command=None):
    matches=list(re.finditer(r'^  ([a-z][a-z0-9-]+):\n',source,re.M))
    jobs={m[1]:source[m.start():end]for m,end in zip(matches,[x.start()for x in matches[1:]]+[len(source)])}
    if job not in jobs:raise ValueError('original workflow job is absent')
    pieces=re.split(r'(?=^      - )',jobs[job],flags=re.M)
    found=[]
    for piece in pieces:
        if not piece.startswith('      - name: '):continue
        title=piece.splitlines()[0].split(': ',1)[1]
        if '        run: |\n'in piece:
            block=[]
            for line in piece.split('        run: |\n',1)[1].splitlines(keepends=True):
                if line.strip() and not line.startswith('          '):break
                block.append(line)
            script=textwrap.dedent(''.join(block)).strip()
        elif '        run: 'in piece:
            script=piece.split('        run: ',1)[1].splitlines()[0]
        else:continue
        if (name is None or title==name)and(command is None or script==command):found.append((title,script))
    if len(found)!=1:raise ValueError('original workflow step is absent or ambiguous')
    return found[0]


def recovery_runner_environment(raw, script, required):
    """Read only the exact runner-echoed script's generated environment block."""
    if not isinstance(raw,bytes)or not 0<len(raw)<=4*1024**2 or not raw.endswith(b'\n'):
        raise ValueError('incomplete or excessive original job log')
    decoded=raw.decode('utf-8')
    if decoded.startswith('\ufeff'):decoded=decoded[1:]
    if '\ufeff'in decoded:raise ValueError('unexpected interior original job log BOM')
    lines=[]
    for line in decoded.splitlines():
        match=re.fullmatch(r'\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d\.\d+Z (.*)',line)
        if match:lines.append(re.sub(r'\x1b\[[0-9;]*m','',match[1]))
    if not any('Cleaning up orphan processes'in line for line in lines):
        raise ValueError('original job log is truncated before runner cleanup')
    expected=script.splitlines();blocks=[]
    for i,line in enumerate(lines):
        if line!='##[group]Run '+expected[0]:continue
        end=next((j for j in range(i+1,len(lines))if lines[j]=='##[endgroup]'),None)
        if end is None:raise ValueError('original runner environment block is truncated')
        body=lines[i+1:end]
        if body[:len(expected)]!=expected:continue
        rest=body[len(expected):]
        if len(rest)<2 or not rest[0].startswith('shell: ')or rest[1]!='env:':continue
        values={}
        for item in rest[2:]:
            match=re.fullmatch(r'  ([A-Z][A-Z0-9_]*): (.*)',item)
            if not match:raise ValueError('malformed original runner environment')
            if match[1]in values and values[match[1]]!=match[2]:raise ValueError('conflicting original runner environment')
            values[match[1]]=match[2]
        if not set(required)<=set(values):raise ValueError('missing original trusted workflow output')
        blocks.append(values)
    if not blocks:raise ValueError('original runner script/environment was not observed')
    selected={key:blocks[0][key]for key in required}
    if any({key:block[key]for key in required}!=selected for block in blocks):
        raise ValueError('original trusted workflow outputs conflict')
    return selected


def api_log_fetcher(environment, *, cleanup_seconds=120, output_limit=4*1024**2):
    if (type(cleanup_seconds) is not int or cleanup_seconds < 10
            or type(output_limit) is not int or not 0 < output_limit <= 16*1024**2):
        raise ValueError('invalid job log bounds')
    inherited=float(environment['GZ_VERIFY_DEADLINE'])
    if not math.isfinite(inherited):raise ValueError('original job log deadline must be finite')
    deadline=min(time.monotonic()+30,inherited-cleanup_seconds)
    if deadline<=time.monotonic():
        raise ValueError('original job log deadline is unavailable')
    class LogNoRedirect(HTTPRedirectHandler):
        def redirect_request(self, req, fp, code, msg, headers, newurl):
            return None
    token=environment['GH_TOKEN'];opener=build_opener(LogNoRedirect())
    def read(response):
        body=bytearray()
        while True:
            if time.monotonic()>=deadline:raise TimeoutError('original job log deadline exhausted')
            chunk=response.read(65536)
            if not chunk:break
            body.extend(chunk)
            if len(body)>output_limit:raise ValueError('original job log exceeds bound')
        if time.monotonic()>=deadline:raise TimeoutError('original job log deadline exhausted')
        length=response.headers.get('Content-Length')
        if length is not None and int(length)!=len(body):raise ValueError('truncated original job log response')
        return bytes(body)
    def fetch(job):
        if type(job)is not int or job<=0:raise ValueError('invalid original job ID')
        request=Request('https://api.github.com/repos/'+environment['GITHUB_REPOSITORY']+'/actions/jobs/'+str(job)+'/logs',
            headers={'Authorization':'Bearer '+token,'Accept':'application/vnd.github+json','Accept-Encoding':'identity','X-GitHub-Api-Version':'2022-11-28'})
        remaining=deadline-time.monotonic()
        if remaining<=0:raise TimeoutError('original job log deadline exhausted')
        try:
            response=opener.open(request,timeout=min(5,remaining))
        except HTTPError as error:
            if error.code!=302:raise
            location=error.headers.get('Location','')
            error.close()
            url=urlsplit(location)
            if (url.scheme!='https' or url.username or url.password or url.fragment or url.port not in(None,443)
                    or not url.hostname or not(url.hostname.endswith('.blob.core.windows.net')or url.hostname.endswith('.actions.githubusercontent.com'))):
                raise ValueError('untrusted original job log redirect')from None
            # Never forward the GitHub bearer token to the signed storage URL.
            remaining=deadline-time.monotonic()
            if remaining<=0:raise TimeoutError('original job log deadline exhausted')
            response=opener.open(Request(location,headers={'Accept-Encoding':'identity'}),timeout=min(5,remaining))
        with response:return read(response)
    return fetch


def recovery_job_names(workflow, *, refresh=True):
    names={'verify-ordinary','verify-core','verify-renderer'}
    if refresh:
        names.add('verify-core-renderer (3)')
    else:
        expression="github.event_name == 'workflow_dispatch' && inputs.recovery_run == '50090190719' && inputs.recovery_attempt == '1' && 'verify-core-renderer (reused)' || format('verify-core-renderer ({0})', matrix.shard)"
        if workflow.splitlines().count('    name: ${{ '+expression+' }}')!=1:
            raise ValueError('R15 skipped renderer family differs from exact workflow Source')
        names.add(expression)
    for family in ('verify-core-inputs','verify-renderer-inputs'):
        expression=("github.event_name == 'workflow_dispatch' && (inputs.recovery_run != '' || inputs.recovery_attempt != '') && '"
            +family+" (reused)' || format('"+family+" ({0})', matrix.shard)")
        sections=list(re.finditer(r'^  ([a-z][a-z0-9-]+):\n',workflow,re.M))
        bodies=[workflow[m.start():end]for m,end in zip(sections,[v.start()for v in sections[1:]]+[len(workflow)])if m[1]==family]
        if len(bodies)!=1 or bodies[0].splitlines().count('    name: ${{ '+expression+' }}')!=1:
            raise ValueError('recovery skipped family name differs from exact workflow Source')
        names.add(expression)
    return names


def recovery_renderer_refresh(environment,fetch,current,now,tree,index_sha, *, refresh=True):
    """One actual current producer replaces only the original renderer shard3."""
    role='verify-core-renderer (3)'
    if refresh and (not isinstance(index_sha,str)or re.fullmatch('[0-9a-f]{64}',index_sha)is None):
        raise ValueError('trusted current renderer3 workflow index output is missing')
    base=f'/repos/{environment["GITHUB_REPOSITORY"]}/actions/runs/{current["id"]}'
    jobs=fetch(base+f'/attempts/{current["run_attempt"]}/jobs?per_page=100')
    artifacts=fetch(base+'/artifacts?per_page=100')
    root=Path(__file__).resolve().parents[1]
    workflow=recovery_git(root,'show',current['head_sha']+':'+WORKFLOW).decode()
    names=[job.get('name')for job in jobs.get('jobs',[])]
    if jobs.get('total_count')!=len(names)or len(names)!=len(set(names))or set(names)!=recovery_job_names(workflow,refresh=refresh):
        raise ValueError('current mixed recovery job roster differs')
    selected=[job for job in jobs['jobs']if job.get('name')==role]
    ids=[job.get('id')for job in jobs['jobs']]
    if len(selected)!=(1 if refresh else 0) or any(type(value)is not int or value<=0 for value in ids)or len(set(ids))!=len(ids):
        raise ValueError('current renderer3 job identities differ')
    for row in jobs['jobs']:
        if(row.get('run_id'),row.get('run_attempt'),row.get('head_sha'))!=(current['id'],current['run_attempt'],current['head_sha']):
            raise ValueError('current mixed recovery job Source differs')
        if row['name']not in((role,'verify-core','verify-renderer') if refresh else ('verify-core','verify-renderer')):
            if row.get('status')!='completed'or row.get('conclusion')!='skipped'or row.get('steps'):
                raise ValueError('unchanged current producer did not remain skipped')
    allowed={f'{ROLE_ARTIFACTS[name]}-{current["id"]}-{current["run_attempt"]}'for name in ((role,'verify-core','verify-renderer') if refresh else ('verify-core','verify-renderer'))}
    current_cards=artifacts.get('artifacts',[])
    if (artifacts.get('total_count')!=len(current_cards)or len({a.get('name')for a in current_cards})!=len(current_cards)
            or any(a.get('name')not in allowed for a in current_cards)):
        raise ValueError('current mixed recovery artifact roster differs')
    if not refresh:
        return None
    job=selected[0]
    if not complete_proof(current,{'total_count':1,'jobs':[job]},artifacts,current['head_sha'],now,
            timestamp(current['created_at'])+timedelta(minutes=60),roles=(role,),after=timestamp(current['created_at'])):
        raise ValueError('current renderer3 did not actually pass and retain its artifact')
    for title in ('Bind completed producer index','Retain separate coverage profiles'):
        steps=[step for step in job.get('steps',[])if step.get('name')==title]
        if len(steps)!=1 or steps[0].get('status')!='completed'or steps[0].get('conclusion')!='success':
            raise ValueError('current renderer3 index/retention step did not pass')
    name=f'{ROLE_ARTIFACTS[role]}-{current["id"]}-{current["run_attempt"]}'
    artifact=next(a for a in artifacts['artifacts']if a['name']==name)
    if (type(artifact.get('size_in_bytes'))is not int or not 0<artifact['size_in_bytes']<=2*1024**3
            or not isinstance(artifact.get('digest'),str)or re.fullmatch('sha256:[0-9a-f]{64}',artifact['digest'])is None):
        raise ValueError('current renderer3 artifact digest/size differs')
    return dict(profile='renderer',shard=3,role=role,source_sha=current['head_sha'],current_tree=tree,
        run_id=current['id'],attempt=current['run_attempt'],run_name=f'profiles-ci-{current["id"]}-{current["run_attempt"]}',
        index_sha256=index_sha,job_id=job['id'],job=job,artifact=artifact)


def authenticate_recovery_inputs(environment, fetch, now, *, log_fetch=None, root=None, source_policy=None,
                                 current_run=None, completed=False, prior_inputs=None, refresh_index_sha=None):
    deadline=float(environment['GZ_VERIFY_DEADLINE'])
    if not math.isfinite(deadline) or deadline-time.monotonic()<=120:
        raise ValueError('recovery admission exhausted the original deadline')
    repository=environment['GITHUB_REPOSITORY'];sha=environment['GITHUB_SHA']
    if (not re.fullmatch(r'[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+',repository)
            or not re.fullmatch('[0-9a-f]{40}',sha)
            or (not completed and environment.get('CHECK_NAME')not in('verify-core','verify-renderer'))
            or (not completed and any(k in environment for k in('GZ_VERIFY_CI_SHARD_INDEX','GZ_VERIFY_CI_SHARD_COUNT')))):
        raise ValueError('recovery requires an exact aggregate caller')
    run_id,attempt=((str(current_run['id']),str(current_run['run_attempt']))if completed and current_run is not None
                    else(environment.get('GITHUB_RUN_ID',''),environment.get('GITHUB_RUN_ATTEMPT','')))
    prior_id,prior_attempt=(prior_inputs if completed and prior_inputs is not None else
        (environment.get('GZ_CI_PRIOR_RUN_ID',''),environment.get('GZ_CI_PRIOR_RUN_ATTEMPT','')))
    if not all(isinstance(value,str)and re.fullmatch('[1-9][0-9]*',value)for value in(run_id,attempt,prior_id,prior_attempt)):
        raise ValueError('paired positive original run/attempt inputs required')
    r15_case=(prior_id,prior_attempt)==RECOVERY_R15_INPUTS
    producer_sha=RECOVERY_R15_SHA if r15_case else RECOVERY_PRODUCER_SHA
    run_id,attempt,prior_id,prior_attempt=map(int,(run_id,attempt,prior_id,prior_attempt))
    base=f'/repos/{repository}/actions/runs/'
    current=fetch(base+str(run_id))if current_run is None else current_run
    observed=now()if callable(now)else now
    if (current.get('id')!=run_id or current.get('run_attempt')!=attempt or current.get('head_sha')!=sha
            or current.get('path')!=WORKFLOW or current.get('event')!='workflow_dispatch'
            or current.get('repository',{}).get('full_name')!=repository
            or current.get('head_repository',{}).get('full_name')!=repository
            or not isinstance(current.get('head_branch'),str)or not current['head_branch'].startswith('review/')
            or current.get('status')not in(('completed',)if completed else ACTIVE_RUN)
            or (completed and current.get('conclusion')!='success')
            or (not completed and (environment.get('GZ_CI_RUN_HEAD_SHA')!=sha or environment.get('GZ_CI_HEAD_REPOSITORY')!=repository
                or environment.get('GITHUB_EVENT_NAME')!='workflow_dispatch'
                or environment.get('GITHUB_REF')!='refs/heads/'+current['head_branch']
                or environment.get('GZ_CI_RUN_NAME')!=f'profiles-ci-{run_id}-{attempt}'))):
        raise ValueError('authenticated current recovery workflow differs')
    if (not r15_case and completed and not timestamp(current['updated_at'])<timestamp(current['created_at'])+timedelta(minutes=60)):
        raise ValueError('completed recovery exceeded its original work window')
    if not completed and (not timestamp(current['created_at'])<=observed or (not r15_case and not observed<timestamp(current['created_at'])+timedelta(minutes=60))):
        raise ValueError('current recovery exceeded its original work window')
    original=fetch(base+str(prior_id))
    if (prior_id==run_id or original.get('id')!=prior_id or original.get('run_attempt')!=prior_attempt
            or original.get('head_sha')!=producer_sha or original.get('path')!=WORKFLOW
            or original.get('event')not in('push','workflow_dispatch')or original.get('status')!='completed'
            or original.get('repository',{}).get('full_name')!=repository
            or original.get('head_repository',{}).get('full_name')!=repository
            or not isinstance(original.get('head_branch'),str)or not original['head_branch'].startswith('review/')
            or not timestamp(original['updated_at'])<timestamp(current['created_at'])):
        raise ValueError('original producer run identity/completion differs')
    jobs=fetch(base+f'{prior_id}/attempts/{prior_attempt}/jobs?per_page=100')
    artifacts=fetch(base+f'{prior_id}/artifacts?per_page=100')
    producers=INPUT_ROLES+COMPANION_INPUT_ROLES
    if not complete_proof(original,jobs,artifacts,producer_sha,observed,
            timestamp(current['created_at']),roles=producers,after=timestamp(original['created_at'])):
        raise ValueError('all thirteen original executed producers/artifacts are required')
    if set(job.get('name')for job in jobs['jobs'])!=set(CHECKS):raise ValueError('original full job roster differs')
    allowed={f'{prefix}-{prior_id}-{prior_attempt}'for prefix in ARTIFACTS}
    if (len({a.get('name')for a in artifacts['artifacts']})!=len(artifacts['artifacts'])
            or any(a.get('name')not in allowed for a in artifacts['artifacts'])):
        raise ValueError('unknown or duplicate original artifact')
    selected={role:next(a for a in artifacts['artifacts']if a['name']==f'{ROLE_ARTIFACTS[role]}-{prior_id}-{prior_attempt}')for role in producers}
    if any(not isinstance(a.get('digest'),str)or re.fullmatch('sha256:[0-9a-f]{64}',a['digest'])is None for a in selected.values()):
        raise ValueError('original artifact API digest is unavailable')
    for role,artifact in selected.items():
        cap=9*1024**3 if role.endswith('(0)')else 2*1024**3
        if type(artifact.get('size_in_bytes'))is not int or not 0<artifact['size_in_bytes']<=cap:
            raise ValueError('original producer artifact exceeds its download bound')
    root=Path(__file__).resolve().parents[1]if root is None else Path(root)
    policy=recovery_source_equivalence if source_policy is None else source_policy
    equivalence=policy(root,producer_sha,sha)
    workflow=recovery_git(root,'show',producer_sha+':'+WORKFLOW).decode()
    read_logs=api_log_fetcher(environment)if log_fetch is None else log_fetch
    values={};logs={}
    for job_name,workflow_job,step_name in (('verify-core','verify-core','Start shared verification deadline'),
            ('verify-renderer','verify-renderer','Start shared verification deadline'),
            ('verify-ordinary','verify-ordinary','Run python3 scripts/verify.py')):
        job=next(j for j in jobs['jobs']if j['name']==job_name)
        if (job.get('run_id')!=prior_id or job.get('run_attempt')!=prior_attempt
                or job.get('head_sha')!=producer_sha or job.get('status')!='completed'):
            raise ValueError('original authority job identity differs')
        steps=[step for step in job.get('steps',[])if step.get('name')==step_name]
        if (len(steps)!=1 or steps[0].get('status')!='completed'or steps[0].get('conclusion')!='success'
                or type(steps[0].get('number'))is not int or steps[0]['number']<=0):
            raise ValueError('original authority step did not execute successfully')
        title,script=recovery_workflow_step(workflow,workflow_job,name=step_name)
        raw=read_logs(job['id'])
        required=(['GZ_COVERAGE_BASE']if job_name=='verify-ordinary'else
            ['GZ_CI_ORDINARY_RESULT_SHA']+[f'GZ_CI_{profile}_INDEX_SHA_{i}'for profile in('HEADLESS','RENDERER')for i in range(CI_SHARD_COUNT)]
            if job_name=='verify-core'else[f'GZ_CI_COMPANION_INDEX_SHA_{i}'for i in range(CI_SHARD_COUNT)])
        fields=recovery_runner_environment(raw,script,required)
        # The exact R15 dispatch supplied an explicit empty coverage base.
        # Reproduce verify.py's documented HEAD^ fallback, never an absent field.
        derived_base=False
        if (r15_case and original['event']=='workflow_dispatch' and job_name=='verify-ordinary'
                and fields.get('GZ_COVERAGE_BASE')==''):
            fields['GZ_COVERAGE_BASE']=recovery_git(root,'rev-parse',producer_sha+'^').decode().strip()
            derived_base=True
        if any(re.fullmatch('[0-9a-f]{40}'if key=='GZ_COVERAGE_BASE'else'[0-9a-f]{64}',value)is None for key,value in fields.items()):
            raise ValueError('original index/base output is malformed')
        values.update(fields);logs[job_name]=dict(job_id=job['id'],step_number=steps[0].get('number'),
            step_name=title,sha256=hashlib.sha256(raw).hexdigest(),bytes=len(raw))
        if derived_base:logs[job_name]['coverage_base_origin']='authenticated-empty-dispatch-parent'
    coverage_base=values['GZ_COVERAGE_BASE']
    if recovery_git(root,'rev-parse',producer_sha+'^').decode().strip()!=coverage_base:
        raise ValueError('original changed-line base differs from its exact parent')
    cohort='core'if completed or environment['CHECK_NAME']=='verify-core'else'companion'
    prefixes={'headless':'HEADLESS','renderer':'RENDERER'}if cohort=='core'else{'renderer':'COMPANION'}
    indexes={name:{str(i):values[f'GZ_CI_{prefix}_INDEX_SHA_{i}']for i in range(CI_SHARD_COUNT)}for name,prefix in prefixes.items()}
    roles=INPUT_ROLES if cohort=='core'else COMPANION_INPUT_ROLES
    refresh=None;selected_inputs={role:selected[role]for role in roles}
    if cohort=='core' and not r15_case:
        trusted=refresh_index_sha if completed else environment.get('GZ_CI_RENDERER_INDEX_SHA_3')
        refresh=recovery_renderer_refresh(environment,fetch,current,observed,equivalence['candidate_tree'],trusted)
        indexes['renderer']['3']=refresh['index_sha256'];selected_inputs[refresh['role']]=refresh['artifact']
    result=dict(run_id=prior_id,attempt=prior_attempt,repository=repository,source_sha=producer_sha,
        api_head_sha=producer_sha,head_repository=repository,workflow=WORKFLOW,event=original['event'],
        index_sha256=indexes,cohort=cohort,shard_count=CI_SHARD_COUNT,
        ordinary_result_sha256=values['GZ_CI_ORDINARY_RESULT_SHA']if cohort=='core'else None,
        role_artifacts=selected_inputs,recovery=dict(
            current=dict(run_id=run_id,attempt=attempt,source_sha=sha,api_head_sha=sha,repository=repository,
                head_repository=repository,workflow=WORKFLOW,event=current['event'],branch=current['head_branch'],created_at=current['created_at']),
            producer=dict(run_id=prior_id,attempt=prior_attempt,source_sha=producer_sha,
                run_name=f'profiles-ci-{prior_id}-{prior_attempt}',coverage_base=coverage_base,created_at=original['created_at'],
                updated_at=original['updated_at'],status=original['status'],conclusion=original.get('conclusion')),
            source_equivalence=equivalence,producer_jobs={j['name']:j for j in jobs['jobs']if j['name']in producers},
            aggregate_log_cards=logs,artifact_cards=selected))
    if r15_case:
        recovery_renderer_refresh(environment,fetch,current,observed,equivalence['candidate_tree'],None,refresh=False)
        result['recovery']['deadline_policy']='per-job-v1'
    if refresh is not None:result['recovery']['refresh']=refresh
    return result


def recovery_persisted_proof(environment, proof):
    path=environment.get('GZ_CI_RECOVERY_PROOF')
    digest=environment.get('GZ_CI_RECOVERY_PROOF_SHA256')
    if path is None and digest is None:return proof
    expected=Path(__file__).resolve().parents[1]/'artifacts/verification/recovery-input-proof.json'
    if path!=str(expected)or not isinstance(digest,str)or re.fullmatch('[0-9a-f]{64}',digest)is None:
        raise ValueError('recovery proof path/SHA differs')
    before=expected.lstat();stamp=lambda value:(value.st_dev,value.st_ino,value.st_uid,value.st_mode,value.st_nlink,value.st_size,value.st_mtime_ns,value.st_ctime_ns)
    if (expected.resolve()!=expected or not stat.S_ISREG(before.st_mode)or before.st_uid!=os.getuid()
            or before.st_nlink!=1 or before.st_mode&0o022 or not 0<before.st_size<=2*1024**2):
        raise ValueError('unsafe persisted recovery proof')
    with os.fdopen(os.open(expected,os.O_RDONLY|os.O_NOFOLLOW),'rb')as stream:
        if stamp(os.fstat(stream.fileno()))!=stamp(before):raise ValueError('recovery proof replaced')
        body=stream.read(2*1024**2+1)
        if stamp(os.fstat(stream.fileno()))!=stamp(before):raise ValueError('recovery proof changed')
    if (len(body)!=before.st_size or stamp(expected.lstat())!=stamp(before)
            or hashlib.sha256(body).hexdigest()!=digest or json.loads(body)!=proof):
        raise ValueError('re-authenticated recovery proof differs from prepared original')
    return proof


def complete_recovery_review(run,jobs,artifacts,sha,environment,fetch,now,before,*,log_fetch=None,root=None,source_policy=None):
    """One level only: two executed finalizers plus thirteen original producers."""
    root=Path(__file__).resolve().parents[1]if root is None else Path(root)
    workflow=recovery_git(root,'show',sha+':'+WORKFLOW).decode()
    final_roles=('verify-core','verify-renderer')
    read_logs=api_log_fetcher(environment)if log_fetch is None else log_fetch
    if any(sum(job.get('name')==role for job in jobs.get('jobs',[]))!=1 for role in final_roles):
        raise ValueError('completed recovery finalizer roster differs')
    pairs=[];refresh_sha=None
    for role in final_roles:
        job=next(job for job in jobs['jobs']if job['name']==role)
        title,script=recovery_workflow_step(workflow,role,command='python3 scripts/ci_qualification_reuse.py --prepare-recovery')
        selected=[step for step in(job.get('steps')or[])if step.get('name')==title]
        if (len(selected)!=1 or selected[0].get('conclusion')!='success'or selected[0].get('status')!='completed'
                or type(selected[0].get('number'))is not int or selected[0]['number']<=0):
            raise ValueError('completed recovery never authenticated original inputs')
        required=['GZ_CI_PRIOR_RUN_ID','GZ_CI_PRIOR_RUN_ATTEMPT']
        # Recover the exact pair first; R15 has no refreshed producer output.
        values=recovery_runner_environment(read_logs(job['id']),script,required)
        pair=(values['GZ_CI_PRIOR_RUN_ID'],values['GZ_CI_PRIOR_RUN_ATTEMPT'])
        if any(re.fullmatch('[1-9][0-9]*',value)is None for value in pair):
            raise ValueError('completed recovery original run/attempt is malformed')
        if role=='verify-core' and pair!=RECOVERY_R15_INPUTS:
            refresh_sha=recovery_runner_environment(read_logs(job['id']),script,['GZ_CI_RENDERER_INDEX_SHA_3'])['GZ_CI_RENDERER_INDEX_SHA_3']
        pairs.append(pair)
    if len(set(pairs))!=1:raise ValueError('completed finalizers disagree on original producers')
    r15_case=pairs[0]==RECOVERY_R15_INPUTS
    if r15_case:
        core=next(job for job in jobs['jobs']if job['name']=='verify-core')
        tooling=[step for step in(core.get('steps')or[])if step.get('name')=='Run fresh recovery tooling regressions']
        if len(tooling)!=1 or tooling[0].get('status')!='completed' or tooling[0].get('conclusion')!='success':
            raise ValueError('fresh R15 recovery tooling regressions did not pass')
    names=[job.get('name')for job in jobs.get('jobs',[])]
    if (jobs.get('total_count')!=len(names)or len(names)!=len(set(names))
            or set(names)!=recovery_job_names(workflow,refresh=not r15_case)):
        raise ValueError('completed mixed recovery job roster differs')
    ids=[job.get('id')for job in jobs['jobs']]
    if any(type(value)is not int or value<=0 for value in ids)or len(set(ids))!=len(ids):
        raise ValueError('completed recovery job IDs differ')
    final_roles=('verify-core','verify-renderer')
    for job in jobs['jobs']:
        if (job.get('run_id')!=run['id']or job.get('run_attempt')!=run['run_attempt']
                or job.get('head_sha')!=sha or job.get('status')!='completed'):
            raise ValueError('completed recovery job identity differs')
        if not r15_case and job['name']=='verify-core-renderer (3)':
            if job.get('conclusion')!='success':raise ValueError('current renderer3 did not pass')
        elif job['name']not in final_roles:
            if job.get('conclusion')!='skipped'or any(step.get('conclusion')not in(None,'skipped')
                    for step in(job.get('steps')or[])):
                raise ValueError('recovery producer was not an explicit skipped role')
    final_jobs={'total_count':2,'jobs':[job for job in jobs['jobs']if job['name']in final_roles]}
    if not complete_proof(run,final_jobs,artifacts,sha,now,before,roles=final_roles,after=timestamp(run['created_at']),per_job=r15_case):
        raise ValueError('completed recovery finalizers/artifacts did not pass')
    expected={f'{ROLE_ARTIFACTS[role]}-{run["id"]}-{run["run_attempt"]}'for role in (final_roles if r15_case else (*final_roles,'verify-core-renderer (3)'))}
    if artifacts.get('total_count')!=(2 if r15_case else 3) or {a.get('name')for a in artifacts['artifacts']}!=expected:
        raise ValueError('completed recovery final artifact roster differs')
    if any(not isinstance(a.get('digest'),str)or re.fullmatch('sha256:[0-9a-f]{64}',a['digest'])is None
            or type(a.get('size_in_bytes'))is not int or not 0<a['size_in_bytes']<=(1024**3 if a['name'].startswith('renderer-companion-coverage-')else 2*1024**3)
            for a in artifacts['artifacts']):
        raise ValueError('completed recovery final artifact digest/size differs')
    read_logs=api_log_fetcher(environment)if log_fetch is None else log_fetch
    return authenticate_recovery_inputs(environment,fetch,now,log_fetch=read_logs,root=root,
        source_policy=source_policy,current_run=run,completed=True,prior_inputs=pairs[0],refresh_index_sha=refresh_sha)


def prepare_recovery(environment):
    proof=authenticate_recovery_inputs(environment,api_fetcher(environment),lambda:datetime.now(timezone.utc))
    root=Path(__file__).resolve().parents[1];directory=root/'artifacts/verification'
    directory.mkdir(parents=True,exist_ok=True);path=directory/'recovery-input-proof.json'
    info=directory.lstat()
    if directory.resolve()!=directory or not stat.S_ISDIR(info.st_mode)or info.st_uid!=os.getuid()or info.st_mode&0o022:
        raise ValueError('unsafe recovery proof directory')
    body=(json.dumps(proof,sort_keys=True,indent=2)+'\n').encode()
    if not 0<len(body)<=2*1024**2:raise ValueError('recovery proof exceeds its byte bound')
    with os.fdopen(os.open(path,os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o600),'wb')as stream:stream.write(body)
    digest=hashlib.sha256(body).hexdigest()
    artifact_ids=[str(card['id'])for role,card in proof['role_artifacts'].items()
                  if role!='verify-ordinary'and role!=proof.get('recovery',{}).get('refresh',{}).get('role')]
    with open(environment['GITHUB_OUTPUT'],'a')as output:
        output.write('producer-artifact-ids='+','.join(artifact_ids)+'\n')
        output.write(f'producer-run-id={proof["run_id"]}\nproducer-attempt={proof["attempt"]}\nproducer-run-name={proof["recovery"]["producer"]["run_name"]}\nproof-sha256={digest}\n')
    with open(environment['GITHUB_ENV'],'a')as output:
        output.write(f'GZ_CI_INPUT_RUN_ID={proof["run_id"]}\nGZ_CI_INPUT_RUN_ATTEMPT={proof["attempt"]}\nGZ_CI_RECOVERY_PROOF={path}\nGZ_CI_RECOVERY_PROOF_SHA256={digest}\n')
    return proof


def authenticate_current_inputs(environment, fetch, now):
    """Authenticate current producer roles; the caller still validates bytes."""
    if any(environment.get(key) for key in ('GZ_CI_PRIOR_RUN_ID', 'GZ_CI_PRIOR_RUN_ATTEMPT')):
        return authenticate_recovery_inputs(environment, fetch, now)
    repository = environment['GITHUB_REPOSITORY']
    source_sha = environment['GITHUB_SHA']
    api_sha = environment['GZ_CI_RUN_HEAD_SHA']
    head_repository = environment['GZ_CI_HEAD_REPOSITORY']
    run_id, attempt = int(environment['GITHUB_RUN_ID']), int(environment['GITHUB_RUN_ATTEMPT'])
    if (not re.fullmatch(r'[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+', repository)
            or not re.fullmatch(r'[0-9a-f]{40}', source_sha)
            or not re.fullmatch(r'[0-9a-f]{40}', api_sha)
            or run_id <= 0 or attempt <= 0
            or environment['GZ_CI_RUN_NAME'] != f'profiles-ci-{run_id}-{attempt}'
            or environment['GITHUB_EVENT_NAME'] not in ('push', 'pull_request', 'workflow_dispatch')
            or (environment['GITHUB_EVENT_NAME'] in ('push', 'workflow_dispatch')
                and (source_sha != api_sha or head_repository != repository))
            or (environment['GITHUB_EVENT_NAME'] == 'workflow_dispatch'
                and not environment.get('GITHUB_REF', '').startswith('refs/heads/'))):
        raise InputProofError('current_source_identity')
    cohort = environment.get('CHECK_NAME')
    if cohort == 'verify-core':
        roles, group = INPUT_ROLES, 'core'
        prefixes = {'headless': 'GZ_CI_HEADLESS_INDEX_SHA_',
                    'renderer': 'GZ_CI_RENDERER_INDEX_SHA_'}
        ordinary_sha = environment.get('GZ_CI_ORDINARY_RESULT_SHA', '')
        if not isinstance(ordinary_sha, str) or not re.fullmatch(r'[0-9a-f]{64}', ordinary_sha):
            raise InputProofError('trusted_outputs')
    elif cohort == 'verify-renderer':
        roles, group = COMPANION_INPUT_ROLES, 'companion'
        prefixes = {'renderer': 'GZ_CI_COMPANION_INDEX_SHA_'}
        ordinary_sha = None
    else:
        raise InputProofError('aggregate_role')
    if any(key in environment for key in ('GZ_VERIFY_CI_SHARD_INDEX', 'GZ_VERIFY_CI_SHARD_COUNT')):
        raise InputProofError('aggregate_role')
    indexes = {profile: {str(index): environment.get(prefix + str(index), '') for index in range(CI_SHARD_COUNT)}
               for profile, prefix in prefixes.items()}
    if any(not isinstance(value, str) or not re.fullmatch(r'[0-9a-f]{64}', value)
           for pairs in indexes.values() for value in pairs.values()):
        raise InputProofError('trusted_outputs')
    base = f'/repos/{repository}/actions/runs/{run_id}'
    run = fetch(base)
    if (run.get('id') != run_id or run.get('run_attempt') != attempt
            or run.get('head_sha') != api_sha or run.get('path') != WORKFLOW
            or run.get('repository', {}).get('full_name') != repository
            or run.get('head_repository', {}).get('full_name') != head_repository
            or run.get('event') != environment['GITHUB_EVENT_NAME']
            or run.get('status') not in ACTIVE_RUN
            or (environment['GITHUB_EVENT_NAME'] == 'workflow_dispatch'
                and run.get('head_branch') != environment['GITHUB_REF'].removeprefix('refs/heads/'))):
        raise InputProofError('run_identity')
    jobs = fetch(f'{base}/attempts/{attempt}/jobs?per_page=100')
    artifacts = fetch(f'{base}/artifacts?per_page=100')
    observed = now() if callable(now) else now
    diagnostic = []
    if not complete_proof(run, jobs, artifacts, api_sha, observed, observed, roles=roles,
                          after=timestamp(run['created_at']), per_job=True, diagnostic=diagnostic):
        raise InputProofError(diagnostic[0] if diagnostic else 'metadata_invalid')
    return {'run_id': run_id, 'attempt': attempt, 'repository': repository,
            'source_sha': source_sha, 'api_head_sha': api_sha, 'head_repository': head_repository,
            'workflow': WORKFLOW, 'event': run['event'], 'index_sha256': indexes,
            'cohort': group, 'shard_count': CI_SHARD_COUNT,
            'ordinary_result_sha256': ordinary_sha,
            'role_artifacts': {role: next(a for a in artifacts['artifacts']
                if a['name'] == f"{ROLE_ARTIFACTS[role]}-{run_id}-{attempt}") for role in roles}}


def current_inputs_proof(environment):
    try:
        proof=authenticate_current_inputs(environment,api_fetcher(environment),lambda:datetime.now(timezone.utc))
        return recovery_persisted_proof(environment,proof)if 'recovery'in proof else proof
    except Exception as error:
        category = error.category if isinstance(error, InputProofError) else 'metadata_invalid'
        # Reconstruct through the literal allowlist even for a modified error.
        category = InputProofError(category).category
        raise ValueError('current authenticated CI input proof unavailable or invalid: ' + category) from None


def main():
    if release_admission_candidate(os.environ):
        with open(os.environ['GITHUB_OUTPUT'], 'a') as output:
            output.write('reused=true\nrelease_tooling=true\n')
        print('Selected bounded release tooling route; required qualification step must pass before acceptance.')
        return
    reused = None
    try:
        # The workflow owns a hard one-minute optional lookup step. Socket idle
        # limits and late-result vetoes are additional bounds, not a whole-read
        # elapsed guarantee; step timeout falls back to the full gates.
        fetch = api_fetcher(os.environ)
        reused = lookup(os.environ, fetch, lambda: datetime.now(timezone.utc), per_job=True)
    except Exception:
        print('Exact prior qualification unavailable or uncertain; running full gates.')
    with open(os.environ['GITHUB_OUTPUT'], 'a') as output:
        output.write('reused=' + ('true' if reused else 'false') + '\n')
    if reused:
        url = f"https://github.com/{os.environ['GITHUB_REPOSITORY']}/actions/runs/{reused['id']}/attempts/{reused['run_attempt']}"
        message = ('Reused qualification; no checks executed in this Main job. '
                   f'Exact commit: {os.environ["GITHUB_SHA"]}. Original full review run: {url}. '
                   + ('Two recovery finalizers and renderer shard3 executed successfully; twelve unchanged original producer results were reused.'
                    if reused.get('refreshed_producer') else
                    'Two recovery finalizers executed successfully; all thirteen original producer results were reused.'
                    if 'producer_origin'in reused else
                    'All fifteen original jobs executed successfully; all fifteen original attempt artifacts are unexpired.'))
        if 'release_admission' in reused:
            message = ('Reused unchanged product qualification at '+RELEASE_ADMISSION_BASE+' from '+url
                       +'; current release tooling requires the separate mandatory fresh admission step. '
                       +'No current-SHA product executions are claimed.')
        print(message)
        with open(os.environ['GITHUB_STEP_SUMMARY'], 'a') as output:
            output.write(message + '\n')


if __name__ == '__main__':
    if sys.argv[1:] == ['--prepare-recovery']:
        prepare_recovery(os.environ)
    elif sys.argv[1:] == ['--restore-source-times']:
        restore_source_times(os.environ)
    elif sys.argv[1:] == ['--build-cache-admission']:
        build_cache_admission(os.environ)
    elif sys.argv[1:] == ['--release-admission-checks']:
        release_admission_checks(os.environ)
    elif not sys.argv[1:]:
        main()
    else:
        raise SystemExit('unsupported CI qualification arguments')
