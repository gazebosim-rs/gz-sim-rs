#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Reuse an authenticated, exact-commit review qualification on Main only."""
from datetime import datetime, timezone
import json
import hashlib
import os
from pathlib import Path
import re
import stat
import sys
import time
from urllib.parse import urlencode
from urllib.request import HTTPRedirectHandler, Request, build_opener


WORKFLOW = '.github/workflows/ci.yml'
CHECKS = ('verify-core', 'verify-renderer')
ARTIFACTS = ('render-coverage', 'renderer-companion-coverage')


def timestamp(value):
    result = datetime.fromisoformat(value.replace('Z', '+00:00'))
    if result.tzinfo is None:
        raise ValueError('timestamp has no timezone')
    return result


def review_run(run, current, repository, sha):
    """Only a real prior review PUSH can supply proof; Main cannot recurse."""
    return (type(run.get('id')) is int and run['id'] != current['id']
            and type(run.get('run_attempt')) is int and run['run_attempt'] > 0
            and type(run.get('run_number')) is int
            and run['run_number'] < current['run_number']
            and run.get('repository', {}).get('full_name') == repository
            and run.get('head_repository', {}).get('full_name') == repository
            and run.get('head_sha') == sha and run.get('path') == WORKFLOW
            and run.get('event') == 'push' and run.get('status') == 'completed'
            and run.get('conclusion') == 'success'
            and isinstance(run.get('head_branch'), str)
            and run['head_branch'].startswith('review/')
            and timestamp(run['created_at']) < timestamp(current['created_at'])
            and timestamp(run['updated_at']) < timestamp(current['created_at']))


def complete_proof(run, jobs, artifacts, sha, now, before):
    """All jobs come from the explicit attempt endpoint; never mix attempts."""
    if jobs.get('total_count') != len(jobs.get('jobs', [])):
        return False
    for name in CHECKS:
        selected = [job for job in jobs['jobs'] if job.get('name') == name]
        if len(selected) != 1:
            return False
        job = selected[0]
        executed = [step for step in job.get('steps', [])
                    if step.get('name') == 'Run python3 scripts/verify.py']
        if (job.get('run_id') != run['id'] or job.get('head_sha') != sha
                or job.get('status') != 'completed' or job.get('conclusion') != 'success'
                or timestamp(job['completed_at']) >= before
                or len(executed) != 1 or executed[0].get('status') != 'completed'
                or executed[0].get('conclusion') != 'success'):
            return False
    if artifacts.get('total_count') != len(artifacts.get('artifacts', [])):
        return False
    for prefix in ARTIFACTS:
        name = f"{prefix}-{run['id']}-{run['run_attempt']}"
        selected = [a for a in artifacts['artifacts'] if a.get('name') == name]
        if len(selected) != 1:
            return False
        artifact = selected[0]
        if (artifact.get('expired') is not False or artifact.get('size_in_bytes', 0) <= 0
                or timestamp(artifact['expires_at']) <= now
                or timestamp(artifact['created_at']) >= before
                or timestamp(artifact['updated_at']) >= before
                or artifact.get('workflow_run', {}).get('id') != run['id']
                or artifact.get('workflow_run', {}).get('head_sha') != sha):
            return False
    return True


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise ValueError('API redirect refused')


def lookup(environment, fetch, now):
    if (environment.get('GITHUB_EVENT_NAME') != 'push'
            or environment.get('GITHUB_REF') != 'refs/heads/main'):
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
            or current.get('repository', {}).get('full_name') != repository
            or current.get('head_repository', {}).get('full_name') != repository
            or current.get('event') != 'push' or current.get('head_branch') != 'main'
            or current.get('path') != WORKFLOW or type(current.get('run_number')) is not int):
        return None
    query = urlencode(dict(event='push', status='completed', head_sha=sha, per_page=20))
    candidates = fetch(f'{base}/workflows/ci.yml/runs?{query}').get('workflow_runs', [])
    for run in candidates[:3]:
        if not review_run(run, current, repository, sha):
            continue
        jobs = fetch(f"{base}/runs/{run['id']}/attempts/{run['run_attempt']}/jobs?per_page=100")
        artifacts = fetch(f"{base}/runs/{run['id']}/artifacts?per_page=100")
        if complete_proof(run, jobs, artifacts, sha, now() if callable(now) else now,
                          timestamp(current['created_at'])):
            return run
    return None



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


def build_cache_admission(environment, root=Path('.')):
    safe = False
    try:
        if (environment.get('GITHUB_EVENT_NAME') == 'push'
                and environment.get('GITHUB_REPOSITORY')
                and environment.get('GITHUB_REF', '').startswith('refs/heads/')):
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
                    arguments = [] if check == 'verify-core' else ['--renderer-companion']
                    expected = [sys.executable, str(script), *arguments]
                    safe = (check in CHECKS and report.get('command') == expected
                            and report.get('verifier_sha256') == hashlib.sha256(script.read_bytes()).hexdigest()
                            and completed_build_report(report, deadline))
    except Exception:
        safe = False
    with open(environment['GITHUB_OUTPUT'], 'a') as output:
        output.write('safe=' + ('true' if safe else 'false') + '\n')
    print('Build cache only; failed checks remain failed. ' +
          ('Guardian child returned/reaped; compiler products may be saved.' if safe
           else 'No completed trusted guardian receipt; compiler cache save refused.'))


def main():
    reused = None
    try:
        # The workflow owns a hard one-minute optional lookup step. Socket idle
        # limits and late-result vetoes are additional bounds, not a whole-read
        # elapsed guarantee; step timeout falls back to the full gates.
        deadline = min(time.monotonic() + 30,
                       float(os.environ.get('GZ_VERIFY_DEADLINE', 'inf')))
        token = os.environ['GH_TOKEN']
        opener = build_opener(NoRedirect())
        def fetch(path):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('qualification lookup budget exhausted')
            request = Request('https://api.github.com' + path, headers={
                'Authorization': 'Bearer ' + token, 'Accept': 'application/vnd.github+json',
                'X-GitHub-Api-Version': '2022-11-28'})
            with opener.open(request, timeout=min(5, remaining)) as response:
                data = response.read(8 * 1024**2 + 1)
            if len(data) > 8 * 1024**2 or time.monotonic() >= deadline:
                raise ValueError('API response exceeds lookup bounds')
            return json.loads(data)
        reused = lookup(os.environ, fetch, lambda: datetime.now(timezone.utc))
    except Exception:
        print('Exact prior qualification unavailable or uncertain; running full gates.')
    with open(os.environ['GITHUB_OUTPUT'], 'a') as output:
        output.write('reused=' + ('true' if reused else 'false') + '\n')
    if reused:
        url = f"https://github.com/{os.environ['GITHUB_REPOSITORY']}/actions/runs/{reused['id']}/attempts/{reused['run_attempt']}"
        message = ('Reused qualification; no checks executed in this Main job. '
                   f'Exact commit: {os.environ["GITHUB_SHA"]}. Original full review run: {url}. '
                   'Both verify-core and verify-renderer succeeded; both original attempt artifacts are unexpired.')
        print(message)
        with open(os.environ['GITHUB_STEP_SUMMARY'], 'a') as output:
            output.write(message + '\n')


if __name__ == '__main__':
    if sys.argv[1:] == ['--build-cache-admission']:
        build_cache_admission(os.environ)
    elif not sys.argv[1:]:
        main()
    else:
        raise SystemExit('unsupported CI qualification arguments')
