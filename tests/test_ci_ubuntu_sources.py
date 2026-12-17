# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Exercise bootstrap shell argv and private APT selection without host actions.

Shell tests substitute command recorders for sudo/APT. The real apt-cache query uses
only synthetic cached indexes; a loopback APT update checks immutable addressing
and byte rejection. None of these controls establishes signatures,
package installation or hosted qualification.
"""
import json
import hashlib
from email.utils import formatdate
import http.server
import threading
import time
import os
import pwd
from pathlib import Path
import subprocess
import tempfile
import textwrap
import unittest

ROOT = Path(__file__).resolve().parents[1]
NATIVE_SOURCE = '/etc/apt/sources.list.d/ubuntu.sources'
KEYRING = '/usr/share/keyrings/ubuntu-archive-keyring.gpg'
NATIVE_TEXT = ('# Native runner source retained apart from URI and immutable-index policy.\n'
               'Types: deb\nURIs: mirror+file:/etc/apt/apt-mirrors.txt\n'
               'Suites: noble noble-updates noble-backports\n'
               'Components: main restricted universe multiverse\n'
               'Architectures: amd64\nSigned-By: ' + KEYRING + '\n\n'
               '# Native security stanza is independently retained.\n'
               'Types: deb\nURIs: mirror+file:/etc/apt/apt-security-mirrors.txt\n'
               'Suites: noble-security\nComponents: main restricted universe multiverse\n'
               'Signed-By: ' + KEYRING + '\n')
PACKAGES = ('build-essential', 'libssl-dev', 'pkg-config', 'protobuf-compiler',
            'libprotobuf-dev', 'gpgv', 'mesa-vulkan-drivers', 'libvulkan1', 'python3-venv')


def bootstrap_blocks():
    source = (ROOT / '.github/workflows/ci.yml').read_text()
    marker = '      - name: Install Rust, Python and Vulkan build dependencies\n'
    return [textwrap.dedent(section.split('\n      - ', 1)[0].split('        run: |\n', 1)[1])
            for section in source.split(marker)[1:]]


def apt_arguments(argv):
    options, rest = {}, []
    iterator = iter(argv)
    for value in iterator:
        if value == '-o':
            key, separator, setting = next(iterator).partition('=')
            if not separator or key in options:
                raise ValueError('malformed or repeated APT override')
            options[key] = setting
        else:
            rest.append(value)
    return options, rest


class UbuntuBootstrapSources(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='gz-ci-ubuntu-sources-')
        self.addCleanup(temporary.cleanup)
        self.directory = Path(temporary.name)
        self.keyring = self.directory / 'ubuntu-archive-keyring.gpg'
        self.keyring.write_bytes(b'noncryptographic resolver fixture; never used to authenticate\n')
        self.native = self.directory / 'native.sources'
        self.native.write_text(NATIVE_TEXT)
        self.blocks = bootstrap_blocks()
        self.assertEqual(len(self.blocks), 4)
        commands = self.directory / 'commands'
        commands.mkdir()
        # PATH contains only these owned substitutes. No real sudo or APT can
        # run while exercising the production shell's quoting/array expansion.
        fixtures = {
            'python3': ('#!/usr/bin/python3\nimport os,pathlib,sys\n'
                        'from unittest.mock import patch\n'
                        'read = pathlib.Path.read_text\n'
                        'def selected(path, *args, **kwargs):\n'
                        '    return read(pathlib.Path(os.environ["APT_NATIVE_SOURCE"]) if str(path) == '
                        + repr(NATIVE_SOURCE) + ' else path, *args, **kwargs)\n'
                        'with patch.object(pathlib.Path, "read_text", selected):\n'
                        '    sys.argv = sys.argv[1:]\n'
                        '    exec(compile(sys.stdin.read(), "<actual-bootstrap>", "exec"))\n'),
            'sudo': '#!/bin/sh\ncase "$1" in apt-get) exec "$@";; /bin/rm) test "${APT_CLEANUP_EXIT:-0}" = 0 || exit "$APT_CLEANUP_EXIT"; exec "$@";; *) exit 89;; esac\n',
            'apt-get': ('#!/usr/bin/python3\nimport json,os,sys,pathlib,subprocess,time\n'
                        'source = sys.argv[sys.argv.index("-o")+1].split("=",1)[1]\n'
                        'with open(source) as f: selected = f.read()\n'
                        'record = pathlib.Path(os.environ["APT_RECORD"])\n'
                        'previous = [json.loads(x) for x in record.read_text().splitlines()] if record.exists() else []\n'
                        'row = {"argv":sys.argv[1:],"source":selected,"mode":os.stat(source).st_mode & 0o777}\n'
                        'with record.open("a") as f: f.write(json.dumps(row)+chr(10))\n'
                        'if "update" not in sys.argv:\n'
                        '    if os.environ.get("APT_REPLACE_STATE") == "1":\n'
                        '        option=next(x for x in sys.argv if x.startswith("Dir::State::lists="))\n'
                        '        state=pathlib.Path(option.split("=",1)[1]).parent\n'
                        '        state.rename(state.with_name(state.name+"-retained"));state.mkdir(mode=0o755)\n'
                        '    raise SystemExit(0)\n'
                        'if os.environ.get("APT_STALL") == "1" or (os.environ.get("APT_STALL") == "first" and not previous):\n'
                        '    print(os.environ.get("APT_STALL_LINE","partial actual APT stdout"),flush=True);print("partial actual APT stderr",file=sys.stderr,flush=True);time.sleep(8)\n'
                        'if os.environ.get("APT_REAL_UPDATE") == "1":\n'
                        '    p=subprocess.run(["/usr/bin/apt-get",*sys.argv[1:]],capture_output=True,text=True,timeout=10)\n'
                        '    print(p.stdout,end="");print(p.stderr,end="",file=sys.stderr);raise SystemExit(p.returncode)\n'
                        'index=sum("update" in r["argv"] for r in previous)\n'
                        'exits=os.environ["APT_UPDATE_EXIT"].split(",")\n'
                        'status=int(exits[min(index,len(exits)-1)])\n'
                        'if status: print(os.environ.get("APT_UPDATE_MESSAGE", ""),file=sys.stderr)\n'
                        'raise SystemExit(status)\n'),
        }
        for name, source in fixtures.items():
            path = commands / name
            path.write_text(source)
            path.chmod(0o755)
        (commands / 'profile_process.py').write_text(
            'import os,time,subprocess\nfrom pathlib import Path\ncalls=0\n'
            'def remaining_budget(environment, reserve):\n'
            '    global calls\n    calls+=1\n    assert reserve == 120\n'
            '    if calls>int(environment.get("APT_BUDGET_CALLS","99")): raise RuntimeError("expired budget")\n'
            '    value=float(environment.get("GZ_VERIFY_DEADLINE", "inf"))-time.monotonic()-reserve\n'
            '    if value<=0: raise RuntimeError("expired inherited budget")\n'
            '    return min(225,value)\n'
            'def run(command,**kw):\n'
            '    assert kw["output_limit"]==1024**2 and kw["termination_grace"]==5\n'
            '    timeout=min(kw["timeout"],float(kw["env"]["GZ_VERIFY_DEADLINE"])-time.monotonic()-10)\n'
            '    stalled=kw["env"].get("APT_STALL")\n'
            '    if (stalled=="1" and kw["label"].startswith("update")) or (stalled=="first" and kw["label"]=="update-1"): timeout=min(timeout,0.75)\n'
            '    if timeout<=0: raise RuntimeError("expired child budget")\n'
            '    p=subprocess.Popen(command,cwd=kw["cwd"],env=kw["env"],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,start_new_session=True)\n'
            '    if kw.get("on_start"): kw["on_start"](p)\n'
            '    try: out,err=p.communicate(timeout=timeout)\n'
            '    except BaseException:\n'
            '        p.kill();out,err=p.communicate()\n'
            '        for channel,data in (("stdout",out),("stderr",err)):\n'
            '            path=Path(kw["directory"])/(kw["label"]+"."+channel);path.write_text(data);path.chmod(0o600)\n'
            '        raise\n'
            '    assert len(out.encode())<=kw["output_limit"] and len(err.encode())<=kw["output_limit"]\n'
            '    for channel,data in (("stdout",out),("stderr",err)):\n'
            '        path=Path(kw["directory"])/(kw["label"]+"."+channel);path.write_text(data);path.chmod(0o600)\n'
            '    return subprocess.CompletedProcess(command,p.returncode,out,err)\n')
        self.command_path = commands

    def capture(self, block, update_exit=0, message="", extra=None):
        record = self.directory / 'apt-argv.jsonl'
        record.unlink(missing_ok=True)
        environment = {'PATH': str(self.command_path), 'APT_RECORD': str(record),
                       'APT_UPDATE_EXIT': str(update_exit), 'APT_UPDATE_MESSAGE': message,
                       'LC_ALL': 'C', 'APT_NATIVE_SOURCE': str(self.native),
                       'RUNNER_TEMP': str(self.directory), 'PYTHONPATH': str(self.command_path)}
        if 'GZ_VERIFY_DEADLINE' in os.environ:
            environment['GZ_VERIFY_DEADLINE'] = os.environ['GZ_VERIFY_DEADLINE']
        environment.update(extra or {})
        self.last_cwd = Path(tempfile.mkdtemp(prefix='bootstrap-cwd-', dir=self.directory))
        result = subprocess.run(['/usr/bin/bash', '-e', '-o', 'pipefail', '-c', block],
            env=environment, cwd=self.last_cwd, capture_output=True, text=True, timeout=30)
        self.last_result = result
        rows = [json.loads(line) for line in record.read_text().splitlines()] if record.exists() else []
        self.captured_sources = rows
        return result.returncode, [row['argv'] for row in rows]

    def test_actual_shell_argv_preserves_all_four_dependency_and_signature_policies(self):
        for index, block in enumerate(self.blocks):
            with self.subTest(block=index):
                status, records = self.capture(block)
                self.assertEqual(status, 0)
                self.assertEqual(len(records), 2)
                for row in records:
                    options, _ = apt_arguments(row)
                    # An exact external APT interface leaves all authentication,
                    # signed-key and configuration defaults with the runner/APT.
                    expected = {key: options[key] for key in (
                        'Dir::Etc::sourcelist', 'Dir::State::lists',
                        'Dir::Cache::pkgcache', 'Dir::Cache::srcpkgcache')}
                    expected['Dir::Etc::sourceparts'] = '-'
                    expected.update({'Acquire::http::Timeout': '20', 'Acquire::https::Timeout': '20',
                                     'Acquire::Retries': '1'})
                    if '--error-on=any' in row:
                        expected.update({'Acquire::http::No-Cache': 'true',
                                         'Acquire::https::No-Cache': 'true',
                                         'Acquire::http::Max-Age': '0',
                                         'Acquire::https::Max-Age': '0', 'Acquire::Languages': 'none'})
                    self.assertEqual(options, expected)
                self.assertEqual(apt_arguments(records[0])[0]['Dir::State::lists'],
                                 apt_arguments(records[1])[0]['Dir::State::lists'])
                self.assertFalse(Path(apt_arguments(records[0])[0]['Dir::State::lists']).exists())
                selected = Path(apt_arguments(records[0])[0]['Dir::Etc::sourcelist'])
                self.assertEqual(selected.parent, self.directory)
                self.assertTrue(selected.name.startswith('gz-ubuntu-'))
                self.assertEqual(selected.suffix, '.sources')
                self.assertFalse(selected.exists(), 'owned source must be cleaned after APT')
                expected = NATIVE_TEXT.replace('mirror+file:/etc/apt/apt-mirrors.txt',
                                             'https://archive.ubuntu.com/ubuntu').replace(
                                                 'mirror+file:/etc/apt/apt-security-mirrors.txt',
                                                 'https://security.ubuntu.com/ubuntu')
                expected = expected.replace('URIs: https://archive.ubuntu.com/ubuntu\n',
                                            'URIs: https://archive.ubuntu.com/ubuntu\nBy-Hash: force\nTargets: Packages\n').replace(
                                                'URIs: https://security.ubuntu.com/ubuntu\n',
                                                'URIs: https://security.ubuntu.com/ubuntu\nBy-Hash: force\nTargets: Packages\n')
                self.assertEqual([row['source'] for row in self.captured_sources], [expected, expected])
                self.assertEqual([row['mode'] for row in self.captured_sources], [0o600, 0o600])
                self.assertEqual(self.native.read_text(), NATIVE_TEXT)
                self.assertEqual(apt_arguments(records[0])[1], ['--error-on=any', 'update'])
                self.assertEqual(apt_arguments(records[1])[1], ['install', '-y', *PACKAGES])

    def test_failed_update_stops_every_block_before_install_without_retry(self):
        for index, block in enumerate(self.blocks):
            with self.subTest(block=index):
                status, records = self.capture(block, update_exit=100)
                self.assertEqual(status, 100)
                self.assertEqual(len(records), 1)
                self.assertEqual(apt_arguments(records[0])[1], ['--error-on=any', 'update'])
                self.assertFalse(Path(apt_arguments(records[0])[0]['Dir::Etc::sourcelist']).exists())
                self.assertEqual(self.native.read_text(), NATIVE_TEXT)
        # Unknown native mirror configurations fail closed before any APT action.
        self.native.write_text(NATIVE_TEXT.replace('apt-mirrors.txt', 'unselected.txt'))
        for index, block in enumerate(self.blocks):
            with self.subTest(unknown_source=index):
                status, records = self.capture(block)
                self.assertNotEqual(status, 0)
                self.assertEqual(records, [])
                self.assertEqual(list(self.directory.glob('gz-ubuntu-*.sources')), [])

    def test_whole_metadata_refresh_is_bounded_and_only_follows_integrity_failure(self):
        integrity = ('E: Failed to fetch https://archive.ubuntu.com/ubuntu/Packages.xz '
                     'File has unexpected size (1 != 2)\nE: Some index files failed to download.')
        # Real logs can have one blank E: fetch companion alongside a detailed
        # integrity failure. It is not a standalone reason to retry.
        blank = '\nE: Failed to fetch https://archive.ubuntu.com/ubuntu/other.xz'
        for block in self.blocks:
            status, rows = self.capture(block, '100,0', integrity + blank)
            self.assertEqual(status, 0)
            self.assertEqual([apt_arguments(row)[1][0] for row in rows],
                             ['--error-on=any', '--error-on=any', 'install'])
            paths = [apt_arguments(row)[0]['Dir::State::lists'] for row in rows]
            self.assertNotEqual(paths[0], paths[1])
            self.assertEqual(paths[1], paths[2])
            self.assertTrue(all(not Path(path).exists() for path in paths))
            for message, expected_updates in ((integrity, 2), (blank.lstrip(), 1), ('E: network failed', 1),
                    (integrity + '\nE: The repository is not signed. NO_PUBKEY', 1),
                    (integrity + '\nE: Failed to fetch https://archive.ubuntu.com/other Could not resolve host', 1)):
                with self.subTest(message=message):
                    status, rows = self.capture(block, 100, message)
                    self.assertNotEqual(status, 0)
                    self.assertEqual(len(rows), expected_updates)
                    self.assertTrue(all('install' not in row for row in rows))
            status, rows = self.capture(block, '100,0', integrity,
                                        extra={'APT_BUDGET_CALLS': '2'})
            self.assertNotEqual(status, 0)
            self.assertEqual(len(rows), 1, 'expired common budget must prevent a second update')
            self.assertEqual(list(self.directory.glob('gz-apt-*')), [])

    def test_timeout_keeps_actual_channels_after_reap_without_install_or_retry(self):
        for index, block in enumerate(self.blocks):
            with self.subTest(block=index):
                status, rows = self.capture(block, extra={'APT_STALL': '1'})
                self.assertNotEqual(status, 0)
                self.assertEqual(len(rows), 1, 'timeout must not trigger integrity-only refresh')
                self.assertIn('TimeoutExpired', self.last_result.stderr)
                self.assertIn('partial actual APT stdout', self.last_result.stdout)
                self.assertIn('partial actual APT stderr', self.last_result.stderr)
                retained = self.last_cwd / 'artifacts/verification/ubuntu-provisioning'
                self.assertEqual(sorted(path.name for path in retained.iterdir()),
                                 ['update-1.stderr', 'update-1.stdout'])
                for channel in ('stdout', 'stderr'):
                    path = retained / ('update-1.' + channel)
                    self.assertEqual(path.read_text(), 'partial actual APT ' + channel + '\n')
                    self.assertEqual(path.stat().st_mode & 0o777, 0o600)
                self.assertEqual(list(self.directory.glob('gz-apt-*')), [])
                self.assertFalse(Path(apt_arguments(rows[0])[0]['Dir::State::lists']).exists())

    def test_slow_archive_restarts_once_on_ranked_alternate_in_fresh_lists(self):
        hosts = {'GZ_APT_ARCHIVE_HOSTS': 'azure.archive.ubuntu.com us.archive.ubuntu.com'}
        for block in self.blocks:
            status, rows = self.capture(block, extra={**hosts, 'APT_STALL': 'first'})
            self.assertEqual(status, 0, self.last_result.stderr)
            self.assertEqual([apt_arguments(row)[1][0] for row in rows],
                             ['--error-on=any', '--error-on=any', 'install'])
            self.assertIn('URIs: https://azure.archive.ubuntu.com/ubuntu', self.captured_sources[0]['source'])
            self.assertIn('URIs: https://us.archive.ubuntu.com/ubuntu', self.captured_sources[1]['source'])
            self.assertEqual(self.captured_sources[1]['source'], self.captured_sources[2]['source'])
            self.assertIn('URIs: https://security.ubuntu.com/ubuntu', self.captured_sources[2]['source'])
            dirs = [apt_arguments(row)[0]['Dir::State::lists'] for row in rows]
            self.assertNotEqual(dirs[0], dirs[1])
            self.assertEqual(dirs[1], dirs[2])
        status, rows = self.capture(self.blocks[0], extra={**hosts, 'APT_STALL': '1'})
        self.assertNotEqual(status, 0)
        self.assertEqual(len(rows), 2)
        # APT can report a per-file failure before emitting its final E: summary.
        for warning in ['Err:4 archive noble InRelease', 'W: an invalid signature was encountered']:
            status, rows = self.capture(self.blocks[0], extra={
                **hosts, 'APT_STALL': 'first', 'APT_STALL_LINE': warning})
            self.assertNotEqual(status, 0)
            self.assertEqual(len(rows), 1)
        status, rows = self.capture(self.blocks[0], extra={'GZ_APT_ARCHIVE_HOSTS': 'unknown.example'})
        self.assertNotEqual(status, 0)
        self.assertFalse(rows)
        status, rows = self.capture(self.blocks[0], 100, 'E: BADSIG', extra=hosts)
        self.assertNotEqual(status, 0)
        self.assertEqual(len(rows), 1)

    def test_runner_uses_completed_range_to_rank_only_ubuntu_archives(self):
        probe = self.directory / 'probe'
        subprocess.run(['rustc', '--edition=2024', str(ROOT / 'scripts/ci-ubuntu-mirror.rs'),
                        '-o', probe], check=True)
        curl = self.command_path / 'curl'
        curl.write_text('#!/usr/bin/python3\nimport sys\n'
                        'assert "--range" in sys.argv and "0-1048575" in sys.argv and "--max-time" in sys.argv\n'
                        'print("206 1048576" if "//azure." in sys.argv[-1] else "200 100", end="")\n')
        curl.chmod(0o755)
        env = dict(os.environ, PATH=str(self.command_path))
        def rank():
            return subprocess.check_output([probe], env=env, text=True, stderr=subprocess.PIPE).split()
        self.assertEqual(rank(), ['azure.archive.ubuntu.com', 'archive.ubuntu.com'])
        curl.unlink()
        self.assertEqual(rank(), ['archive.ubuntu.com', 'us.archive.ubuntu.com'])

    def test_package_only_target_selection_normalizes_native_defaults_and_refuses_malformed_fields(self):
        for value in ('Packages', 'Packages Translations DEP-11 CNF'):
            self.native.write_text(NATIVE_TEXT.replace('Types: deb\n',
                                                       'Types: deb\nTargets: ' + value + '\n'))
            for block in self.blocks:
                status, _ = self.capture(block)
                self.assertEqual(status, 0)
                self.assertEqual(self.captured_sources[0]['source'].count('Targets: Packages\n'), 2)
                self.assertNotIn('Targets: Packages Translations', self.captured_sources[0]['source'])
        for field in ('Targets: \n', 'Targets: Packages\nTargets: CNF\n',
                      'Targets: Packages\n continued\n', 'Targets: Packages/path\n',
                      'Targets: Päckages\n', 'Targets-Add: Extra\n',
                      'Targets-Remove: Packages\n'):
            self.native.write_text(NATIVE_TEXT.replace('Types: deb\n', 'Types: deb\n' + field, 1))
            status, rows = self.capture(self.blocks[0])
            self.assertNotEqual(status, 0)
            self.assertEqual(rows, [])

    def test_owned_cleanup_failures_preserve_state_and_refuse_replacement(self):
        for extra in ({'APT_CLEANUP_EXIT': '19'}, {'APT_REPLACE_STATE': '1'}):
            with self.subTest(extra=extra):
                status, rows = self.capture(self.blocks[0], extra=extra)
                self.assertNotEqual(status, 0)
                self.assertEqual(len(rows), 2)
                state = Path(apt_arguments(rows[-1])[0]['Dir::State::lists']).parent
                self.assertTrue(state.exists(), 'failed cleanup must retain remaining state')
                self.assertTrue(list(self.directory.glob('gz-apt-capture-*')))
                if 'APT_REPLACE_STATE' in extra:
                    self.assertTrue(state.with_name(state.name + '-retained').exists())

    def test_native_by_hash_override_is_exact_and_malformed_fields_refuse(self):
        for value in ('yes', 'no', 'force'):
            self.native.write_text(NATIVE_TEXT.replace('Types: deb\n',
                                                       'Types: deb\nBy-Hash: ' + value + '\n'))
            for block in self.blocks:
                status, _ = self.capture(block)
                self.assertEqual(status, 0)
                for row in self.captured_sources:
                    self.assertEqual(row['source'].count('By-Hash: force\n'), 2)
                    if value != 'force':
                        self.assertNotIn('By-Hash: ' + value + '\n', row['source'])
        for field in ('By-Hash: maybe\n', 'By-Hash: no\nBy-Hash: yes\n',
                      'By-Hash: no\n continued\n'):
            self.native.write_text(NATIVE_TEXT.replace('Types: deb\n', 'Types: deb\n' + field, 1))
            for block in self.blocks:
                status, rows = self.capture(block)
                self.assertNotEqual(status, 0)
                self.assertEqual(rows, [])
                self.assertEqual(list(self.directory.glob('gz-ubuntu-*.sources')), [])

    def test_actual_bootstrap_reacquires_release_and_indexes_in_new_state(self):
        # Run the actual bootstrap orchestration with real unprivileged APT
        # update and a recorded, never-executed install. Trusted is fixture-only.
        repo = self.directory / 'refresh-repository'
        index = repo / 'dists/fixture/main/binary-amd64/Packages'
        index.parent.mkdir(parents=True)
        release = repo / 'dists/fixture/Release'
        first = b'Package: refresh-control\nVersion: 1\nArchitecture: amd64\nDescription: fixture\n\n'
        second = first.replace(b'Version: 1', b'Version: 2')
        extra = b'unneeded default index must never be fetched\n'
        extra_index = repo / 'dists/fixture/main/extra-index'
        extra_index.write_bytes(extra)
        def publish(payload):
            digest = hashlib.sha256(payload).hexdigest()
            pending = release.with_suffix('.pending')
            pending.write_text('Origin: Private fixture\nLabel: Private fixture\nSuite: fixture\n'
                               'Codename: fixture\nDate: ' + formatdate(usegmt=True)
                               + '\nArchitectures: amd64\nComponents: main\nSHA256:\n '
                               + digest + ' ' + str(len(payload))
                               + ' main/binary-amd64/Packages\n '
                               + hashlib.sha256(extra).hexdigest() + ' ' + str(len(extra))
                               + ' main/extra-index\n')
            pending.replace(release)
            return digest
        publish(first)
        index.write_bytes(b'wrong initial stable bytes\n')
        requests = []
        switched = []
        retried = []
        transition = threading.Lock()
        class Handler(http.server.SimpleHTTPRequestHandler):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, directory=str(repo), **kwargs)
            def do_GET(self):
                with transition:
                    requests.append(self.path)
                    if self.path.endswith('/' + hashlib.sha256(second).hexdigest()) and not retried:
                        retried.append(True)
                        self.close_connection = True
                        self.connection.shutdown(2)
                        self.connection.close()
                        return
                    super().do_GET()
                    if self.path == '/dists/fixture/main/binary-amd64/Packages' and not switched:
                        digest = hashlib.sha256(second).hexdigest()
                        immutable = index.parent / 'by-hash/SHA256' / digest
                        immutable.parent.mkdir(parents=True)
                        immutable.write_bytes(second)
                        index.write_bytes(second)
                        publish(second)
                        switched.append(True)
            def log_message(self, *args):
                pass
        server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        deadline = min(float(os.environ.get('GZ_VERIFY_DEADLINE', 'inf')),
                       time.monotonic() + 30)
        try:
            private = self.directory / 'native-update-config'
            private.mkdir()
            config = self.directory / 'apt-private.conf'
            config.write_text('Dir::Etc::main "/dev/null";\nDir::Etc::parts "' + str(private)
                              + '";\nDir::Log "' + str(private) + '";\n'
                              'Acquire::http::Proxy "DIRECT";\nAcquire::https::Proxy "DIRECT";\n'
                              'Acquire::Languages "none";\nAPT::Architecture "amd64";\n'
                              'Acquire::IndexTargets::deb::Extra { MetaKey "$(COMPONENT)/extra-index"; '
                              'ShortDescription "Extra"; Description "Unneeded fixture index"; '
                              'DefaultEnabled "true"; Optional "false"; };\n'
                              'APT::Sandbox::User "' + pwd.getpwuid(os.getuid()).pw_name + '";\n')
            self.native.write_text('Types: deb\nURIs: mirror+file:/etc/apt/apt-mirrors.txt\n'
                                   'Suites: fixture\nComponents: main\nArchitectures: amd64\nTrusted: yes\n')
            block = self.blocks[0].replace('https://archive.ubuntu.com/ubuntu',
                                           'http://127.0.0.1:' + str(server.server_port))
            status, rows = self.capture(block, extra={'APT_REAL_UPDATE': '1', 'APT_CONFIG': str(config)})
            self.assertEqual(status, 0)
            self.assertEqual([apt_arguments(row)[1][0] for row in rows],
                             ['--error-on=any', '--error-on=any', 'install'])
            lists = [apt_arguments(row)[0]['Dir::State::lists'] for row in rows]
            self.assertNotEqual(lists[0], lists[1])
            self.assertEqual(lists[1], lists[2])
            self.assertEqual(requests.count('/dists/fixture/Release'), 2)
            self.assertEqual(switched, [True])
            self.assertEqual(retried, [True], 'actual APT must retry the disconnected file')
            expected_path = '/dists/fixture/main/binary-amd64/by-hash/SHA256/' + hashlib.sha256(second).hexdigest()
            self.assertGreaterEqual(requests.count(expected_path), 2)
            self.assertTrue(all('extra-index' not in path
                                and hashlib.sha256(extra).hexdigest() not in path for path in requests),
                            'Targets: Packages must exclude even configured default non-package indexes')
            self.assertIn('/dists/fixture/main/binary-amd64/by-hash/SHA256/'
                          + hashlib.sha256(second).hexdigest(), requests)
            self.assertEqual(list(self.directory.glob('gz-apt-*')), [])
            self.assertLess(time.monotonic(), deadline)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)
            self.assertFalse(thread.is_alive())
            self.assertLess(time.monotonic(), deadline)

    def test_actual_apt_immutable_index_avoids_mutable_mismatch_and_fails_closed(self):
        # This loopback-only trusted fixture proves actual APT index addressing
        # and hash validation, not Release signature authentication. Production
        # Signed-By and all authentication defaults remain covered above.
        repo = self.directory / 'repository'
        index = repo / 'dists/fixture/main/binary-amd64/Packages'
        index.parent.mkdir(parents=True)
        packages = (b'Package: immutable-index-control\nVersion: 1\nArchitecture: amd64\n'
                    b'Maintainer: Test <test@example.invalid>\nDescription: never installed\n\n')
        digest = hashlib.sha256(packages).hexdigest()
        immutable = index.parent / 'by-hash/SHA256' / digest
        immutable.parent.mkdir(parents=True)
        immutable.write_bytes(packages)
        index.write_bytes(b'intentionally inconsistent stable index\n')
        release = repo / 'dists/fixture/Release'
        release.write_text('Origin: Private test\nLabel: Private test\nSuite: fixture\n'
                           'Codename: fixture\nArchitectures: amd64\nComponents: main\n'
                           'SHA256:\n ' + digest + ' ' + str(len(packages))
                           + ' main/binary-amd64/Packages\n')
        requests = []
        class Handler(http.server.SimpleHTTPRequestHandler):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, directory=str(repo), **kwargs)
            def do_GET(self):
                requests.append(self.path)
                super().do_GET()
            def log_message(self, *args):
                pass
        server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        deadline = min(float(os.environ.get('GZ_VERIFY_DEADLINE', 'inf')),
                       time.monotonic() + 30)
        try:
            status, _ = self.capture(self.blocks[0])
            self.assertEqual(status, 0)
            # Use actual production bootstrap output, narrowed to this private
            # single suite. Trusted is test-only; no package download/install.
            source = self.captured_sources[0]['source'].split('\n\n')[0]
            source = source.replace('https://archive.ubuntu.com/ubuntu',
                                    'http://127.0.0.1:' + str(server.server_port))
            source = source.replace('Suites: noble noble-updates noble-backports', 'Suites: fixture')
            source = source.replace('Components: main restricted universe multiverse', 'Components: main')
            source = source.replace('Signed-By: ' + KEYRING, 'Trusted: yes')
            for case in ('valid', 'missing_hash', 'valid_stable_fallback', 'tampered_hash'):
                with self.subTest(case=case):
                    if case == 'missing_hash':
                        immutable.unlink()
                    elif case == 'valid_stable_fallback':
                        index.write_bytes(packages)
                    elif case == 'tampered_hash':
                        immutable.write_bytes(b'wrong immutable bytes\n')
                        index.write_bytes(b'intentionally inconsistent stable index\n')
                    stable_before = index.read_bytes()
                    state = self.directory / ('apt-' + case)
                    for name in ('lists/partial', 'archives/partial', 'config.d', 'preferences.d'):
                        (state / name).mkdir(parents=True, exist_ok=True)
                    selected = state / 'selected.sources'
                    selected.write_text(source)
                    (state / 'status').write_bytes(b'')
                    options = {'Dir::Etc::main': '/dev/null', 'Dir::Etc::parts': str(state / 'config.d'),
                               'Dir::Etc::sourcelist': str(selected), 'Dir::Etc::sourceparts': '-',
                               'Dir::Etc::preferences': '/dev/null',
                               'Dir::Etc::preferencesparts': str(state / 'preferences.d'),
                               'Dir::State::status': str(state / 'status'),
                               'Dir::State::lists': str(state / 'lists'),
                               'Dir::Cache::archives': str(state / 'archives'),
                               'Dir::Cache::pkgcache': str(state / 'pkgcache.bin'),
                               'Dir::Cache::srcpkgcache': str(state / 'srcpkgcache.bin'),
                               'Debug::NoLocking': '1', 'APT::Architecture': 'amd64',
                               'Dir::Log': str(state),
                               'APT::Sandbox::User': pwd.getpwuid(os.getuid()).pw_name,
                               'Acquire::Languages': 'none',
                               'Acquire::http::Proxy::127.0.0.1': 'DIRECT',
                               'Acquire::http::Timeout': '5', 'Acquire::Retries': '0'}
                    command = ['/usr/bin/apt-get']
                    for key, value in options.items():
                        command.extend(['-o', key + '=' + value])
                    command.extend(['--error-on=any', 'update'])
                    environment = {key: value for key, value in os.environ.items()
                                   if key != 'APT_CONFIG' and not key.lower().endswith('_proxy')}
                    environment['LC_ALL'] = 'C'
                    requests.clear()
                    remaining = deadline - time.monotonic()
                    self.assertGreater(remaining, 0)
                    result = subprocess.run(command, env=environment, capture_output=True,
                                            text=True, timeout=min(10, remaining))
                    valid = case in ('valid', 'valid_stable_fallback')
                    self.assertEqual(result.returncode == 0, valid, result.stdout + result.stderr)
                    self.assertIn('/dists/fixture/main/binary-amd64/by-hash/SHA256/' + digest, requests)
                    stable_path = '/dists/fixture/main/binary-amd64/Packages'
                    if case == 'valid':
                        self.assertNotIn(stable_path, requests)
                    elif case in ('missing_hash', 'valid_stable_fallback'):
                        # APT may retry the stable name after an immutable 404;
                        # only the exact Release-hashed bytes may succeed.
                        self.assertIn(stable_path, requests)
                    if not valid:
                        self.assertRegex(result.stdout + result.stderr,
                                         r'Hash Sum mismatch|File has unexpected size')
                    self.assertEqual(index.read_bytes(), stable_before)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)
            self.assertFalse(thread.is_alive())
            self.assertLess(time.monotonic(), deadline)

    def test_actual_private_apt_resolver_ignores_cached_unselected_repository(self):
        # Query actual APT candidate selection with private status/index/cache
        # only. No install, download or simulation archive is needed. This does
        # not establish signature or package-installation success.
        for name in ('sources', 'config.d', 'preferences.d', 'lists/partial', 'archives/partial'):
            (self.directory / name).mkdir(parents=True)
        main = self.directory / 'selected.sources'
        status, records = self.capture(self.blocks[0])
        self.assertEqual(status, 0)
        # Use the actual private bootstrap output as the native APT input, with
        # only its keyring remapped to this explicitly noncryptographic fixture.
        main.write_text(self.captured_sources[0]['source'].replace(KEYRING, str(self.keyring)))
        extra = self.directory / 'sources/extra.list'
        extra.write_text('deb https://packages.microsoft.com/ubuntu/24.04/prod noble main\n')
        for filename, version in (
                ('archive.ubuntu.com_ubuntu_dists_noble_main_binary-amd64_Packages', '1'),
                ('packages.microsoft.com_ubuntu_24.04_prod_dists_noble_main_binary-amd64_Packages', '99')):
            (self.directory / 'lists' / filename).write_text(
                'Package: review-ubuntu-selection\nVersion: ' + version + '\nArchitecture: amd64\n'
                'Maintainer: Review <review@example.invalid>\nInstalled-Size: 1\n'
                'Filename: pool/review-ubuntu-selection_' + version + '_amd64.deb\nSize: 1\n'
                'SHA256: ' + '0' * 64 + '\nDescription: nonexecuted resolver fixture\n\n')
        for name in ('status', 'extended_states', 'preferences'):
            (self.directory / name).write_bytes(b'')
        options = {'Debug::NoLocking': '1', 'APT::Architecture': 'amd64',
            'Dir::Etc::main': '/dev/null', 'Dir::Etc::parts': str(self.directory / 'config.d'),
            'Dir::Etc::sourcelist': str(main), 'Dir::Etc::preferences': str(self.directory / 'preferences'),
            'Dir::Etc::preferencesparts': str(self.directory / 'preferences.d'),
            'Dir::State::status': str(self.directory / 'status'),
            'Dir::State::extended_states': str(self.directory / 'extended_states'),
            'Dir::State::lists': str(self.directory / 'lists'),
            'Dir::Cache::archives': str(self.directory / 'archives'),
            'Dir::Cache::pkgcache': str(self.directory / 'pkgcache.bin'),
            'Dir::Cache::srcpkgcache': str(self.directory / 'srcpkgcache.bin')}
        # Consume the actual production sourceparts value; the source filename is
        # remapped to the private fixture instead of touching host configuration.
        production, _ = apt_arguments(records[0])
        self.assertTrue({'Dir::Etc::sourcelist', 'Dir::Etc::sourceparts'} <= set(production))
        original = {p: p.read_bytes() for p in (main, extra, self.directory / 'status', self.directory / 'extended_states')}
        environment = dict(os.environ, LC_ALL='C')
        environment.pop('APT_CONFIG', None)
        for sourceparts, expected in ((str(extra.parent), '99'), (production['Dir::Etc::sourceparts'], '1')):
            command = ['/usr/bin/apt-cache']
            for key, value in {**options, 'Dir::Etc::sourceparts': sourceparts}.items():
                command.extend(['-o', key + '=' + value])
            command.extend(['policy', 'review-ubuntu-selection'])
            result = subprocess.run(command, env=environment, capture_output=True, text=True, timeout=15)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            candidates = [line.partition(':')[2].strip() for line in result.stdout.splitlines()
                          if line.startswith('  Candidate: ')]
            self.assertEqual(candidates, [expected], result.stdout)
            if expected == '1':
                self.assertNotIn('packages.microsoft.com', result.stdout)
            self.assertEqual(original, {p: p.read_bytes() for p in original})
            self.assertEqual(list((self.directory / 'archives/partial').iterdir()), [])


if __name__ == '__main__':
    unittest.main()
