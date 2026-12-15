# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Exercise bootstrap shell argv and private APT selection without host actions.

Shell tests substitute command recorders for sudo/APT. The real apt-cache query uses
only synthetic cached indexes; none of these controls establishes signatures,
package installation or hosted qualification.
"""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import textwrap
import unittest

ROOT = Path(__file__).resolve().parents[1]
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
        self.blocks = bootstrap_blocks()
        self.assertEqual(len(self.blocks), 4)
        commands = self.directory / 'commands'
        commands.mkdir()
        # PATH contains only these owned substitutes. No real sudo or APT can
        # run while exercising the production shell's quoting/array expansion.
        fixtures = {
            'python3': '#!/bin/sh\n/bin/cat >/dev/null\n',
            'sudo': '#!/bin/sh\ntest "$1" = apt-get || exit 89\nexec "$@"\n',
            'apt-get': ('#!/usr/bin/python3\nimport json,os,sys\n'
                        'with open(os.environ["APT_RECORD"],"a") as f: f.write(json.dumps(sys.argv[1:])+chr(10))\n'
                        'raise SystemExit(int(os.environ["APT_UPDATE_EXIT"]) if "update" in sys.argv[1:] else 0)\n'),
        }
        for name, source in fixtures.items():
            path = commands / name
            path.write_text(source)
            path.chmod(0o755)
        self.command_path = commands

    def capture(self, block, update_exit=0):
        record = self.directory / 'apt-argv.jsonl'
        record.unlink(missing_ok=True)
        result = subprocess.run(['/usr/bin/bash', '-e', '-o', 'pipefail', '-c', block],
            env={'PATH': str(self.command_path), 'APT_RECORD': str(record),
                 'APT_UPDATE_EXIT': str(update_exit), 'LC_ALL': 'C'},
            capture_output=True, text=True, timeout=5)
        rows = [json.loads(line) for line in record.read_text().splitlines()] if record.exists() else []
        return result.returncode, rows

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
                    self.assertEqual(options, {
                        'Dir::Etc::sourcelist': '/etc/apt/sources.list.d/ubuntu.sources',
                        'Dir::Etc::sourceparts': '-'})
                self.assertEqual(apt_arguments(records[0])[1], ['--error-on=any', 'update'])
                self.assertEqual(apt_arguments(records[1])[1], ['install', '-y', *PACKAGES])

    def test_failed_update_stops_every_block_before_install_without_retry(self):
        for index, block in enumerate(self.blocks):
            with self.subTest(block=index):
                status, records = self.capture(block, update_exit=100)
                self.assertEqual(status, 100)
                self.assertEqual(len(records), 1)
                self.assertEqual(apt_arguments(records[0])[1], ['--error-on=any', 'update'])

    def test_actual_private_apt_resolver_ignores_cached_unselected_repository(self):
        # Query actual APT candidate selection with private status/index/cache
        # only. No install, download or simulation archive is needed. This does
        # not establish signature or package-installation success.
        for name in ('sources', 'config.d', 'preferences.d', 'lists/partial', 'archives/partial'):
            (self.directory / name).mkdir(parents=True)
        main = self.directory / 'selected.sources'
        main.write_text('Types: deb\nURIs: https://archive.ubuntu.com/ubuntu\n'
                        'Suites: noble\nComponents: main\nSigned-By: ' + str(self.keyring) + '\n')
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
        status, records = self.capture(self.blocks[0])
        self.assertEqual(status, 0)
        production, _ = apt_arguments(records[0])
        self.assertEqual(set(production), {'Dir::Etc::sourcelist', 'Dir::Etc::sourceparts'})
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
