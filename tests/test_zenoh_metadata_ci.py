#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Archived input staging must retain the real verification and build chain."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SignedMetadataWorkflow(unittest.TestCase):
    def test_staging_precedes_unchanged_verification_build_and_validation(self):
        workflow = (ROOT / '.github/workflows/ci.yml').read_text()
        step = workflow.split('      - name: Authenticate the archived Ubuntu snapshot', 1)[1]
        step = step.split('      - uses: actions/cache@', 1)[0]
        # These assertions own the native chain; the independent Python step
        # below has its own signed-release and ordering controls.
        python = step.index('      - name: Install the independently locked Python security packages')
        build = step.index('      - name: Build and validate the selected Zenoh client reference')
        step = step[:python] + step[build:]
        required = [
            'python3 scripts/stage-zenoh-package-metadata.py',
            'python3 scripts/bootstrap-zenoh-native.py --verify-packages-only',
            'file:%s/repo/\\ttype:index',
            'https://azure.archive.ubuntu.com/ubuntu/\\tpriority:1 type:deb',
            'https://archive.ubuntu.com/ubuntu/\\tpriority:2 type:deb',
            'https://snapshot.ubuntu.com/ubuntu/%s/\\tpriority:3 type:deb',
            'https://raw.githubusercontent.com/gazebosim-rs/gz-sim-rs/87aeb49fba2408cdca9d26f1a55e9e2633a4fcfc/\\tpriority:4 type:deb',
            'Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg',
            '-o Acquire::https::Timeout=15',
            'sudo apt-get "${options[@]}" --error-on=any update',
            'sudo apt-get "${options[@]}" -y --allow-downgrades install "${packages[@]}"',
            'artifacts/check-signed-apt\n      - name:',
            'Build and validate the selected Zenoh client reference',
            "subprocess.run(['curl', '--fail', '--location', archive_url, '--output', str(archive)], check=True)",
            "if hashlib.sha256(archive.read_bytes()).hexdigest() != vendor['sha256']:",
            "subprocess.run(['python3', 'scripts/bootstrap-zenoh-native.py', '--jobs', '2', '--vendor-archive', str(archive.resolve())], check=True)",
            "subprocess.run(['python3', 'scripts/bootstrap-zenoh-native.py', '--validate-only'], check=True)",
        ]
        for command in required:
            self.assertEqual(step.count(command), 1, command)
        positions = [step.index(command) for command in required]
        self.assertEqual(positions, sorted(positions))
        self.assertNotIn('continue-on-error:', step)
        self.assertNotIn('|| true', step)
        self.assertIn('python3 scripts/verify.py || status=$?', workflow)
        self.assertIn('exit "$status"', workflow)
        self.assertIn('if-no-files-found: error', workflow)

    def test_python_profile_is_authenticated_separately_before_native_build_in_both_jobs(self):
        workflow = (ROOT / '.github/workflows/ci.yml').read_text()
        native = workflow.index('      - name: Authenticate the archived Ubuntu snapshot')
        damaged = workflow.index('      - name: Check that APT rejects a damaged transitive package')
        python = workflow.index('      - name: Install the independently locked Python security packages')
        build = workflow.index('      - name: Build and validate the selected Zenoh client reference')
        self.assertLess(native, damaged)
        self.assertLess(damaged, python)
        self.assertLess(python, build)
        step = workflow[python:build]
        required = [
            "profile = python_binding_build.load_profile(Path('.'))",
            "apt = Path('artifacts/python-ci-apt').resolve()",
            "'Suites: noble-security\\nComponents: main\\n'",
            "'Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg\\n'",
            "subprocess.run(['sudo', 'apt-get', *options, '--error-on=any', 'update'], check=True)",
            "release = python_binding_build.verify_apt_release(Path('.'), apt / 'lists')",
            "retained = proof / 'noble-security.InRelease'",
            "with retained.open('xb') as stream:",
            "subprocess.run(['sudo', 'apt-get', *options, 'install', '-y', '--allow-downgrades',",
            "*python_binding_build.package_specs(Path('.'))], check=True)",
        ]
        for text in required:
            self.assertEqual(step.count(text), 1, text)
        self.assertEqual([step.index(text) for text in required],
                         sorted(step.index(text) for text in required))
        self.assertIn('fail-fast: false', workflow)
        for name in ('verify-core', 'verify-renderer'):
            self.assertIn('- check: ' + name, workflow)
        self.assertIn('python3 scripts/verify.py --renderer-companion || status=$?', workflow)
        self.assertNotIn('continue-on-error:', step)
        self.assertNotIn('|| true', step)


if __name__ == '__main__':
    unittest.main()
