#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Keep independent Python authentication and Rust/GPU CI; C++ provisioning is retired."""
from pathlib import Path
import os
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SignedMetadataWorkflow(unittest.TestCase):
    def test_wire_only_jobs_keep_rust_gpu_and_sandbox_dependencies(self):
        workflow = (ROOT / '.github/workflows/ci.yml').read_text()
        for retired in ('scripts/bootstrap-zenoh-native.py', 'scripts/stage-zenoh-package-metadata.py',
                        'artifacts/zenoh-native-reference', 'GZ_ZENOH_REFERENCE_ROOT',
                        'artifacts/check-signed-apt'):
            self.assertNotIn(retired, workflow)
        for required in ('build-essential', 'libssl-dev', 'pkg-config', 'protobuf-compiler',
                         'libprotobuf-dev', 'gpgv', 'mesa-vulkan-drivers', 'libvulkan1',
                         'unshare -Ur true', 'fail-fast: false', 'if-no-files-found: error',
                         'python3 scripts/verify.py || status=$?',
                         'python3 scripts/verify.py --renderer-companion || status=$?', 'exit "$status"'):
            self.assertIn(required, workflow)

    def test_python_profile_is_authenticated_separately_before_native_build_in_both_jobs(self):
        workflow = (ROOT / '.github/workflows/ci.yml').read_text()
        # Historical ID retained for the independent Python assertions; there
        # is deliberately no native C++ build stage after the owner retirement.
        python = workflow.index('      - name: Install the independently locked Python security packages')
        run = workflow.index('      - name: Run python3 scripts/verify.py')
        self.assertLess(python, run)
        step = workflow[python:run]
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


    def test_authored_cpp_sources_and_dedicated_support_are_absent(self):
        # Source policy only; frozen artifacts, archives and shared C dependencies are not scanned.
        excluded = {'.git', 'artifacts', 'target', 'vendor', 'cache', 'evidence', 'osrf-dart'}
        for directory in ('crates', 'scripts', 'reference', 'tests'):
            for parent, dirs, files in os.walk(ROOT / directory, followlinks=False):
                dirs[:] = [name for name in dirs if name not in excluded]
                for name in files:
                    path = Path(parent) / name
                    self.assertFalse(path.suffix == '.C' or path.suffix.lower() in
                                     {'.cc', '.cpp', '.cxx', '.c++', '.hh', '.hpp', '.hxx'}, str(path))
        for name in (
            'planning/benchmarks/zenoh-matched-streams-v1/raw/native-pipeline-source.cc',
            'planning/benchmarks/zenoh-matched-streams-c3/raw/native-pipeline-source.cc',
        ):
            self.assertFalse((ROOT / name).exists(), name)
        for name in (
            'scripts/probe-capsule.py',
            'scripts/probe-cylinder.py',
            'scripts/probe-headless-imu.py',
            'scripts/probe-imu-activation.py',
            'scripts/probe-imu-interest.py',
            'scripts/probe-imu-orientation.py',
            'scripts/probe-imu-rate.py',
            'scripts/probe-input-imu.py',
            'scripts/probe-joint-effort.py',
            'scripts/probe-joint-force-text.py',
            'scripts/probe-joints.py',
            'scripts/probe-lifecycle-controls.py',
            'scripts/probe-local-resources.py',
            'scripts/probe-model-contacts.py',
            'scripts/probe-noise.py',
            'scripts/probe-offline-fuel.py',
            'scripts/probe-physics-inputs.py',
            'scripts/probe-pose-rate.py',
            'scripts/probe-sensor-schedule.py',
            'scripts/probe-tpe-static.py',
            'scripts/probe-world-physics.py',
            'scripts/bootstrap-native.py',
            'scripts/bootstrap-zenoh-native.py',
            'scripts/bootstrap-zenoh-headless.py',
            'scripts/native-peer.py',
            'scripts/native_reference.py',
            'scripts/stage-zenoh-package-metadata.py',
            'scripts/inventory-native-tests.py',
            'scripts/run-native-registration-baseline.py',
            'scripts/summarize-native-math-runtime.py',
            'scripts/benchmark-tpe-contacts.py',
            'scripts/benchmark-tpe-motion.py',
            'scripts/benchmark-headless-pipeline.py',
            'reference/build-reference.py',
            'reference/capture_math_runtime.py',
            'reference/apt-sources.sh',
            'reference/Dockerfile',
            'reference/Dockerfile.dockerignore',
            'crates/gz-camera-output/tests/fixtures/capture-camera-info.py',
            'planning/transport-reference-lock.json',
            'planning/zenoh-native-lock.json',
            'planning/zenoh-native-packages.json',
            'planning/zenoh-native-package-archive.json',
            'reference/headless-tpe.lock.json',
        ):
            self.assertFalse((ROOT / name).exists(), name)



if __name__ == '__main__':
    unittest.main()
