#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Keep Rust, general Python and GPU CI; C++ provisioning is retired."""
from pathlib import Path
import os
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SignedMetadataWorkflow(unittest.TestCase):
    def test_wire_only_jobs_keep_rust_gpu_and_sandbox_dependencies(self):
        workflow = (ROOT / '.github/workflows/ci.yml').read_text()
        for retired in ('scripts/bootstrap-zenoh-native.py', 'scripts/stage-zenoh-package-metadata.py',
                        'artifacts/zenoh-native-reference', 'GZ_ZENOH_REFERENCE_ROOT',
                        'artifacts/check-signed-apt'):
            self.assertNotIn(retired, workflow)
        roles = {'verify-ordinary': '--ci-ordinary-core', 'verify-core-inputs': '--ci-headless-core',
                 'verify-core-renderer': '--ci-renderer-core',
                 'verify-renderer-inputs': '--renderer-companion'}
        for role, flag in roles.items():
            block = re.search(r'^  ' + role + r':\n(.*?)(?=^  [a-z][a-z0-9-]*:\n|\Z)',
                              workflow, re.MULTILINE | re.DOTALL).group(1)
            for required in ('build-essential', 'libssl-dev', 'pkg-config', 'protobuf-compiler',
                             'libprotobuf-dev', 'gpgv', 'mesa-vulkan-drivers', 'libvulkan1',
                             'unshare -Ur true', 'if-no-files-found: error', 'exit "$status"',
                             'python3 scripts/verify.py ' + flag + ' --ci-run-name "$GZ_CI_RUN_NAME"'):
                with self.subTest(role=role, required=required):
                    self.assertIn(required, block)
            if role != 'verify-ordinary':
                # Automatic runs and ordinary dispatches use all four shards.
                # Only an explicitly requested renderer-core recovery uses shard 3 alone.
                shard_matrix = (
                    "${{ fromJSON(github.event_name == 'workflow_dispatch' && "
                    "(inputs.recovery_run != '' || inputs.recovery_attempt != '') && "
                    "'[3]' || '[0,1,2,3]') }}"
                    if role == 'verify-core-renderer' else '[0, 1, 2, 3]'
                )
                with self.subTest(role=role):
                    self.assertEqual(re.findall(r'^        shard: (.+)$', block, re.MULTILINE), [shard_matrix])
                    self.assertIn('      fail-fast: false', block)
                    self.assertIn("      GZ_VERIFY_CI_SHARD_COUNT: '4'", block)
        self.assertEqual(workflow.count('      fail-fast: false'), 3)
        self.assertEqual(workflow.count("      GZ_VERIFY_CI_SHARD_COUNT: '4'"), 3)
        self.assertIn('needs: [verify-ordinary, verify-core-inputs, verify-core-renderer]', workflow)
        self.assertIn('needs: [verify-renderer-inputs]', workflow)
        self.assertIn('python3 scripts/verify.py --ci-aggregate-renderer --ci-run-name "$GZ_CI_RUN_NAME"', workflow)
        self.assertIn('python3 scripts/verify.py --ci-aggregate-core --ci-run-name "$GZ_CI_RUN_NAME"', workflow)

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
