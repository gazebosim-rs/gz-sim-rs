# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
import json
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class JointForceTextFixture(unittest.TestCase):
    def test_native_inputs_are_bound_to_source_and_pinned_repositories(self):
        fixture = json.loads((ROOT / 'crates/gz-sim-scene/tests/fixtures/joint_force_text.json').read_text())
        baseline = {v['name']: v['commit'] for v in
                    json.loads((ROOT / 'planning/baseline.json').read_text())['repositories']}
        # Historical generator/runner at f68770063cf5521ff1b65b1cdd12bb876a7c56d6.
        # Their dedicated C++ capture support is retired, not recaptured.
        for key, expected in [
                ('source_sha256', '628098160bac2055c7d4e8676722deffc662cf445a4ec3aebcc585fd7ff70d91'),
                ('script_sha256', '2d45ee235796b40a15e43a61c3d33701f2aaa9659ca16055b69892cd83e42d06')]:
            self.assertEqual(fixture[key], expected)
        self.assertEqual(fixture['sdformat_commit'], baseline['sdformat'])
        self.assertEqual(fixture['sim_commit'], baseline['gz-sim'])
        rows = fixture['observations']
        self.assertEqual(len(rows), 14)
        self.assertEqual(len({r['name'] for r in rows}), len(rows))
        self.assertTrue(all(r['stdout'] for r in rows))
