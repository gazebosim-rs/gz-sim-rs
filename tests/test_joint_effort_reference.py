# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Keep the retained Rapier oracle bound to its upstream Gazebo generator."""
import json
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class JointEffortReference(unittest.TestCase):
    def test_native_fixture_binds_peer_source_and_physics_baseline(self):
        directory = ROOT / 'crates/gz-physics-rapier/tests/fixtures'
        fixture = json.loads((directory / 'joint_effort.json').read_text())
        # Historical generator at f68770063cf5521ff1b65b1cdd12bb876a7c56d6.
        # The owner retired its C++ Source; observations and provenance stay fixed.
        self.assertEqual(fixture['source_sha256'],
                         '64819aa706ff6fa55d8e1d0174e3cb60300e078d3fe9e9754177c414a07ae782')
        baseline = json.loads((ROOT / 'planning/baseline.json').read_text())
        physics = next(row['commit'] for row in baseline['repositories'] if row['name'] == 'gz-physics')
        self.assertEqual(fixture['physics_commit'], physics)
        self.assertEqual(fixture['dart_version'], '6.13.2')
        self.assertEqual([row['effort'] for row in fixture['observations']], [1.5, 0, -3, 0, 2, 0])

