# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Keep the public support inventory complete without claiming execution parity."""
import json
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class PortBaselineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.matrix = json.loads((ROOT / 'planning/port-baseline.json').read_text())

    def test_exact_retained_system_inventory_and_families(self):
        original = json.loads((ROOT / 'planning/system-migration.json').read_text())['systems']
        rows = self.matrix['systems']
        self.assertEqual(len(rows), len(original))
        self.assertEqual(len({row['name'] for row in rows}), len(rows))
        self.assertEqual({r['name']: r['family'] for r in rows},
                         {r['name']: r['family'] for r in original})

    def test_every_stable_packet_is_mapped_once(self):
        required = set(re.findall(r'^\| ([A-Z]+-\d+) \|',
                                 (ROOT / 'docs/IMPLEMENTATION_TASKS.md').read_text(), re.M))
        rows = self.matrix['packets']
        self.assertEqual({r['id'] for r in rows}, required)
        self.assertEqual(len(rows), len(required))

    def test_source_evidence_and_successor_routes_are_explicit(self):
        for row in self.matrix['systems'] + self.matrix['packets']:
            with self.subTest(row=row.get('name', row.get('id'))):
                self.assertIn(row['status'], {'partial', 'not_admitted', 'retired'})
                self.assertEqual(row['verification'], 'source_review_only')
                self.assertTrue(row['limitation'].strip())
                self.assertTrue(row['source_paths'])
                for path in row['source_paths'] + row.get('test_paths', []):
                    candidate = ROOT / path
                    self.assertTrue(candidate.resolve().is_relative_to(ROOT))
                    self.assertTrue(candidate.is_file(), path)
                self.assertTrue(row['successors'])
                for url in row['successors']:
                    self.assertRegex(url, r'^https://halyard-ai\.com/natekoenig/GazeboRS/(milestones|issue)/[1-9][0-9]*$')
                    self.assertNotEqual(url, self.matrix['milestone'])

    def test_no_family_parity_or_retired_backend_pass(self):
        for row in self.matrix['systems']:
            self.assertIs(row['full_parity_claim'], False)
            self.assertTrue(row['test_paths'])
        packets = {r['id']: r for r in self.matrix['packets']}
        for key in ['PHY-03', 'PHY-04', 'EXT-01', 'MSG-02', 'NET-01', 'NET-02']:
            self.assertEqual(packets[key]['status'], 'retired')
        systems = {r['name']: r for r in self.matrix['systems']}
        self.assertEqual(systems['python_system_loader']['status'], 'retired')
        self.assertEqual(systems['contact']['status'], 'partial')
        self.assertEqual(systems['navsat']['status'], 'not_admitted')

    def test_public_matrix_contains_every_retained_entry(self):
        document = (ROOT / 'docs/PORT_BASELINE.md').read_text()
        for row in self.matrix['systems']:
            self.assertEqual(document.count('| `' + row['name'] + '` |'), 1)
        for row in self.matrix['packets']:
            self.assertEqual(document.count('| ' + row['id'] + ' |'), 1)


if __name__ == '__main__':
    unittest.main()
