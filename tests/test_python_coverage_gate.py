# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Synthetic LLVM records exercise the separate shipping-wrapper gate."""
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('python_shipping_verify', ROOT / 'scripts/verify.py')
verify = importlib.util.module_from_spec(spec)
spec.loader.exec_module(verify)


class PythonShippingCoverage(unittest.TestCase):
    def fixture(self, metric=None, covered=96):
        sources = [ROOT / 'crates/gz-sim-python/src' / name
                   for name in verify.PYTHON_SHIPPING_SOURCES]
        files = [{'filename': str(path), 'summary': {
            name: {'count': 100, 'covered': covered if name == metric else 96}
            for name in ('lines', 'regions')}} for path in sources]
        # Many fully covered control regions must not rescue shipping code.
        controls = ROOT / 'crates/gz-sim-python/src/tests.rs'
        files.append({'filename': str(controls), 'summary': {
            name: {'count': 10000, 'covered': 10000} for name in ('lines', 'regions')}})
        return {'data': [{'files': files}]}, {'gz-sim-python': sources + [controls]}

    def test_shipping_totals_exclude_control_module_and_require_both_metrics(self):
        report, crates = self.fixture()
        self.assertEqual(verify.check_python_shipping_coverage(report, crates),
                         {'lines': [480, 500], 'regions': [480, 500]})

    def test_fully_covered_controls_cannot_rescue_a_95_percent_shipping_boundary(self):
        for metric in ('lines', 'regions'):
            report, crates = self.fixture(metric, 95)
            verify.check_coverage(report, crates)
            with self.subTest(metric=metric), self.assertRaisesRegex(ValueError, metric + '.*must exceed 95%'):
                verify.check_python_shipping_coverage(report, crates)

    def test_missing_shipping_source_cannot_be_reclassified_as_controls(self):
        report, crates = self.fixture()
        crates['gz-sim-python'].pop(0)
        with self.assertRaisesRegex(ValueError, 'shipping source inventory is incomplete'):
            verify.check_python_shipping_coverage(report, crates)

    def test_missing_or_duplicate_instrumentation_is_refused(self):
        for duplicate in (False, True):
            report, crates = self.fixture()
            files = report['data'][0]['files']
            files.append(files[0]) if duplicate else files.pop(0)
            with self.subTest(duplicate=duplicate), self.assertRaisesRegex(ValueError, 'duplicate coverage|uninstrumented'):
                verify.check_python_shipping_coverage(report, crates)

    def test_renderer_profile_without_python_has_no_shipping_claim(self):
        self.assertIsNone(verify.check_python_shipping_coverage({'data': []}, {}))
