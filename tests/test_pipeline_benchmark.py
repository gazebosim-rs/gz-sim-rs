#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Retained Rust build-record and workload controls; no foreign build or driver."""
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('pipeline', Path(__file__).resolve().parents[1] / 'scripts/rust_benchmark_records.py')
pipeline = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pipeline)


class PipelineEvidence(unittest.TestCase):
    def build_fixture(self, directory):
        root = Path(directory) / 'source'
        for name in pipeline.RUST_BUILD_INPUTS | {
                'crates/example/src/lib.rs', 'crates/example/Cargo.toml',
                'crates/gz-sim-proto/schemas/imu.proto',
                'third_party/prost-derive-0.14.4/src/field/scalar.rs'}:
            path = root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('synthetic build-record input\n')
        (root / 'rust-toolchain.toml').write_text('[toolchain]\nchannel="1.95.0"\n')
        (root / 'Cargo.toml').write_text('[patch.crates-io]\nprost-derive = { path = "third_party/prost-derive-0.14.4" }\n')
        build_json = Path(directory) / 'build.jsonl'
        build_json.write_text(json.dumps({'reason': 'build-finished', 'success': True}) + '\n')
        binary = Path(directory) / 'unexecuted-rust-fixture'
        binary.write_bytes(b'\x7fELFsynthetic executable identity; never executed')
        record = {'git_base': 'a'*40, 'source_tree': 'b'*40, 'rustc_vv': 'rustc 1.95.0 (retained fixture)\n',
                  'build_json_sha256': pipeline.digest(build_json), 'binary_sha256': pipeline.digest(binary),
                  'source_sha256': {str(path.relative_to(root)): pipeline.digest(path)
                                    for path in root.rglob('*') if path.is_file()}}
        record_path = Path(directory) / 'build-info.json'
        record_path.write_text(json.dumps(record))
        return root, record_path, build_json, binary, record

    def test_rust_build_record_needs_no_local_compiler_or_git_process(self):
        with tempfile.TemporaryDirectory() as directory:
            root, record_path, build_json, binary, record = self.build_fixture(directory)
            with patch.object(pipeline, 'ROOT', root), patch('subprocess.run') as child:
                self.assertEqual(pipeline.validate_rust_build(record_path, build_json, binary), record)
            child.assert_not_called()

    def test_stale_build_binary_and_source_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root, record_path, build_json, binary, _ = self.build_fixture(directory)
            with patch.object(pipeline, 'ROOT', root):
                for path in [build_json, binary, root/'crates/example/src/lib.rs']:
                    original = path.read_bytes()
                    path.write_bytes(original + b'changed')
                    with self.subTest(path=path), self.assertRaises(ValueError):
                        pipeline.validate_rust_build(record_path, build_json, binary)
                    path.write_bytes(original)

    def test_failed_missing_or_duplicate_build_completion_cannot_qualify_an_elf(self):
        with tempfile.TemporaryDirectory() as directory:
            root, record_path, build_json, binary, record = self.build_fixture(directory)
            with patch.object(pipeline, 'ROOT', root):
                for messages in [[], [{'reason': 'build-finished', 'success': False}],
                                 [{'reason': 'build-finished', 'success': True}] * 2]:
                    build_json.write_text(''.join(json.dumps(row)+'\n' for row in messages))
                    changed = record | {'build_json_sha256': pipeline.digest(build_json)}
                    record_path.write_text(json.dumps(changed))
                    with self.subTest(messages=messages), self.assertRaisesRegex(ValueError, 'did not complete'):
                        pipeline.validate_rust_build(record_path, build_json, binary)

    def test_incomplete_escaping_and_wrong_toolchain_build_records_fail(self):
        with tempfile.TemporaryDirectory() as directory:
            root, record_path, build_json, binary, record = self.build_fixture(directory)
            variants = [record | {'git_base': 'invalid'}, record | {'source_tree': 'invalid'},
                        record | {'rustc_vv': 'rustc 1.94.0 (wrong compiler)\n'}]
            missing = copy.deepcopy(record)
            missing['source_sha256'].pop('crates/example/src/lib.rs')
            variants.append(missing)
            outside = Path(directory) / 'outside'
            outside.write_text('outside source')
            escape = copy.deepcopy(record)
            escape['source_sha256']['../outside'] = pipeline.digest(outside)
            variants.append(escape)
            with patch.object(pipeline, 'ROOT', root):
                for changed in variants:
                    record_path.write_text(json.dumps(changed))
                    with self.subTest(changed=changed), self.assertRaises(ValueError):
                        pipeline.validate_rust_build(record_path, build_json, binary)
                record_path.write_text(json.dumps(record))
                source = root/'crates/example/src/lib.rs'
                outside.write_bytes(source.read_bytes())
                source.unlink()
                source.symlink_to(outside)
                with self.assertRaises(ValueError):
                    pipeline.validate_rust_build(record_path, build_json, binary)

    def row(self):
        return dict(steps=2, nanos=10, logical_bytes=42, time_sum=5_000_000,
                    force_sum=19.62, final_x=0.003, fixture_hex=b'fixture'.hex())

    def decode(self, row):
        return pipeline.decode('PIPELINE ' + json.dumps(row), 2, hashlib.sha256(b'fixture').hexdigest())

    def test_complete_work_is_required(self):
        self.assertEqual(self.decode(self.row()), self.row())
        for key, value in [('steps', 1), ('nanos', 0), ('nanos', float('nan')),
                           ('logical_bytes', 0), ('time_sum', 0), ('force_sum', 0),
                           ('force_sum', float('nan')), ('final_x', float('nan')),
                           ('final_x', 0.004), ('fixture_hex', b'other'.hex())]:
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                self.decode(dict(self.row(), **{key: value}))

    def test_missing_and_duplicate_results_fail(self):
        expected = hashlib.sha256(b'fixture').hexdigest()
        for output in ['', 'PIPELINE {}\nPIPELINE {}']:
            with self.subTest(output=output), self.assertRaises(ValueError):
                pipeline.decode(output, 2, expected)

    def test_full_server_requires_configured_warmup(self):
        row = self.row()
        row['warmup_force_x'] = 0.0
        fixture_hash = hashlib.sha256(b'fixture').hexdigest()
        row['fixture_hex'] = b'fixture'.hex()
        pipeline.decode('PIPELINE ' + json.dumps(row), 2, fixture_hash, warmup_force_x=0.0)
        for wrong in [1000.0, float('nan'), float('inf'), -float('inf'), 1e-9]:
            row['warmup_force_x'] = wrong
            with self.subTest(wrong=wrong), self.assertRaises(ValueError):
                pipeline.decode('PIPELINE ' + json.dumps(row), 2, fixture_hash, warmup_force_x=0.0)

    def test_complete_stream_evidence_and_opaque_id_accounting(self):
        row = self.row()
        row.update(warmup_force_x=0.0, wall_nanos=40_000_100, pacing_wait_nanos=40_000_000, request_period_us=20000, clock_count=2, pose_count=2,
                   clock_time_sum=5_000_000, pose_time_sum=5_000_000,
                   clock_bytes=60, pose_bytes=100, pose_bytes_without_id_values=92,
                   pose_ids=dict(ground=4, ball=7, base=5, body=8))
        fixture_hash = hashlib.sha256(bytes.fromhex(row['fixture_hex'])).hexdigest()
        def decode(value):
            return pipeline.decode('PIPELINE ' + json.dumps(value), 2, fixture_hash,
                                   warmup_force_x=0.0, streams=True, request_period_us=20000)
        decode(row)
        for key, wrong in [('request_period_us', 1000), ('wall_nanos', 10), ('pacing_wait_nanos', 50_000_000), ('clock_count', 1), ('pose_count', 3),
                           ('clock_time_sum', 4_000_000), ('pose_time_sum', 0),
                           ('clock_bytes', 0), ('pose_bytes_without_id_values', 91),
                           ('pose_ids', dict(ground=4, ball=7, base=5, body=7)),
                           ('pose_ids', dict(ground=4, ball=7, base=5, body=True)),
                           ('pose_ids', dict(ground=4, ball=7, base=5, body=2**32)),
                           ('pose_ids', dict(ground=4, ball=7, base=5))]:
            with self.subTest(key=key, wrong=wrong), self.assertRaises(ValueError):
                decode(dict(row, **{key: wrong}))
        larger_ids = dict(row, pose_ids=dict(ground=4, ball=7, base=5, body=128),
                          pose_bytes_without_id_values=90)
        decode(larger_ids)



class AppInputCorrections(unittest.TestCase):
    def test_declared_versioned_derive_and_rust_build_inputs_cannot_be_omitted_or_changed(self):
        with tempfile.TemporaryDirectory() as directory:
            root, record_path, build_json, binary, record = PipelineEvidence().build_fixture(directory)
            repair = root / 'third_party/prost-derive-0.14.4/src/field/scalar.rs'
            schema = root / 'crates/gz-sim-proto/schemas/imu.proto'
            with patch.object(pipeline, 'ROOT', root):
                pipeline.validate_rust_build(record_path, build_json, binary)
                for path in [repair, schema, root / '.cargo/config.toml',
                             root / 'scripts/rust_benchmark_records.py']:
                    name = str(path.relative_to(root))
                    missing = copy.deepcopy(record)
                    missing['source_sha256'].pop(name)
                    record_path.write_text(json.dumps(missing))
                    with self.subTest(missing=name), self.assertRaisesRegex(ValueError, 'omits required'):
                        pipeline.validate_rust_build(record_path, build_json, binary)
                    record_path.write_text(json.dumps(record))
                    original = path.read_bytes()
                    path.write_bytes(original + b'changed')
                    with self.subTest(changed=name), self.assertRaisesRegex(ValueError, 'source changed'):
                        pipeline.validate_rust_build(record_path, build_json, binary)
                    path.write_bytes(original)
                repair.parent.parent.parent.rename(root / 'third_party/wrong-unversioned-directory')
                with self.assertRaisesRegex(ValueError, 'real directory'):
                    pipeline.validate_rust_build(record_path, build_json, binary)


class SeparateSourceContexts(unittest.TestCase):
    def full_rust_fixture(self, directory):
        return PipelineEvidence().build_fixture(directory)

    def test_rust_record_uses_actual_export_without_relabeling_tool_context(self):
        with tempfile.TemporaryDirectory() as directory:
            root, record_path, build_json, binary, record = self.full_rust_fixture(directory)
            other = Path(directory) / 'tool'
            shutil.copytree(root, other)
            changed = other / 'crates/example/src/lib.rs'
            changed.write_text('different source export\n')
            with patch.object(pipeline, 'ROOT', other):
                self.assertEqual(pipeline.validate_rust_build(
                    record_path, build_json, binary, source_root=root), record)
                with self.assertRaisesRegex(ValueError, 'source changed'):
                    pipeline.validate_rust_build(record_path, build_json, binary)
            original = root / 'crates/example/src/lib.rs'
            original.write_text('actual Rust input changed\n')
            with self.assertRaisesRegex(ValueError, 'source changed'):
                pipeline.validate_rust_build(record_path, build_json, binary,
                                             source_root=root)


if __name__ == '__main__':
    unittest.main()
