#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Pure retained Rust benchmark record and workload validators; no foreign driver."""
import hashlib
import json
import math
from pathlib import Path
import re
import tomllib

ROOT = Path(__file__).resolve().parents[1]
RUST_BUILD_INPUTS = {
    '.cargo/config.toml', 'Cargo.toml', 'Cargo.lock', 'rust-toolchain.toml',
    'planning/baseline.json', 'scripts/rust_benchmark_records.py',
    'crates/gz-sim-scene/tests/fixtures/headless_imu.sdf',
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def contained_file(root, name):
    relative = Path(name)
    if relative.is_absolute() or '..' in relative.parts:
        raise ValueError('reference path escapes its root')
    path = root / relative
    if not path.is_file() or not path.resolve(strict=True).is_relative_to(root.resolve()):
        raise ValueError('reference file is missing or escapes its root: ' + name)
    return path


def validate_rust_build(record_path, build_json, binary, *, source_root=None):
    """Check retained Rust Source and build evidence without executing a program."""
    root = ROOT if source_root is None else source_root
    record = json.loads(record_path.read_text())
    for key in ['source_tree', 'git_base']:
        if not re.fullmatch('[0-9a-f]{40}', record[key]):
            raise ValueError('invalid Rust source identity')
    if record['build_json_sha256'] != digest(build_json) or record['binary_sha256'] != digest(binary):
        raise ValueError('Rust build or executable identity differs')
    with binary.open('rb') as executable:
        if executable.read(4) != b'\x7fELF':
            raise ValueError('Rust benchmark requires an ELF executable')
    messages = [json.loads(line) for line in build_json.read_text().splitlines()]
    if [row.get('success') for row in messages if row.get('reason') == 'build-finished'] != [True]:
        raise ValueError('Rust build did not complete successfully')
    channel = tomllib.loads((root / 'rust-toolchain.toml').read_text())['toolchain']['channel']
    if not record['rustc_vv'].startswith('rustc ' + channel + ' '):
        raise ValueError('Rust compiler version differs from the pinned toolchain')
    required = RUST_BUILD_INPUTS.copy()
    required |= {str(path.relative_to(root)) for path in (root / 'tests/support').rglob('*.rs')}
    manifest = tomllib.loads((root / 'Cargo.toml').read_text())
    patch_path = Path(manifest['patch']['crates-io']['prost-derive']['path'])
    if patch_path.is_absolute() or '..' in patch_path.parts:
        raise ValueError('Rust derive patch escapes source root')
    for directory in [root / 'crates/gz-sim-proto', root / patch_path]:
        if directory.is_symlink() or not directory.is_dir() or not directory.resolve().is_relative_to(root.resolve()):
            raise ValueError('Rust generation/derive input must be a real directory')
        required |= {str(path.relative_to(root)) for path in directory.rglob('*')
                     if path.is_file() and (path.suffix in {'.proto', '.rs', '.toml', '.json'}
                                            or path.name in {'LICENSE', 'NOTICE'})}
    required |= {str(path.relative_to(root)) for path in (root / 'crates').rglob('*.rs')}
    required |= {str(path.relative_to(root)) for path in (root / 'crates').rglob('Cargo.toml')}
    sources = record['source_sha256']
    if not required.issubset(sources):
        raise ValueError('Rust build record omits required source inputs')
    for name, expected in sources.items():
        path = contained_file(root, name)
        if path.is_symlink() or digest(path) != expected:
            raise ValueError('Rust build source changed: ' + name)
    return record


def decode(output, steps, fixture_sha256, *, warmup_force_x=None, streams=False, request_period_us=None):
    rows = [json.loads(line.split('PIPELINE ', 1)[1]) for line in output.splitlines()
            if 'PIPELINE ' in line]
    if len(rows) != 1:
        raise ValueError('expected exactly one validated pipeline result')
    row = rows[0]
    if any(type(row[key]) is not int for key in ['steps', 'nanos', 'logical_bytes', 'time_sum']) or row['steps'] != steps or row['nanos'] <= 0 or row['logical_bytes'] <= 0:
        raise ValueError('invalid measured work or duration')
    if row['time_sum'] != steps * (steps + 3) // 2 * 1_000_000:
        raise ValueError('sample timestamps/checksum differ')
    if not math.isclose(row['force_sum'], 9.81 * steps, rel_tol=1e-12, abs_tol=1e-8):
        raise ValueError('physical checksum differs')
    if not math.isfinite(row['final_x']) or not abs(row['final_x'] - (steps + 1) * 0.001) < 1e-9:
        raise ValueError('physical motion checksum differs')
    if hashlib.sha256(bytes.fromhex(row['fixture_hex'])).hexdigest() != fixture_sha256:
        raise ValueError('application consumed a different SDF fixture')
    if warmup_force_x is not None and (not math.isfinite(row['warmup_force_x']) or abs(row['warmup_force_x'] - warmup_force_x) >= 1e-9):
        raise ValueError('velocity replacement warmup differs from configured input')
    if streams:
        for key in ['wall_nanos', 'pacing_wait_nanos', 'request_period_us', 'clock_count', 'pose_count', 'clock_time_sum', 'pose_time_sum',
                    'clock_bytes', 'pose_bytes', 'pose_bytes_without_id_values']:
            if type(row[key]) is not int or row[key] <= 0:
                raise ValueError('invalid stream work: ' + key)
        period = row['request_period_us']
        if request_period_us is not None and period != request_period_us:
            raise ValueError('application ignored requested cadence')
        if not 20000 <= period <= 1000000 or row['wall_nanos'] < steps * period * 1000:
            raise ValueError('wrong request cadence or elapsed wall time')
        if row['wall_nanos'] < row['nanos'] + row['pacing_wait_nanos']:
            raise ValueError('latency/pacing intervals exceed elapsed wall time')
        if row['clock_count'] != steps or row['pose_count'] != steps:
            raise ValueError('incomplete clock/pose observations')
        if row['clock_time_sum'] != row['time_sum'] or row['pose_time_sum'] != row['time_sum']:
            raise ValueError('stream timestamps differ')
        ids = row['pose_ids']
        if not isinstance(ids, dict) or set(ids) != {'ball', 'ground', 'body', 'base'}:
            raise ValueError('wrong pose identity roles')
        if any(type(value) is not int or not 0 < value <= 0xffffffff for value in ids.values()) or len(set(ids.values())) != 4:
            raise ValueError('invalid pose identities')
        id_bytes = steps * sum((value.bit_length() + 6) // 7 for value in ids.values())
        if row['pose_bytes'] - row['pose_bytes_without_id_values'] != id_bytes:
            raise ValueError('pose normalization removed more than opaque ID values')
    return row


