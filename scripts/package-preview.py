#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Assemble source-bound legacy previews or the explicit local CPU/viewer profile."""
import argparse
import base64
import gzip
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import stat
import struct
import tarfile
import tomllib
import tempfile

from preview_licenses import collect_notices

ROOT = Path(__file__).resolve().parents[1]
VIEWER_FILES = ('index.html', 'startup.mjs', *(
    'target/wasm32-unknown-unknown/release/' + flavor + '/' + name
    for flavor in ('webgpu', 'webgl2') for name in ('gzweb.js', 'gzweb_bg.wasm')))
COMMIT = re.compile(r'^[0-9a-f]{40}$')
DIGEST = re.compile(r'^[0-9a-f]{64}$')
MAX_FILE = 256 * 1024 * 1024
MAX_EXAMPLE = 1024 * 1024
NOISY_EXAMPLES = (
    'm21_altimeter_noise.sdf', 'm22_air_pressure_noise.sdf',
    'm23_magnetometer_noise.sdf', 'm24_cpu_lidar_noise.sdf',
    'm26_air_speed.sdf', 'm27_pose_publisher.sdf', 'm28_air_speed_noise.sdf',
    'm30_logical_camera.sdf', 'm31_pose_static_publisher.sdf',
    'm33_robot_sensors.sdf', 'm34_odometry_publisher.sdf',
    'm35_apply_link_wrench.sdf', 'm36_wrench_odometry.sdf',
    'm38_odometry_3d.sdf', 'm39_odometry_translation_offsets.sdf',
    'm41_air_speed_wind.sdf', 'm42_joint_force_feedback.sdf',
    'm43_imu_reference_frames.sdf',
    'm45_imu_custom_world.sdf',
    'm46_odometry_rotation_offsets.sdf',
    'm47_odometry_noise.sdf',
    'm48_imu_world_heading.sdf',
    'm49_multiple_altimeters.sdf',
    'm50_multiple_air_pressures.sdf',
    'm51_multiple_air_speeds.sdf',
    'm52_multiple_magnetometers.sdf',
    'm53_multiple_logical_cameras.sdf',
    'm54_multiple_lidars.sdf',
    'm55_multiple_pose_publishers.sdf',
    'm56_multiple_odometry_publishers.sdf',
    'm57_multiple_joint_state_publishers.sdf',
    'm58_multiple_joint_controllers.sdf',
    'm59_multiple_diff_drives.sdf',
)
M65_FLEET_EXAMPLES = ('m61_eight_diff_drives.sdf', 'm62_eight_joint_controllers.sdf')
M70_CAMERA_EXAMPLES = (
    'm63_two_rgb_cameras.sdf', 'm64_rgb_cylinder.sdf', 'm66_rgb_sphere.sdf',
    'm67_rgb_ellipsoid.sdf', 'm68_depth_primitives.sdf', 'm69_two_depth_cameras.sdf',
)
R14_CAMERA_EXAMPLES = ('r14_rgbd.sdf',)
CPU_VIEWER_PROFILE = 'local-cpu-viewer-v1'
CPU_VIEWER_BINARY_ROLES = {
    'gz-sim-rs': {'path': 'bin/gz-sim-rs', 'package': 'gz-sim-cli',
        'target': 'gz-sim-rs', 'kind': 'bin', 'source': 'crates/gz-sim-cli/src/main.rs', 'features': []},
    'gz-sim-control': {'path': 'bin/gz-sim-control', 'package': 'gz-sim-cli',
        'target': 'gz-sim-control', 'kind': 'bin', 'source': 'crates/gz-sim-cli/src/bin/gz-sim-control.rs', 'features': []},
    'gz-sim-local-replay': {'path': 'bin/gz-sim-local-replay', 'package': 'gz-sim-cli',
        'target': 'gz-sim-local-replay', 'kind': 'bin', 'source': 'crates/gz-sim-cli/src/bin/gz-sim-local-replay.rs', 'features': []},
    'serial_transfer': {'path': 'bin/serial_transfer', 'package': 'gz-sim-cli',
        'target': 'serial_transfer', 'kind': 'example', 'source': 'crates/gz-sim-cli/examples/serial_transfer.rs', 'features': []},
    'serial_switch_soak': {'path': 'bin/serial_switch_soak', 'package': 'gz-sim-cli',
        'target': 'serial_switch_soak', 'kind': 'example', 'source': 'crates/gz-sim-cli/examples/serial_switch_soak.rs', 'features': []},
    'humanoid_terrain': {'path': 'bin/humanoid_terrain', 'package': 'gz-sim-cli',
        'target': 'humanoid_terrain', 'kind': 'example', 'source': 'crates/gz-sim-cli/examples/humanoid_terrain.rs', 'features': []},
    'traction_course': {'path': 'bin/traction_course', 'package': 'gz-sim-cli',
        'target': 'traction_course', 'kind': 'example', 'source': 'crates/gz-sim-cli/examples/traction_course.rs', 'features': []},
    'loaded_arm_grip': {'path': 'bin/loaded_arm_grip', 'package': 'gz-sim-cli',
        'target': 'loaded_arm_grip', 'kind': 'example', 'source': 'crates/gz-sim-cli/examples/loaded_arm_grip.rs', 'features': []},
    'moving_grip_catch': {'path': 'bin/moving_grip_catch', 'package': 'gz-sim-cli',
        'target': 'moving_grip_catch', 'kind': 'example', 'source': 'crates/gz-sim-cli/examples/moving_grip_catch.rs', 'features': []},
    'parcel_first_touch': {'path': 'bin/parcel_first_touch', 'package': 'gz-sim-cli',
        'target': 'parcel_first_touch', 'kind': 'example', 'source': 'crates/gz-sim-cli/examples/parcel_first_touch.rs', 'features': []},
    'serial_cable': {'path': 'bin/serial_cable', 'package': 'gz-sim-cli',
        'target': 'serial_cable', 'kind': 'example', 'source': 'crates/gz-sim-cli/examples/serial_cable.rs', 'features': []},
    'local_robot_foundations': {'path': 'bin/local_robot_foundations', 'package': 'gz-sim-cli',
        'target': 'local_robot_foundations', 'kind': 'example', 'source': 'crates/gz-sim-cli/examples/local_robot_foundations.rs', 'features': []},
    'kinematic_gates': {'path': 'bin/kinematic_gates', 'package': 'gz-sim-cli',
        'target': 'kinematic_gates', 'kind': 'example', 'source': 'crates/gz-sim-cli/examples/kinematic_gates.rs', 'features': []},
    'drive_command': {'path': 'bin/drive_command', 'package': 'gz-sim-server',
        'target': 'drive_command', 'kind': 'example', 'source': 'crates/gz-sim-server/examples/drive_command.rs', 'features': []},
    'loaded_joint_chain': {'path': 'bin/loaded_joint_chain', 'package': 'gz-sim-scene',
        'target': 'loaded_joint_chain', 'kind': 'example', 'source': 'crates/gz-sim-scene/examples/loaded_joint_chain.rs', 'features': []},
    'cable_support_reference': {'path': 'bin/cable_support_reference', 'package': 'gz-sim-scene',
        'target': 'cable_support_reference', 'kind': 'example', 'source': 'crates/gz-sim-scene/examples/cable_support_reference.rs', 'features': []},
    'local_cpu_smoke': {'path': 'bin/local_cpu_smoke', 'package': 'gz-physics-audit-checks',
        'target': 'local_cpu_smoke', 'kind': 'bin', 'source': 'tools/physics-audit/numerics/src/bin/local_cpu_smoke.rs', 'features': []},
    'turn_stop_trace': {'path': 'bin/turn_stop_trace', 'package': 'gz-physics-audit-checks',
        'target': 'turn_stop_trace', 'kind': 'bin', 'source': 'tools/physics-audit/numerics/src/bin/turn_stop_trace.rs', 'features': []},
    'loaded_grip_force': {'path': 'bin/loaded_grip_force', 'package': 'gz-physics-audit-checks',
        'target': 'loaded_grip_force', 'kind': 'bin', 'source': 'tools/physics-audit/numerics/src/bin/loaded_grip_force.rs', 'features': []},
    'humanoid_foot_pressure': {'path': 'bin/humanoid_foot_pressure', 'package': 'gz-physics-audit-checks',
        'target': 'humanoid_foot_pressure', 'kind': 'bin', 'source': 'tools/physics-audit/numerics/src/bin/humanoid_foot_pressure.rs', 'features': []},
}

M70_PROFILE = ('release; no-default-features; simulator rgb-camera; helpers native-free; '
               'optional packaged GPU worker')
M70_BINARY_ROLES = {
    'simulator': {'path': 'bin/gz-sim-rs', 'package': 'gz-sim-cli',
                  'target': 'gz-sim-rs', 'features': ['rgb-camera']},
    'drive_command': {'path': 'bin/gz-drive-command', 'package': 'gz-sim-server',
                      'target': 'drive_command', 'features': []},
    'joint_command': {'path': 'bin/gz-joint-command', 'package': 'gz-sim-server',
                      'target': 'joint_command', 'features': []},
    'camera_worker': {'path': 'bin/gz-render-worker', 'package': 'gz-render-worker',
                      'target': 'gz-render-worker', 'features': []},
}
R14_PROFILE = ('release; no-default-features; simulator rgb-camera; helpers native-free; '
               'packaged RGBD worker')
R14_BINARY_ROLES = {**M70_BINARY_ROLES,
    'control': {'path': 'bin/gz-sim-control', 'package': 'gz-sim-cli',
                'target': 'gz-sim-control', 'features': []},
}
M70_ROLE_SOURCES = {
    'simulator': ('bin', 'crates/gz-sim-cli/src/main.rs'),
    'drive_command': ('example', 'crates/gz-sim-server/examples/drive_command.rs'),
    'joint_command': ('example', 'crates/gz-sim-server/examples/joint_command.rs'),
    'camera_worker': ('bin', 'crates/gz-render-worker/src/main.rs'),
}
R14_ROLE_SOURCES = {**M70_ROLE_SOURCES,
    'control': ('bin', 'crates/gz-sim-cli/src/bin/gz-sim-control.rs'),
}


def regular(path, maximum=MAX_FILE):
    path = Path(path)
    if not path.is_absolute() or path.is_symlink() or not path.is_file():
        raise ValueError('an absolute regular input file is required: ' + str(path))
    if path.stat().st_size > maximum:
        raise ValueError('input exceeds the package file bound: ' + str(path))
    return path


def digest(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def bound_file(path, expected, maximum=MAX_FILE):
    path = regular(path, maximum)
    if not isinstance(expected, str) or not DIGEST.fullmatch(expected) or digest(path) != expected:
        raise ValueError('input hash does not match its build record: ' + str(path))
    return path


def json_file(path):
    path = regular(path, 64 * 1024 * 1024)
    return json.loads(path.read_text())


def binary_input(record, target, package, *, expected_features=(), expected_kind=None,
                 expected_source=None):
    path = bound_file(record['path'], record['sha256'])
    with path.open('rb') as stream:
        header = stream.read(64)
    if (len(header) < 64 or header[:6] != b'\x7fELF\x02\x01'
            or struct.unpack_from('<H', header, 18)[0] != 62
            or not path.stat().st_mode & 0o111):
        raise ValueError('an executable Linux x86_64 ELF input is required')
    transcript = bound_file(record['cargo_messages'], record['cargo_messages_sha256'], 64 * 1024 * 1024)
    artifacts = []
    messages = []
    for line in transcript.read_text().splitlines():
        try:
            event = json.loads(line)
        except json.JSONDecodeError:
            continue
        messages.append(event)
        if event.get('reason') == 'compiler-artifact':
            artifacts.append(event)
    finished = [event for event in messages if event.get('reason') == 'build-finished']
    if (len(finished) != 1 or finished[0].get('success') is not True
            or not messages or messages[-1] is not finished[0]):
        raise ValueError('exactly one terminal successful build-finished record is required')
    matching = [event for event in artifacts if event.get('executable') is not None
                and Path(event['executable']).resolve() == path.resolve()
                and event.get('target', {}).get('name') == target]
    if len(matching) != 1:
        raise ValueError('the selected binary must have exactly one Cargo artifact record')
    event = matching[0]
    if (not ('#' + package + '@' in event['package_id'] or '/' + package + '#' in event['package_id'])
            or event.get('features') != list(expected_features)
            or event.get('profile', {}).get('test') is not False
            or event.get('profile', {}).get('opt_level') != '3'):
        raise ValueError('a native-free, GPU-free release artifact is required'
                         if expected_kind is None else 'M70 release artifact role differs')
    if expected_kind is not None:
        if (event.get('target', {}).get('kind') != [expected_kind]
                or event['target'].get('crate_types') != ['bin']
                or event['target'].get('src_path') != str(ROOT / expected_source)):
            raise ValueError('M70 Cargo target kind or source differs from its role')
    return path, {event['package_id'] for event in artifacts}


def output_path(value):
    path = Path(value).absolute()
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}', path.name):
        raise ValueError('package output needs a simple directory or archive name')
    if path.exists() or path.is_symlink():
        raise ValueError('refusing to replace existing output: ' + str(path))
    if not path.parent.is_dir() or path.parent.is_symlink():
        raise ValueError('output parent must be an existing real directory')
    return path


def copy_file(source, destination, mode=0o644, expected=None):
    expected = digest(source) if expected is None else expected
    destination.parent.mkdir(parents=True, exist_ok=True)
    with Path(source).open('rb') as incoming, destination.open('xb') as outgoing:
        shutil.copyfileobj(incoming, outgoing)
        outgoing.flush()
        os.fsync(outgoing.fileno())
    destination.chmod(mode)
    if digest(source) != expected or digest(destination) != expected:
        raise ValueError('input changed while copying: ' + str(source))


def archive_prefix(prefix, destination, *, include_root=False):
    # No absolute names, links, host identity or development timestamps in the archive.
    with destination.open('xb') as output:
        with gzip.GzipFile(fileobj=output, mode='wb', filename='', mtime=0) as compressed:
            with tarfile.open(fileobj=compressed, mode='w|', format=tarfile.PAX_FORMAT) as archive:
                paths = sorted(prefix.rglob('*'))
                if include_root:
                    paths.insert(0, prefix)
                for path in paths:
                    if path.is_symlink() or not (path.is_dir() or path.is_file()):
                        raise ValueError('only ordinary package files can be archived')
                    member = archive.gettarinfo(str(path), arcname=(prefix.name if path == prefix
                        else prefix.name + '/' + path.relative_to(prefix).as_posix()))
                    member.uid = member.gid = 0
                    member.uname = member.gname = ''
                    member.mtime = 0
                    if path.is_file():
                        with path.open('rb') as stream:
                            archive.addfile(member, stream)
                    else:
                        archive.addfile(member)
        output.flush()
        os.fsync(output.fileno())


# The CPU catalogue is the maintained local package's Source payload, not a
# downloaded release or an arbitrary caller-provided directory tree.
CPU_DIRECT_FILES = {
    'docs/measurements/local-manipulation/parcel-first-touch.json': 'parcel-first-touch.json',
    **{'examples/worlds/upstream_' + n + '.sdf': 'upstream_' + n + '.sdf'
       for n in ('joint_force', 'double_pendulum', 'diff_drive', 'joint_position')},
    **{'examples/replay/upstream_' + n + '.json': 'upstream_' + n + '.json'
       for n in ('joint_force', 'double_pendulum', 'diff_drive', 'joint_position')},
    **{'examples/' + n + '.sdf': n + '.sdf'
       for n in ('multifidelity_rocking_foot', 'multifidelity_two_support_foot', 'm8_diff_drive')},
    **{'examples/worlds/' + n + '.sdf': n + '.sdf'
       for n in ('local_fast_obstacle', 'local_robot_serial_obstacle', 'local_robot_serial_shared_shelf',
                 'loaded_joint_chain', 'local_wheel_turn_stop', 'local_moving_cable',
                 'cable_support_reference', 'local_humanoid_terrain')},
    **{'examples/replay/' + n + '.json': n + '.json'
       for n in ('course_foot_edge', 'course_paused_support', 'local_fast_obstacle')},
}
CPU_ARCHIVES = {
    **{n: '' for n in ('cloth-course-replays', 'humanoid-landing', 'humanoid-recovery-view',
        'traction-course', 'gripper-slip-course', 'gpu-mixed-course-view', 'braking-course',
        'finite-pad-calibration', 'moving-grip-catch', 'missed-impact', 'missed-catch-view',
        'parcel-mirror-impact', 'moving-cable-view', 'humanoid-terrain-view', 'adaptive-arm-view',
        'controlled-arm-view', 'contact-course-view', 'drive-view', 'pendulum-view')},
    'warehouse-publish-course': 'warehouse-publish-course/',
    'warehouse-fleet-view': 'warehouse-fleet/', 'gpu-gripper-live-replay': 'gpu-control/',
    'mvp-robot-replays': 'gripper-replay/',
}
CPU_REQUIRED_EXTRAS = {'licenses/Apache-2.0.txt', 'OSRF-NOTICE.txt', 'Geist-OFL.txt',
    'Rust-COPYRIGHT.html', 'Rust-LICENSE-APACHE.txt', 'Rust-LICENSE-MIT.txt',
    'Viewer-mesh-loader-LICENSE.txt', 'Viewer-proto-LICENSE.txt'}
PLOTTERS_PIN = 'cb7791f6814024d85aa6f9968e73051a4b295bf0'
PLOTTERS_BODY = 'cab8ff38785be68c4c914b6a01f871711b7c983e98c8f5c5f7057e31c46fe05c'
PLOTTERS_BLOB = '5436c289a5f97d3bf6f065c04ec855f0cf44f156'


def cpu_source_names():
    return {'Cargo.toml', 'Cargo.lock', 'rust-toolchain.toml', 'LICENSE', 'NOTICE',
        'crates/gz-sim-cli/Cargo.toml', 'crates/gz-sim-server/Cargo.toml', 'crates/gz-sim-scene/Cargo.toml',
        'scripts/package-preview.py', 'scripts/preview_licenses.py',
        'scripts/preview_runtime.py', 'docs/R8_CPU_VIEWER_INSTALL.md',
        'crates/gz-sim-cli/src/live.rs', 'crates/gz-sim-cli/src/web.rs',
        'crates/gz-sim-cli/src/web/socket.rs', 'crates/gz-sim-cli/src/web/assets.rs',
        *{'crates/gz-sim-cli/src/web/recording/' + name + '.rs' for name in ('mod', 'playback', 'endpoint')},
        'tools/physics-audit/numerics/Cargo.toml', 'tools/physics-audit/numerics/Cargo.lock',
        *CPU_DIRECT_FILES, *{v['source'] for v in CPU_VIEWER_BINARY_ROLES.values()},
        *{'docs/measurements/local-manipulation/' + n + '.tar.xz' for n in CPU_ARCHIVES}}


def cpu_sources(spec):
    if not isinstance(spec.get('source_files'), dict) or set(spec['source_files']) != cpu_source_names():
        raise ValueError('CPU profile requires the exact Source input catalogue')
    result = {}
    for name, expected in spec['source_files'].items():
        path = bound_file(ROOT / name, expected)
        if path.resolve() != ROOT.resolve() / name:
            raise ValueError('CPU Source path traverses a link')
        result[name] = path
    return result


def cpu_viewer(spec):
    root = Path(spec['viewer_root'])
    if not root.is_absolute() or not root.is_dir() or root.resolve() != root:
        raise ValueError('CPU viewer root must be an ordinary canonical directory')
    if set(spec['viewer_files']) != set(VIEWER_FILES):
        raise ValueError('CPU profile requires exactly six viewer files')
    files, budgets = {}, {}
    for name in VIEWER_FILES:
        path = bound_file(root / name, spec['viewer_files'][name], 64 * 1024**2)
        if path.resolve() != root / name:
            raise ValueError('linked CPU viewer input')
        if name.endswith('.wasm'):
            data = path.read_bytes()
            if data[:8] != b'\0asm\x01\0\0\0':
                raise ValueError('CPU viewer input is not Wasm')
            budgets[name] = len(gzip.compress(data, mtime=0))
            if budgets[name] > 14_000_000:
                raise ValueError('CPU viewer exceeds unchanged gzip budget')
        files[name] = path
    return files, budgets


def cpu_graphs(spec, compiled):
    records = spec['cargo_metadata']
    if not isinstance(records, list) or len(records) != 4:
        raise ValueError('CPU profile requires native, numerics and two viewer graphs')
    documents, seen, inputs = [], set(), {}
    for record in records:
        label = record['configuration']
        if label not in {'native', 'numerics', 'viewer-webgpu', 'viewer-webgl2'} or label in seen:
            raise ValueError('CPU metadata configurations must be unique and complete')
        seen.add(label)
        repository = 'gz-sim-rs' if label in ('native', 'numerics') else 'gzweb-rs'
        if record['repository'] != repository or record['commit'] != spec['repositories'][repository]:
            raise ValueError('CPU graph Source identity differs')
        path = bound_file(record['path'], record['sha256'], 64 * 1024**2)
        document = json_file(path)
        selected = record['selected_package_ids']
        if not isinstance(selected, list) or not selected or len(selected) != len(set(selected)):
            raise ValueError('CPU graph package IDs must be unique and nonempty')
        packages = {p['id']: p for p in document['packages']}
        if len(packages) != len(document['packages']) or not set(selected) <= packages.keys():
            raise ValueError('CPU graph package identities are incomplete or ambiguous')
        if label in compiled and set(selected) != compiled[label]:
            raise ValueError('CPU graph must exactly cover its actual compiler artifacts')
        if label in compiled:
            forbidden = {'gz-render-worker', 'gz-renderer', 'gz-camera-output', 'gz-physics-gpu',
                'bevy', 'bevy_internal', 'bevy_render', 'bevy_core_pipeline', 'bevy_pbr',
                'wgpu', 'wgpu-core', 'wgpu-hal'}
            if any(packages[i]['name'] in forbidden for i in selected):
                raise ValueError('CPU native graphs may not contain renderer/GPU worker packages')
            expected_root = ROOT if label == 'native' else ROOT / 'tools/physics-audit/numerics'
            if Path(document['workspace_root']) != expected_root:
                raise ValueError('CPU metadata belongs to a different Source workspace')
        documents.append({'label': label, 'workspace_root': document['workspace_root'],
                          'packages': [packages[i] for i in selected]})
        inputs[label] = record['sha256']
    return documents, inputs


def cpu_recordings(prefix, sources):
    count, total, names = 0, 0, set()
    for name, destination in CPU_ARCHIVES.items():
        path = sources['docs/measurements/local-manipulation/' + name + '.tar.xz']
        with tarfile.open(path, 'r:xz') as archive:
            local = set()
            for member_count, member in enumerate(archive, 1):
                if member_count > 16384:
                    raise ValueError('CPU recording archive member bound exceeded')
                raw = member.name
                while raw.startswith('./'):
                    raw = raw[2:]
                if member.isdir() and raw.endswith('/'):
                    raw = raw[:-1]
                if member.isdir() and raw in ('', '.'):
                    raw = '.'
                relative = PurePosixPath(raw)
                if (relative.is_absolute() or '\\' in raw or ':' in raw or '..' in relative.parts
                        or relative.as_posix() != raw
                        or any(ord(c) < 32 for c in raw)
                        or not (member.isfile() or member.isdir()) or member.size > MAX_FILE
                        or raw in local):
                    raise ValueError('unsafe or duplicate CPU Source archive member')
                local.add(raw)
                if not member.isfile():
                    continue
                if name == 'mvp-robot-replays':
                    if not raw.startswith('switched/'):
                        continue
                    raw = raw.removeprefix('switched/')
                if not raw or raw in ('.', '..'):
                    raise ValueError('empty CPU recording filename')
                target = 'share/gz-sim/' + destination + raw
                if target in names or (prefix / target).exists():
                    raise ValueError('CPU recording destination collision')
                names.add(target); count += 1; total += member.size
                if count > 12000 or total > 4 * 1024**3:
                    raise ValueError('CPU recording aggregate bound exceeded')
                data = archive.extractfile(member).read(MAX_FILE + 1)
                if len(data) != member.size:
                    raise ValueError('CPU recording member length differs')
                output = prefix / target
                output.parent.mkdir(parents=True, exist_ok=True)
                with output.open('xb') as stream:
                    stream.write(data)
                output.chmod(0o644)


def cpu_plotters(spec, documents, notices, prefix):
    # The three published crates contain literal ../LICENSE source references.
    # Preserve them as references and bind the separately authenticated full body.
    ids = {'registry+https://github.com/rust-lang/crates.io-index#' + name + '@0.3.7'
           for name in ('plotters', 'plotters-backend', 'plotters-svg')}
    selected = {p['id']: p for d in documents for p in d['packages'] if p['id'] in ids}
    if set(selected) != ids:
        raise ValueError('CPU profile requires the exact three Plotters notice bindings')
    publisher = spec['plotters_publisher']
    body_path = bound_file(publisher['license']['path'], publisher['license']['sha256'], 65536)
    response_path = bound_file(publisher['response']['path'], publisher['response']['sha256'], 65536)
    body = body_path.read_bytes(); response = json_file(response_path)
    if (digest(body_path) != PLOTTERS_BODY or len(body) != 1091
            or response['sha'] != PLOTTERS_BLOB or response['path'] != 'LICENSE'
            or response['type'] != 'file' or response['encoding'] != 'base64'
            or response['url'] != 'https://api.github.com/repos/plotters-rs/plotters/contents/LICENSE?ref=' + PLOTTERS_PIN
            or base64.b64decode(response['content'], validate=False) != body
            or hashlib.sha1(b'blob 1091\0' + body).hexdigest() != PLOTTERS_BLOB):
        raise ValueError('CPU Plotters publisher body/provenance differs')
    full = 'Plotters-0.3.7-LICENSE-MIT.txt'
    provenance = 'Plotters-0.3.7-publisher-response.json'
    copy_file(body_path, prefix / 'notices' / full, expected=PLOTTERS_BODY)
    copy_file(response_path, prefix / 'notices' / provenance, expected=publisher['response']['sha256'])
    for name, path in [(full, body_path), (provenance, response_path)]:
        notices['files'].append({'path': name, 'bytes': path.stat().st_size,
            'sha256': digest(path), 'source_path': str(path)})
    rows = {row['id']: row for row in notices['packages']}
    lock = tomllib.loads((ROOT / 'Cargo.lock').read_text())
    locked = {p['name']: p for p in lock['package'] if p['name'] in
              ('plotters', 'plotters-backend', 'plotters-svg') and p['version'] == '0.3.7'}
    if set(locked) != {'plotters', 'plotters-backend', 'plotters-svg'}:
        raise ValueError('CPU Plotters exact locked crate inputs are required')
    bindings, inputs = {}, {str(body_path): PLOTTERS_BODY,
                            str(response_path): publisher['response']['sha256']}
    for identity, package in selected.items():
        root = Path(package['manifest_path']).parent
        reference = regular(root / 'LICENSE', 65536).read_bytes()
        vcs_raw = regular(root / '.cargo_vcs_info.json', 65536).read_bytes(); vcs = json.loads(vcs_raw)
        name = package['name']
        archive = regular(root.parent.parent.parent / 'cache' / root.parent.name
                          / (root.name + '.crate'), 64 * 1024**2)
        checksum = locked[name]['checksum']
        if (locked[name]['source'] != 'registry+https://github.com/rust-lang/crates.io-index'
                or digest(archive) != checksum):
            raise ValueError('CPU Plotters crate checksum differs from Cargo.lock')
        with tarfile.open(archive, 'r:gz') as stream:
            for member, expected in [('LICENSE', reference), ('.cargo_vcs_info.json', vcs_raw)]:
                record = stream.getmember(name + '-0.3.7/' + member)
                if not record.isfile() or record.size != len(expected):
                    raise ValueError('CPU Plotters crate Source member differs')
                with stream.extractfile(record) as incoming:
                    if incoming.read(65537) != expected:
                        raise ValueError('CPU Plotters crate Source bytes differ')
        inputs.update({str(archive): checksum, str(root / 'LICENSE'): hashlib.sha256(reference).hexdigest(),
                       str(root / '.cargo_vcs_info.json'): hashlib.sha256(vcs_raw).hexdigest()})
        repository = 'https://github.com/plotters-rs/plotters' + ('.git' if name == 'plotters-svg' else '')
        if (package['license'] != 'MIT' or package['repository'] != repository
                or reference != b'../LICENSE' or vcs['git']['sha1'] != PLOTTERS_PIN
                or vcs['path_in_vcs'] != name):
            raise ValueError('CPU Plotters exact Source reference differs')
        row = rows[identity]
        references = [p for p in row['texts'] if (prefix / 'notices' / p).read_bytes() == reference]
        if not references:
            raise ValueError('CPU Plotters source reference was not preserved')
        row['texts'] = [p for p in row['texts'] if p not in references] + [full]
        row['source_references'] = references
        vcs_name = name + '-0.3.7-cargo-vcs-info.json'
        copy_file(root / '.cargo_vcs_info.json', prefix / 'notices' / vcs_name,
                  expected=hashlib.sha256(vcs_raw).hexdigest())
        notices['files'].append({'path': vcs_name, 'bytes': len(vcs_raw),
            'sha256': hashlib.sha256(vcs_raw).hexdigest(), 'source_path': str(root / '.cargo_vcs_info.json')})
        bindings[identity] = {'declared_repository': repository, 'source_references': references,
            'crate_checksum': checksum, 'vcs_member': name + '-0.3.7/.cargo_vcs_info.json',
            'reference_member': name + '-0.3.7/LICENSE', 'vcs_file': vcs_name,
            'reference_sha256': hashlib.sha256(reference).hexdigest(),
            'vcs_sha256': hashlib.sha256(vcs_raw).hexdigest(), 'license_text': full}
    supplement = {'scope': 'three exact Plotters 0.3.7 publisher-backed MIT completions',
        'commit': PLOTTERS_PIN, 'repository': 'plotters-rs/plotters', 'path': 'LICENSE',
        'git_blob': PLOTTERS_BLOB, 'license_sha256': PLOTTERS_BODY,
        'response_sha256': digest(response_path), 'packages': bindings}
    (prefix / 'physics-notice-supplement.json').write_text(json.dumps(supplement, indent=2) + '\n')
    return inputs


def assemble_cpu(spec, output, archive):
    output = output_path(output)
    archive = output_path(archive) if archive is not None else None
    if archive is not None and (archive == output or archive.is_relative_to(output)):
        raise ValueError('archive must remain outside installed CPU prefix')
    if spec.get('schema_version') != 1 or spec.get('target') != 'ubuntu-24.04-x86_64':
        raise ValueError('CPU profile requires Ubuntu 24.04 x86_64')
    repositories = spec['repositories']
    if set(repositories) != {'gz-sim-rs', 'gzweb-rs'} or not all(isinstance(v, str) and COMMIT.fullmatch(v) for v in repositories.values()):
        raise ValueError('CPU profile requires exact simulator and viewer commits')
    if not isinstance(spec.get('binaries'), dict) or set(spec['binaries']) != set(CPU_VIEWER_BINARY_ROLES):
        raise ValueError('CPU profile requires exactly twenty named release roles')
    sources = cpu_sources(spec)
    binaries, compiled = {}, {'native': set(), 'numerics': set()}
    transcripts, invocations = {}, {}
    for name, role in CPU_VIEWER_BINARY_ROLES.items():
        record = spec['binaries'][name]
        transcript = bound_file(record['cargo_messages'], record['cargo_messages_sha256'], 64 * 1024**2)
        messages = transcript.read_text().splitlines()
        # Each input is the original stdout of ONE Cargo invocation, not a
        # concatenated log with a successful final line masking an earlier exit.
        if any(not isinstance(json.loads(line), dict) for line in messages):
            raise ValueError('CPU Cargo transcript must contain only JSON objects')
        path, ids = binary_input(record, role['target'], role['package'],
            expected_kind=role['kind'], expected_source=role['source'])
        stderr = bound_file(record['cargo_stderr'], record['cargo_stderr_sha256'], 64 * 1024**2)
        if type(record['cargo_exit_code']) is not int or record['cargo_exit_code'] != 0:
            raise ValueError('CPU Cargo invocation actual exit must be zero')
        invocation = {'stdout_sha256': record['cargo_messages_sha256'],
                      'stderr_sha256': record['cargo_stderr_sha256'], 'actual_exit_code': 0}
        key = str(Path(record['cargo_messages']))
        if key in invocations and invocations[key] != invocation:
            raise ValueError('CPU roles disagree about their original Cargo invocation')
        invocations[key] = invocation
        group = 'numerics' if role['package'] == 'gz-physics-audit-checks' else 'native'
        compiled[group].update(ids)
        binaries[name] = path
        transcripts[str(Path(record['cargo_messages']))] = record['cargo_messages_sha256']
        transcripts[str(stderr)] = record['cargo_stderr_sha256']
    documents, graph_inputs = cpu_graphs(spec, compiled)
    viewer, budgets = cpu_viewer(spec)
    extras = {name: regular(path, 1024**2) for name, path in spec['extra_notices'].items()}
    if not CPU_REQUIRED_EXTRAS <= extras.keys():
        raise ValueError('CPU project/viewer/font/standard-library notices are required')
    toolchain = bound_file(spec['rustc_version']['path'], spec['rustc_version']['sha256'], 65536)
    version = toolchain.read_text()
    if 'host: x86_64-unknown-linux-gnu\n' not in version:
        raise ValueError('CPU toolchain host differs')
    with tempfile.TemporaryDirectory(prefix='.gz-preview-cpu-', dir=output.parent) as temporary:
        prefix = Path(temporary) / 'prefix'; prefix.mkdir()
        for name, role in CPU_VIEWER_BINARY_ROLES.items():
            copy_file(binaries[name], prefix / role['path'], 0o755, spec['binaries'][name]['sha256'])
        for source, target in CPU_DIRECT_FILES.items():
            copy_file(sources[source], prefix / 'share/gz-sim' / target, expected=spec['source_files'][source])
        cpu_recordings(prefix, sources)
        for name, source in viewer.items():
            copy_file(source, prefix / 'web' / name, expected=spec['viewer_files'][name])
        for source, target in [('scripts/preview_runtime.py', 'bin/gz-preview'),
                ('docs/R8_CPU_VIEWER_INSTALL.md', 'INSTALL.md'), ('LICENSE', 'LICENSE'), ('NOTICE', 'NOTICE')]:
            copy_file(sources[source], prefix / target, 0o755 if target.startswith('bin/') else 0o644,
                      spec['source_files'][source])
        (prefix / 'BUILD-INFO').write_text(repositories['gz-sim-rs'] + '\n' + version)
        notices = collect_notices(documents, extras, prefix / 'notices')
        publisher_inputs = cpu_plotters(spec, documents, notices, prefix)
        for entry in notices['files']:
            if digest(Path(entry['source_path'])) != entry['sha256']:
                raise ValueError('CPU notice input changed during collection')
            (prefix / 'notices' / entry['path']).chmod(0o644)
            entry.pop('source_path')
        for entry in notices['packages']:
            if entry['source'] is None:
                entry['id'] = 'workspace:' + entry['name'] + '@' + entry['version']
            entry.pop('license_file', None)
        (prefix / 'notices.json').write_text(json.dumps(notices, indent=2) + '\n')
        for name, source in sources.items():
            if digest(source) != spec['source_files'][name]:
                raise ValueError('CPU Source input changed during assembly')
        for path, expected in transcripts.items():
            bound_file(path, expected, 64 * 1024**2)
        for record in spec['cargo_metadata']:
            bound_file(record['path'], record['sha256'], 64 * 1024**2)
        bound_file(toolchain, spec['rustc_version']['sha256'], 65536)
        for path, expected in publisher_inputs.items():
            bound_file(path, expected, 64 * 1024**2)
        prefix.chmod(0o755)
        directories = {'': 0o755}
        files = {}
        for path in sorted(prefix.rglob('*')):
            if path.is_dir():
                path.chmod(0o755)
                directories[path.relative_to(prefix).as_posix()] = 0o755
            if path.is_file():
                path.chmod(0o755 if path.parent == prefix / 'bin' else 0o644)
                with path.open('rb') as stream:
                    os.fsync(stream.fileno())
                files[path.relative_to(prefix).as_posix()] = {'bytes': path.stat().st_size,
                    'sha256': digest(path), 'mode': stat.S_IMODE(path.stat().st_mode)}
        manifest = {'schema_version': 1, 'target': spec['target'], 'repositories': repositories,
            'profile': CPU_VIEWER_PROFILE, 'guide_generation': CPU_VIEWER_PROFILE,
            'binary_roles': CPU_VIEWER_BINARY_ROLES, 'viewer_gzip_bytes': budgets,
            'build_artifacts': {name: {'sha256': spec['binaries'][name]['sha256'],
                'cargo_messages_sha256': spec['binaries'][name]['cargo_messages_sha256'],
                'source_sha256': spec['source_files'][role['source']],
                'configuration': ('numerics' if role['package'] == 'gz-physics-audit-checks' else 'native'),
                'profile': {'test': False, 'opt_level': '3'}}
                for name, role in CPU_VIEWER_BINARY_ROLES.items()},
            'source_files': spec['source_files'], 'cargo_metadata_sha256': graph_inputs,
            'cargo_transcripts_sha256': sorted({r['stdout_sha256'] for r in invocations.values()}),
            'cargo_invocations': sorted(invocations.values(), key=lambda r: r['stdout_sha256']), 'files': files,
            'directories': directories,
            'historical_recordings_are_reference_data': True}
        if len(files) > 16384 or sum(v['bytes'] for v in files.values()) > 4 * 1024**3:
            raise ValueError('CPU installed inventory bound exceeded')
        with (prefix / 'manifest.json').open('x') as stream:
            stream.write(json.dumps(manifest, indent=2) + '\n')
            stream.flush()
            os.fsync(stream.fileno())
        (prefix / 'manifest.json').chmod(0o644)
        for directory in [*sorted((p for p in prefix.rglob('*') if p.is_dir()), reverse=True), prefix]:
            descriptor = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(descriptor)
            finally:
                os.close(descriptor)
        output.mkdir()
        try:
            os.replace(prefix, output)
            descriptor = os.open(output.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(descriptor)
            finally:
                os.close(descriptor)
        except BaseException:
            if prefix.exists():
                try:
                    output.rmdir()
                except OSError:
                    pass  # Preserve unexpected content or an already published prefix.
            raise
    if archive is not None:
        archive_prefix(output, archive, include_root=True)
    return manifest


def assemble(spec, output, archive=None):
    if spec.get('profile') == CPU_VIEWER_PROFILE:
        return assemble_cpu(spec, output, archive)

    output = output_path(output)
    archive = output_path(archive) if archive is not None else None
    if archive is not None and (archive == output or archive.is_relative_to(output)):
        raise ValueError('the archive must be outside the installed prefix')
    if spec.get('schema_version') != 1 or spec.get('target') != 'ubuntu-24.04-x86_64':
        raise ValueError('only the admitted Ubuntu 24.04 x86_64 package is supported')
    generation = spec.get('guide_generation', 'M44')
    if type(generation) is not str or generation not in ('M44', 'M60', 'M65', 'M70', 'R14'):
        raise ValueError('guide_generation must be M44, M60, M65, M70 or R14')
    guide_sources = {
        'M44': ('M44_INSTALL.md', 'M44_CAPABILITIES.md', 'M44_PREVIEW.md'),
        'M60': ('M60_INSTALL.md', 'M60_CAPABILITIES.md', 'M60_PREVIEW.md'),
        'M65': ('M65_INSTALL.md', 'M65_CAPABILITIES.md', 'M65_PREVIEW.md'),
        'M70': ('M70_INSTALL.md', 'M70_CAPABILITIES.md', 'M70_PREVIEW.md'),
        'R14': ('R14_INSTALL.md', 'R14_CAPABILITIES.md', 'R14_PREVIEW.md'),
    }[generation]
    selected_examples = NOISY_EXAMPLES + M65_FLEET_EXAMPLES if generation in ('M65', 'M70', 'R14') else NOISY_EXAMPLES
    if generation in ('M70', 'R14'):
        selected_examples += M70_CAMERA_EXAMPLES
    if generation == 'R14':
        selected_examples += R14_CAMERA_EXAMPLES
    binary_roles = R14_BINARY_ROLES if generation == 'R14' else M70_BINARY_ROLES
    role_sources = R14_ROLE_SOURCES if generation == 'R14' else M70_ROLE_SOURCES
    control_ids = set()
    repositories = spec['repositories']
    if set(repositories) != {'gz-sim-rs', 'gzweb-rs'} or not all(
            isinstance(value, str) and COMMIT.fullmatch(value) for value in repositories.values()):
        raise ValueError('exact simulator and viewer commit identities are required')
    if generation in ('M70', 'R14'):
        selected_roles = {}
        for role, definition in binary_roles.items():
            if not isinstance(spec.get(role), dict):
                raise ValueError('M70 requires all four release artifact roles' if generation == 'M70'
                                 else 'R14 requires all five release artifact roles')
            kind, source = role_sources[role]
            selected_roles[role] = binary_input(
                spec[role], definition['target'], definition['package'],
                expected_features=definition['features'], expected_kind=kind,
                expected_source=source)
        simulator, native_ids = selected_roles['simulator']
        sender, helper_ids = selected_roles['drive_command']
        joint_sender, joint_ids = selected_roles['joint_command']
        worker, worker_ids = selected_roles['camera_worker']
        if generation == 'R14':
            control, control_ids = selected_roles['control']
    else:
        simulator, native_ids = binary_input(spec['simulator'], 'gz-sim-rs', 'gz-sim-cli')
        sender, helper_ids = binary_input(spec['drive_command'], 'drive_command', 'gz-sim-server')
        if not isinstance(spec.get('joint_command'), dict):
            raise ValueError('a joint-command release artifact record is required')
        joint_sender, joint_ids = binary_input(spec['joint_command'], 'joint_command', 'gz-sim-server')
    viewer_root = Path(spec['viewer_root'])
    if not viewer_root.is_absolute() or not viewer_root.is_dir() or viewer_root.is_symlink():
        raise ValueError('an absolute accepted viewer bundle directory is required')
    if set(spec['viewer_files']) != set(VIEWER_FILES):
        raise ValueError('exactly the six maintained viewer files are required')
    viewer = {}
    budgets = {}
    for name in VIEWER_FILES:
        path = bound_file(viewer_root / name, spec['viewer_files'][name], 64 * 1024 * 1024)
        if not path.resolve().is_relative_to(viewer_root.resolve()):
            raise ValueError('viewer input escapes its bundle')
        if name.endswith('.wasm'):
            with path.open('rb') as stream:
                if stream.read(8) != b'\0asm\x01\0\0\0':
                    raise ValueError('viewer input is not an admitted Wasm module')
            size = len(gzip.compress(path.read_bytes(), mtime=0))
            if size > 14_000_000:
                raise ValueError('viewer flavor exceeds its unchanged gzip budget')
            budgets[name] = size
        viewer[name] = path
    metadata = spec['cargo_metadata']
    if not isinstance(metadata, list) or not 1 <= len(metadata) <= 4:
        raise ValueError('bounded native/helper and viewer Cargo metadata inputs are required')
    documents = []
    admitted_ids = set()
    configurations = set()
    worker_admitted_ids = set()
    native_package_names = {}
    required_configurations = {'native', 'viewer-webgpu', 'viewer-webgl2'}
    if generation in ('M70', 'R14'):
        required_configurations.add('worker')
    for record in metadata:
        document = json_file(bound_file(record['path'], record['sha256'], 64 * 1024 * 1024))
        configuration = record.get('configuration')
        if configuration not in required_configurations or configuration in configurations:
            raise ValueError('unique native and both viewer metadata configurations are required')
        configurations.add(configuration)
        if (record.get('repository') == 'gz-sim-rs') != (configuration in {'native', 'worker'}):
            raise ValueError('metadata configuration and repository disagree')
        if record.get('repository') not in repositories:
            raise ValueError('unknown metadata repository')
        if record.get('commit') != repositories[record['repository']]:
            raise ValueError('metadata commit does not match the packaged repository')
        selected = record['selected_package_ids']
        if not isinstance(selected, list) or not selected or len(selected) != len(set(selected)):
            raise ValueError('unique selected Cargo package identities are required')
        by_id = {package['id']: package for package in document['packages']}
        if not set(selected) <= by_id.keys():
            raise ValueError('selected package is missing from Cargo metadata')
        if configuration == 'native':
            admitted_ids.update(selected)
            native_package_names.update({identity: by_id[identity]['name'] for identity in selected})
        elif configuration == 'worker':
            worker_admitted_ids.update(selected)
        documents.append({'label': configuration, 'workspace_root': document['workspace_root'],
                          'packages': [by_id[identity] for identity in selected]})
    if configurations != required_configurations:
        raise ValueError('native and both accepted viewer feature graphs are required')
    if not (native_ids | helper_ids | joint_ids | control_ids) <= admitted_ids:
        raise ValueError('notices omit native compiler artifact packages')
    if generation in ('M70', 'R14'):
        if not worker_ids <= worker_admitted_ids:
            raise ValueError('notices omit worker compiler artifact packages')
        gpu_packages = {'gz-render-worker', 'gz-renderer', 'bevy', 'bevy_internal',
                        'bevy_render', 'bevy_core_pipeline', 'bevy_pbr',
                        'wgpu', 'wgpu-core', 'wgpu-hal'}
        if any(native_package_names[identity] in gpu_packages
               for identity in native_ids | helper_ids | joint_ids | control_ids):
            raise ValueError('M70 native roles must remain GPU-free')
    extras = {name: regular(path, 1024 * 1024) for name, path in spec['extra_notices'].items()}
    if not {'licenses/Apache-2.0.txt', 'OSRF-NOTICE.txt', 'Geist-OFL.txt',
            'Rust-COPYRIGHT.html', 'Rust-LICENSE-APACHE.txt', 'Rust-LICENSE-MIT.txt',
            'Viewer-mesh-loader-LICENSE.txt', 'Viewer-proto-LICENSE.txt'} <= extras.keys():
        raise ValueError('project, embedded font and Rust standard-library notices are required')
    # This fixed fixture's only local mesh must be an ordinary bounded source
    # file. Reject linked parent directories too, not just a symlink at the leaf.
    mesh_name = Path('examples/meshes/m16-asymmetric.obj')
    mesh = regular(ROOT / mesh_name, 16 * 1024 * 1024)
    if mesh.resolve() != ROOT.resolve() / mesh_name:
        raise ValueError('the fixed mesh source may not traverse linked directories')
    examples = {}
    for name in selected_examples:
        relative = Path('examples') / name
        source = regular(ROOT / relative, MAX_EXAMPLE)
        if source.resolve() != ROOT.resolve() / relative:
            raise ValueError('fixed example sources may not traverse linked directories')
        examples[name] = source
    mesh_sha = digest(mesh)
    with tempfile.TemporaryDirectory(prefix='.gz-preview-assembly-', dir=output.parent) as temporary:
        prefix = Path(temporary) / 'prefix'
        prefix.mkdir()
        copy_file(simulator, prefix / 'bin/gz-sim-rs', 0o755, spec['simulator']['sha256'])
        copy_file(sender, prefix / 'bin/gz-drive-command', 0o755, spec['drive_command']['sha256'])
        copy_file(joint_sender, prefix / 'bin/gz-joint-command', 0o755, spec['joint_command']['sha256'])
        if generation in ('M70', 'R14'):
            copy_file(worker, prefix / 'bin/gz-render-worker', 0o755, spec['camera_worker']['sha256'])
        if generation == 'R14':
            copy_file(control, prefix / 'bin/gz-sim-control', 0o755, spec['control']['sha256'])
        copy_file(regular(ROOT / 'scripts/preview_runtime.py'), prefix / 'bin/gz-preview', 0o755)
        copy_file(regular(ROOT / 'examples/m19_robot.sdf'), prefix / 'share/robot.sdf')
        copy_file(mesh, prefix / 'share/meshes/m16-asymmetric.obj', expected=mesh_sha)
        # M33's unchanged relative URI resolves from share/examples, while the
        # default robot retains its original share/meshes location.
        copy_file(mesh, prefix / 'share/examples/meshes/m16-asymmetric.obj', expected=mesh_sha)
        for name, source in examples.items():
            copy_file(source, prefix / 'share/examples' / name)
        config = prefix / 'share/zenoh.json5'
        config.write_text(json.dumps({'listen': {'endpoints': ['tcp/127.0.0.1:7449']},
                                      'scouting': {'multicast': {'enabled': False}}}, indent=2) + '\n')
        for name, path in viewer.items():
            copy_file(path, prefix / 'web' / name, expected=spec['viewer_files'][name])
        for source_name, installed_name in zip(guide_sources, ('INSTALL.md', 'CAPABILITIES.md', 'PREVIEW.md')):
            maximum = MAX_EXAMPLE if generation in ('M60', 'M65', 'M70', 'R14') else MAX_FILE
            source = regular(ROOT / 'docs' / source_name, maximum)
            if generation in ('M60', 'M65', 'M70', 'R14') and source.resolve() != ROOT.resolve() / 'docs' / source_name:
                raise ValueError(generation + ' guide source may not traverse linked directories')
            copy_file(source, prefix / installed_name)
        copy_file(regular(ROOT / 'LICENSE'), prefix / 'LICENSE')
        copy_file(regular(ROOT / 'NOTICE'), prefix / 'NOTICE')
        notices = collect_notices(documents, extras, prefix / 'notices')
        # Build-input paths belong in qualification evidence, never installed metadata.
        for entry in notices['files']:
            entry.pop('source_path', None)
        for entry in notices['packages']:
            if entry['source'] is None:
                entry['id'] = 'workspace:' + entry['name'] + '@' + entry['version']
            entry.pop('license_file', None)
        (prefix / 'notices.json').write_text(json.dumps(notices, indent=2) + '\n')
        files = {}
        for path in sorted(prefix.rglob('*')):
            if path.is_file():
                with path.open('rb') as stream:
                    os.fsync(stream.fileno())
                files[path.relative_to(prefix).as_posix()] = {
                    'bytes': path.stat().st_size, 'sha256': digest(path),
                    'mode': stat.S_IMODE(path.stat().st_mode)}
        manifest = {'schema_version': 1, 'target': spec['target'], 'repositories': repositories,
                    'guide_generation': generation,
                    'profile': (R14_PROFILE if generation == 'R14' else M70_PROFILE if generation == 'M70'
                                else 'release; no-default-features; no rgb-camera'),
                    'viewer_gzip_bytes': budgets, 'files': files}
        if generation in ('M70', 'R14'):
            manifest['binary_roles'] = {
                role: {key: (list(value) if isinstance(value, list) else value)
                       for key, value in definition.items()}
                for role, definition in binary_roles.items()}
        with (prefix / 'manifest.json').open('x') as stream:
            stream.write(json.dumps(manifest, indent=2) + '\n')
            stream.flush()
            os.fsync(stream.fileno())
        for directory in [*sorted((path for path in prefix.rglob('*') if path.is_dir()), reverse=True), prefix]:
            descriptor = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(descriptor)
            finally:
                os.close(descriptor)
        # Exclusive mkdir claims a new destination; replacing our empty claim is atomic.
        output.mkdir()
        try:
            os.replace(prefix, output)
            descriptor = os.open(output.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(descriptor)
            finally:
                os.close(descriptor)
        except BaseException:
            if prefix.exists():
                try:
                    output.rmdir()
                except OSError:
                    pass  # Never remove unexpected content or a published prefix.
            raise
    if archive is not None:
        archive_prefix(output, archive)
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--spec', type=Path, required=True, help='source/build-bound package input JSON')
    parser.add_argument('--output', type=Path, required=True, help='new relocatable installation prefix')
    parser.add_argument('--archive', type=Path, help='optional new tar.gz outside the prefix')
    args = parser.parse_args(argv)
    try:
        manifest = assemble(json_file(args.spec), args.output, args.archive)
        print(json.dumps({'prefix': str(args.output), 'files': len(manifest['files']),
                          'viewer_gzip_bytes': manifest['viewer_gzip_bytes']}))
        return 0
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(1, 'Package assembly failed: ' + str(error) + '\n')


if __name__ == '__main__':
    raise SystemExit(main())
