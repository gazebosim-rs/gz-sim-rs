#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Run the installed, loopback-only integrated preview without a source checkout."""
import argparse
import functools
import hashlib
import http.server
import json
import os
import re
import struct
from pathlib import Path, PurePosixPath
import signal
import secrets
import shutil
import socket
import stat
import subprocess
import sys
import threading
import tempfile
from urllib.parse import unquote, urlsplit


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
CAMERA_ICD_DIRECTORY = Path('/usr/share/vulkan/icd.d')
CAMERA_LIBRARY_DIRECTORIES = (Path('/usr/lib/x86_64-linux-gnu'),
                              Path('/lib/x86_64-linux-gnu'))


def relative_file(name):
    if (not isinstance(name, str) or not name or "\\" in name or ":" in name
            or any(ord(character) < 32 for character in name)
            or any(part in {"", ".", ".."} for part in name.split("/"))):
        raise ValueError('invalid installed manifest path')
    path = PurePosixPath(name)
    if path.is_absolute():
        raise ValueError('invalid installed manifest path')
    return Path(*path.parts)


def verify_prefix(prefix):
    """Require the complete ordinary-file installation, including its notices."""
    if prefix.is_symlink() or not prefix.is_dir():
        raise ValueError('an ordinary installed prefix is required')
    manifest_path = prefix / 'manifest.json'
    if manifest_path.is_symlink() or not manifest_path.is_file():
        raise ValueError('missing or linked installed manifest')
    with manifest_path.open('rb') as stream:
        encoded = stream.read(16 * 1024 * 1024 + 1)
    if len(encoded) > 16 * 1024 * 1024:
        raise ValueError('installed manifest exceeds its bound')
    manifest = json.loads(encoded)
    if (type(manifest.get('schema_version')) is not int or manifest['schema_version'] != 1
            or not isinstance(manifest.get('files'), dict)
            or not 1 <= len(manifest['files']) <= 16384):
        raise ValueError('unsupported or incomplete preview manifest')
    files = manifest['files']
    cpu_profile = manifest.get('profile') == CPU_VIEWER_PROFILE
    if manifest.get('guide_generation') == CPU_VIEWER_PROFILE and not cpu_profile:
        raise ValueError('CPU installation profile differs')
    if cpu_profile:
        repositories = manifest.get('repositories', {})
        if (manifest.get('target') != 'ubuntu-24.04-x86_64'
                or manifest.get('guide_generation') != CPU_VIEWER_PROFILE
                or manifest.get('binary_roles') != CPU_VIEWER_BINARY_ROLES
                or set(repositories) != {'gz-sim-rs', 'gzweb-rs'}
                or not all(isinstance(v, str) and re.fullmatch('[0-9a-f]{40}', v)
                           for v in repositories.values())
                or set(manifest.get('cargo_metadata_sha256', {})) != {
                    'native', 'numerics', 'viewer-webgpu', 'viewer-webgl2'}
                or any(not isinstance(v, str) or not re.fullmatch('[0-9a-f]{64}', v)
                       for v in manifest['cargo_metadata_sha256'].values())):
            raise ValueError('CPU installation requires exact roles, Sources and four graphs')
        expected_bin = {'bin/gz-preview', *(r['path'] for r in CPU_VIEWER_BINARY_ROLES.values())}
        if {n for n in files if n.startswith('bin/')} != expected_bin:
            raise ValueError('CPU installation requires exactly twenty ELF tools and its launcher')
        artifacts = manifest.get('build_artifacts', {})
        if set(artifacts) != set(CPU_VIEWER_BINARY_ROLES):
            raise ValueError('CPU installed artifact provenance is incomplete')
        invocations = manifest.get('cargo_invocations', [])
        if (not isinstance(invocations, list) or not 1 <= len(invocations) <= 20
                or any(not isinstance(r, dict) or set(r) != {
                    'stdout_sha256', 'stderr_sha256', 'actual_exit_code'}
                    or type(r['actual_exit_code']) is not int or r['actual_exit_code'] != 0
                    or any(not isinstance(r[k], str) or not re.fullmatch('[0-9a-f]{64}', r[k])
                           for k in ('stdout_sha256', 'stderr_sha256')) for r in invocations)
                or set(manifest.get('cargo_transcripts_sha256', [])) != {
                    r['stdout_sha256'] for r in invocations}):
            raise ValueError('CPU original Cargo invocation channel/exit bindings differ')
        for name, role in CPU_VIEWER_BINARY_ROLES.items():
            artifact = artifacts[name]
            path = prefix / role['path']; entry = files.get(role['path'], {})
            if path.resolve() != prefix.resolve() / role['path'] or not path.is_file():
                raise ValueError('linked or missing CPU binary role')
            if (artifact.get('sha256') != entry.get('sha256')
                    or not isinstance(artifact.get('source_sha256'), str)
                    or not re.fullmatch('[0-9a-f]{64}', artifact['source_sha256'])
                    or artifact.get('source_sha256') != manifest.get('source_files', {}).get(role['source'])
                    or artifact.get('cargo_messages_sha256') not in manifest.get('cargo_transcripts_sha256', [])
                    or artifact.get('profile') != {'test': False, 'opt_level': '3'}
                    or artifact.get('configuration') != ('numerics' if role['package'] == 'gz-physics-audit-checks' else 'native')):
                raise ValueError('CPU installed artifact provenance differs')
            if entry.get('mode') != 0o755 or not 0 < entry.get('bytes', 0) <= 256 * 1024**2:
                raise ValueError('invalid CPU binary role size or mode')
            with path.open('rb') as stream:
                header = stream.read(64)
            if len(header) != 64 or header[:6] != b'\x7fELF\x02\x01' or struct.unpack_from('<H', header, 18)[0] != 62:
                raise ValueError('CPU binary role is not Linux x86_64 ELF')
    generation = manifest.get('guide_generation')
    camera_generation = generation in ('M70', 'R14')
    camera_roles = R14_BINARY_ROLES if generation == 'R14' else M70_BINARY_ROLES
    camera_profile = R14_PROFILE if generation == 'R14' else M70_PROFILE
    if camera_generation and (manifest.get('target') != 'ubuntu-24.04-x86_64'
                              or manifest.get('profile') != camera_profile
                              or manifest.get('binary_roles') != camera_roles):
        raise ValueError('camera package requires its exact installed binary roles')
    if 'manifest.json' in files:
        raise ValueError('manifest cannot list itself')
    required = {'bin/gz-preview', 'bin/gz-sim-rs', 'bin/gz-drive-command', 'bin/gz-joint-command',
                'share/robot.sdf', 'share/zenoh.json5', 'web/index.html', 'web/startup.mjs',
                'LICENSE', 'NOTICE', 'notices.json',
                *{'web/target/wasm32-unknown-unknown/release/' + flavor + '/' + name
                  for flavor in ('webgpu', 'webgl2') for name in ('gzweb.js', 'gzweb_bg.wasm')},
                *{'notices/' + name for name in ('licenses/Apache-2.0.txt', 'OSRF-NOTICE.txt',
                  'Geist-OFL.txt', 'Rust-COPYRIGHT.html', 'Rust-LICENSE-APACHE.txt',
                  'Rust-LICENSE-MIT.txt', 'Viewer-mesh-loader-LICENSE.txt', 'Viewer-proto-LICENSE.txt')}}
    if cpu_profile:
        required.difference_update({'bin/gz-drive-command', 'bin/gz-joint-command',
                                    'share/robot.sdf', 'share/zenoh.json5'})
        required.update({'BUILD-INFO', 'INSTALL.md', 'physics-notice-supplement.json',
            'share/gz-sim/m8_diff_drive.sdf', 'share/gz-sim/upstream_joint_force.sdf',
            'share/gz-sim/upstream_joint_force.json',
            *(r['path'] for r in CPU_VIEWER_BINARY_ROLES.values())})
    if camera_generation:
        required.update({'bin/gz-render-worker', 'INSTALL.md', 'CAPABILITIES.md', 'PREVIEW.md'})
        if generation == 'R14':
            required.update({'bin/gz-sim-control', 'share/examples/r14_rgbd.sdf'})
            if {name for name in files if name.startswith('bin/')} != {
                    'bin/gz-preview', *(role['path'] for role in camera_roles.values())}:
                raise ValueError('R14 requires exactly five ELF roles and its launcher')
        for role in camera_roles.values():
            entry = files.get(role['path'])
            if (not isinstance(entry, dict) or entry.get('mode') != 0o755
                    or type(entry.get('bytes')) is not int or not 0 < entry['bytes'] <= 256 * 1024**2):
                raise ValueError('camera package requires bounded executable binary files')
    guide_pairs = ({'INSTALL.md', 'CAPABILITIES.md'},
                   {'M12_INSTALL.md', 'M12_CAPABILITIES.md'})
    if not required <= files.keys() or (not cpu_profile and not any(pair <= files.keys() for pair in guide_pairs)):
        raise ValueError('preview manifest omits required runtime, guide pair or notice files')
    directories = {'.'}
    for name in files:
        relative = relative_file(name)
        directories.update(str(parent) for parent in relative.parents)
    actual_files = set()
    actual_directories = {'': stat.S_IMODE(prefix.stat().st_mode)}
    for directory, children, names in os.walk(prefix, followlinks=False):
        parent = Path(directory)
        for name in [*children, *names]:
            path = parent / name
            info = path.lstat()
            if stat.S_ISLNK(info.st_mode):
                raise ValueError('linked installed file or directory: ' + str(path.relative_to(prefix)))
            if stat.S_ISDIR(info.st_mode):
                actual_directories[path.relative_to(prefix).as_posix()] = stat.S_IMODE(info.st_mode)
                if path.relative_to(prefix).as_posix() not in directories:
                    raise ValueError('unlisted installed directory')
            elif stat.S_ISREG(info.st_mode):
                actual_files.add(path.relative_to(prefix).as_posix())
            else:
                raise ValueError('unsupported installed file type')
    if cpu_profile and actual_directories != manifest.get('directories'):
        raise ValueError('CPU installed directory inventory or modes differ')
    if actual_files != set(files) | {'manifest.json'}:
        raise ValueError('installed file inventory differs from manifest')
    for name, entry in files.items():
        path = prefix / relative_file(name)
        with path.open('rb') as stream:
            digest = hashlib.file_digest(stream, 'sha256').hexdigest()
        if (path.stat().st_size != entry['bytes'] or digest != entry['sha256']
                or stat.S_IMODE(path.stat().st_mode) != entry['mode']):
            raise ValueError('installed file differs from manifest: ' + name)
    notices = json.loads((prefix / 'notices.json').read_text())
    if notices.get('version') != 1 or not isinstance(notices.get('files'), list):
        raise ValueError('invalid installed notice inventory')
    notice_names = set()
    for entry in notices['files']:
        name = 'notices/' + relative_file(entry['path']).as_posix()
        if name in notice_names or name not in files:
            raise ValueError('invalid installed notice inventory')
        notice_names.add(name)
        if any(entry[key] != files[name][key] for key in ('bytes', 'sha256')):
            raise ValueError('installed notice differs from its inventory')
    if notice_names != {name for name in files if name.startswith('notices/')}:
        raise ValueError('incomplete installed notice inventory')
    if cpu_profile and (prefix / 'BUILD-INFO').read_text().splitlines()[0] != repositories['gz-sim-rs']:
        raise ValueError('CPU build identity differs from manifest')
    return manifest


def example_path(prefix, manifest, basename):
    """Select only a direct copied SDF whose complete installation was verified."""
    relative = relative_file(basename)
    if relative.parts != (basename,) or not basename.endswith('.sdf'):
        raise ValueError('example must be a direct SDF basename')
    name = ('share/gz-sim/' if manifest.get('profile') == CPU_VIEWER_PROFILE else 'share/examples/') + basename
    if name not in manifest['files']:
        raise ValueError('example is not listed in the installed manifest')
    return prefix / name


def environment(prefix, partition):
    result = dict(os.environ)
    result['GZ_PARTITION'] = partition
    result['ZENOH_CONFIG'] = str(prefix / 'share/zenoh.json5')
    return result


def cpu_environment(partition, runtime=None):
    """CPU tools inherit no loader, SDK, transport or user configuration overrides."""
    result = {'PATH': '/usr/bin:/bin', 'LANG': 'C', 'LC_ALL': 'C',
              'HOME': '/nonexistent', 'GZ_PARTITION': partition}
    if runtime is not None:
        result.update(HOME=str(runtime / 'home'), XDG_RUNTIME_DIR=str(runtime / 'runtime'),
                      TMPDIR=str(runtime / 'tmp'), ZENOH_CONFIG=str(runtime / 'zenoh.json5'))
    return result


def cpu_ports(http_port, ws_port, zenoh_port):
    ports = (http_port, ws_port, zenoh_port)
    if any(type(port) is not int or not 1024 <= port <= 65535 for port in ports):
        raise ValueError('CPU HTTP, WebSocket and Zenoh ports must be in 1024..=65535')
    if len(set(ports)) != 3:
        raise ValueError('CPU HTTP, WebSocket and Zenoh ports must be distinct')


def serve_cpu(prefix, http_port, ws_port, partition, zenoh_port, **options):
    """Use an exclusive user-owned config outside the verified read-only prefix."""
    cpu_ports(http_port, ws_port, zenoh_port)
    if verify_prefix(prefix).get('profile') != CPU_VIEWER_PROFILE:
        raise ValueError('CPU runtime requires the CPU viewer profile')
    runtime = Path(tempfile.mkdtemp(prefix='gz-preview-cpu-', dir='/tmp'))
    info = runtime.lstat()
    retirement = {'confirmed': True}
    try:
        for name in ('home', 'runtime', 'tmp'):
            (runtime / name).mkdir(mode=0o700)
        config = {'listen': {'endpoints': [f'tcp/127.0.0.1:{zenoh_port}']},
                  'scouting': {'multicast': {'enabled': False}, 'gossip': {'enabled': False}}}
        (runtime / 'zenoh.json5').write_text(json.dumps(config) + '\n')
        return _serve(prefix, http_port, ws_port, partition, zenoh_port=zenoh_port, cpu_profile=True,
                      child_environment=cpu_environment(partition, runtime),
                      retirement=retirement, **options)
    finally:
        current = runtime.lstat()
        if ((current.st_dev, current.st_ino, current.st_uid, stat.S_IMODE(current.st_mode))
                != (info.st_dev, info.st_ino, info.st_uid, 0o700)
                or not stat.S_ISDIR(current.st_mode) or not retirement['confirmed']):
            raise RuntimeError('CPU child/config retirement unconfirmed; runtime retained: ' + str(runtime))
        shutil.rmtree(runtime)


def refuse_camera_overrides():
    overrides = sorted(name for name, value in os.environ.items() if value
                       and (name.startswith(('LD_', 'VK_', 'WGPU_', 'MESA_', 'GALLIUM_'))
                            or name == 'DRI_PRIME'))
    if overrides:
        raise ValueError('remove inherited camera/loader overrides: ' + ', '.join(overrides))


def camera_environment(prefix, partition, runtime):
    """Select one ordinary OS lavapipe provider; no inherited driver overrides.

    This is startup admission, not proof of the provider actually loaded or of
    resource fit. Those require the separate installed runtime observations.
    """
    refuse_camera_overrides()
    runtime = Path(runtime)
    info = runtime.lstat()
    if (not stat.S_ISDIR(info.st_mode) or runtime.is_symlink()
            or stat.S_IMODE(info.st_mode) != 0o700 or info.st_uid != os.geteuid()
            or any(parent.is_symlink() for parent in runtime.parents)):
        raise ValueError('camera runtime must be a private owned ordinary directory')
    directory = CAMERA_ICD_DIRECTORY
    if (not directory.is_dir()
            or any(path.is_symlink() for path in (directory, *directory.parents))):
        raise ValueError('ordinary system lavapipe ICD directory is required')
    candidates = list(directory.glob('lvp_icd*.json'))
    if len(candidates) != 1:
        raise ValueError('exactly one system lavapipe ICD is required')
    icd = candidates[0]
    before = icd.lstat()
    if not stat.S_ISREG(before.st_mode) or not 0 < before.st_size <= 65536:
        raise ValueError('ordinary bounded lavapipe ICD is required')
    fd = os.open(icd, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK | os.O_CLOEXEC)
    with os.fdopen(fd, 'rb') as stream:
        stamp = lambda value: (value.st_dev, value.st_ino, value.st_mode,
                                value.st_size, value.st_mtime_ns, value.st_ctime_ns)
        opened = os.fstat(stream.fileno())
        encoded = stream.read(65537)
        if (stamp(before) != stamp(opened) or len(encoded) != before.st_size
                or stamp(before) != stamp(os.fstat(stream.fileno()))
                or stamp(before) != stamp(icd.lstat())):
            raise ValueError('lavapipe ICD changed during admission')
    document = json.loads(encoded)
    record = document.get('ICD') if isinstance(document, dict) else None
    library = record.get('library_path') if isinstance(record, dict) else None
    if not isinstance(library, str) or not library or '\x00' in library:
        raise ValueError('lavapipe ICD lacks its actual library path')
    supplied = Path(library)
    allowed = {path.resolve() for path in CAMERA_LIBRARY_DIRECTORIES}
    if not supplied.is_absolute():
        if library != 'libvulkan_lvp.so':
            raise ValueError('lavapipe ICD must select an absolute provider or the system LVP basename')
        providers = set()
        for directory in CAMERA_LIBRARY_DIRECTORIES:
            candidate = directory / library
            if not os.path.lexists(candidate):
                continue
            try:
                provider = candidate.resolve(strict=True)
            except (OSError, RuntimeError) as error:
                raise ValueError('invalid system lavapipe provider path') from error
            if (not provider.is_file() or provider.name != 'libvulkan_lvp.so'
                    or provider.parent not in allowed):
                raise ValueError('lavapipe OS provider is absent or outside its system directory')
            providers.add(provider)
        if len(providers) != 1:
            raise ValueError('exactly one ordinary system lavapipe provider is required')
        supplied = providers.pop()
    provider = supplied.resolve()
    if (not supplied.is_file() or provider.name != 'libvulkan_lvp.so'
            or provider.parent not in allowed):
        raise ValueError('lavapipe OS provider is absent or outside its system directory')
    # Vulkan-only renderer Source is unchanged. Pin its one installed ICD and
    # keep its HOME/cache/runtime writes inside our owned, short-lived directory.
    result = {'PATH': '/usr/bin:/bin', 'LANG': 'C.UTF-8', 'LC_ALL': 'C',
              'HOME': str(runtime), 'XDG_RUNTIME_DIR': str(runtime),
              'VK_ICD_FILENAMES': str(icd), 'MESA_SHADER_CACHE_DISABLE': 'true',
              'GZ_PARTITION': partition, 'ZENOH_CONFIG': str(prefix / 'share/zenoh.json5')}
    return result


def serve(prefix, http_port, ws_port, partition, *, lifecycle=False, example=None,
          camera_output=False, rgbd_output=False, xyzrgb_topic=None):
    if xyzrgb_topic is not None and (not rgbd_output or not valid_cloud_topic(xyzrgb_topic)):
        raise ValueError('xyzrgb topic requires RGBD output and a concrete absolute topic')
    if camera_output and rgbd_output:
        raise ValueError('choose camera output or synchronized RGBD output')
    if not camera_output and not rgbd_output:
        return _serve(prefix, http_port, ws_port, partition,
                      lifecycle=lifecycle, example=example)
    if lifecycle:
        raise ValueError('camera output cannot be combined with lifecycle editing')
    refuse_camera_overrides()
    manifest = verify_prefix(prefix)
    if manifest.get('guide_generation') not in ('M70', 'R14'):
        raise ValueError('camera output requires a camera-enabled packaged worker')
    if rgbd_output and manifest.get('guide_generation') != 'R14':
        raise ValueError('RGBD output requires the R14 package')
    if rgbd_output and example is None:
        example = 'r14_rgbd.sdf'
    if example is not None:
        example_path(prefix, manifest, example)
    worker = prefix / manifest['binary_roles']['camera_worker']['path']
    runtime = Path(tempfile.mkdtemp(prefix='gz-preview-camera-', dir='/tmp'))
    identity = None
    retirement = {'confirmed': True}
    try:
        identity = runtime.lstat()
        env = camera_environment(prefix, partition, runtime)
        options = {'rgbd_output': True, 'xyzrgb_topic': xyzrgb_topic} if rgbd_output else {}
        return _serve(prefix, http_port, ws_port, partition, example=example,
                      worker=worker, child_environment=env, retirement=retirement, **options)
    finally:
        primary = sys.exception()
        cleanup_error = None
        try:
            if identity is None:
                raise ValueError('camera runtime ownership is unconfirmed; retained: ' + str(runtime))
            current = runtime.lstat()
            if (not stat.S_ISDIR(current.st_mode)
                    or (current.st_dev, current.st_ino, current.st_uid,
                        stat.S_IMODE(current.st_mode))
                    != (identity.st_dev, identity.st_ino, identity.st_uid, 0o700)):
                raise ValueError('camera runtime identity changed; retained: ' + str(runtime))
            if not retirement['confirmed']:
                raise RuntimeError('camera child retirement is unconfirmed; runtime retained: '
                                   + str(runtime))
            shutil.rmtree(runtime)
        except BaseException as error:
            cleanup_error = error
        if cleanup_error is not None:
            if primary is not None:
                primary.add_note(str(cleanup_error))
                print(str(cleanup_error), file=sys.stderr)
            else:
                raise cleanup_error


def check_port(port):
    """Fail on an occupied local listener without touching its owner."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        listener.bind(('127.0.0.1', port))


def stop_child(child):
    if child.poll() is not None:
        return
    # This process group was created exclusively for our simulator child.
    try:
        os.killpg(child.pid, signal.SIGINT)
    except ProcessLookupError:
        pass  # The child may have exited between poll and signal; still reap it.
    try:
        child.wait(timeout=10)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(child.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        child.wait(timeout=5)


class ViewerHTTPRequestHandler(http.server.SimpleHTTPRequestHandler):
    """Keep each launch's relative module URLs inside its fresh asset path."""

    def __init__(self, *args, asset_prefix, **kwargs):
        self.asset_prefix = asset_prefix
        self.asset_relative_path = None
        super().__init__(*args, **kwargs)

    def send_head(self):
        self.asset_relative_path = None
        requested = urlsplit(self.path)
        if requested.scheme or requested.netloc:
            self.send_error(404, 'Unknown viewer asset path')
            return None
        path = requested.path
        try:
            decoded = unquote(path, errors='strict')
        except UnicodeError:
            self.send_error(404, 'Unknown viewer asset path')
            return None
        if ('\\' in decoded or any(ord(character) < 32 for character in decoded)
                or any(part in {'.', '..'} for part in decoded.split('/'))):
            self.send_error(404, 'Invalid viewer asset path')
            return None
        namespace_path = '/' + decoded.lstrip('/')
        if namespace_path == '/__gz_preview__' or namespace_path.startswith('/__gz_preview__/'):
            if (path != decoded or decoded != namespace_path
                    or not path.startswith(self.asset_prefix)):
                self.send_error(404, 'Unknown viewer asset path')
                return None
            relative = path[len(self.asset_prefix):]
            if relative and '' in relative.split('/'):
                self.send_error(404, 'Invalid viewer asset path')
                return None
            self.asset_relative_path = '/' + relative
        # A previous launch's validators must never turn this launch's body
        # into a 304. The directory token also isolates browser module caches.
        for name in ('If-Modified-Since', 'If-None-Match'):
            if name in self.headers:
                del self.headers[name]
        return super().send_head()

    def translate_path(self, path):
        return super().translate_path(self.asset_relative_path
                                      if self.asset_relative_path is not None else path)

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()


def valid_cloud_topic(topic):
    # The server performs canonical topic/key admission too, before camera IO.
    return (isinstance(topic, str) and topic.startswith('/') and len(topic) <= 4096
            and not any(c.isspace() or ord(c) < 32 or c in '*?#$\\' for c in topic)
            and all(part and part not in ('.', '..') for part in topic[1:].split('/')))


def _serve(prefix, http_port, ws_port, partition, *, lifecycle=False, example=None,
           worker=None, child_environment=None, retirement=None, zenoh_port=7449, cpu_profile=False,
           rgbd_output=False, xyzrgb_topic=None):
    if cpu_profile:
        cpu_ports(http_port, ws_port, zenoh_port)
    world = prefix / ('share/gz-sim/m8_diff_drive.sdf' if cpu_profile else 'share/robot.sdf')
    if example is not None:
        world = example_path(prefix, verify_prefix(prefix), example)
    if len({http_port, ws_port, zenoh_port}) != 3:
        raise ValueError('HTTP, WebSocket and Zenoh ports must be distinct')
    check_port(ws_port)
    check_port(zenoh_port)
    asset_prefix = '/__gz_preview__/' + secrets.token_hex(16) + '/'
    handler = functools.partial(ViewerHTTPRequestHandler, directory=str(prefix / 'web'),
                                asset_prefix=asset_prefix)
    server = http.server.ThreadingHTTPServer(('127.0.0.1', http_port), handler)
    child = None
    thread = None
    thread_started = False
    stopping = threading.Event()
    previous = {}

    def interrupt(_signum, _frame):
        stopping.set()

    try:
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            previous[signum] = signal.signal(signum, interrupt)
        command = [str(prefix / 'bin/gz-sim-rs'), str(world),
                   '--server', '--web-viewer', str(ws_port)]
        if cpu_profile:
            command.extend(['--web-http-port', str(http_port)])
        if lifecycle:
            command.append('--web-lifecycle')
        if worker is not None:
            command.extend(['--camera-worker', str(worker)])
        if rgbd_output:
            command.append('--camera-rgbd-pair')
        if xyzrgb_topic is not None:
            command.extend(['--camera-xyzrgb-topic', xyzrgb_topic])
        # Even a constructor exception can leave spawn outcome uncertain.
        if retirement is not None:
            retirement['confirmed'] = False
        child = subprocess.Popen(command, cwd=prefix,
                                 env=(environment(prefix, partition) if child_environment is None
                                      else child_environment),
                                 start_new_session=True)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        thread_started = True
        url = (f'http://127.0.0.1:{http_port}{asset_prefix}'
               f'?backend=primitive&ui=full&url=ws://127.0.0.1:{ws_port}/')
        if lifecycle:
            url += '&lifecycle=1'
        print('Open ' + url, flush=True)
        print('The robot starts paused. Use Play before sending a finite drive command.', flush=True)
        while child.poll() is None and not stopping.wait(0.1):
            pass
    finally:
        primary = sys.exception()
        errors = []
        if child is not None:
            try:
                stop_child(child)
                if retirement is not None:
                    if child.poll() is None:
                        raise RuntimeError('owned camera child has not retired')
                    retirement['confirmed'] = True
            except BaseException as error:
                errors.append(error)
        if thread_started:
            for cleanup in (server.shutdown, lambda: thread.join(timeout=5)):
                try:
                    cleanup()
                except BaseException as error:
                    errors.append(error)
        try:
            server.server_close()
        except BaseException as error:
            errors.append(error)
        for signum, original in previous.items():
            try:
                signal.signal(signum, original)
            except BaseException as error:
                errors.append(error)
        if errors:
            for error in errors:
                print('Preview cleanup failed: ' + repr(error), file=sys.stderr)
            if primary is None:
                primary = errors.pop(0)
                for error in errors:
                    primary.add_note('additional cleanup failure: ' + repr(error))
                raise primary
            for error in errors:
                primary.add_note('cleanup failure: ' + repr(error))

    # The stop request says why we retired the child, not whether it succeeded.
    # Read the reaped outcome after cleanup, including any watchdog escalation.
    if child is None or type(child.returncode) is not int:
        raise RuntimeError('owned simulator exit outcome is unconfirmed')
    return child.returncode if child.returncode >= 0 else 128 - child.returncode


def main(argv=None, prefix=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--partition', default='gz-preview')
    parser.add_argument('--zenoh-port', type=int, default=7449)
    commands = parser.add_subparsers(dest='command', required=True)
    run = commands.add_parser('run', help='start the paused robot and local browser server')
    run.add_argument('--http-port', type=int, default=8081)
    run.add_argument('--ws-port', type=int, default=9014)
    run.add_argument('--camera-output', action='store_true',
                     help='use the manifest-verified M70 camera worker and system lavapipe')
    run.add_argument('--rgbd-output', action='store_true',
                     help='run the R14 synchronized RGBD scene with the packaged worker')
    run.add_argument('--xyzrgb-topic', metavar='TOPIC',
                     help='publish organized XYZ+RGB on a concrete topic; requires --rgbd-output')
    run.add_argument('--lifecycle', action='store_true',
                     help='enable existing local lifecycle controls and publication credit')
    run.add_argument('--example', metavar='BASENAME',
                     help='select a manifest-listed copied share/examples/*.sdf basename')
    drive = commands.add_parser('drive', help='send a finite canonical drive command, then brake')
    drive.add_argument('--topic', metavar='KEY',
                       help='explicit concrete command topic; default is the M8 robot topic')
    drive.add_argument('linear_m_per_s')
    drive.add_argument('yaw_rad_per_s')
    drive.add_argument('duration_seconds')
    commands.add_parser('verify', help='verify installed files without launching the simulator')
    args = parser.parse_args(argv)
    root = Path(prefix) if prefix is not None else Path(__file__).resolve().parent.parent
    try:
        manifest = verify_prefix(root)
        if not args.partition or any(character.isspace() for character in args.partition):
            raise ValueError('a nonempty partition without whitespace is required')
        cpu_profile = manifest.get('profile') == CPU_VIEWER_PROFILE
        if not 1024 <= args.zenoh_port <= 65535 or (not cpu_profile and args.zenoh_port != 7449):
            raise ValueError('custom Zenoh ports require the CPU viewer profile and 1024..65535')
        if args.command == 'verify':
            print('Installed preview files verified.')
            return 0
        if args.command == 'drive':
            # Replace the wrapper so a signal cannot orphan a still-driving helper.
            helper = str(root / (manifest['binary_roles']['drive_command']['path']
                                 if cpu_profile else 'bin/gz-drive-command'))
            command = [helper, f'tcp/127.0.0.1:{args.zenoh_port}', args.linear_m_per_s,
                       args.yaw_rad_per_s, args.duration_seconds]
            if args.topic is not None:
                command.extend(['--topic', args.topic])
            return os.execve(helper, command, cpu_environment(args.partition) if cpu_profile
                             else environment(root, args.partition))
        if cpu_profile:
            cpu_ports(args.http_port, args.ws_port, args.zenoh_port)
        elif args.http_port not in (8080, 8081, 8082):
            parser.error('argument --http-port: invalid choice: ' + str(args.http_port)
                         + ' (choose from 8080, 8081, 8082)')
        if not 1024 <= args.ws_port <= 65535:
            raise ValueError('WebSocket port must be in 1024..=65535')
        if args.xyzrgb_topic is not None and (not args.rgbd_output or not valid_cloud_topic(args.xyzrgb_topic)):
            raise ValueError('xyzrgb topic requires RGBD output and a concrete absolute topic')
        if args.camera_output and args.rgbd_output:
            raise ValueError('choose camera output or synchronized RGBD output')
        if (args.camera_output or args.rgbd_output) and args.lifecycle:
            raise ValueError('camera output cannot be combined with lifecycle editing')
        options = {}
        if args.camera_output:
            if manifest.get('guide_generation') not in ('M70', 'R14'):
                raise ValueError('camera output requires a camera-enabled packaged worker')
            options['camera_output'] = True
        if args.rgbd_output:
            if manifest.get('guide_generation') != 'R14':
                raise ValueError('RGBD output requires the R14 package')
            options['rgbd_output'] = True
            if args.xyzrgb_topic is not None:
                options['xyzrgb_topic'] = args.xyzrgb_topic
        if args.lifecycle:
            options['lifecycle'] = True
        if args.example is not None:
            example_path(root, manifest, args.example)
            options['example'] = args.example
        if cpu_profile:
            return serve_cpu(root, args.http_port, args.ws_port, args.partition, args.zenoh_port, **options)
        return serve(root, args.http_port, args.ws_port, args.partition, **options)
    except (OSError, ValueError, KeyError, TypeError) as error:
        print('Preview failed: ' + str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
