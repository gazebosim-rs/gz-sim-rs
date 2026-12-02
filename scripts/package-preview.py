#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Assemble a source-bound Linux preview; M44 defaults and explicit M60/M65/M70/M77 guides."""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import stat
import struct
import tarfile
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
M77_CAMERA_EXAMPLES = (
    'm71_mixed_cameras.sdf', 'm72_camera_intrinsics.sdf',
    'm73_camera_projection.sdf', 'm74_camera_skew.sdf',
    'm75_camera_visibility.sdf', 'm76_camera_projection_offsets.sdf',
)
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
M70_ROLE_SOURCES = {
    'simulator': ('bin', 'crates/gz-sim-cli/src/main.rs'),
    'drive_command': ('example', 'crates/gz-sim-server/examples/drive_command.rs'),
    'joint_command': ('example', 'crates/gz-sim-server/examples/joint_command.rs'),
    'camera_worker': ('bin', 'crates/gz-render-worker/src/main.rs'),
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


def archive_prefix(prefix, destination):
    # No absolute names, links, host identity or development timestamps in the archive.
    with destination.open('xb') as output:
        with gzip.GzipFile(fileobj=output, mode='wb', filename='', mtime=0) as compressed:
            with tarfile.open(fileobj=compressed, mode='w|', format=tarfile.PAX_FORMAT) as archive:
                for path in sorted(prefix.rglob('*')):
                    if path.is_symlink() or not (path.is_dir() or path.is_file()):
                        raise ValueError('only ordinary package files can be archived')
                    member = archive.gettarinfo(str(path), arcname=prefix.name + '/' + path.relative_to(prefix).as_posix())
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



PYTHON_TARGET = 'ubuntu-24.04-x86_64-cpython3.12-gil-abi3-py312'
PYTHON_MODULE = 'python/gz/sim/_gz_sim_rs.abi3.so'
PYTHON_NAMESPACE = 'python/gz/sim/__init__.py'
PYTHON_SYSTEM_LIBRARIES = frozenset(('libc.so.6', 'libm.so.6', 'libgcc_s.so.1',
    'libpthread.so.0', 'libdl.so.2', 'librt.so.1', 'ld-linux-x86-64.so.2',
    'libssl.so.3', 'libcrypto.so.3'))


def python_file(record, maximum, *, system=False):
    """Pin an ordinary canonical input; no symlink is copied into the package."""
    if not isinstance(record, dict) or set(record) != {'path', 'sha256', 'bytes', 'mode'}:
        raise ValueError('complete Python input file card is required')
    path = bound_file(record['path'], record['sha256'], maximum)
    info = path.stat()
    if (path.resolve() != path or type(record['bytes']) is not int
            or info.st_size != record['bytes'] or type(record['mode']) is not int
            or stat.S_IMODE(info.st_mode) != record['mode'] or info.st_mode & 0o7000
            or (system and not path.is_relative_to('/usr'))):
        raise ValueError('Python input path/size/mode differs from its card')
    return path


def python_elf(path, expected=None):
    """Read only bounded ELF64 tables; never load or execute the object."""
    path = regular(path)
    descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        before = os.fstat(descriptor)
        if not stat.S_ISREG(before.st_mode) or before.st_size > MAX_FILE:
            raise ValueError('Python ELF input is not an ordinary bounded file')
        data = bytearray()
        while True:
            chunk = os.read(descriptor, min(65536, MAX_FILE + 1 - len(data)))
            if not chunk:
                break
            data.extend(chunk)
            if len(data) > MAX_FILE:
                raise ValueError('Python ELF grew beyond its byte bound')
        identity = lambda row: (row.st_dev, row.st_ino, row.st_mode, row.st_size,
                                row.st_mtime_ns, row.st_ctime_ns)
        if (len(data) != before.st_size or identity(before) != identity(os.fstat(descriptor))
                or identity(before) != identity(path.lstat())
                or expected is not None and hashlib.sha256(data).hexdigest() != expected):
            raise ValueError('Python ELF bytes or file identity changed')
    finally:
        os.close(descriptor)
    def span(offset, size):
        if offset < 0 or size < 0 or offset > len(data) or size > len(data) - offset:
            raise ValueError('Python ELF table escapes the object')
        return data[offset:offset + size]
    if (len(data) < 64 or data[:7] != b'\x7fELF\x02\x01\x01'
            or data[7] not in (0, 3) or data[8] != 0):
        raise ValueError('Python object must be ELF64 little-endian')
    header = struct.unpack('<16sHHIQQQIHHHHHH', span(0, 64))
    _, kind, machine, version, _, phoff, shoff, flags, ehsize, phsize, phnum, shsize, shnum, _ = header
    if (kind != 3 or machine != 62 or version != 1 or flags != 0 or ehsize != 64
            or phsize != 56 or not 1 <= phnum <= 128
            or shsize != 64 or not 1 <= shnum <= 4096):
        raise ValueError('Python object requires bounded x86_64 ET_DYN tables')
    programs = [struct.unpack('<IIQQQQQQ', span(phoff + i * phsize, phsize)) for i in range(phnum)]
    sections = [struct.unpack('<IIQQQQIIQQ', span(shoff + i * shsize, shsize)) for i in range(shnum)]
    def strings(section):
        link = section[6]
        if link >= shnum or sections[link][1] != 3 or sections[link][5] > 16 * 1024**2:
            raise ValueError('Python ELF string table is invalid or unbounded')
        return span(sections[link][4], sections[link][5])
    def name(table, offset):
        if offset < 0 or offset >= len(table):
            raise ValueError('Python ELF name offset is invalid')
        end = table.find(b'\0', offset, min(len(table), offset + 4096))
        if end < 0:
            raise ValueError('Python ELF name is unterminated or exceeds its bound')
        try:
            return table[offset:end].decode('ascii')
        except UnicodeDecodeError as error:
            raise ValueError('Python ELF dynamic names must be ASCII') from error
    dynamic = [section for section in sections if section[1] == 6]
    symbols = [section for section in sections if section[1] == 11]
    if len(dynamic) != 1 or len(symbols) != 1:
        raise ValueError('one dynamic and dynamic-symbol table is required')
    section = dynamic[0]
    if section[9] != 16 or section[5] % 16 or not 1 <= section[5] // 16 <= 4096:
        raise ValueError('Python ELF dynamic table exceeds its bound')
    table = strings(section)
    needed, search, sonames, terminated = [], [], [], False
    for i in range(section[5] // 16):
        tag, value = struct.unpack('<qQ', span(section[4] + i * 16, 16))
        if tag == 0:
            terminated = True
            break
        if tag == 1:
            needed.append(name(table, value))
        elif tag in (15, 29):
            search.append(name(table, value))
        elif tag == 14:
            sonames.append(name(table, value))
    if not terminated or len(needed) > 16 or len(set(needed)) != len(needed) or len(sonames) > 1:
        raise ValueError('Python ELF needed entries are invalid or exceed their bound')
    section = symbols[0]
    if section[9] != 24 or section[5] % 24 or not 1 <= section[5] // 24 <= 100000:
        raise ValueError('Python ELF symbol table exceeds its bound')
    table = strings(section)
    defined, undefined, initializer = set(), set(), []
    for i in range(section[5] // 24):
        offset, info, other, index, value, _ = struct.unpack('<IBBHQQ', span(section[4] + i * 24, 24))
        symbol = name(table, offset)
        if not symbol:
            continue
        if index == 0:
            undefined.add(symbol)
        else:
            if info >> 4 in (1, 2) and other & 3 in (0, 3):
                defined.add(symbol)
            if symbol == 'PyInit__gz_sim_rs':
                if (index >= shnum or sections[index][1] != 1 or not sections[index][2] & 4
                        or not sections[index][3] <= value < sections[index][3] + sections[index][5]):
                    raise ValueError('Python initializer is not in its executable section')
                initializer.append((info, other, value))
    return dict(needed=needed, search=search, soname=sonames[0] if sonames else None, interpreter=any(row[0] == 3 for row in programs),
                defined=defined, undefined=undefined, initializer=initializer)


def python_input(record, commit):
    """Optional cdylib input, separate from the unchanged executable roles."""
    try:
        return _python_input(record, commit)
    except (KeyError, TypeError, IndexError, struct.error) as error:
        raise ValueError('malformed bounded Python input metadata') from error


def _python_input(record, commit):
    keys = {'schema_version', 'target', 'source_commit', 'module', 'namespace',
            'cargo_messages', 'cargo_messages_sha256', 'build_environment',
            'build_admission', 'needed_libraries'}
    if (not isinstance(record, dict) or set(record) != keys
            or type(record['schema_version']) is not int or record['schema_version'] != 1
            or record['target'] != PYTHON_TARGET or record['source_commit'] != commit
            or record['build_environment'] != {'PYO3_PYTHON': '/usr/bin/python3.12',
                                               'PYO3_BUILD_EXTENSION_MODULE': '1'}):
        raise ValueError('closed Python distribution input/target/environment is required')
    module = python_file(record['module'], MAX_FILE)
    namespace = python_file(record['namespace'], MAX_EXAMPLE)
    if namespace != ROOT / PYTHON_NAMESPACE:
        raise ValueError('Python namespace must be the exact packaged Source input')
    admission = json_file(python_file(record['build_admission'], 16 * 1024**2))
    if admission.get('state') != 'PYTHON_BINDING_BUILD_INPUT_CUSTODY_CLEAR':
        raise ValueError('actual Python build-input custody must be clear')
    pre, post = admission.get('pre'), admission.get('post')
    if (not isinstance(pre, dict) or not isinstance(post, dict)
            or any(pre.get(key) != post.get(key) for key in ('metadata', 'files', 'ownership_sha256',
                'package_files', 'package_files_sha256', 'header_membership'))):
        raise ValueError('Python build-input pre/post closure differs')
    inventory = pre.get('package_files')
    headers = pre.get('header_membership')
    if (not isinstance(inventory, list) or not inventory or len(inventory) > 32768
            or inventory != sorted(set(inventory))
            or any(not isinstance(name, str) or not Path(name).is_absolute()
                   or '..' in Path(name).parts or str(Path(name)) != name for name in inventory)
            or not re.fullmatch('[0-9a-f]{64}', pre.get('package_files_sha256', ''))
            or not isinstance(headers, list) or not headers or headers != sorted(set(headers))
            or headers != sorted(row['path'] for row in pre['files'] if Path(row['path']).suffix == '.h')
            or any(row['path'] != '/etc/os-release'
                   and (row['path'] not in inventory or row['resolved'] not in inventory)
                   for row in pre['files'])):
        raise ValueError('actual selected Python package/header membership is required')
    metadata = pre['metadata']
    variables = metadata['variables']
    if (metadata['implementation'] != 'cpython' or metadata['version'][:2] != [3, 12]
            or metadata['machine'] != 'x86_64' or metadata['platform'] != 'linux'
            or metadata['executable'] != '/usr/bin/python3.12'
            or metadata['prefix'] != '/usr' or metadata['base_prefix'] != '/usr'
            or variables['Py_GIL_DISABLED'] not in (None, 0) or variables['Py_ENABLE_SHARED'] != 1
            or variables['SOABI'] != 'cpython-312-x86_64-linux-gnu'
            or variables['LDLIBRARY'] != 'libpython3.12.so'
            or variables['MULTIARCH'] != 'x86_64-linux-gnu'):
        raise ValueError('actual GIL-enabled system CPython3.12 build inputs are required')
    for phase in (pre, post):
        if (len(phase['commands']) != 4
                or any(type(row.get('actual_exit_code')) is not int
                       or row['actual_exit_code'] != 0 for row in phase['commands'])):
            raise ValueError('eight successful actual Python metadata commands are required')
    for relative in ('planning/python-bindings-lock.json', 'scripts/python_binding_build.py',
                     PYTHON_NAMESPACE, 'crates/gz-sim-python/Cargo.toml',
                     'crates/gz-sim-python/tests/fixtures/server_TEST.py',
                     'crates/gz-sim-python/tests/consumer/test_sdf_string.py'):
        if admission['inputs'].get(relative) != digest(regular(ROOT / relative, MAX_EXAMPLE)):
            raise ValueError('Python Source admission input changed')
    library_name = str(Path(variables['LIBDIR']) / variables['LDLIBRARY'])
    libraries = [row for row in pre['files'] if row['path'] == library_name]
    if len(libraries) != 1:
        raise ValueError('Python ABI library is missing from actual admitted inputs')
    library = libraries[0]
    python_library = python_file({'path': library['resolved'], 'sha256': library['sha256'],
        'bytes': library['bytes'], 'mode': stat.S_IMODE(library['resolved_identity'][2])}, 32 * 1024**2, system=True)
    elf = python_elf(module, record['module']['sha256'])
    if (elf['interpreter'] or elf['search'] or len(elf['initializer']) != 1
            or elf['initializer'][0][0] != 18 or elf['initializer'][0][1] != 0
            or elf['initializer'][0][2] == 0 or not elf['needed']
            or not set(elf['needed']) <= PYTHON_SYSTEM_LIBRARIES):
        raise ValueError('Python extension ELF interpreter/search/initializer/link policy differs')
    undefined_python = sorted(name for name in elf['undefined'] if name.startswith(('Py', '_Py')))
    if not undefined_python or not set(undefined_python) <= python_elf(python_library, library['sha256'])['defined']:
        raise ValueError('undefined Python symbols do not resolve in the admitted interpreter ABI')
    closure = record['needed_libraries']
    if not isinstance(closure, list) or not 1 <= len(closure) <= 16:
        raise ValueError('bounded actual Python system-link closure is required')
    by_name, total, transitive = {}, 0, set(elf['needed'])
    for row in closure:
        if (not isinstance(row, dict) or set(row) != {'soname', 'file', 'package', 'version'}
                or row['soname'] not in PYTHON_SYSTEM_LIBRARIES or row['soname'] in by_name
                or not isinstance(row['package'], str) or not row['package']
                or not isinstance(row['version'], str) or not row['version']):
            raise ValueError('Python system-link closure identity differs')
        path = python_file(row['file'], 32 * 1024**2, system=True)
        total += path.stat().st_size
        if total > 128 * 1024**2:
            raise ValueError('Python system-link closure exceeds byte bound')
        system_elf = python_elf(path, row['file']['sha256'])
        if (system_elf['search'] or system_elf['soname'] != row['soname']
                or not set(system_elf['needed']) <= PYTHON_SYSTEM_LIBRARIES):
            raise ValueError('Python system-link input escapes the closed distro set')
        transitive.update(system_elf['needed'])
        by_name[row['soname']] = row
    if not transitive <= by_name.keys() or 'ld-linux-x86-64.so.2' not in by_name:
        raise ValueError('Python direct/transitive loader closure is incomplete')
    transcript = bound_file(record['cargo_messages'], record['cargo_messages_sha256'], 64 * 1024**2)
    messages = []
    for line in transcript.read_text().splitlines():
        if len(messages) >= 200000:
            raise ValueError('Python Cargo event count exceeds bound')
        try:
            messages.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    finished = [event for event in messages if event.get('reason') == 'build-finished']
    artifacts = [event for event in messages if event.get('reason') == 'compiler-artifact']
    selected = [event for event in artifacts if str(module) in event.get('filenames', [])]
    if (len(finished) != 1 or finished[0].get('success') is not True or not messages
            or messages[-1] is not finished[0] or len(selected) != 1):
        raise ValueError('one terminal successful Python Cargo artifact build is required')
    event = selected[0]
    if (event.get('target', {}).get('name') != '_gz_sim_rs'
            or set(event['target'].get('kind', [])) != {'cdylib', 'rlib'}
            or set(event['target'].get('crate_types', [])) != {'cdylib', 'rlib'}
            or event['target'].get('src_path') != str(ROOT / 'crates/gz-sim-python/src/lib.rs')
            or event.get('executable') is not None or event.get('features') != []
            or event.get('profile', {}).get('test') is not False
            or event['profile'].get('opt_level') != '3'
            or not ('#gz-sim-python@' in event['package_id'] or '/gz-sim-python#' in event['package_id'])):
        raise ValueError('Python release cdylib target/source/features differ')
    pyo3 = [event for event in artifacts if '#pyo3@0.30.1' in event.get('package_id', '')]
    if (not pyo3 or any(not {'abi3-py312', 'macros'} <= set(event.get('features', []))
            or 'auto-initialize' in event.get('features', []) for event in pyo3)):
        raise ValueError('exact PyO3 ABI312/macros compiler feature witness is required')
    manifest = {'target': PYTHON_TARGET, 'source_commit': commit, 'module': PYTHON_MODULE,
        'namespace': PYTHON_NAMESPACE, 'module_sha256': record['module']['sha256'],
        'namespace_sha256': record['namespace']['sha256'], 'needed': sorted(elf['needed']),
        'undefined_python_symbols': undefined_python, 'libraries': [
            {'soname': name, 'sha256': row['file']['sha256'], 'package': row['package'], 'version': row['version']}
            for name, row in sorted(by_name.items())]}
    return module, namespace, {event['package_id'] for event in artifacts}, manifest

def assemble(spec, output, archive=None):
    output = output_path(output)
    archive = output_path(archive) if archive is not None else None
    if archive is not None and (archive == output or archive.is_relative_to(output)):
        raise ValueError('the archive must be outside the installed prefix')
    if spec.get('schema_version') != 1 or spec.get('target') != 'ubuntu-24.04-x86_64':
        raise ValueError('only the admitted Ubuntu 24.04 x86_64 package is supported')
    generation = spec.get('guide_generation', 'M44')
    if type(generation) is not str or generation not in ('M44', 'M60', 'M65', 'M70', 'M77'):
        raise ValueError('guide_generation must be M44, M60, M65, M70 or M77')
    guide_sources = {
        'M44': ('M44_INSTALL.md', 'M44_CAPABILITIES.md', 'M44_PREVIEW.md'),
        'M60': ('M60_INSTALL.md', 'M60_CAPABILITIES.md', 'M60_PREVIEW.md'),
        'M65': ('M65_INSTALL.md', 'M65_CAPABILITIES.md', 'M65_PREVIEW.md'),
        'M70': ('M70_INSTALL.md', 'M70_CAPABILITIES.md', 'M70_PREVIEW.md'),
        'M77': ('M77_INSTALL.md', 'M77_CAPABILITIES.md', 'M77_PREVIEW.md'),
    }[generation]
    selected_examples = NOISY_EXAMPLES + M65_FLEET_EXAMPLES if generation in ('M65', 'M70', 'M77') else NOISY_EXAMPLES
    if generation in ('M70', 'M77'):
        selected_examples += M70_CAMERA_EXAMPLES
    if generation == 'M77':
        selected_examples += M77_CAMERA_EXAMPLES
    repositories = spec['repositories']
    if set(repositories) != {'gz-sim-rs', 'gzweb-rs'} or not all(
            isinstance(value, str) and COMMIT.fullmatch(value) for value in repositories.values()):
        raise ValueError('exact simulator and viewer commit identities are required')
    if generation in ('M70', 'M77'):
        selected_roles = {}
        for role, definition in M70_BINARY_ROLES.items():
            if not isinstance(spec.get(role), dict):
                raise ValueError('M70 requires all four release artifact roles')
            kind, source = M70_ROLE_SOURCES[role]
            selected_roles[role] = binary_input(
                spec[role], definition['target'], definition['package'],
                expected_features=definition['features'], expected_kind=kind,
                expected_source=source)
        simulator, native_ids = selected_roles['simulator']
        sender, helper_ids = selected_roles['drive_command']
        joint_sender, joint_ids = selected_roles['joint_command']
        worker, worker_ids = selected_roles['camera_worker']
    else:
        simulator, native_ids = binary_input(spec['simulator'], 'gz-sim-rs', 'gz-sim-cli')
        sender, helper_ids = binary_input(spec['drive_command'], 'drive_command', 'gz-sim-server')
        if not isinstance(spec.get('joint_command'), dict):
            raise ValueError('a joint-command release artifact record is required')
        joint_sender, joint_ids = binary_input(spec['joint_command'], 'joint_command', 'gz-sim-server')
    if 'python_binding' in spec and generation != 'M77':
        raise ValueError('optional Python payload is limited to the current M77 package')
    python = python_input(spec['python_binding'], repositories['gz-sim-rs']) if 'python_binding' in spec else None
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
    if not isinstance(metadata, list) or not 1 <= len(metadata) <= (5 if python else 4):
        raise ValueError('bounded native/helper and viewer Cargo metadata inputs are required')
    documents = []
    admitted_ids = set()
    configurations = set()
    worker_admitted_ids = set()
    python_admitted_ids = set()
    python_package_names = {}
    native_package_names = {}
    required_configurations = {'native', 'viewer-webgpu', 'viewer-webgl2'}
    if generation in ('M70', 'M77'):
        required_configurations.add('worker')
    if python:
        required_configurations.add('python')
    for record in metadata:
        document = json_file(bound_file(record['path'], record['sha256'], 64 * 1024 * 1024))
        configuration = record.get('configuration')
        if configuration not in required_configurations or configuration in configurations:
            raise ValueError('unique native and both viewer metadata configurations are required')
        configurations.add(configuration)
        if (record.get('repository') == 'gz-sim-rs') != (configuration in {'native', 'worker', 'python'}):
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
        elif configuration == 'python':
            python_admitted_ids.update(selected)
            python_package_names.update({identity: by_id[identity]['name'] for identity in selected})
        documents.append({'label': configuration, 'workspace_root': document['workspace_root'],
                          'packages': [by_id[identity] for identity in selected]})
    if configurations != required_configurations:
        raise ValueError('native and both accepted viewer feature graphs are required')
    if not (native_ids | helper_ids | joint_ids) <= admitted_ids:
        raise ValueError('notices omit native compiler artifact packages')
    if generation in ('M70', 'M77'):
        if not worker_ids <= worker_admitted_ids:
            raise ValueError('notices omit worker compiler artifact packages')
        gpu_packages = {'gz-render-worker', 'gz-renderer', 'bevy', 'bevy_internal',
                        'bevy_render', 'bevy_core_pipeline', 'bevy_pbr',
                        'wgpu', 'wgpu-core', 'wgpu-hal'}
        if any(native_package_names[identity] in gpu_packages
               for identity in native_ids | helper_ids | joint_ids):
            raise ValueError('M70 native roles must remain GPU-free')
    if python:
        if not python[2] <= python_admitted_ids:
            raise ValueError('notices omit Python compiler artifact packages')
        if any(python_package_names[identity] in gpu_packages for identity in python[2]):
            raise ValueError('Python module must remain GPU-free')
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
        if generation in ('M70', 'M77'):
            copy_file(worker, prefix / 'bin/gz-render-worker', 0o755, spec['camera_worker']['sha256'])
        copy_file(regular(ROOT / 'scripts/preview_runtime.py'), prefix / 'bin/gz-preview', 0o755)
        copy_file(regular(ROOT / 'examples/m19_robot.sdf'), prefix / 'share/robot.sdf')
        copy_file(mesh, prefix / 'share/meshes/m16-asymmetric.obj', expected=mesh_sha)
        # M33's unchanged relative URI resolves from share/examples, while the
        # default robot retains its original share/meshes location.
        copy_file(mesh, prefix / 'share/examples/meshes/m16-asymmetric.obj', expected=mesh_sha)
        for name, source in examples.items():
            copy_file(source, prefix / 'share/examples' / name)
        if python:
            copy_file(python[0], prefix / PYTHON_MODULE, 0o644, python[3]['module_sha256'])
            copy_file(python[1], prefix / PYTHON_NAMESPACE, 0o644, python[3]['namespace_sha256'])
        config = prefix / 'share/zenoh.json5'
        config.write_text(json.dumps({'listen': {'endpoints': ['tcp/127.0.0.1:7449']},
                                      'scouting': {'multicast': {'enabled': False}}}, indent=2) + '\n')
        for name, path in viewer.items():
            copy_file(path, prefix / 'web' / name, expected=spec['viewer_files'][name])
        for source_name, installed_name in zip(guide_sources, ('INSTALL.md', 'CAPABILITIES.md', 'PREVIEW.md')):
            maximum = MAX_EXAMPLE if generation in ('M60', 'M65', 'M70', 'M77') else MAX_FILE
            source = regular(ROOT / 'docs' / source_name, maximum)
            if generation in ('M60', 'M65', 'M70', 'M77') and source.resolve() != ROOT.resolve() / 'docs' / source_name:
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
                    'profile': (M70_PROFILE if generation in ('M70', 'M77')
                                else 'release; no-default-features; no rgb-camera'),
                    'viewer_gzip_bytes': budgets, 'files': files}
        if generation in ('M70', 'M77'):
            manifest['binary_roles'] = {
                role: {key: (list(value) if isinstance(value, list) else value)
                       for key, value in definition.items()}
                for role, definition in M70_BINARY_ROLES.items()}
        if python:
            manifest['python_binding'] = python[3]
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
