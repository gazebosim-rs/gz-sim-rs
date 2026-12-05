# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Synthetic ELF/input admission; this never builds or imports the extension."""
import copy
import json
from pathlib import Path
import shutil
import stat
import struct
import tarfile
import unittest
from unittest.mock import patch

import test_preview_package as maintained

package = maintained.package
runtime = maintained.runtime
sha = maintained.sha
SOURCE = Path(__file__).resolve().parents[1]


def elf_bytes(*, needed=('libc.so.6',), defined=('PyInit__gz_sim_rs',),
              undefined=('PyLong_FromLong',), soname=None, search=None, interpreter=False):
    """Bounded table fixture, not a loadable or qualified compiled library."""
    table = bytearray(b'\0')
    offsets = {}
    for value in [*needed, *defined, *undefined, *([soname] if soname else []),
                  *([search] if search is not None else [])]:
        if value not in offsets:
            offsets[value] = len(table)
            table.extend(value.encode('ascii') + b'\0')
    symbols = [(0, 0, 0, 0, 0, 0)]
    symbols += [(offsets[name], 18, 0, 4, 3584, 1) for name in defined]
    symbols += [(offsets[name], 16, 0, 0, 0, 0) for name in undefined]
    dynamic = [(1, offsets[name]) for name in needed]
    if soname:
        dynamic.append((14, offsets[soname]))
    if search is not None:
        dynamic.append((29, offsets[search]))
    dynamic.append((0, 0))
    data = bytearray(4096)
    ident = b'\x7fELF\x02\x01\x01' + b'\0' * 9
    struct.pack_into('<16sHHIQQQIHHHHHH', data, 0,
                     ident, 3, 62, 1, 0, 64, 128, 0, 64, 56, 1, 64, 5, 0)
    struct.pack_into('<IIQQQQQQ', data, 64, 3 if interpreter else 1, 5, 0, 0, 0, 4096, 4096, 4096)
    struct.pack_into('<IIQQQQIIQQ', data, 192, 0, 3, 0, 0, 1024, len(table), 0, 0, 1, 0)
    struct.pack_into('<IIQQQQIIQQ', data, 256, 0, 11, 0, 0, 2048, 24 * len(symbols), 1, 1, 8, 24)
    struct.pack_into('<IIQQQQIIQQ', data, 320, 0, 6, 0, 0, 3072, 16 * len(dynamic), 1, 0, 8, 16)
    struct.pack_into('<IIQQQQIIQQ', data, 384, 0, 1, 6, 3584, 3584, 16, 0, 0, 16, 0)
    data[1024:1024 + len(table)] = table
    for i, row in enumerate(symbols):
        struct.pack_into('<IBBHQQ', data, 2048 + 24 * i, *row)
    for i, row in enumerate(dynamic):
        struct.pack_into('<qQ', data, 3072 + 16 * i, *row)
    return bytes(data)


def file_card(path):
    return dict(path=str(path), sha256=sha(path), bytes=path.stat().st_size,
                mode=stat.S_IMODE(path.stat().st_mode))


class PreviewPythonPackage(unittest.TestCase):
    def setUp(self):
        # Reuse the existing M70 fixture without inheriting/reexecuting its IDs.
        self.base = maintained.M70PreviewPackage(
            'test_m70_generation_preserves_legacy_registry_and_selects_exact_41_camera_files')
        self.base.setUp()
        self.addCleanup(self.base.doCleanups)
        self.directory, self.source = self.base.directory, self.base.source
        for relative in ('planning/python-bindings-lock.json', 'scripts/python_binding_build.py',
                         package.PYTHON_NAMESPACE, 'crates/gz-sim-python/Cargo.toml',
                         'crates/gz-sim-python/tests/fixtures/server_TEST.py',
                         'crates/gz-sim-python/tests/consumer/test_sdf_string.py'):
            destination = self.source / relative
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(SOURCE / relative, destination)
        self.module = self.directory / 'lib_gz_sim_rs.so'
        self.module.write_bytes(elf_bytes())
        self.module.chmod(0o644)
        self.python_library = self.directory / 'libpython3.12.so.1.0'
        self.python_library.write_bytes(elf_bytes(defined=('PyLong_FromLong',), undefined=(),
            soname='libpython3.12.so.1.0'))
        self.systems = []
        for name, deps in [('libc.so.6', ('ld-linux-x86-64.so.2',)), ('ld-linux-x86-64.so.2', ())]:
            path = self.directory / name
            path.write_bytes(elf_bytes(needed=deps, defined=('malloc',), undefined=(), soname=name))
            path.chmod(0o644)
            self.systems.append(dict(soname=name, file=file_card(path), package='fixture-libc6', version='fixture'))
        self.admission_path = self.directory / 'python-admission.json'
        metadata = dict(implementation='cpython', version=[3, 12, 3], machine='x86_64', platform='linux',
            executable='/usr/bin/python3.12', prefix='/usr', base_prefix='/usr', variables={
                'Py_GIL_DISABLED': 0, 'Py_ENABLE_SHARED': 1, 'SOABI': 'cpython-312-x86_64-linux-gnu',
                'LDLIBRARY': 'libpython3.12.so', 'MULTIARCH': 'x86_64-linux-gnu', 'LIBDIR': str(self.directory)})
        row = dict(path=str(self.directory / 'libpython3.12.so'), resolved=str(self.python_library),
                   bytes=self.python_library.stat().st_size, sha256=sha(self.python_library),
                   resolved_identity=[0, 0, self.python_library.stat().st_mode, 0, 0, 0])
        header = self.directory / 'Python.h'
        header.write_text('Synthetic header input; never compiled')
        header_row = dict(path=str(header), resolved=str(header), bytes=header.stat().st_size,
                          sha256=sha(header), resolved_identity=[0, 0, header.stat().st_mode, 0, 0, 0])
        phase = dict(metadata=metadata, files=[row, header_row], ownership_sha256='fixture',
                     package_files=sorted({row['path'], row['resolved'], str(header)}),
                     package_files_sha256='a' * 64, header_membership=[str(header)],
                     commands=[dict(actual_exit_code=0) for _ in range(4)])
        self.admission = dict(state='PYTHON_BINDING_BUILD_INPUT_CUSTODY_CLEAR',
            inputs={name: sha(self.source / name) for name in (
                'planning/python-bindings-lock.json', 'scripts/python_binding_build.py',
                package.PYTHON_NAMESPACE, 'crates/gz-sim-python/Cargo.toml',
                'crates/gz-sim-python/tests/fixtures/server_TEST.py',
                'crates/gz-sim-python/tests/consumer/test_sdf_string.py')},
            pre=copy.deepcopy(phase), post=copy.deepcopy(phase))
        identity = 'path+file://' + str(self.source / 'crates/gz-sim-python') + '#0.1.0'
        pyo3_id = 'registry+https://github.com/rust-lang/crates.io-index#pyo3@0.30.1'
        self.events = [dict(reason='compiler-artifact', executable=None, package_id=identity,
            target=dict(name='_gz_sim_rs', kind=['cdylib', 'rlib'], crate_types=['cdylib', 'rlib'],
                        src_path=str(self.source / 'crates/gz-sim-python/src/lib.rs')),
            filenames=[str(self.module)], features=[], profile=dict(test=False, opt_level='3')),
            dict(reason='compiler-artifact', package_id=pyo3_id, filenames=[],
                 features=['abi3', 'abi3-py312', 'macros']), dict(reason='build-finished', success=True)]
        self.transcript = self.directory / 'python-cargo.jsonl'
        self.record = dict(schema_version=1, target=package.PYTHON_TARGET,
            source_commit=self.base.spec['repositories']['gz-sim-rs'], module=file_card(self.module),
            namespace=file_card(self.source / package.PYTHON_NAMESPACE), cargo_messages=str(self.transcript),
            cargo_messages_sha256='', build_environment={'PYO3_PYTHON': '/usr/bin/python3.12',
                'PYO3_BUILD_EXTENSION_MODULE': '1'}, build_admission={}, needed_libraries=self.systems)
        # All other production input checks stay real. Only /usr location is
        # redirected for these explicit non-runtime synthetic distro fixtures.
        self.original_file = package.python_file
        def fixture_file(record, maximum, *, system=False):
            if system:
                self.assertTrue(Path(record['path']).is_relative_to(self.directory))
            return self.original_file(record, maximum, system=False)
        system_patch = patch.object(package, 'python_file', fixture_file)
        system_patch.start()
        self.addCleanup(system_patch.stop)
        pyo3_root = self.directory / 'pyo3-source'
        pyo3_root.mkdir()
        (pyo3_root / 'Cargo.toml').write_text('fixture')
        (pyo3_root / 'LICENSE-MIT').write_text('fixture MIT author notice')
        metadata_path = self.directory / 'python-metadata.json'
        metadata_path.write_text(json.dumps(dict(workspace_root=str(self.source), packages=[
            dict(id=identity, name='gz-sim-python', version='0.1.0', source=None, license='Apache-2.0',
                 manifest_path=str(self.source / 'crates/gz-sim-python/Cargo.toml')),
            dict(id=pyo3_id, name='pyo3', version='0.30.1', source='registry+fixture', license='MIT',
                 manifest_path=str(pyo3_root / 'Cargo.toml'))])))
        self.python_metadata = dict(path=str(metadata_path), sha256=sha(metadata_path),
            repository='gz-sim-rs', commit=self.record['source_commit'], configuration='python',
            selected_package_ids=[identity, pyo3_id])
        self.refresh()

    def refresh(self):
        self.admission_path.write_text(json.dumps(self.admission))
        self.record['build_admission'] = file_card(self.admission_path)
        self.transcript.write_text(''.join(json.dumps(event) + '\n' for event in self.events))
        self.record['cargo_messages_sha256'] = sha(self.transcript)
        self.record['module'] = file_card(self.module)

    def enable(self):
        self.base.spec['python_binding'] = self.record
        self.base.spec['cargo_metadata'].append(self.python_metadata)

    def test_optional_python_copies_exact_two_files_notices_archive_and_relocation(self):
        self.enable()
        archive = self.directory / 'python-package.tar.gz'
        manifest = package.assemble(self.base.spec, self.base.output, archive)
        self.assertEqual(manifest['binary_roles'], package.M70_BINARY_ROLES)
        self.assertEqual(manifest['python_binding']['module'], package.PYTHON_MODULE)
        self.assertEqual({name for name in manifest['files'] if name.startswith('python/')},
                         {package.PYTHON_MODULE, package.PYTHON_NAMESPACE})
        for name, original in [(package.PYTHON_MODULE, self.module),
                               (package.PYTHON_NAMESPACE, self.source / package.PYTHON_NAMESPACE)]:
            self.assertEqual((self.base.output / name).read_bytes(), original.read_bytes())
            self.assertEqual(manifest['files'][name]['mode'], 0o644)
            with tarfile.open(archive, 'r:gz') as packed:
                member = packed.getmember(self.base.output.name + '/' + name)
                self.assertTrue(member.isfile())
                self.assertEqual(member.mode, 0o644)
                self.assertEqual(packed.extractfile(member).read(), original.read_bytes())
        notices = json.loads((self.base.output / 'notices.json').read_text())
        self.assertTrue({'gz-sim-python', 'pyo3'} <= {row['name'] for row in notices['packages']})
        moved = self.directory / 'relocated-python'
        shutil.move(self.base.output, moved)
        self.assertEqual(runtime.verify_prefix(moved), manifest)
        (moved / package.PYTHON_MODULE).write_bytes(b'tampered')
        with self.assertRaises(ValueError):
            runtime.verify_prefix(moved)

    def test_absent_optional_input_preserves_four_roles_and_no_python_namespace(self):
        manifest = package.assemble(self.base.spec, self.base.output)
        self.assertNotIn('python_binding', manifest)
        self.assertEqual(manifest['binary_roles'], package.M70_BINARY_ROLES)
        self.assertFalse(any(name.startswith('python/') for name in manifest['files']))
        self.assertEqual(runtime.verify_prefix(self.base.output), manifest)
        self.enable()
        # Feed each legacy generation valid feature-free executable records so
        # the explicit optional-Python generation refusal is the tested guard.
        self.base.role_events['simulator']['features'] = []
        self.base.refresh_m70_transcripts()
        for generation in ('M44', 'M60', 'M65'):
            with self.subTest(generation=generation):
                self.base.spec['guide_generation'] = generation
                output = self.directory / ('unsupported-python-' + generation)
                with self.assertRaisesRegex(ValueError, 'optional Python payload is limited'):
                    package.assemble(self.base.spec, output)
                self.assertFalse(output.exists())
        self.base.spec['guide_generation'] = 'M70'
        self.base.role_events['simulator']['features'] = ['rgb-camera']
        self.base.refresh_m70_transcripts()
        output = self.directory / 'restored-m70-python'
        restored = package.assemble(self.base.spec, output)
        self.assertEqual(restored['binary_roles'], package.M70_BINARY_ROLES)
        self.assertEqual(restored['python_binding']['module'], package.PYTHON_MODULE)
        self.assertEqual(runtime.verify_prefix(output), restored)

    def test_python_elf_rejects_executable_interpreter_missing_initializer_and_sdk_link(self):
        for data in [elf_bytes(interpreter=True), elf_bytes(defined=()),
                     elf_bytes(needed=('libpython3.12.so.1.0',)),
                     elf_bytes(needed=('libgz-sim.so',)), elf_bytes(search='/opt/native/lib')]:
            with self.subTest(data=data[:64]):
                self.module.write_bytes(data)
                self.refresh()
                with self.assertRaises(ValueError):
                    package.python_input(self.record, self.record['source_commit'])
        data = bytearray(elf_bytes())
        struct.pack_into('<H', data, 16, 2)
        self.module.write_bytes(data)
        self.refresh()
        with self.assertRaises(ValueError):
            package.python_input(self.record, self.record['source_commit'])

    def test_python_elf_rejects_table_bounds_and_truncated_names_without_loading(self):
        for position, fmt, value in [(40, '<Q', 999999), (60, '<H', 4097),
                                     (320 + 24, '<Q', 999999), (2048 + 24 + 6, '<H', 65521)]:
            raw = bytearray(elf_bytes())
            struct.pack_into(fmt, raw, position, value)
            self.module.write_bytes(raw)
            with self.assertRaises(ValueError):
                package.python_elf(self.module)
        for position, fmt, value in [(7, '<B', 9), (18, '<H', 3), (54, '<H', 1),
                                     (320 + 4, '<I', 1), (320 + 56, '<Q', 8),
                                     (256 + 56, '<Q', 8), (256 + 40, '<I', 9)]:
            raw = bytearray(elf_bytes())
            struct.pack_into(fmt, raw, position, value)
            self.module.write_bytes(raw)
            with self.assertRaises(ValueError):
                package.python_elf(self.module)
        self.module.write_bytes(elf_bytes())
        with self.assertRaisesRegex(ValueError, 'bytes or file identity'):
            package.python_elf(self.module, '0' * 64)
        self.module.write_bytes(elf_bytes()[:63])
        with self.assertRaises(ValueError):
            package.python_elf(self.module)

    def test_python_input_requires_current_commit_closed_environment_and_source_namespace(self):
        for field, replacement in [('source_commit', 'f' * 40), ('target', 'cpython313'),
                ('build_environment', {'PYO3_PYTHON': '/usr/bin/python3.12'})]:
            record = copy.deepcopy(self.record)
            record[field] = replacement
            with self.assertRaises(ValueError):
                package.python_input(record, self.record['source_commit'])
        foreign = self.directory / 'foreign-init.py'
        foreign.write_bytes((self.source / package.PYTHON_NAMESPACE).read_bytes())
        record = copy.deepcopy(self.record)
        record['namespace'] = file_card(foreign)
        with self.assertRaises(ValueError):
            package.python_input(record, self.record['source_commit'])
        with self.assertRaises(ValueError):
            self.original_file(file_card(self.module), package.MAX_FILE, system=True)
        for malformed in [None, {}, dict(self.record, invented=True)]:
            with self.assertRaises(ValueError):
                package.python_input(malformed, self.record['source_commit'])

    def test_python_payload_refuses_symlink_and_wrong_hash_before_destination(self):
        linked = self.directory / 'linked.so'
        linked.symlink_to(self.module)
        for record in [dict(self.record['module'], path=str(linked)),
                       dict(self.record['module'], sha256='0' * 64),
                       dict(self.record['module'], bytes=1), dict(self.record['module'], mode=0o755)]:
            with self.assertRaises(ValueError):
                self.original_file(record, package.MAX_FILE)
        self.assertFalse(self.base.output.exists())

    def test_python_requires_complete_unchanged_metadata_and_actual_all_zero_commands(self):
        for change in ['pending', 'post-drift', 'unknown-child', 'wrong-runtime', 'Source-drift']:
            admission = copy.deepcopy(self.admission)
            if change == 'pending':
                admission['state'] = 'PYTHON_BINDING_ADMISSION_PENDING'
            elif change == 'post-drift':
                admission['post']['ownership_sha256'] = 'different'
            elif change == 'unknown-child':
                admission['pre']['commands'][0]['actual_exit_code'] = None
            elif change == 'wrong-runtime':
                for phase in ['pre', 'post']:
                    admission[phase]['metadata']['version'] = [3, 13, 0]
            else:
                admission['inputs'][package.PYTHON_NAMESPACE] = '0' * 64
            self.admission_path.write_text(json.dumps(admission))
            self.record['build_admission'] = file_card(self.admission_path)
            with self.assertRaises(ValueError):
                package.python_input(self.record, self.record['source_commit'])

    def test_python_package_requires_selected_header_membership_and_exact_eight_observed_commands(self):
        for change in ('inventory-drift', 'header-drift', 'missing-inventory', 'missing-header',
                       'extra-command', 'old-three-command-phase', 'unobserved-new-child'):
            admission = copy.deepcopy(self.admission)
            if change == 'inventory-drift':
                admission['post']['package_files'].append('/usr/changed')
            elif change == 'header-drift':
                admission['post']['header_membership'] = []
            elif change in ('missing-inventory', 'missing-header'):
                for phase in ('pre', 'post'):
                    admission[phase]['package_files' if change == 'missing-inventory'
                                     else 'header_membership'] = []
            elif change == 'extra-command':
                admission['pre']['commands'].append(dict(actual_exit_code=0))
            elif change == 'old-three-command-phase':
                admission['pre']['commands'].pop()
            else:
                admission['pre']['commands'][2]['actual_exit_code'] = None
            self.admission_path.write_text(json.dumps(admission))
            self.record['build_admission'] = file_card(self.admission_path)
            with self.assertRaises(ValueError):
                package.python_input(self.record, self.record['source_commit'])

    def test_python_requires_full_actual_system_loader_soname_and_undefined_symbol_closure(self):
        original = copy.deepcopy(self.record['needed_libraries'])
        for closure in [original[:1], [original[0], original[0]],
                        [dict(original[0], soname='libm.so.6'), original[1]]]:
            self.record['needed_libraries'] = closure
            with self.assertRaises(ValueError):
                package.python_input(self.record, self.record['source_commit'])
        self.record['needed_libraries'] = original
        self.module.write_bytes(elf_bytes(undefined=('PyInventedMissingSymbol',)))
        self.refresh()
        with self.assertRaises(ValueError):
            package.python_input(self.record, self.record['source_commit'])

    def test_python_requires_terminal_release_cdylib_source_and_exact_pyo3_feature_witness(self):
        original = copy.deepcopy(self.events)
        changes = [('target-kind', lambda e: e[0]['target'].update(kind=['bin'])),
                   ('source', lambda e: e[0]['target'].update(src_path='/foreign/src/lib.rs')),
                   ('debug', lambda e: e[0]['profile'].update(opt_level='0')),
                   ('pyo3-feature', lambda e: e[1].update(features=['macros'])),
                   ('failure', lambda e: e[-1].update(success=False)),
                   ('no-finish', lambda e: e.pop())]
        for label, mutate in changes:
            with self.subTest(label=label):
                self.events = copy.deepcopy(original)
                mutate(self.events)
                self.refresh()
                with self.assertRaises(ValueError):
                    package.python_input(self.record, self.record['source_commit'])

    def test_python_notice_configuration_cannot_omit_compiled_units_or_replace_worker(self):
        self.enable()
        self.python_metadata['selected_package_ids'] = self.python_metadata['selected_package_ids'][:1]
        with self.assertRaisesRegex(ValueError, 'notices omit Python'):
            package.assemble(self.base.spec, self.base.output)
        self.assertFalse(self.base.output.exists())
        self.python_metadata['configuration'] = 'worker'
        with self.assertRaises(ValueError):
            package.assemble(self.base.spec, self.base.output)
        self.assertFalse(self.base.output.exists())

    def test_installed_optional_roles_refuse_renames_modes_and_extra_namespace_even_rehashed(self):
        self.enable()
        manifest = package.assemble(self.base.spec, self.base.output)
        original = copy.deepcopy(manifest)
        for kind in ['rename', 'mode', 'extra', 'removed-record', 'M65-generation']:
            manifest = copy.deepcopy(original)
            if kind == 'rename':
                manifest['python_binding']['module'] = 'python/gz/sim/wrong.so'
            elif kind == 'mode':
                path = self.base.output / package.PYTHON_MODULE
                path.chmod(0o600)
                manifest['files'][package.PYTHON_MODULE]['mode'] = 0o600
            elif kind == 'extra':
                manifest['files']['python/gz/__init__.py'] = dict(bytes=0, sha256='0' * 64, mode=0o644)
            elif kind == 'removed-record':
                # All actual Python files/cards stay intact: removing only the
                # discriminator must not turn a Python package into legacy mode.
                del manifest['python_binding']
            else:
                manifest['guide_generation'] = 'M65'
            (self.base.output / 'manifest.json').write_text(json.dumps(manifest))
            with self.assertRaises(ValueError):
                runtime.verify_prefix(self.base.output)
            (self.base.output / package.PYTHON_MODULE).chmod(0o644)

    def test_elf_read_growth_is_rejected_before_parsing_or_output(self):
        self.module.write_bytes(b'x' * 400)
        with patch.object(package, 'MAX_FILE', 500), patch.object(package.os, 'read', return_value=b'x' * 501):
            with self.assertRaisesRegex(ValueError, 'grew beyond'):
                package.python_elf(self.module)
        self.assertFalse(self.base.output.exists())


    def openssl3_closure(self, direct=('libssl.so.3', 'libcrypto.so.3')):
        # These are bounded synthetic ELF tables, never loaded or attributed to
        # an actual Ubuntu package. The maintained system-file fixture redirect
        # remains limited to this test's ordinary temporary directory.
        paths = {}
        libraries = []
        for name, dependencies in [('libssl.so.3', ('libcrypto.so.3', 'libc.so.6')),
                                   ('libcrypto.so.3', ('libc.so.6',))]:
            path = self.directory / name
            path.write_bytes(elf_bytes(needed=dependencies, defined=('fixture_tls_symbol',),
                                       undefined=(), soname=name))
            path.chmod(0o644)
            paths[name] = path
            libraries.append(dict(soname=name, file=file_card(path),
                                  package='fixture-libssl3t64', version='fixture-openssl-3'))
        self.record['needed_libraries'] = copy.deepcopy(self.systems) + libraries
        self.module.write_bytes(elf_bytes(needed=(*direct, 'libc.so.6')))
        self.refresh()
        return paths

    def test_python_openssl3_manifest_preserves_owners_without_copying_system_libraries(self):
        paths = self.openssl3_closure()
        self.enable()
        archive = self.directory / 'openssl3-python-package.tar.gz'
        manifest = package.assemble(self.base.spec, self.base.output, archive)
        binding = manifest['python_binding']
        self.assertEqual(binding['needed'], ['libc.so.6', 'libcrypto.so.3', 'libssl.so.3'])
        self.assertEqual(binding['undefined_python_symbols'], ['PyLong_FromLong'])
        libraries = {row['soname']: row for row in binding['libraries']}
        self.assertEqual(set(libraries),
                         {'libc.so.6', 'ld-linux-x86-64.so.2', 'libssl.so.3', 'libcrypto.so.3'})
        for name, path in paths.items():
            self.assertEqual(libraries[name], dict(soname=name, sha256=sha(path),
                package='fixture-libssl3t64', version='fixture-openssl-3'))
        self.assertEqual({name for name in manifest['files'] if name.startswith('python/')},
                         {package.PYTHON_MODULE, package.PYTHON_NAMESPACE})
        self.assertFalse({'libssl.so.3', 'libcrypto.so.3'} &
                         {Path(name).name for name in manifest['files']})
        with tarfile.open(archive, 'r:gz') as packed:
            entry = packed.getmember(self.base.output.name + '/manifest.json')
            self.assertEqual(json.loads(packed.extractfile(entry).read())['python_binding'], binding)
            for relative, original in [(package.PYTHON_MODULE, self.module),
                                       (package.PYTHON_NAMESPACE, self.source / package.PYTHON_NAMESPACE)]:
                member = packed.getmember(self.base.output.name + '/' + relative)
                self.assertEqual(member.mode, 0o644)
                self.assertEqual(packed.extractfile(member).read(), original.read_bytes())
        relocated = self.directory / 'relocated-openssl3-python'
        shutil.move(self.base.output, relocated)
        self.assertEqual(runtime.verify_prefix(relocated), manifest)

    def test_python_openssl3_requires_transitive_crypto_loader_and_owner_records(self):
        self.openssl3_closure(direct=('libssl.so.3',))
        _, _, _, manifest = package.python_input(self.record, self.record['source_commit'])
        self.assertEqual(manifest['needed'], ['libc.so.6', 'libssl.so.3'])
        self.assertIn('libcrypto.so.3', {row['soname'] for row in manifest['libraries']})
        complete = copy.deepcopy(self.record['needed_libraries'])
        for missing in ('libssl.so.3', 'libcrypto.so.3', 'ld-linux-x86-64.so.2'):
            with self.subTest(missing=missing):
                self.record['needed_libraries'] = [row for row in complete if row['soname'] != missing]
                with self.assertRaisesRegex(ValueError, 'closure is incomplete'):
                    package.python_input(self.record, self.record['source_commit'])
        for name in ('libssl.so.3', 'libcrypto.so.3'):
            for field in ('package', 'version'):
                with self.subTest(soname=name, field=field):
                    self.record['needed_libraries'] = copy.deepcopy(complete)
                    next(row for row in self.record['needed_libraries'] if row['soname'] == name)[field] = ''
                    with self.assertRaisesRegex(ValueError, 'closure identity differs'):
                        package.python_input(self.record, self.record['source_commit'])
        self.record['needed_libraries'] = complete
        self.assertEqual(package.python_input(self.record, self.record['source_commit'])[3], manifest)
        self.assertFalse(self.base.output.exists())

    def test_python_openssl3_refuses_foreign_majors_rehashed_sonames_and_search_paths(self):
        paths = self.openssl3_closure()
        self.enable()
        for foreign in ('libssl.so.1.1', 'libcrypto.so.1.1', 'libssl.so.4', 'libcrypto.so.4'):
            with self.subTest(direct=foreign):
                self.module.write_bytes(elf_bytes(needed=(foreign, 'libc.so.6')))
                self.refresh()
                with self.assertRaisesRegex(ValueError, 'extension ELF interpreter/search/initializer/link policy'):
                    package.assemble(self.base.spec, self.base.output)
                self.assertFalse(self.base.output.exists())
        for name in ('libssl.so.3', 'libcrypto.so.3'):
            for mutation in ('foreign-soname', 'foreign-transitive', 'SDK-search-path'):
                with self.subTest(library=name, mutation=mutation):
                    paths = self.openssl3_closure()
                    path = paths[name]
                    data = elf_bytes(needed=('libc.so.6',), defined=('fixture_tls_symbol',),
                        undefined=(), soname=name.replace('.3', '.1.1') if mutation == 'foreign-soname' else name,
                        search='/opt/native-sdk/lib' if mutation == 'SDK-search-path' else None)
                    if mutation == 'foreign-transitive':
                        data = elf_bytes(needed=('libssl.so.4',), defined=('fixture_tls_symbol',),
                                         undefined=(), soname=name)
                    path.write_bytes(data)
                    next(row for row in self.record['needed_libraries']
                         if row['soname'] == name)['file'] = file_card(path)
                    with self.assertRaisesRegex(ValueError, 'system-link input escapes the closed distro set'):
                        package.assemble(self.base.spec, self.base.output)
                    self.assertFalse(self.base.output.exists())
        self.openssl3_closure()
        self.assertEqual(package.python_input(self.record, self.record['source_commit'])[3]['needed'],
                         ['libc.so.6', 'libcrypto.so.3', 'libssl.so.3'])
