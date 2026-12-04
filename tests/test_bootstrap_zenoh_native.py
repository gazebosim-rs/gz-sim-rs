# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Bootstrap integrity controls; synthetic artifacts are not SDK qualification."""
import copy
import importlib.util
import io
import json
import lzma
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('bootstrap_zenoh_native', ROOT / 'scripts/bootstrap-zenoh-native.py')
bootstrap = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bootstrap)
LAUNCHERS = ('CMAKE_C_COMPILER_LAUNCHER', 'CMAKE_CXX_COMPILER_LAUNCHER',
             'CMAKE_C_LINKER_LAUNCHER', 'CMAKE_CXX_LINKER_LAUNCHER')


class BootstrapZenohTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.lock = json.loads((ROOT / 'planning/zenoh-native-lock.json').read_text())
        self.baseline = json.loads((ROOT / 'planning/baseline.json').read_text())

    def test_separate_profile_cannot_admit_off_flags_wrong_sources_or_vendor(self):
        bootstrap.validate_lock(self.lock, self.baseline)
        changes = [
            ('profile', 'transport-client-v1'), ('functional_implementation', 'zeromq'),
            ('cmake', dict(self.lock['cmake'], CMAKE_BUILD_TYPE='Debug')),
            ('transport_cmake', dict(self.lock['transport_cmake'], GZ_TRANSPORT_ENABLE_ZENOH='OFF')),
            ('platform', dict(self.lock['platform'], ubuntu_snapshot='latest')),
            ('platform', dict(self.lock['platform'], ubuntu_snapshot='20261024T000000Z')),
            ('platform', dict(self.lock['platform'], ubuntu_snapshot='20261129T000000Z')),
            ('platform', dict(self.lock['platform'], ubuntu_snapshot='20261202T090000Z')),
            ('packages', {'--unsafe-option': '1.0'}),
            ('vendor', dict(self.lock['vendor'], sha256='unbound')),
            ('vendor', dict(self.lock['vendor'], url='https://example.invalid/decoy.deb')),
            ('vendor', dict(self.lock['vendor'], zenoh_version='1.7.2')),
            ('vendor', dict(self.lock['vendor'], version='../escape')),
        ]
        for key, value in changes:
            changed = dict(self.lock, **{key: value})
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                bootstrap.validate_lock(changed, self.baseline)
        for action in ['missing', 'duplicate', 'floating', 'foreign']:
            changed = copy.deepcopy(self.lock)
            if action == 'missing': changed['repositories'].pop()
            if action == 'duplicate': changed['repositories'].append(changed['repositories'][0])
            if action == 'floating': changed['repositories'][0]['sha'] = 'main'
            if action == 'foreign': changed['repositories'][0]['url'] = 'https://example.invalid/source'
            with self.subTest(action=action), self.assertRaises(ValueError):
                bootstrap.validate_lock(changed, self.baseline)

    def test_build_environment_drops_compiler_loader_and_foreign_git_overrides(self):
        overrides = {name: 'not-used' for name in ['CC', 'CXX', 'CFLAGS', 'CXXFLAGS', 'LDFLAGS',
            'CPATH', 'CPLUS_INCLUDE_PATH', 'LIBRARY_PATH', 'CMAKE_TOOLCHAIN_FILE', 'PKG_CONFIG_SYSROOT_DIR',
            'LD_PRELOAD', 'LD_AUDIT', 'ROS_DISTRO', 'AMENT_PREFIX_PATH', 'GIT_DIR', 'GIT_WORK_TREE', 'GIT_INDEX_FILE',
            *LAUNCHERS]}
        with patch.dict(os.environ, overrides | {'GIT_SSH_COMMAND': 'false'}):
            env = bootstrap.build_environment(self.root / 'install', self.root / 'vendor')
        for name in overrides:
            self.assertNotIn(name, env)
        self.assertEqual(env['GIT_SSH_COMMAND'], 'false')
        self.assertEqual(env['CMAKE_PREFIX_PATH'], str(self.root/'install') + os.pathsep + str(self.root/'vendor'))
        self.assertEqual(env['PKG_CONFIG_PATH'], str(self.root/'install/lib/pkgconfig'))

    def test_functional_child_always_selects_zenoh_with_explicit_isolation(self):
        env = bootstrap.probe_environment({'GZ_IP': 'invalid', 'GZ_TRANSPORT_IMPLEMENTATION': 'zeromq',
                'GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE': 'foreign', 'ZENOH_CONFIG': 'foreign', 'PATH': '/usr/bin'}, self.root/'config.json')
        self.assertEqual(env['GZ_TRANSPORT_IMPLEMENTATION'], 'zenoh')
        self.assertEqual(env['ZENOH_CONFIG'], str(self.root/'config.json'))
        self.assertNotIn('GZ_IP', env)
        self.assertNotIn('GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE', env)
        self.assertEqual(env['PATH'], '/usr/bin')

    def test_inventory_rejects_root_links_escapes_broken_links_and_special_entries(self):
        install = self.root/'install'
        install.mkdir()
        (install/'lib').write_bytes(b'synthetic library')
        (install/'alias').symlink_to('lib')
        before = bootstrap.inventory(install)
        self.assertEqual(before['alias'], {'symlink': 'lib'})
        (install/'lib').write_bytes(b'changed')
        self.assertNotEqual(bootstrap.inventory(install), before)
        alias = self.root/'root-alias'
        alias.symlink_to(install)
        with self.assertRaisesRegex(ValueError, 'real directory'):
            bootstrap.inventory(alias)
        (install/'alias').unlink()
        (install/'alias').symlink_to('/etc/passwd')
        with self.assertRaisesRegex(ValueError, 'escapes'):
            bootstrap.inventory(install)
        (install/'alias').unlink()
        (install/'alias').symlink_to('missing')
        with self.assertRaises(FileNotFoundError):
            bootstrap.inventory(install)
        (install/'alias').unlink()
        os.mkfifo(install/'pipe')
        with self.assertRaisesRegex(ValueError, 'unsupported'):
            bootstrap.inventory(install)

    def test_configure_request_is_not_evidence_that_zenoh_was_found(self):
        source, prefix, vendor = [self.root/name for name in ['source', 'install', 'vendor']]
        expected = bootstrap.COMMON | bootstrap.TRANSPORT | {
            'CMAKE_INSTALL_PREFIX': str(prefix), 'CMAKE_HOME_DIRECTORY': str(source),
            'CMAKE_C_COMPILER': '/usr/bin/gcc', 'CMAKE_CXX_COMPILER': '/usr/bin/g++',
            'HAVE_ZENOH': 'ON', 'zenohc_DIR': str(vendor/'lib/cmake/zenohc'),
            'zenohcxx_DIR': str(vendor/'lib/cmake/zenohcxx')}
        cache = self.root/'CMakeCache.txt'
        def write(values): cache.write_text(''.join(f'{key}:STRING={value}\n' for key, value in values.items()))
        write(expected)
        bootstrap.validate_cache(cache, source, prefix, vendor, True)
        for key, value in [('HAVE_ZENOH', 'OFF'), ('GZ_TRANSPORT_ENABLE_ZENOH', 'OFF'),
                           ('zenohc_DIR', '/opt/foreign'), ('CMAKE_CXX_COMPILER', '/tmp/foreign'),
                           ('CMAKE_INSTALL_PREFIX', '/tmp/foreign'), ('CMAKE_BUILD_TYPE', 'Debug')]:
            write(expected | {key: value})
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                bootstrap.validate_cache(cache, source, prefix, vendor, True)
        for key in LAUNCHERS:
            self.assertEqual(self.lock['cmake'][key], '')
            write(expected | {key: '/tmp/unqualified-wrapper;--rewrite'})
            with self.subTest(launcher=key), self.assertRaisesRegex(ValueError, key):
                bootstrap.validate_cache(cache, source, prefix, vendor, True)
            missing = dict(expected)
            missing.pop(key)
            write(missing)
            with self.subTest(missing_launcher=key), self.assertRaisesRegex(ValueError, key):
                bootstrap.validate_cache(cache, source, prefix, vendor, True)

    def test_real_cmake_sanitized_environment_and_empty_flags_block_launchers(self):
        # A tiny native build tests CMake's launcher initialization, not the SDK.
        source = self.root/'tiny-source'; source.mkdir()
        (source/'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.22)\nproject(launcher_control LANGUAGES C CXX)\nadd_executable(control main.cc)\n')
        (source/'main.cc').write_text('int main() { return 0; }\n')
        marker = self.root/'unqualified-launcher-ran'
        launcher = self.root/'launcher'
        launcher.write_text('#!' + sys.executable + '\nimport os,sys\nfrom pathlib import Path\nPath(' + repr(str(marker)) + ').touch()\nos.execvp(sys.argv[1],sys.argv[1:])\n')
        launcher.chmod(0o755)
        contaminated = bootstrap.git_environment() | dict.fromkeys(LAUNCHERS, str(launcher))
        with patch.dict(os.environ, dict.fromkeys(LAUNCHERS, str(launcher))):
            sanitized = bootstrap.build_environment(self.root/'install', self.root/'vendor')
        for name, env in [('contaminated', contaminated), ('sanitized', sanitized)]:
            build = self.root/name
            command = ['/usr/bin/cmake', '-S', str(source), '-B', str(build),
                       '-DCMAKE_C_COMPILER=/usr/bin/gcc', '-DCMAKE_CXX_COMPILER=/usr/bin/g++',
                       *(f'-D{key}={self.lock["cmake"][key]}' for key in LAUNCHERS)]
            for command in [command, ['/usr/bin/cmake', '--build', str(build), '--parallel', '2']]:
                result = subprocess.run(command, env=env, capture_output=True)
                self.assertEqual(result.returncode, 0, result.stdout.decode(errors='replace') + result.stderr.decode(errors='replace'))
            if name == 'contaminated':
                self.assertTrue(marker.exists(), 'the positive control must actually invoke the unqualified wrapper')
                marker.unlink()
        self.assertFalse(marker.exists())
        values = bootstrap.cache_values(self.root/'sanitized/CMakeCache.txt')
        for key in LAUNCHERS:
            self.assertEqual(values[key], '')

    def test_vendor_version_and_kernel_feature_disclosure_are_exact(self):
        for name in ['zenohc', 'zenohcxx']:
            path = self.root/f'lib/cmake/{name}/{name}ConfigVersion.cmake'
            path.parent.mkdir(parents=True)
            path.write_text('set(PACKAGE_VERSION "1.8.0")\n')
        config = self.root/'lib/cmake/zenohc/zenohcConfig.cmake'
        text = 'set(ZENOHC_BUILD_WITH_UNSTABLE_API TRUE)\nset(ZENOHC_BUILD_WITH_SHARED_MEMORY TRUE)\n'
        config.write_text(text)
        self.assertEqual(bootstrap.vendor_versions(self.root, '1.8.0'), {'UNSTABLE_API': True, 'SHARED_MEMORY': True})
        config.write_text(text.replace('TRUE', 'FALSE', 1))
        with self.assertRaisesRegex(ValueError, 'features'):
            bootstrap.vendor_versions(self.root, '1.8.0')
        config.write_text(text)
        version = self.root/'lib/cmake/zenohcxx/zenohcxxConfigVersion.cmake'
        version.write_text('set(PACKAGE_VERSION "1.9.0")\n')
        with self.assertRaisesRegex(ValueError, 'zenohcxx'):
            bootstrap.vendor_versions(self.root, '1.8.0')

    def test_linkage_requires_both_generated_message_and_zenoh_libraries(self):
        prefix, vendor = self.root/'install', self.root/'vendor'
        (prefix/'lib').mkdir(parents=True)
        (vendor/'lib').mkdir(parents=True)
        names = ['libgz-transport.so.16', 'libgz-msgs.so.13', 'libzenohc.so']
        paths = [prefix/'lib'/names[0], prefix/'lib'/names[1], vendor/'lib'/names[2]]
        for path in paths: path.write_bytes(b'synthetic nonexecuted artifact')
        rows = [f'{name} => {path} (0x01)' for name, path in zip(names, paths)]
        self.assertEqual(set(bootstrap.validate_linkage('\n'.join(rows), prefix, vendor)), set(names))
        for missing in range(3):
            with self.subTest(missing=missing), self.assertRaisesRegex(ValueError, 'missing'):
                bootstrap.validate_linkage('\n'.join(rows[:missing]+rows[missing+1:]), prefix, vendor)
        with self.assertRaisesRegex(ValueError, 'unresolved'):
            bootstrap.validate_linkage('\n'.join(rows)+'\nother => not found', prefix, vendor)
        foreign = self.root/'foreign.so'
        foreign.write_bytes(b'foreign')
        for index in range(3):
            changed = rows.copy(); changed[index] = f'{names[index]} => {foreign} (0x02)'
            with self.subTest(index=index), self.assertRaisesRegex(ValueError, 'escapes'):
                bootstrap.validate_linkage('\n'.join(changed), prefix, vendor)

    def test_exact_vendor_archive_control_and_checksum_precede_extraction(self):
        package = self.root/'package'
        (package/'DEBIAN').mkdir(parents=True)
        (package/'DEBIAN/control').write_text('Package: fixture-zenoh\nVersion: 1.0\nArchitecture: amd64\nMaintainer: Test <test@example.invalid>\nDescription: Nonexecuted extraction fixture\n')
        (package/'payload').write_text('fixture')
        archive = self.root/'fixture.deb'
        subprocess.run(['dpkg-deb', '--build', package, archive], check=True, capture_output=True)
        vendor = {'url': 'https://unused.invalid/fixture.deb', 'sha256': bootstrap.digest(archive),
                  'package': 'fixture-zenoh', 'version': '1.0', 'architecture': 'amd64'}
        root = self.root/'reference'
        env = bootstrap.builder.git_environment()
        with patch.object(bootstrap.urllib.request, 'urlretrieve', side_effect=AssertionError('no network')):
            bootstrap.vendor_archive(root, vendor, archive, self.root/'extract.log', env)
        self.assertEqual((root/'vendor/payload').read_text(), 'fixture')
        with self.assertRaisesRegex(ValueError, 'already exists'):
            bootstrap.vendor_archive(root, vendor, archive, self.root/'extract.log', env)
        for changed in [vendor | {'sha256': '0'*64}, vendor | {'version': '2.0'}]:
            with self.subTest(changed=changed), self.assertRaisesRegex(ValueError, 'differs'):
                bootstrap.vendor_archive(self.root/'reject', changed, archive, self.root/'extract.log', env)
        self.assertFalse((self.root/'reject/vendor').exists())

    def test_transport_elf_must_directly_link_zenoh_not_only_a_transitive_peer(self):
        with patch.object(bootstrap.builder, 'output', return_value='(NEEDED) Shared library: [libzenohc.so]'):
            bootstrap.transport_dynamic(self.root, {})
        with patch.object(bootstrap.builder, 'output', return_value='(NEEDED) Shared library: [libgz-msgs.so.13]'):
            with self.assertRaisesRegex(ValueError, 'direct Zenoh'):
                bootstrap.transport_dynamic(self.root, {})

    def test_wrong_host_package_or_protobuf_is_not_accepted(self):
        versions = self.lock['packages']
        release = self.root / 'os-release'
        release.write_text('ID=ubuntu\nVERSION_ID="24.04"\n')
        def output(command, env):
            return versions[command[-1]] if command[0] == 'dpkg-query' else 'libprotoc 3.21.12'
        with patch.object(bootstrap, 'Path', return_value=release), patch.object(bootstrap.platform, 'machine', return_value='x86_64'):
            with patch.object(bootstrap.builder, 'output', side_effect=output):
                self.assertEqual(bootstrap.verify_host(self.lock, {}), versions)
            with patch.object(bootstrap.builder, 'output', return_value='wrong package version'), self.assertRaisesRegex(ValueError, 'host package differs'):
                bootstrap.verify_host(self.lock, {})
            def wrong_protoc(command, env):
                return output(command, env) if command[0] == 'dpkg-query' else 'libprotoc 36.2'
            with patch.object(bootstrap.builder, 'output', side_effect=wrong_protoc), self.assertRaisesRegex(ValueError, 'native protobuf compiler differs'):
                bootstrap.verify_host(self.lock, {})
            release.write_text('ID=ubuntu\nVERSION_ID="26.04"\n')
            with self.assertRaisesRegex(ValueError, 'Ubuntu 24.04'):
                bootstrap.verify_host(self.lock, {})

    def test_git_refresh_refuses_retired_host_version_and_historical_sdk(self):
        self.assertEqual(self.lock['packages']['git'], '1:2.43.0-1ubuntu7.5')
        versions = self.lock['packages']
        def output(command, env):
            if command[0] == 'dpkg-query':
                return ('1:2.43.0-1ubuntu7.4' if command[-1] == 'git'
                        else versions[command[-1]])
            return 'libprotoc 3.21.12'
        with patch.object(bootstrap.platform, 'machine', return_value='x86_64'), \
                patch.object(bootstrap.builder, 'output', side_effect=output):
            with self.assertRaisesRegex(ValueError,
                    r'host package differs: git: expected 1:2\.43\.0-1ubuntu7\.5, got 1:2\.43\.0-1ubuntu7\.4'):
                bootstrap.verify_host(self.lock, {})
        historical = copy.deepcopy(self.lock)
        historical['platform']['ubuntu_snapshot'] = '20261129T000000Z'
        historical['packages']['git'] = '1:2.43.0-1ubuntu7.4'
        reference = self.root/'historical-reference'
        reference.mkdir()
        metadata = {'profile': bootstrap.PROFILE, 'lock': historical,
                    'inputs_sha256': bootstrap.inputs()}
        # Even identical remaining inputs cannot relabel an older reference.
        with patch.object(bootstrap, 'verify_host', side_effect=AssertionError('no host probe')):
            with self.assertRaisesRegex(ValueError, 'Zenoh reference contract differs'):
                bootstrap.validate_reference(reference, self.lock, metadata)

    def test_uuid_sqlite_refresh_refuses_each_retired_host_version_and_historical_sdk(self):
        retired = {'uuid-dev': '2.39.3-9ubuntu6.6', 'libuuid1': '2.39.3-9ubuntu6.6',
                   'libsqlite3-dev': '3.45.1-1ubuntu2.8', 'libsqlite3-0': '3.45.1-1ubuntu2.8'}
        current = {'uuid-dev': '2.39.3-9ubuntu6.7', 'libuuid1': '2.39.3-9ubuntu6.7',
                   'libsqlite3-dev': '3.45.1-1ubuntu2.12', 'libsqlite3-0': '3.45.1-1ubuntu2.12'}
        self.assertEqual(self.lock['platform']['ubuntu_snapshot'], '20261203T090000Z')
        self.assertEqual(len(self.lock['packages']), 27)
        self.assertEqual({name: self.lock['packages'][name] for name in current}, current)
        release = self.root/'os-release'
        release.write_text('ID=ubuntu\nVERSION_ID="24.04"\n')
        def output(command, env):
            return self.lock['packages'][command[-1]] if command[0] == 'dpkg-query' else 'libprotoc 3.21.12'
        with patch.object(bootstrap, 'Path', return_value=release), \
                patch.object(bootstrap.platform, 'machine', return_value='x86_64'):
            with patch.object(bootstrap.builder, 'output', side_effect=output):
                self.assertEqual(bootstrap.verify_host(self.lock, {}), self.lock['packages'])
            for name, previous in retired.items():
                def old_output(command, env):
                    return previous if command[0] == 'dpkg-query' and command[-1] == name else output(command, env)
                with self.subTest(package=name), patch.object(bootstrap.builder, 'output', side_effect=old_output):
                    with self.assertRaisesRegex(ValueError, 'host package differs: ' + name + ':') as failure:
                        bootstrap.verify_host(self.lock, {})
                    self.assertEqual(str(failure.exception),
                                     f'host package differs: {name}: expected {current[name]}, got {previous}')
        historical = copy.deepcopy(self.lock)
        historical['platform']['ubuntu_snapshot'] = '20261202T090000Z'
        historical['packages'].update(retired)
        reference = self.root/'retired-dec2-reference'
        reference.mkdir()
        metadata = {'profile': bootstrap.PROFILE, 'lock': historical,
                    'inputs_sha256': bootstrap.inputs()}
        with patch.object(bootstrap, 'verify_host', side_effect=AssertionError('no host probe')):
            with self.assertRaisesRegex(ValueError, 'Zenoh reference contract differs'):
                bootstrap.validate_reference(reference, self.lock, metadata)

    def test_refreshed_signed_records_keep_both_sqlite_updates_memberships_and_exact_endpoints(self):
        pins = json.loads((ROOT/'planning/zenoh-native-packages.json').read_text())
        self.assertEqual(pins['snapshot'], '20261203T090000Z')
        self.assertEqual(len(pins['packages']), 42)
        self.assertEqual(len({(row['Package'], row['suite'], row['component'])
                              for row in pins['packages']}), 42)
        bootstrap.validate_package_pins(pins, self.lock)
        bootstrap.validate_package_records(copy.deepcopy(pins['packages']), pins['packages'])
        for name in ('libsqlite3-0', 'libsqlite3-dev'):
            selected = [row for row in pins['packages'] if (row['Package'], row['suite'], row['component'])
                        == (name, 'noble-updates', 'main')]
            self.assertEqual(len(selected), 1)
            self.assertEqual(selected[0]['Version'], '3.45.1-1ubuntu2.12')
            incomplete = [row for row in pins['packages'] if row is not selected[0]]
            with self.subTest(missing=name), self.assertRaisesRegex(ValueError, 'signed snapshot indexes'):
                bootstrap.validate_package_records(incomplete, pins['packages'])
        changed = copy.deepcopy(pins)
        row = next(row for row in changed['packages'] if (row['Package'], row['suite'], row['component'])
                   == ('libsqlite3-dev', 'noble-updates', 'main'))
        self.assertEqual(bootstrap.exact_package_dependencies(row), {'libsqlite3-0': '3.45.1-1ubuntu2.12'})
        row['Depends'] = row['Depends'].replace('libsqlite3-0 (= 3.45.1-1ubuntu2.12)',
                                              'libsqlite3-0 (= 3.45.1-1ubuntu2.8)')
        with self.assertRaisesRegex(ValueError, 'locked exact package dependency differs'):
            bootstrap.validate_package_pins(changed, self.lock)
        with self.assertRaisesRegex(ValueError, 'signed snapshot indexes'):
            bootstrap.validate_package_records(changed['packages'], pins['packages'])

    def test_input_mutation_and_legacy_manifest_fail_without_builds(self):
        initial = bootstrap.inputs()
        changed = dict(initial)
        changed['scripts/bootstrap-zenoh-native.py'] = '0'*64
        with patch.object(bootstrap, 'inputs', return_value=changed), self.assertRaisesRegex(ValueError, 'input changed'):
            bootstrap.verify_inputs(initial)
        root = self.root/'reference'
        root.mkdir()
        (root/'environment.json').write_text(json.dumps({'profile': 'transport-client-v1'}))
        with self.assertRaisesRegex(ValueError, 'contract differs'):
            bootstrap.validate_reference(root)
        alias = self.root/'alias'; alias.symlink_to(root)
        with self.assertRaisesRegex(ValueError, 'real directory'):
            bootstrap.validate_reference(alias)

    def test_real_foreign_git_environment_and_dirty_ignored_inputs_fail_closed(self):
        source = self.root/'source'; source.mkdir()
        env = bootstrap.builder.git_environment()
        def git(*args):
            return subprocess.check_output(['git', '-C', source, *args], env=env, stderr=subprocess.PIPE).decode().strip()
        git('init', '-q'); (source/'input').write_text('pin')
        git('add', 'input')
        git('-c', 'user.name=Reference test', '-c', 'user.email=test@example.invalid', '-c', 'core.hooksPath=/dev/null', 'commit', '-qm', 'pin')
        row = {'sha': git('rev-parse', 'HEAD')}
        bogus = self.root/'never-created-index'
        with patch.dict(os.environ, {'GIT_DIR': str(ROOT/'.git'), 'GIT_WORK_TREE': str(ROOT), 'GIT_INDEX_FILE': str(bogus)}):
            bootstrap.builder.verify_source(source, row, bootstrap.builder.git_environment())
        self.assertFalse(bogus.exists())
        (source/'.git/info/exclude').write_text('ignored-payload\n')
        (source/'ignored-payload').write_text('untracked build input')
        with self.assertRaisesRegex(ValueError, 'dirty'):
            bootstrap.builder.verify_source(source, row, env)

    def test_failed_build_command_retains_streams(self):
        log = self.root/'failure.log'
        with self.assertRaises(subprocess.CalledProcessError):
            bootstrap.builder.run([sys.executable, '-c', 'import sys;print("out");print("err",file=sys.stderr);sys.exit(7)'], log, bootstrap.builder.git_environment())
        self.assertIn('out\n', log.read_text())
        self.assertIn('err\n', log.read_text())
        self.assertFalse((self.root/'environment.json').exists())

    def test_package_proof_covers_exact_versions_and_all_direct_dependencies(self):
        pins = json.loads((ROOT/'planning/zenoh-native-packages.json').read_text())
        bootstrap.validate_package_pins(pins, self.lock)
        for action in ['missing', 'version', 'snapshot', 'retired_snapshot', 'key', 'architecture']:
            changed = copy.deepcopy(pins)
            if action == 'missing':
                name = changed['packages'][0]['Package']
                changed['packages'] = [row for row in changed['packages'] if row['Package'] != name]
            if action == 'version': changed['packages'][0]['Version'] = '0.0'
            if action == 'snapshot': changed['snapshot'] = 'latest'
            if action == 'retired_snapshot': changed['snapshot'] = '20261024T000000Z'
            if action == 'key': changed['signing_key'] = '0'*40
            if action == 'architecture': changed['packages'][0]['Architecture'] = 'arm64'
            with self.subTest(action=action), self.assertRaises(ValueError):
                bootstrap.validate_package_pins(changed, self.lock)

    def test_metadata_cache_and_fresh_download_require_exact_hashes(self):
        path = self.root/'index'
        payload = b'synthetic package index bytes'
        expected = bootstrap.hashlib.sha256(payload).hexdigest()
        with patch.object(bootstrap.urllib.request, 'urlopen', return_value=io.BytesIO(payload)):
            bootstrap.checked_download('https://unused.invalid/index', path, expected)
        with patch.object(bootstrap.urllib.request, 'urlopen', side_effect=AssertionError('cache is local')):
            bootstrap.checked_download('https://unused.invalid/index', path, expected)
        path.write_bytes(b'changed cache')
        with self.assertRaisesRegex(ValueError, 'cached metadata changed'):
            bootstrap.checked_download('https://unused.invalid/index', path, expected)
        path.unlink()
        with patch.object(bootstrap.urllib.request, 'urlopen', return_value=io.BytesIO(b'wrong')):
            with self.assertRaisesRegex(ValueError, 'download checksum differs'):
                bootstrap.checked_download('https://unused.invalid/index', path, expected)
        self.assertFalse(path.exists())
        target = self.root/'target'; target.write_bytes(payload)
        path.symlink_to(target)
        with self.assertRaisesRegex(ValueError, 'symlink'):
            bootstrap.checked_download('https://unused.invalid/index', path, expected)

    def test_release_and_package_parsers_keep_exact_digest_size_and_last_record(self):
        text = 'Origin: fixture\nSHA256:\n ' + 'a'*64 + ' 123 main/binary-amd64/Packages.xz\nOther: field\n'
        self.assertEqual(bootstrap.release_hashes(text), {'main/binary-amd64/Packages.xz': ('a'*64, 123)})
        path = self.root/'Packages.xz'
        path.write_bytes(lzma.compress(b'Package: first\nVersion: 1\nDescription: test\n continued\n\n\nPackage: second\nVersion: 2\n'))
        self.assertEqual(list(bootstrap.package_records(path)), [
            {'Package': 'first', 'Version': '1', 'Description': 'test'}, {'Package': 'second', 'Version': '2'}])

    def test_real_gpgv_refuses_a_checksum_bound_but_unsigned_release(self):
        pins = json.loads((ROOT/'planning/zenoh-native-packages.json').read_text())
        fake_project = self.root/'project'
        (fake_project/'planning').mkdir(parents=True)
        metadata = self.root/'metadata'; metadata.mkdir()
        bad = metadata/'noble.InRelease'
        bad.write_text('Origin: untrusted fixture, deliberately not signed\n')
        pins['releases'][0]['sha256'] = bootstrap.digest(bad)
        (fake_project/'planning/zenoh-native-packages.json').write_text(json.dumps(pins))
        with patch.object(bootstrap, 'ROOT', fake_project), patch.object(bootstrap.urllib.request, 'urlopen', side_effect=AssertionError('no network')):
            with self.assertRaises(subprocess.CalledProcessError):
                bootstrap.verify_package_indexes(metadata, self.lock)
        self.assertTrue((metadata/'noble.gpgv.stderr').read_text())
        self.assertFalse((metadata/'environment.json').exists())

    def test_manifest_is_not_published_after_validation_input_or_tool_drift(self):
        expected = bootstrap.inputs()
        tool = self.root/'tool'; tool.write_bytes(b'current executable fixture')
        metadata = {'inputs_sha256': expected, 'tools': {'fixture': {'path': str(tool), 'sha256': bootstrap.digest(tool)}}}
        with patch.object(bootstrap, 'validate_reference', side_effect=ValueError('invalid installed inventory')):
            with self.assertRaisesRegex(ValueError, 'inventory'):
                bootstrap.publish_manifest(self.root, self.lock, metadata)
        self.assertFalse((self.root/'environment.json').exists())
        with patch.object(bootstrap, 'validate_reference'), patch.object(bootstrap, 'inputs', return_value={}):
            with self.assertRaisesRegex(ValueError, 'input changed'):
                bootstrap.publish_manifest(self.root, self.lock, metadata)
        self.assertFalse((self.root/'environment.json').exists())
        tool.write_bytes(b'changed after validation')
        with patch.object(bootstrap, 'validate_reference'):
            with self.assertRaisesRegex(ValueError, 'tool changed'):
                bootstrap.publish_manifest(self.root, self.lock, metadata)
        self.assertFalse((self.root/'environment.json').exists())


    def ruby_reference(self, name):
        reference = self.root/name
        outputs = [
            ('lib/ruby/gz/cmdmsgs.rb', 'gz-msgs', 'core/cmd/cmdmsgs.rb'),
            ('share/gz/msgs.yaml', 'gz-msgs', 'conf/msgs.yaml'),
            ('lib/ruby/gz/cmdtransport.rb', 'gz-transport', 'src/cmd/cmdtransport.rb'),
            ('share/gz/transport.yaml', 'gz-transport', 'conf/transport.yaml'),
            ('lib/ruby/gz/cmdlog.rb', 'gz-transport', 'log/src/cmd/cmdlog.rb'),
            ('share/gz/transportlog.yaml', 'gz-transport', 'log/src/cmd/transportlog.yaml'),
            ('lib/ruby/gz/cmdparam.rb', 'gz-transport', 'parameters/src/cmd/cmdparam.rb'),
            ('share/gz/transportparam.yaml', 'gz-transport', 'parameters/src/cmd/transportparam.yaml'),
        ]
        cpp = [
            'libexec/gz/msgs/gz-msgs',
            'libexec/gz/transport/gz-transport-topic',
            'libexec/gz/transport/gz-transport-service',
            'libexec/gz/transport/gz-transport-log-main',
            'include/gz/retained.hpp',
            'share/tests/retained.cc',
        ]
        manifests = {'gz-msgs': [], 'gz-transport': []}
        for installed, owner, generated in outputs:
            output = reference/'install'/installed
            built = reference/'build'/owner/generated
            template = reference/'sources'/owner/(generated+'.in')
            for path in [output, built, template]:
                path.parent.mkdir(parents=True, exist_ok=True)
            payload = (b'#!/usr/bin/ruby\n# synthetic nonexecuted launcher\n' if installed.endswith('.rb')
                       else ('---\n# synthetic command routing for '+str(reference)+'\n').encode())
            output.write_bytes(payload); output.chmod(0o644)
            built.write_bytes(payload); built.chmod(0o664)
            template.write_bytes(b'# retained upstream template, never edited\n')
            manifests[owner].append(str(output))
        for relative in cpp:
            path = reference/'install'/relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b'\x7fELF synthetic nonexecuted C++ payload '+relative.encode())
            manifests['gz-msgs' if relative.startswith('libexec/gz/msgs/') else 'gz-transport'].append(str(path))
        for owner, rows in manifests.items():
            (reference/'build'/owner/'install_manifest.txt').write_text('\n'.join(rows)+'\n')
        return reference, outputs, cpp

    def test_exact_eight_generated_ruby_omissions_keep_cpp_and_original_build_inputs(self):
        reference, outputs, cpp = self.ruby_reference('positive')
        self.assertEqual(bootstrap.RUBY_OMISSIONS,
                         {installed: (owner, generated) for installed, owner, generated in outputs})
        originals = {str(path.relative_to(reference)): path.read_bytes()
                     for path in reference.rglob('*') if path.is_file()}
        metadata = bootstrap.omit_ruby_outputs(reference)
        self.assertEqual(metadata['state'], 'omitted')
        self.assertEqual([row['installed'] for row in metadata['files']], [row[0] for row in outputs])
        self.assertEqual(len(metadata['files']), 8)
        for installed, owner, generated in outputs:
            self.assertFalse(os.path.lexists(reference/'install'/installed))
            for relative in [f'build/{owner}/{generated}', f'sources/{owner}/{generated}.in',
                             f'build/{owner}/install_manifest.txt']:
                self.assertEqual((reference/relative).read_bytes(), originals[relative])
        for relative in cpp:
            self.assertEqual((reference/'install'/relative).read_bytes(), originals['install/'+relative])
        self.assertEqual(bootstrap.ruby_outputs(reference/'install'), set())
        self.assertEqual(json.loads((reference/'ruby-omissions.json').read_text()), metadata)
        bootstrap.validate_ruby_omissions(reference, metadata)
        self.assertFalse((reference/'ruby-omissions.partial.json').exists())

    def test_unknown_ruby_output_names_suffixes_and_shebangs_refuse_before_omission(self):
        candidates = [
            ('lib/ruby/gz/extra', b'unknown Ruby payload'),
            ('share/gz/extra.yaml', b'---\nunknown command'),
            ('share/gz/extra.yml', b'---\nunknown command'),
            ('bin/gz', b'\x7fELF still outside the selected command domain'),
            ('bin/unknown.rb', b'not a shebang'),
            ('share/unknown.gemspec', b'Gem::Specification.new'),
            ('bin/without_extension', b'#!/usr/bin/env -S ruby -w\n'),
            ('bin/versioned', b'#!/usr/bin/ruby3.2\n'),
            ('bin/ruby3.2', b'\x7fELF unknown interpreter'),
            ('lib/libruby-3.2.so', b'\x7fELF unknown runtime'),
        ]
        for index, (relative, payload) in enumerate(candidates):
            with self.subTest(relative=relative):
                reference, outputs, cpp = self.ruby_reference('unknown-'+str(index))
                path = reference/'install'/relative
                path.parent.mkdir(parents=True, exist_ok=True); path.write_bytes(payload)
                with self.assertRaisesRegex(ValueError, 'unknown or missing Ruby'):
                    bootstrap.omit_ruby_outputs(reference)
                self.assertTrue(all((reference/'install'/row[0]).is_file() for row in outputs))
                self.assertTrue(all((reference/'install'/name).is_file() for name in cpp))
                self.assertFalse((reference/'ruby-omissions.json').exists())

    def test_ruby_omission_refuses_links_hardlinks_mismatch_and_wrong_manifest_owner(self):
        cases = ['output-link', 'generated-link', 'parent-link', 'hardlink', 'generated-drift',
                 'missing-manifest', 'duplicate-manifest', 'wrong-manifest']
        for case in cases:
            with self.subTest(case=case):
                reference, outputs, _ = self.ruby_reference(case)
                installed, owner, generated = outputs[0]
                output = reference/'install'/installed
                built = reference/'build'/owner/generated
                manifest = reference/'build'/owner/'install_manifest.txt'
                if case == 'output-link':
                    output.unlink(); output.symlink_to(built)
                elif case == 'generated-link':
                    target = built.with_suffix('.saved'); built.rename(target); built.symlink_to(target.name)
                elif case == 'parent-link':
                    parent = reference/'install/lib/ruby'; saved = reference/'saved-ruby'
                    parent.rename(saved); parent.symlink_to(saved, target_is_directory=True)
                elif case == 'hardlink':
                    os.link(output, reference/'second-link')
                elif case == 'generated-drift':
                    built.write_bytes(b'changed generated launcher')
                elif case == 'missing-manifest':
                    manifest.unlink()
                elif case == 'duplicate-manifest':
                    manifest.write_text(manifest.read_text()+str(output)+'\n')
                else:
                    manifest.write_text(manifest.read_text().replace(str(output), str(output)+'.decoy'))
                retained = [reference/'install'/row[0] for row in outputs]
                with self.assertRaises(ValueError):
                    bootstrap.omit_ruby_outputs(reference)
                self.assertTrue(all(os.path.lexists(path) for path in retained))
                self.assertFalse((reference/'ruby-omissions.json').exists())

    def test_all_ruby_omission_inputs_are_rechecked_before_the_first_unlink(self):
        reference, outputs, _ = self.ruby_reference('mutation')
        first = 'install/'+outputs[0][0]
        last_owner, last_generated = outputs[-1][1:]
        reads = {}
        original = bootstrap.reference_file
        def changing(root, relative):
            reads[relative] = reads.get(relative, 0)+1
            if relative == first and reads[relative] == 2:
                (reference/'build'/last_owner/last_generated).write_bytes(b'late generated drift')
            return original(root, relative)
        with patch.object(bootstrap, 'reference_file', side_effect=changing):
            with self.assertRaisesRegex(ValueError, 'generated bytes'):
                bootstrap.omit_ruby_outputs(reference)
        self.assertTrue(all((reference/'install'/row[0]).is_file() for row in outputs))
        self.assertFalse((reference/'ruby-omissions.json').exists())

    def test_reference_revalidation_rejects_restored_ruby_original_drift_and_ledger_change(self):
        reference, outputs, _ = self.ruby_reference('revalidation')
        metadata = bootstrap.omit_ruby_outputs(reference)
        installed, owner, generated = outputs[0]
        built = reference/'build'/owner/generated
        output = reference/'install'/installed
        output.write_bytes(built.read_bytes())
        with self.assertRaisesRegex(ValueError, 'absence'):
            bootstrap.validate_ruby_omissions(reference, metadata)
        output.unlink()
        for path in [built, reference/'build'/owner/'install_manifest.txt']:
            original = path.read_bytes(); path.write_bytes(original+b'changed')
            with self.assertRaisesRegex(ValueError, 'retained original changed'):
                bootstrap.validate_ruby_omissions(reference, metadata)
            path.write_bytes(original)
            bootstrap.validate_ruby_omissions(reference, metadata)
        incomplete = copy.deepcopy(metadata); incomplete['files'].pop()
        with self.assertRaisesRegex(ValueError, 'complete closed'):
            bootstrap.validate_ruby_omissions(reference, incomplete)
        ledger = reference/'ruby-omissions.json'
        expected_sha = bootstrap.digest(ledger)
        # Semantically identical JSON must still retain its exact durable bytes.
        ledger.write_bytes(ledger.read_bytes()+b' ')
        record = {'profile': bootstrap.PROFILE, 'lock': self.lock, 'inputs_sha256': {},
                  'ruby_omissions': metadata, 'ruby_omissions_sha256': expected_sha}
        with patch.object(bootstrap, 'validate_lock'), patch.object(bootstrap, 'inputs', return_value={}), \
             patch.object(bootstrap, 'verify_host', side_effect=AssertionError('no host probe')):
            with self.assertRaisesRegex(ValueError, 'ledger checksum'):
                bootstrap.validate_reference(reference, self.lock, record)

    def test_ruby_prerequisites_and_gz_tools_cannot_reenter_the_cpp_profile(self):
        self.assertEqual(bootstrap.SOURCES, ('gz-cmake', 'gz-utils', 'gz-math', 'gz-msgs', 'gz-transport'))
        pins = json.loads((ROOT/'planning/zenoh-native-packages.json').read_text())
        for package in ['ruby', 'ruby-dev', 'ruby3.2', 'libruby3.2', 'rubygems-integration',
                        'rake', 'bundler', 'jruby', 'mruby', 'libmruby-dev']:
            changed = copy.deepcopy(self.lock); changed['packages'][package] = '1.0'
            with self.subTest(package=package):
                with self.assertRaisesRegex(ValueError, 'Ruby-family'):
                    bootstrap.validate_lock(changed, self.baseline)
                with self.assertRaisesRegex(ValueError, 'Ruby-family'):
                    bootstrap.validate_package_pins(pins, changed)
                with patch.object(bootstrap.builder, 'output', side_effect=AssertionError('no host query')):
                    with self.assertRaisesRegex(ValueError, 'Ruby-family'):
                        bootstrap.verify_host(changed, {})
        proof = copy.deepcopy(pins); proof['packages'][0]['Package'] = 'ruby-dev'
        with self.assertRaisesRegex(ValueError, 'Ruby-family'):
            bootstrap.validate_package_pins(proof, self.lock)
        tools = next(row for row in self.baseline['repositories'] if row['name'] == 'gz-tools')
        changed = copy.deepcopy(self.lock)
        changed['repositories'].append({'name': 'gz-tools', 'sha': tools['commit'], 'url': tools['upstream_url']})
        with self.assertRaisesRegex(ValueError, 'source selection'):
            bootstrap.validate_lock(changed, self.baseline)

    def test_native_linkage_refuses_ruby_even_with_every_required_cpp_library(self):
        prefix, vendor = self.root/'install', self.root/'vendor'
        (prefix/'lib').mkdir(parents=True); (vendor/'lib').mkdir(parents=True)
        selected = [('libgz-transport.so.16', prefix), ('libgz-msgs.so.13', prefix), ('libzenohc.so', vendor)]
        rows = []
        for name, root in selected:
            path = root/'lib'/name; path.write_bytes(b'synthetic nonexecuted ELF')
            rows.append(f'{name} => {path} (0x01)')
        for name in ['libruby-3.2.so', 'libruby.so.3.2', 'libjruby.so', 'libmruby.so']:
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, 'Ruby runtime linkage'):
                bootstrap.validate_linkage('\n'.join(rows+[f'{name} => /never-read/runtime (0x02)']), prefix, vendor)


    def test_exact_dependency_closure_requires_locked_matching_versions(self):
        row = {'Depends': 'peer (= 2.0), core (>= 1.0)',
               'Pre-Depends': 'boot (= 1:3.0+u1)'}
        self.assertEqual(bootstrap.exact_package_dependencies(row),
                         {'peer': '2.0', 'boot': '1:3.0+u1'})
        pins = json.loads((ROOT/'planning/zenoh-native-packages.json').read_text())
        bootstrap.validate_package_pins(pins, self.lock)
        for runtime in ['libsqlite3-0', 'binutils-common']:
            for action in ['missing', 'wrong-version']:
                lock = copy.deepcopy(self.lock); proof = copy.deepcopy(pins)
                if action == 'missing':
                    del lock['packages'][runtime]
                    proof['packages'] = [r for r in proof['packages'] if r['Package'] != runtime]
                else:
                    lock['packages'][runtime] = '0.0'
                    for record in proof['packages']:
                        if record['Package'] == runtime:
                            record['Version'] = '0.0'
                with self.subTest(runtime=runtime, action=action):
                    with self.assertRaisesRegex(ValueError, 'exact package dependency'):
                        bootstrap.validate_package_pins(proof, lock)

    def test_exact_dependency_parser_refuses_ambiguous_or_conflicting_equalities(self):
        for text in ['peer (= 2) | fallback', 'peer:any (= 2)', 'peer (= )',
                     'peer = 2', 'peer =(2)',
                     'peer (= 2) [amd64]', 'peer (= 2), peer (= 3)']:
            with self.subTest(text=text):
                with self.assertRaisesRegex(ValueError, 'exact package dependency'):
                    bootstrap.exact_package_dependencies({'Depends': text, 'Pre-Depends': ''})
        for row in [{'Depends': ''}, {'Depends': '', 'Pre-Depends': None}]:
            with self.subTest(row=row):
                with self.assertRaisesRegex(ValueError, 'hard dependency field'):
                    bootstrap.exact_package_dependencies(row)
        self.assertEqual(bootstrap.exact_package_dependencies({
            'Depends': 'peer (= 1:2.0~rc1+u1), peer (= 1:2.0~rc1+u1), core (<= 9)',
            'Pre-Depends': ''}), {'peer': '1:2.0~rc1+u1'})

    def test_package_records_preserves_folded_hard_dependencies_and_final_record(self):
        path = self.root/'folded-Packages.xz'
        text = ('Package: alpha\nVersion: 1\nDepends: runtime (= 2),\n helper (>= 1)\n'
                'Pre-Depends:\n boot (= 1:3.0+u1)\n\n'
                'Package: omega\nVersion: 2\nDepends: final (= 4)\n')
        path.write_bytes(lzma.compress(text.encode()))
        rows = list(bootstrap.package_records(path))
        self.assertEqual(rows, [
            {'Package': 'alpha', 'Version': '1', 'Depends': 'runtime (= 2), helper (>= 1)',
             'Pre-Depends': 'boot (= 1:3.0+u1)'},
            {'Package': 'omega', 'Version': '2', 'Depends': 'final (= 4)'}])
        self.assertEqual(bootstrap.exact_package_dependencies(rows[0]),
                         {'runtime': '2', 'boot': '1:3.0+u1'})
        self.assertEqual(bootstrap.exact_package_dependencies({**rows[1], 'Pre-Depends': ''}),
                         {'final': '4'})
        path.write_bytes(lzma.compress(b' orphan (= 2)\n'))
        with self.assertRaisesRegex(ValueError, 'continuation lacks a field'):
            list(bootstrap.package_records(path))

    def test_signed_package_projection_keeps_dependency_fields_in_evidence(self):
        row = {'Package': 'owner', 'Version': '1', 'Architecture': 'amd64',
               'Filename': 'pool/owner.deb', 'SHA256': 'a'*64, 'Size': '42',
               'Depends': 'runtime (= 2)', 'Pre-Depends': 'boot (= 3)'}
        expected = {'suite': 'noble', 'component': 'main', **row}
        projected = bootstrap.selected_package_record(row, 'noble', 'main')
        bootstrap.validate_package_records([projected], [expected])
        for field in ['Depends', 'Pre-Depends']:
            changed = {**row, field: 'different (= 9)'}
            with self.subTest(field=field):
                observed = bootstrap.selected_package_record(changed, 'noble', 'main')
                self.assertTrue(all(observed[k] == expected[k] for k in row if k != field))
                with self.assertRaisesRegex(ValueError, 'signed snapshot indexes'):
                    bootstrap.validate_package_records([observed], [expected])
        no_dependencies = {k: v for k, v in row.items() if k not in ('Depends', 'Pre-Depends')}
        self.assertEqual(bootstrap.selected_package_record(no_dependencies, 'noble', 'main'),
                         {**expected, 'Depends': '', 'Pre-Depends': ''})


if __name__ == '__main__':
    unittest.main()
