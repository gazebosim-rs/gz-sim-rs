# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Budget and build-cache controls use small real children, never product workloads."""
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("budget_verify", ROOT / "scripts/verify.py")
verify = importlib.util.module_from_spec(spec)
spec.loader.exec_module(verify)
owner = verify.profile_process


class VerificationBudgetTests(unittest.TestCase):
    def test_inherited_deadline_is_not_renewed_and_invalid_values_fail(self):
        environment = {}
        with patch.object(owner.time, "monotonic", return_value=100):
            deadline = owner.start_budget(environment)
        self.assertEqual(deadline, 100 + 60 * 60)
        # A longer fault watchdog does not renew a nested phase or its reserve.
        with patch.object(owner.time, "monotonic", return_value=100 + 51 * 60):
            self.assertEqual(owner.remaining_budget(environment), 9 * 60)
            self.assertEqual(owner.start_budget(environment), deadline)
        with patch.object(owner.time, "monotonic", return_value=deadline):
            with self.assertRaises(subprocess.TimeoutExpired):
                owner.remaining_budget(environment)
        with patch.object(owner.time, "monotonic", return_value=200):
            self.assertEqual(owner.start_budget(environment), deadline)
        for inherited_seconds in (44 * 60, 45 * 60, 70 * 60):
            inherited = {owner.DEADLINE_ENV: str(100 + inherited_seconds)}
            with self.subTest(inherited_seconds=inherited_seconds), \
                    patch.object(owner.time, "monotonic", return_value=100):
                expected = 100 + min(60 * 60, inherited_seconds)
                self.assertEqual(owner.start_budget(inherited), expected)
                self.assertEqual(owner.remaining_budget(inherited, reserve=120), expected - 220)
            with patch.object(owner.time, "monotonic", return_value=expected - 120):
                with self.assertRaises(subprocess.TimeoutExpired):
                    owner.remaining_budget(inherited, reserve=120)
        for value in ("nan", "inf", "-1", "0", "broken"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                owner.start_budget({owner.DEADLINE_ENV: value})

    def test_exhausted_shared_budget_refuses_next_phase_before_spawn(self):
        with tempfile.TemporaryDirectory() as directory:
            environment = dict(os.environ, GZ_VERIFY_DEADLINE=str(time.monotonic() - 1))
            with patch.object(owner.subprocess, "Popen") as spawn:
                with self.assertRaises(subprocess.TimeoutExpired):
                    owner.run([sys.executable, "-c", "pass"], cwd=directory,
                              env=environment, directory=directory, label="never")
            spawn.assert_not_called()
            self.assertFalse(list(Path(directory).iterdir()))

    def test_shared_deadline_covers_term_resistant_child_group_cleanup(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = ("import os,signal,subprocess,sys,time; from pathlib import Path; "
                      "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                      "p=subprocess.Popen([sys.executable,'-c','import signal,time; "
                      "signal.signal(signal.SIGTERM,signal.SIG_IGN); time.sleep(60)']); "
                      "identity=Path('/proc/'+str(p.pid)+'/stat').read_text().rsplit(') ',1)[1].split()[19]; "
                      "Path('pids').write_text(str(os.getpid())+' '+str(p.pid)+' '+identity); "
                      "print('partial',flush=True); time.sleep(60)")
            began = time.monotonic()
            environment = dict(os.environ, GZ_VERIFY_DEADLINE=str(began + 5.6))
            with self.assertRaises(subprocess.TimeoutExpired):
                owner.run([sys.executable, "-c", source], cwd=root, env=environment,
                          directory=root, label="timeout", timeout=3600, termination_grace=0.05)
            self.assertLess(time.monotonic() - began, 2)
            self.assertEqual((root / "timeout.stdout").read_text(), "partial\n")
            child, grandchild, grandchild_start = map(int, (root / "pids").read_text().split())
            with self.assertRaises(ProcessLookupError):
                os.kill(child, 0)
            status = Path(f"/proc/{grandchild}/stat")
            # SIGKILL delivery is asynchronous: waiting for the direct parent
            # does not wait for its orphaned grandchild to finish scheduling.
            # Pin the original starttime recorded by the live parent, observe
            # only that identity, and include this wait in the ORIGINAL bound.
            until = began + 2
            while True:
                try:
                    fields = status.read_text().rsplit(") ", 1)[1].split()
                except FileNotFoundError:
                    break
                if int(fields[19]) != grandchild_start or fields[0] in ("Z", "X"):
                    break  # The original identity exited; never touch a reuse.
                now = time.monotonic()
                self.assertLess(now, until, "original grandchild did not exit within cleanup bound")
                time.sleep(min(.005, until - now))
            self.assertLess(time.monotonic() - began, 2)

    def test_stale_child_environment_cannot_bypass_guardian_or_cache_admission(self):
        with patch.dict(os.environ, {"GZ_VERIFY_BUDGET_CHILD": "1"}), \
                patch.object(verify, "build_cache") as cache, \
                patch.object(verify, "main") as child:
            with self.assertRaisesRegex(ValueError, "unowned"):
                verify.budgeted_main()
        cache.assert_not_called()
        child.assert_not_called()

    def test_outer_call_allows_actual_separate_session_server_retirement(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            script = root / "qualifier.py"
            script.write_text(f"""import importlib.util,os,signal,subprocess,sys,time
from pathlib import Path
sys.path.insert(0,{str(ROOT / 'scripts')!r})
import profile_process as owner
spec=importlib.util.spec_from_file_location('wire',{str(ROOT / 'scripts/qualify-python-wire-client.py')!r})
wire=importlib.util.module_from_spec(spec);spec.loader.exec_module(wire)
p=subprocess.Popen([sys.executable,'-c',"import signal,time;signal.signal(signal.SIGINT,signal.SIG_IGN);signal.signal(signal.SIGTERM,signal.SIG_IGN);from pathlib import Path;Path('server-ready').write_text('ready');time.sleep(60)"],start_new_session=True)
server=dict(process=p,pidfd=os.pidfd_open(p.pid),identity=wire.proc_identity(p.pid))
wait=p.wait
p.wait=lambda timeout=None:wait(timeout=min(timeout or 1,0.05))
retire=owner._retire
owner._retire=lambda process,grace:retire(process,0.05)
def stop(number,frame):
    raise owner.CommandInterrupted(number)
signal.signal(signal.SIGTERM,stop)
try:
    until=time.monotonic()+1
    while not Path('server-ready').exists():
        if time.monotonic()>=until:raise RuntimeError('server not ready')
        time.sleep(0.01)
    Path('server-pid').write_text(str(p.pid))
    time.sleep(60)
except owner.CommandInterrupted:
    pass
finally:
    result,errors=wire.retire_server(server,owner)
    assert result['reaped'] and result['pid_absent'],(result,errors)
    Path('retired').write_text(str(p.pid))
    os.close(server['pidfd'])
""")
            with self.assertRaises(subprocess.TimeoutExpired):
                owner.call([sys.executable, str(script)], cwd=root, timeout=2,
                           termination_grace=2)
            self.assertEqual((root / "retired").read_text(), (root / "server-pid").read_text())
            with self.assertRaises(ProcessLookupError):
                os.kill(int((root / "server-pid").read_text()), 0)

    def test_ordinary_call_preserves_binary_text_redirection_and_nonzero_exit(self):
        with tempfile.TemporaryDirectory() as directory:
            command = [sys.executable, "-c", "import sys; print('out'); print('err',file=sys.stderr)"]
            raw = owner.call(command, cwd=directory, capture_output=True)
            self.assertEqual((raw.stdout, raw.stderr), (b"out\n", b"err\n"))
            text = owner.call(command, cwd=directory, capture_output=True, text=True)
            self.assertEqual((text.stdout, text.stderr), ("out\n", "err\n"))
            with (Path(directory) / "redirected").open("w") as stream:
                owner.call(command, cwd=directory, stdout=stream, stderr=subprocess.DEVNULL, check=True)
            self.assertEqual((Path(directory) / "redirected").read_bytes(), b"out\n")
            with self.assertRaises(subprocess.CalledProcessError) as error:
                owner.call([sys.executable, "-c", "raise SystemExit(7)"], cwd=directory, check=True)
            self.assertEqual(error.exception.returncode, 7)

    def test_supervisor_timeout_cannot_emit_a_passing_result(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with patch.object(verify, "ROOT", root), patch.object(verify.profile_process, "run",
                    side_effect=subprocess.TimeoutExpired("fixture", 0.1)):
                with self.assertRaises(subprocess.TimeoutExpired):
                    verify.supervise_budget({}, time.monotonic() + 2)
            import json
            result, = root.glob("artifacts/verification/run-*/result.json")
            report = json.loads(result.read_bytes())
            self.assertFalse(report["passed"])
            self.assertEqual(report["state"], "failed")
            self.assertIsNone(report["actual_exit_code"])


SCENE_BASELINE_MANIFEST = '[package]\nname = "gz-sim-scene"\nversion.workspace = true\nedition.workspace = true\nrust-version.workspace = true\nlicense.workspace = true\n\n[features]\ngpu-batch = ["dep:gz-physics-gpu", "gz-physics-gpu/native-handoff"]\n\n[dependencies]\nserde = { version = "=1.0.229", features = ["derive"] }\nsha2 = "=0.10.9"\ngz-physics-gpu = { path = "../gz-physics-gpu", optional = true }\ngz-physics-xpbd = { path = "../gz-physics-xpbd", features = ["prescribed-translation"] }\nroxmltree = "=0.20.0"\nquick-xml = "=0.38.3"\npetgraph.workspace = true\nbevy_ecs.workspace = true\nbevy_tasks = { version = "=0.20.0", default-features = false, features = ["multi_threaded"] }\nglam.workspace = true\nparry3d-f64 = "=0.31.1"\nthiserror.workspace = true\nsdformat.workspace = true\ngz-sim-core = { path = "../gz-sim-core" }\ngz-physics = { path = "../gz-physics" }\ngz-physics-multifidelity = { path = "../gz-physics-multifidelity" }\ngz-physics-rapier = { path = "../gz-physics-rapier" }\ngz-physics-tpe = { path = "../gz-physics-tpe" }\ngz-sensors = { path = "../gz-sensors" }\ngz-assets = { path = "../gz-assets" }\n\n[dev-dependencies]\n# Walking regressions compare full native snapshots and ground impulses after reset.\ngz-physics-multifidelity = { path = "../gz-physics-multifidelity", features = ["partition-checkpoint"] }\nrapier3d-f64.workspace = true\ngz-fuel-tools.workspace = true\ntempfile = "=3.25.0"\nserde_json = "=1.0.149"\n\n[target.\'cfg(target_os = "linux")\'.dev-dependencies]\nrustix = { version = "=1.1.5", features = ["time"] }\n\n[lints]\nworkspace = true\n\n[[example]]\nname = "gpu_sdf_batch"\nrequired-features = ["gpu-batch"]\n\n[[example]]\nname = "gpu_placement_cost"\nrequired-features = ["gpu-batch"]\n\n[[example]]\nname = "gpu_placement_crossover"\nrequired-features = ["gpu-batch"]\n\n[[example]]\nname = "gpu_automatic_placement"\nrequired-features = ["gpu-batch"]\n\n[[example]]\nname = "native_gpu_handoff"\nrequired-features = ["gpu-batch"]\n\n[[example]]\nname = "native_support_handoff"\nrequired-features = ["gpu-batch"]\n\n[[example]]\nname = "native_staging_scene"\nrequired-features = ["gpu-batch"]\n\n[[example]]\nname = "gpu_sdf_tool"\nrequired-features = ["gpu-batch"]\n\n[[example]]\nname = "gpu_gripper_population"\nrequired-features = ["gpu-batch"]\n\n[[example]]\nname = "gpu_shelf_transfer"\nrequired-features = ["gpu-batch"]\n\n[[example]]\nname = "gpu_box_flight"\nrequired-features = ["gpu-batch"]\n'


# Dependencies moved since v2.6.0: (current bytes, release bytes).
DEPENDENCIES_SINCE_RELEASE = (
    (b'9b4925243349e20aac67b960bdbf12005c1b23f0', b'9d9c8bb1efedc13d0676bf3a078be3374218d1d5'),
)


def release_input(name):
    """The v2.6.0 workspace file, rebuilt from the current one."""
    body = (ROOT/name).read_bytes()
    for current, released in DEPENDENCIES_SINCE_RELEASE:
        body = body.replace(current, released)
    return body


class VerificationCacheTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name) / "source"
        self.root.mkdir()
        for name in ("Cargo.toml", "Cargo.lock", "rust-toolchain.toml", ".cargo/config.toml",
                     "scripts/rustc-coverage.py", "planning/coverage-profiles.json"):
            path = self.root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(name)
        self.cache = Path(temporary.name) / "build cache"
        self.environment = patch.dict(os.environ, {"GZ_VERIFY_BUILD_CACHE": str(self.cache)})
        self.environment.start()
        self.addCleanup(self.environment.stop)
        root = patch.object(verify, "ROOT", self.root)
        root.start()
        self.addCleanup(root.stop)
        compiler = patch.object(verify, "run", return_value=subprocess.CompletedProcess([], 0, "rustc fixture"))
        compiler.start()
        self.addCleanup(compiler.stop)

    def workspace_version_inputs(self, version):
        manifest = ('[workspace]\nmembers = ["crates/gz-assets"]\n'
                    '[workspace.package]\nversion = "'+version+'"\n'
                    'edition = "2024"\n[workspace.dependencies]\n'
                    'serde = { version = "=1.0.229", features = ["derive"] }\n')
        packages = ''.join('\n[[package]]\nname = "'+name+'"\nversion = "'+version+'"\n'
                           for name in sorted(verify.WORKSPACE_CACHE_OWNED_NAMES))
        locked = ('# Cargo fixture\nversion = 4\n'+packages+
                  '\n[[package]]\nname = "external"\nversion = "1.3.0"\n'
                  'source = "registry+https://github.com/rust-lang/crates.io-index"\n'
                  'checksum = "'+'a'*64+'"\n')
        return manifest.encode(), locked.encode()

    def test_exact_workspace_version_only_change_reuses_storage_without_mutating_inputs(self):
        import hashlib
        old_manifest, old_lock = self.workspace_version_inputs('1.2.0')
        manifest, locked = self.root/'Cargo.toml', self.root/'Cargo.lock'
        with patch.object(verify, 'WORKSPACE_CACHE_MANIFEST_SHA256', hashlib.sha256(old_manifest).hexdigest()), \
                patch.object(verify, 'WORKSPACE_CACHE_LOCK_SHA256', hashlib.sha256(old_lock).hexdigest()):
            manifest.write_bytes(old_manifest); locked.write_bytes(old_lock)
            with verify.build_cache() as old_namespace:
                marker = verify.build_target('coverage-headless')/'compiler-product'
                marker.write_bytes(b'build product, never a test result')
            for version in ('1.3.0', '1.4.0'):
                with self.subTest(version=version):
                    new_manifest, new_lock = self.workspace_version_inputs(version)
                    manifest.write_bytes(new_manifest); locked.write_bytes(new_lock)
                    before = [(p.read_bytes(), p.stat().st_mtime_ns, p.stat().st_ino) for p in (manifest, locked)]
                    self.assertEqual(verify.compiler_input_digest(manifest), hashlib.sha256(old_manifest).hexdigest())
                    self.assertEqual(verify.compiler_input_digest(locked), hashlib.sha256(old_lock).hexdigest())
                    with verify.build_cache() as selected:
                        self.assertEqual(selected, old_namespace)
                        self.assertEqual(marker.read_bytes(), b'build product, never a test result')
                    self.assertEqual([(p.read_bytes(), p.stat().st_mtime_ns, p.stat().st_ino) for p in (manifest, locked)], before)
                    self.assertIn(version.encode(), manifest.read_bytes())
                    self.assertNotEqual(hashlib.sha256(locked.read_bytes()).hexdigest(), verify.compiler_input_digest(locked))

    def test_workspace_storage_projection_refuses_every_nonversion_semantic_change(self):
        import hashlib
        old_manifest, old_lock = self.workspace_version_inputs('1.2.0')
        new_manifest, new_lock = self.workspace_version_inputs('1.4.0')
        manifest, locked = self.root/'Cargo.toml', self.root/'Cargo.lock'
        with patch.object(verify, 'WORKSPACE_CACHE_MANIFEST_SHA256', hashlib.sha256(old_manifest).hexdigest()), \
                patch.object(verify, 'WORKSPACE_CACHE_LOCK_SHA256', hashlib.sha256(old_lock).hexdigest()):
            manifest.write_bytes(new_manifest); locked.write_bytes(new_lock)
            with verify.build_cache() as compatible:
                pass
            cases = [
                (manifest, new_manifest.replace(b'features = ["derive"]', b'features = []')),
                (manifest, new_manifest+b'\n[profile.test]\nopt-level = 2\n'),
                (manifest, new_manifest.replace(b'=1.0.229', b'=1.0.228')),
                (manifest, new_manifest.replace(b'1.4.0', b'1.5.0')),
                (locked, new_lock.replace(b'name = "external"\nversion = "1.3.0"', b'name = "external"\nversion = "1.2.0"')),
                (locked, new_lock.replace(b'checksum = "'+b'a'*64, b'checksum = "'+b'b'*64)),
                (locked, new_lock.replace(b'name = "gz-assets"\nversion = "1.4.0"', b'name = "gz-assets"\nversion = "1.3.0"')),
                (locked, new_lock.replace(b'name = "gz-assets"', b'name = "unlisted-owned"')),
                (locked, new_lock+b'\n[[package]]\nname = "gz-assets"\nversion = "1.4.0"\n'),
                (locked, new_lock.replace(b'name = "gz-assets"\nversion = "1.4.0"', b'name = "gz-assets"\nversion = "1.4.0"\nsource = "registry+foreign"')),
            ]
            for path, body in cases:
                with self.subTest(path=path.name, change=hashlib.sha256(body).hexdigest()):
                    path.write_bytes(body)
                    self.assertEqual(verify.compiler_input_digest(path), hashlib.sha256(body).hexdigest())
                    with verify.build_cache() as rejected:
                        self.assertNotEqual(rejected, compatible)
                    manifest.write_bytes(new_manifest); locked.write_bytes(new_lock)

    def test_exact_2_1_release_projection_retains_2_0_cache_but_no_other_input_change(self):
        import hashlib
        # The workspace manifest still differs only by release version. Main's
        # new gz-assets -> zip dependency changes the lock, so its actual bytes
        # must retain that distinct 2.1.0 storage identity through the patch release.
        import tomllib
        with patch.object(verify, 'ROOT', self.root):
            manifest = self.root/'Cargo.toml'
            original = release_input('Cargo.toml')
            manifest.write_bytes(original)
            self.assertEqual(verify.compiler_input_digest(manifest), verify.WORKSPACE_2_0_CACHE_MANIFEST_SHA256)
            self.assertNotEqual(hashlib.sha256(original).hexdigest(), verify.WORKSPACE_2_0_CACHE_MANIFEST_SHA256)
            self.assertEqual(manifest.read_bytes(), original)
            locked = self.root/'Cargo.lock'
            original = release_input('Cargo.lock')
            locked.write_bytes(original)
            assets = [row for row in tomllib.loads(original.decode())['package'] if row['name'] == 'gz-assets']
            self.assertEqual(len(assets), 1)
            self.assertIn('zip', assets[0]['dependencies'])
            self.assertEqual(assets[0]['version'], '2.6.0')
            parents = original.split(b'\n[[package]]\n')
            for i, block in enumerate(parents[1:], 1):
                package = tomllib.loads(block.decode())
                if package['name'] in verify.WORKSPACE_CACHE_OWNED_NAMES:
                    parents[i] = block.replace(b'version = "2.6.0"\n', b'version = "2.1.0"\n', 1)
            self.assertEqual(verify.compiler_input_digest(locked), hashlib.sha256(b'\n[[package]]\n'.join(parents)).hexdigest())
            self.assertEqual(verify.compiler_input_digest(locked), verify.WORKSPACE_2_1_CACHE_LOCK_SHA256)
            self.assertNotEqual(hashlib.sha256(original).hexdigest(), verify.WORKSPACE_2_0_CACHE_LOCK_SHA256)
            self.assertEqual(locked.read_bytes(), original)
        # Preserve FW12's exact 2.1.1 cache inputs alongside the 2.3 projection.
        walking_manifest = release_input('Cargo.toml').replace(
            b'[workspace.package]\nversion = "2.6.0"\n',
            b'[workspace.package]\nversion = "2.1.1"\n', 1)
        walking_blocks = release_input('Cargo.lock').split(b'\n[[package]]\n')
        for i, block in enumerate(walking_blocks[1:], 1):
            if tomllib.loads(block.decode())['name'] in verify.WORKSPACE_CACHE_OWNED_NAMES:
                walking_blocks[i] = block.replace(b'version = "2.6.0"\n', b'version = "2.1.1"\n', 1)
        with patch.object(verify, 'ROOT', self.root):
            for name, body in (('Cargo.toml', walking_manifest),
                               ('Cargo.lock', b'\n[[package]]\n'.join(walking_blocks))):
                path = self.root/name
                path.write_bytes(body)
                expected = verify.WALKING_PATCH_CACHE_INPUTS[(name, hashlib.sha256(body).hexdigest())]
                self.assertEqual(verify.compiler_input_digest(path), expected)
                changed = body + b'\n# different input bytes\n'
                path.write_bytes(changed)
                self.assertEqual(verify.compiler_input_digest(path), hashlib.sha256(changed).hexdigest())
        baseline_manifest, baseline_lock = self.workspace_version_inputs('2.0.0')
        release_manifest, release_lock = self.workspace_version_inputs('2.1.0')
        manifest, locked = self.root/'Cargo.toml', self.root/'Cargo.lock'
        with patch.object(verify, 'WORKSPACE_2_0_CACHE_MANIFEST_SHA256', hashlib.sha256(baseline_manifest).hexdigest()), \
                patch.object(verify, 'WORKSPACE_2_0_CACHE_LOCK_SHA256', hashlib.sha256(baseline_lock).hexdigest()):
            manifest.write_bytes(baseline_manifest); locked.write_bytes(baseline_lock)
            with verify.build_cache() as original:
                marker = verify.build_target('coverage-headless')/'compiler-product'
                marker.write_bytes(b'prior compiler product; no retained test result')
            manifest.write_bytes(release_manifest); locked.write_bytes(release_lock)
            before = [(path.read_bytes(), path.stat().st_ino, path.stat().st_mtime_ns) for path in (manifest, locked)]
            self.assertEqual(verify.compiler_input_digest(manifest), hashlib.sha256(baseline_manifest).hexdigest())
            self.assertEqual(verify.compiler_input_digest(locked), hashlib.sha256(baseline_lock).hexdigest())
            with verify.build_cache() as current:
                self.assertEqual(current, original)
                self.assertEqual(marker.read_bytes(), b'prior compiler product; no retained test result')
            self.assertEqual(before, [(path.read_bytes(), path.stat().st_ino, path.stat().st_mtime_ns) for path in (manifest, locked)])
            cases = [
                (manifest, release_manifest.replace(b'2.1.0', b'2.3.0')),
                (manifest, release_manifest.replace(b'2.1.0', b'2.1.1')),
                (manifest, release_manifest.replace(b'=1.0.229', b'=1.0.228')),
                (manifest, release_manifest.replace(b'features = ["derive"]', b'features = []')),
                (manifest, release_manifest+b'\n[profile.test]\nopt-level = 2\n'),
                (locked, release_lock.replace(b'2.1.0', b'2.3.0')),
                (locked, release_lock.replace(b'name = "external"\nversion = "1.3.0"', b'name = "external"\nversion = "1.4.0"')),
                (locked, release_lock.replace(b'checksum = "'+b'a'*64, b'checksum = "'+b'b'*64)),
                (locked, release_lock.replace(b'name = "gz-assets"\nversion = "2.1.0"', b'name = "gz-assets"\nversion = "2.0.0"')),
                (locked, release_lock.replace(b'name = "gz-assets"', b'name = "unlisted-owned"')),
                (locked, release_lock+b'\n[[package]]\nname = "gz-assets"\nversion = "2.1.0"\n'),
                (locked, release_lock.replace(b'name = "gz-assets"\nversion = "2.1.0"', b'name = "gz-assets"\nversion = "2.1.0"\nsource = "registry+foreign"')),
                (locked, release_lock.replace(b'version = "2.1.0"\n', b'version = "2.1.0"\ndependencies = ["external"]\n', 1)),
                (locked, release_lock.replace(b'name = "gz-assets"\nversion = "2.1.0"\n',
                    b'name = "gz-assets"\nversion = "2.1.0"\ndependencies = ["zip"]\n')),
            ]
            for path, body in cases:
                with self.subTest(path=path.name, change=hashlib.sha256(body).hexdigest()):
                    path.write_bytes(body)
                    self.assertEqual(verify.compiler_input_digest(path), hashlib.sha256(body).hexdigest())
                    with verify.build_cache() as different:
                        self.assertNotEqual(different, original)
                    manifest.write_bytes(release_manifest); locked.write_bytes(release_lock)

    def test_exact_2_2_release_preserves_current_dependency_cache_only(self):
        import hashlib
        baseline_manifest, baseline_lock = self.workspace_version_inputs('2.1.0')
        release_manifest, release_lock = self.workspace_version_inputs('2.2.0')
        old_manifest, _ = self.workspace_version_inputs('2.0.0')
        manifest, locked = self.root/'Cargo.toml', self.root/'Cargo.lock'
        with patch.object(verify, 'WORKSPACE_2_0_CACHE_MANIFEST_SHA256', hashlib.sha256(old_manifest).hexdigest()), \
                patch.object(verify, 'WORKSPACE_2_1_CACHE_LOCK_SHA256', hashlib.sha256(baseline_lock).hexdigest()):
            manifest.write_bytes(baseline_manifest); locked.write_bytes(baseline_lock)
            with verify.build_cache() as prior:
                marker = verify.build_target('coverage-renderer')/'compiler-product'
                marker.write_bytes(b'build product only')
            manifest.write_bytes(release_manifest); locked.write_bytes(release_lock)
            before = [(p.read_bytes(), p.stat().st_ino, p.stat().st_mtime_ns) for p in (manifest, locked)]
            with verify.build_cache() as current:
                self.assertEqual(current, prior)
                self.assertEqual(marker.read_bytes(), b'build product only')
            self.assertEqual(before, [(p.read_bytes(), p.stat().st_ino, p.stat().st_mtime_ns) for p in (manifest, locked)])
            cases = [
                (manifest, release_manifest.replace(b'2.2.0', b'2.3.0')),
                (manifest, release_manifest.replace(b'=1.0.229', b'=1.0.228')),
                (locked, release_lock.replace(b'2.2.0', b'2.2.1')),
                (locked, release_lock.replace(b'name = "gz-assets"\nversion = "2.2.0"', b'name = "gz-assets"\nversion = "2.1.0"')),
                (locked, release_lock.replace(b'name = "gz-assets"\nversion = "2.2.0"', b'name = "gz-assets"\nversion = "2.2.0"\nsource = "registry+foreign"')),
                (locked, release_lock.replace(b'name = "gz-assets"', b'name = "unlisted-owned"')),
                (locked, release_lock+b'\n[[package]]\nname = "gz-assets"\nversion = "2.2.0"\n'),
                (locked, release_lock.replace(b'checksum = "'+b'a'*64, b'checksum = "'+b'b'*64)),
            ]
            for path, body in cases:
                with self.subTest(path=path.name, change=hashlib.sha256(body).hexdigest()):
                    path.write_bytes(body)
                    self.assertEqual(verify.compiler_input_digest(path), hashlib.sha256(body).hexdigest())
                    with verify.build_cache() as altered:
                        self.assertNotEqual(altered, prior)
                    manifest.write_bytes(release_manifest); locked.write_bytes(release_lock)

    def test_warehouse_release_exact_inputs_reuse_storage_but_modified_inputs_do_not(self):
        import hashlib
        # Test the real release inputs, not a caller-supplied digest exemption.
        expected = {
            'Cargo.toml': verify.WORKSPACE_2_0_CACHE_MANIFEST_SHA256,
            'Cargo.lock': verify.WORKSPACE_2_1_CACHE_LOCK_SHA256,
        }
        self.assertEqual(len(verify.WAREHOUSE_RELEASE_CACHE_INPUTS), 8)
        with patch.object(verify, 'ROOT', self.root):
            for name, storage_digest in expected.items():
                original = release_input(name)
                self.assertEqual(verify.WAREHOUSE_RELEASE_CACHE_INPUTS[
                    (name, hashlib.sha256(original).hexdigest())], storage_digest)
                path = self.root/name
                path.write_bytes(original)
                self.assertEqual(verify.compiler_input_digest(path), storage_digest)
                self.assertEqual(path.read_bytes(), original)
                # The current file moves a dependency, so it must not reuse this storage.
                mutations = [(ROOT/name).read_bytes(),
                             original+b'\n# changed input\n',
                             original.replace(b'2.6.0', b'2.6.1', 1)]
                if name == 'Cargo.toml':
                    mutations.append(original.replace(b'version = "1.8.0"', b'version = "1.8.1"', 1))
                else:
                    mutations += [original.replace(b'name = "gz-assets"', b'name = "foreign-assets"', 1),
                                  original+b'\n[[package]]\nname = "gz-assets"\nversion = "2.6.0"\n',
                                  original.replace(b'"zip",', b'"foreign-dependency",', 1)]
                for changed in mutations:
                    with self.subTest(name=name, digest=hashlib.sha256(changed).hexdigest()):
                        self.assertNotEqual(changed, original)
                        path.write_bytes(changed)
                        self.assertEqual(verify.compiler_input_digest(path), hashlib.sha256(changed).hexdigest())

    def test_reuse_is_build_only_contract_policy_is_cargo_owned_and_abi_changes_invalidate(self):
        with verify.build_cache() as first:
            self.assertEqual(verify.build_target("coverage-headless"), first / "coverage-headless")
            self.assertNotEqual(verify.build_target("coverage-headless"), verify.build_target("coverage-renderer"))
        with verify.build_cache() as second:
            self.assertEqual(first, second)
        contract = self.root / "planning/coverage-profiles.json"
        contract.write_text("different current policy; Source admission is a separate gate")
        with verify.build_cache() as current:
            self.assertEqual(current, first)
        for name in ("Cargo.lock", "scripts/rustc-coverage.py"):
            path = self.root / name
            path.write_text(path.read_text() + " changed")
            with verify.build_cache() as current:
                self.assertNotEqual(current, first)
                first = current
        self.assertFalse(list(self.cache.rglob("*.profraw")))
        self.assertFalse(list(self.cache.rglob("result.json")))
        self.assertEqual(os.environ["GZ_VERIFY_BUILD_CACHE"], str(self.cache))

    def test_scene_target_layout_preserves_only_authenticated_compiler_compatibility(self):
        import hashlib
        manifest = self.root / "crates/gz-sim-scene/Cargo.toml"
        manifest.parent.mkdir(parents=True)
        manifest.write_text(SCENE_BASELINE_MANIFEST)
        self.assertEqual(hashlib.sha256(manifest.read_bytes()).hexdigest(),
                         verify.SCENE_MANIFEST_BASELINE_SHA256)
        with verify.build_cache() as original:
            pass
        layout = SCENE_BASELINE_MANIFEST.replace(
            "[package]\n", "[package]\nautotests = false\n", 1) + (
                '\n[[test]]\nname = "standalone"\npath = "tests/standalone.rs"\n'
                '\n[[test]]\nname = "scene_suite_00"\npath = "tests/suites/scene_suite_00.rs"\n')
        for compatible in (layout, "# formatting does not change Cargo semantics\n" + layout):
            manifest.write_text(compatible)
            with verify.build_cache() as current:
                self.assertEqual(current, original)
        incompatible = {
            "dependency": layout.replace('sha2 = "=0.10.9"', 'sha2 = "=0.10.8"'),
            "features": layout.replace('gpu-batch = [', 'gpu-batch = ["another", '),
            "package": layout.replace('name = "gz-sim-scene"', 'name = "different-scene"'),
            "build": layout.replace('[package]\n', '[package]\nbuild = "build.rs"\n'),
            "lib": layout + '\n[lib]\npath = "different.rs"\n',
            "profile": layout + '\n[profile.test]\nopt-level = 2\n',
            "example": layout.replace('name = "gpu_sdf_batch"', 'name = "different_example"'),
            "dev-dependency": layout.replace('tempfile = "=3.25.0"', 'tempfile = "=3.24.0"'),
            "target-dependency": layout.replace('features = ["time"]', 'features = ["process"]'),
            "automatic": layout.replace('autotests = false', 'autotests = true'),
            "missing-automatic": layout.replace('autotests = false\n', ''),
            "harness": layout + 'harness = false\n',
            "required-features": layout + 'required-features = ["gpu-batch"]\n',
            "foreign-path": layout.replace('tests/standalone.rs', '../standalone.rs'),
            "absolute-path": layout.replace('tests/standalone.rs', '/tests/standalone.rs'),
            "duplicate-name": layout.replace('name = "scene_suite_00"', 'name = "standalone"'),
            "duplicate-path": layout.replace('tests/suites/scene_suite_00.rs', 'tests/standalone.rs'),
            "malformed": layout + '\n[broken',
        }
        for label, value in incompatible.items():
            with self.subTest(label=label):
                manifest.write_text(value)
                with verify.build_cache() as current:
                    self.assertNotEqual(current, original)
        manifest.write_text(layout)
        other = self.root / "crates/other/Cargo.toml"
        other.parent.mkdir()
        other.write_text('[package]\nname = "other"\n')
        with verify.build_cache() as current:
            self.assertNotEqual(current, original)
        self.assertEqual(manifest.read_text(), layout)  # No Cargo/Source rewrite.

    def test_restored_compiler_binary_still_runs_fresh_native_checks_and_isolates_incompatible_inputs(self):
        import hashlib
        import json
        import shlex
        source = self.root / "native_cache_control.rs"
        source.write_text(r"""#[cfg(test)]
use std::io::Write;
#[test]
fn every_invocation_runs() {
    assert!(cfg!(debug_assertions), "test optimization must retain debug assertions");
    let maximum = std::hint::black_box(u8::MAX);
    assert!(std::panic::catch_unwind(|| maximum + 1).is_err(),
        "test optimization must retain integer overflow checks");
    assert!(gz_physics_xpbd::numerical_safety());
    assert_eq!(cache_unaffected::identity(), 7);
    let mut witness = std::fs::OpenOptions::new().create(true).append(true)
        .open(std::env::var("GZ_CACHE_NATIVE_WITNESS").unwrap()).unwrap();
    writeln!(witness, "actual native invocation").unwrap();
    assert_ne!(std::env::var("GZ_CACHE_NATIVE_FAIL").as_deref(), Ok("1"),
        "fresh native failure must remain failed despite a restored compiler binary");
}
""")
        (self.root / "Cargo.toml").write_text(
            '[package]\nname = "native-cache-control"\nversion = "0.0.0"\nedition = "2024"\n'
            '[lib]\npath = "native_cache_control.rs"\n'
            '[dependencies]\ngz-physics-xpbd = { path = "crates/gz-physics-xpbd" }\n'
            'cache-unaffected = { path = "crates/cache-unaffected" }\n'
            '[workspace]\nmembers = ["crates/gz-physics-xpbd"]\n'
            'exclude = ["crates/cache-unaffected"]\n')
        unaffected = self.root / "crates/cache-unaffected"
        (unaffected / "src").mkdir(parents=True)
        (unaffected / "Cargo.toml").write_text(
            '[package]\nname = "cache-unaffected"\nversion = "0.0.0"\nedition = "2024"\n')
        (unaffected / "src/lib.rs").write_text("pub fn identity() -> u8 { 7 }\n")
        numerical = self.root / "crates/gz-physics-xpbd"
        (numerical / "src").mkdir(parents=True)
        (numerical / "Cargo.toml").write_text(
            '[package]\nname = "gz-physics-xpbd"\nversion = "2.6.0"\nedition = "2024"\n')
        (numerical / "src/lib.rs").write_text(r'''pub fn numerical_safety() -> bool {
    assert!(cfg!(debug_assertions), "numerical override must retain debug assertions");
    let maximum = std::hint::black_box(u8::MAX);
    std::panic::catch_unwind(|| maximum + 1).is_err()
}
#[test]
fn numerical_safety_is_retained() { assert!(numerical_safety()); }
''')
        (self.root / "Cargo.lock").write_text(
            'version = 4\n[[package]]\nname = "cache-unaffected"\nversion = "0.0.0"\n'
            '[[package]]\nname = "gz-physics-xpbd"\nversion = "2.6.0"\n'
            '[[package]]\nname = "native-cache-control"\nversion = "0.0.0"\n'
            'dependencies = ["cache-unaffected", "gz-physics-xpbd"]\n')
        (self.root / "rust-toolchain.toml").write_text('[toolchain]\nchannel = "1.97.1"\n')
        (self.root / ".cargo/config.toml").write_text("# No external dependencies.\n")
        contract_path = self.root / "planning/coverage-profiles.json"
        current_contract = (ROOT / "planning/coverage-profiles.json").read_bytes()
        # Reconstruct the historical ABI-salt bytes independently of the
        # current workspace version; never rewrite the retained snapshot/salt.
        legacy_contract = current_contract.replace(b'      "gz-physics-xpbd:2.6.0": 2,\n', b'')
        legacy_contract = legacy_contract.replace(b'"gz-rapier3d-f64:', b'"rapier3d-f64:')
        for package in (b'gz-physics-rapier', b'gz-physics-multifidelity'):
            legacy_contract = legacy_contract.replace(package+b':2.6.0', package+b':1.2.0')
        self.assertNotEqual(legacy_contract, current_contract)
        self.assertEqual(hashlib.sha256(legacy_contract).hexdigest(), verify.COVERAGE_CACHE_ABI_SHA256)
        contract_path.write_bytes(legacy_contract)
        legacy_policy = dict(verify.TEST_PACKAGE_OPT_LEVELS)
        del legacy_policy["gz-physics-xpbd:2.6.0"]
        manifest = self.root / "crates/fixture/Cargo.toml"
        manifest.parent.mkdir(parents=True)
        manifest.write_text("fixture manifest input")
        witness = self.root / "native-invocations"
        with patch.object(verify, "TEST_PACKAGE_OPT_LEVELS", legacy_policy), verify.build_cache() as admitted:
            # Reconstruct the previous key from its actual contract bytes. The
            # salt must preserve this identity, not merely produce any warm key.
            inputs = [self.root / name for name in ("Cargo.toml", "Cargo.lock", "rust-toolchain.toml",
                ".cargo/config.toml", "scripts/rustc-coverage.py", "planning/coverage-profiles.json")]
            inputs += sorted((self.root / "crates").glob("*/Cargo.toml"))
            legacy_identity = {"lane_layout": 2, "compiler": "rustc fixture", "platform": sys.platform,
                "inputs": {str(p.relative_to(self.root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs},
                "flags": {k: v for k, v in os.environ.items()
                    if k.startswith(("CARGO_PROFILE_", "RUSTFLAGS", "CARGO_ENCODED_RUSTFLAGS"))
                    or k in ("CARGO_INCREMENTAL", "RUSTC", "RUSTC_WRAPPER", "RUSTUP_TOOLCHAIN")}}
            self.assertEqual(admitted.name, hashlib.sha256(json.dumps(legacy_identity, sort_keys=True).encode()).hexdigest())
            target = verify.build_target("coverage-renderer")
            compile_environment = dict(os.environ, RUSTUP_TOOLCHAIN="1.97.1",
                CARGO_TARGET_DIR=str(target), CARGO_INCREMENTAL="0",
                CARGO_PROFILE_TEST_OPT_LEVEL="1", CARGO_PROFILE_TEST_DEBUG="0",
                CARGO_PROFILE_TEST_DEBUG_ASSERTIONS="true", CARGO_PROFILE_TEST_OVERFLOW_CHECKS="true",
                CARGO_PROFILE_TEST_CODEGEN_UNITS=str(verify.TEST_CODEGEN_UNITS),
                CARGO_TERM_COLOR="never", CARGO_CACHE_AUTO_CLEAN_FREQUENCY="never",
                RUSTFLAGS="-C instrument-coverage")
            for name in ("CARGO_ENCODED_RUSTFLAGS", "RUSTC", "CARGO_BUILD_RUSTC",
                         "RUSTC_WRAPPER", "RUSTC_WORKSPACE_WRAPPER"):
                compile_environment.pop(name, None)
            build = owner.call(["cargo", "test", "--offline", "--locked", "--no-run",
                                "--workspace", "--message-format=json", "--verbose", "--verbose",
                                "--jobs", "1", *verify.test_profile_config()],
                               cwd=self.root, env=compile_environment, text=True,
                               capture_output=True, check=True, timeout=30, termination_grace=1)
            events = [json.loads(line) for line in build.stdout.splitlines() if line.startswith("{")]
            self.assertEqual(events[-1], {"reason": "build-finished", "success": True})
            artifacts = [row for row in events if row.get("reason") == "compiler-artifact"
                         and row.get("executable") and row["profile"]["test"]]
            self.assertEqual(len(artifacts), 2)
            unaffected_first, = [row for row in events if row.get("reason") == "compiler-artifact"
                and row["target"]["name"] == "cache_unaffected"]
            unaffected_binary = Path(unaffected_first["filenames"][0])
            unaffected_card = (unaffected_binary.stat().st_ino,
                              hashlib.sha256(unaffected_binary.read_bytes()).hexdigest())
            metadata = owner.call(["cargo", "metadata", "--offline", "--locked", "--format-version=1"],
                                  cwd=self.root, env=compile_environment, text=True,
                                  capture_output=True, check=True, timeout=15, termination_grace=1)
            packages = verify.test_package_profiles(json.loads(metadata.stdout))
            verify.check_test_artifact_profiles(artifacts, packages)
            self.assertEqual({packages[a["package_id"]]["name"]: a["profile"]["opt_level"]
                              for a in artifacts}, {"native-cache-control": "1", "gz-physics-xpbd": "1"})
            # Cargo's profile JSON omits CGUs. Bind the actual rustc command,
            # rather than inventing a compiler-artifact metadata field.
            invocations = [shlex.split(line.split("`", 1)[1].rsplit("`", 1)[0])
                           for line in build.stderr.splitlines()
                           if "Running `" in line and "--crate-name " in line]
            tests = {args[args.index("--crate-name") + 1]: args for args in invocations if "--test" in args}
            self.assertEqual(set(tests), {"native_cache_control", "gz_physics_xpbd"})
            for name, level in (("native_cache_control", 1), ("gz_physics_xpbd", 1)):
                args = tests[name]
                flags = [args[i + 1] for i, arg in enumerate(args[:-1]) if arg == "-C"]
                self.assertIn("codegen-units=16", flags)
                self.assertIn(f"opt-level={level}", flags)
            artifact, = [a for a in artifacts if packages[a["package_id"]]["name"] == "native-cache-control"]
            binary = Path(artifact["executable"])
            self.assertTrue(binary.resolve().is_relative_to(target))
            binary_cards = {a["executable"]: (Path(a["executable"]).stat().st_ino,
                            hashlib.sha256(Path(a["executable"]).read_bytes()).hexdigest()) for a in artifacts}
            identity = binary.stat()
            digest = hashlib.sha256(binary.read_bytes()).hexdigest()
            first = self.root / "native-first"
            first.mkdir()
            environment = dict(os.environ, GZ_CACHE_NATIVE_WITNESS=str(witness),
                GZ_CACHE_NATIVE_FAIL="0", LLVM_PROFILE_FILE=str(first / "native-%p.profraw"))
            result = owner.run([str(binary), "--exact", "every_invocation_runs", "--nocapture"],
                cwd=self.root, env=environment, directory=first, label="test", timeout=15,
                output_limit=1024**2)
            self.assertEqual(result.returncode, 0)
            self.assertIn("test result: ok. 1 passed; 0 failed;", result.stdout)
            numerical_binary, = [a["executable"] for a in artifacts
                                 if packages[a["package_id"]]["name"] == "gz-physics-xpbd"]
            numerical_result = owner.run([numerical_binary, "--exact", "numerical_safety_is_retained", "--nocapture"],
                cwd=self.root, env=environment, directory=first, label="numerical", timeout=15,
                output_limit=1024**2)
            self.assertEqual(numerical_result.returncode, 0)
            self.assertIn("test result: ok. 1 passed; 0 failed;", numerical_result.stdout)
            self.assertTrue(any(path.stat().st_size for path in first.glob("*.profraw")))
        # Outer workflow recipe changes may restore compiler products, but
        # never qualification status. Cargo must apply the changed package
        # profile inside the retained compiler namespace.
        workflow = self.root / ".github/workflows/ci.yml"
        workflow.parent.mkdir(parents=True)
        workflow.write_text("changed workflow-only recipe")
        contract_path.write_bytes(current_contract)
        with verify.build_cache() as restored:
            self.assertEqual(restored, admitted)
            same_binary = verify.build_target("coverage-renderer") / "debug/deps" / binary.name
            self.assertEqual(same_binary.stat().st_ino, identity.st_ino)
            self.assertEqual(hashlib.sha256(same_binary.read_bytes()).hexdigest(), digest)
            for name, expected in binary_cards.items():
                retained = restored / Path(name).relative_to(admitted)
                self.assertEqual((retained.stat().st_ino, hashlib.sha256(retained.read_bytes()).hexdigest()), expected)
            rebuilt = owner.call(["cargo", "test", "--offline", "--locked", "--no-run", "--workspace",
                                  "--message-format=json", "--verbose", "--verbose", *verify.test_profile_config()],
                                 cwd=self.root, env=compile_environment, text=True,
                                 capture_output=True, check=True, timeout=30, termination_grace=1)
            rebuilt_events = [json.loads(line) for line in rebuilt.stdout.splitlines() if line.startswith("{")]
            self.assertEqual(rebuilt_events[-1], {"reason": "build-finished", "success": True})
            current_packages = verify.test_package_profiles(json.loads(metadata.stdout))
            current_artifacts = [row for row in rebuilt_events if row.get("reason") == "compiler-artifact"
                                 and row.get("executable") and row["profile"]["test"]]
            verify.check_test_artifact_profiles(current_artifacts, current_packages)
            numerical_current, = [row for row in current_artifacts
                if current_packages[row["package_id"]]["name"] == "gz-physics-xpbd"]
            self.assertEqual(numerical_current["profile"]["opt_level"], "2")
            self.assertIs(numerical_current["fresh"], False)
            current_invocations = [shlex.split(line.split("`", 1)[1].rsplit("`", 1)[0])
                for line in rebuilt.stderr.splitlines() if "Running `" in line and "--crate-name gz_physics_xpbd " in line]
            numerical_invocation, = [args for args in current_invocations if "--test" in args]
            numerical_flags = [numerical_invocation[i + 1] for i, arg in enumerate(numerical_invocation[:-1]) if arg == "-C"]
            self.assertIn("codegen-units=16", numerical_flags)
            self.assertIn("opt-level=2", numerical_flags)
            unaffected_current, = [row for row in rebuilt_events if row.get("reason") == "compiler-artifact"
                and current_packages[row["package_id"]]["name"] == "cache-unaffected"]
            self.assertIs(unaffected_current["fresh"], True)
            self.assertEqual(unaffected_current["profile"]["opt_level"], "1")
            self.assertEqual((unaffected_binary.stat().st_ino,
                              hashlib.sha256(unaffected_binary.read_bytes()).hexdigest()), unaffected_card)
            current_root, = [row for row in current_artifacts
                if current_packages[row["package_id"]]["name"] == "native-cache-control"]
            same_binary = Path(current_root["executable"])
            second = self.root / "native-second"
            second.mkdir()
            environment = dict(os.environ, GZ_CACHE_NATIVE_WITNESS=str(witness),
                GZ_CACHE_NATIVE_FAIL="1", LLVM_PROFILE_FILE=str(second / "native-%p.profraw"))
            passed = owner.run([str(same_binary), "--exact", "every_invocation_runs", "--nocapture"],
                cwd=self.root, env=dict(environment, GZ_CACHE_NATIVE_FAIL="0"), directory=second,
                label="current-policy-pass", timeout=15, output_limit=1024**2)
            self.assertEqual(passed.returncode, 0)
            self.assertIn("test result: ok. 1 passed; 0 failed;", passed.stdout)
            pass_raw = {path for path in second.glob("*.profraw") if path.stat().st_size}
            self.assertTrue(pass_raw)
            result = owner.run([str(same_binary), "--exact", "every_invocation_runs", "--nocapture"],
                cwd=self.root, env=environment, directory=second, label="test", timeout=15,
                output_limit=1024**2)
            self.assertEqual(result.returncode, 101)
            self.assertIn("test result: FAILED. 0 passed; 1 failed;", result.stdout)
            self.assertTrue({path for path in second.glob("*.profraw") if path.stat().st_size} - pass_raw)
        self.assertEqual(witness.read_text().splitlines(), ["actual native invocation"] * 3)
        self.assertFalse(list(self.cache.rglob("*.profraw")))
        self.assertFalse(list(self.cache.rglob("result.json")))
        for name in ("Cargo.toml", "Cargo.lock", ".cargo/config.toml",
                     "scripts/rustc-coverage.py",
                     "crates/gz-physics-xpbd/Cargo.toml",
                     "crates/fixture/Cargo.toml"):
            path = self.root / name
            original = path.read_bytes()
            try:
                path.write_bytes(original + b" incompatible namespace input")
                with verify.build_cache() as different:
                    self.assertNotEqual(different, admitted, name)
                    self.assertFalse((verify.build_target("coverage-renderer") / "debug/deps" / binary.name).exists())
            finally:
                path.write_bytes(original)
        for name in ("RUSTFLAGS", "CARGO_ENCODED_RUSTFLAGS", "CARGO_PROFILE_TEST_OPT_LEVEL",
                     "CARGO_PROFILE_TEST_CODEGEN_UNITS",
                     "RUSTC_WRAPPER", "RUSTUP_TOOLCHAIN"):
            with self.subTest(flag=name), patch.dict(os.environ, {name: "incompatible-fixture-value"}):
                with verify.build_cache() as different:
                    self.assertNotEqual(different, admitted)
                    self.assertFalse((verify.build_target("coverage-renderer") / "debug/deps" / binary.name).exists())
        with patch.object(verify, "run", return_value=subprocess.CompletedProcess([], 0, "different rustc ABI")):
            with verify.build_cache() as different:
                self.assertNotEqual(different, admitted)
                self.assertFalse((verify.build_target("coverage-renderer") / "debug/deps" / binary.name).exists())
        with patch.object(verify.sys, "platform", "different-platform"):
            with verify.build_cache() as different:
                self.assertNotEqual(different, admitted)
                self.assertFalse((verify.build_target("coverage-renderer") / "debug/deps" / binary.name).exists())
        self.assertEqual((unaffected_binary.stat().st_ino,
                          hashlib.sha256(unaffected_binary.read_bytes()).hexdigest()), unaffected_card)

    def test_writable_digest_and_build_lanes_or_nondirectories_are_refused(self):
        with verify.build_cache() as cache:
            first = cache
        first.chmod(0o777)
        with self.assertRaisesRegex(ValueError, "unsafe"):
            with verify.build_cache():
                self.fail("writable digest was accepted")
        first.chmod(0o700)
        with verify.build_cache() as cache:
            lane = cache / "coverage-headless"
            lane.mkdir(mode=0o700)
            lane.chmod(0o777)
            with self.assertRaisesRegex(ValueError, "unsafe"):
                verify.build_target("coverage-headless")
            lane.rmdir()
            lane.write_text("not a directory")
            with self.assertRaisesRegex(ValueError, "unsafe"):
                verify.build_target("coverage-headless")

    def test_ordinary_lane_symlink_cannot_escape_cache_admission(self):
        with verify.build_cache() as cache:
            selected = cache
        # build_cache now creates this private lane; remove only our empty
        # fixture directory before installing the original unsafe-path control.
        (selected / "ordinary").rmdir()
        (selected / "ordinary").symlink_to(self.root, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, "canonical"):
            with verify.build_cache():
                self.fail("ordinary symlink escaped admission")
        self.assertEqual(os.environ["GZ_VERIFY_BUILD_CACHE"], str(self.cache))

    def test_fresh_lanes_are_private_under_group_write_umask_and_repeat_without_repair(self):
        previous = os.umask(0o002)
        try:
            with self.assertRaisesRegex(ValueError, "not been admitted"):
                verify.build_target("ordinary")
            self.assertFalse(self.cache.exists())
            with verify.build_cache() as cache:
                lanes = [verify.build_target(name) for name in
                         ("ordinary", "wrappers", "production-coverage-audit",
                          "coverage-headless", "coverage-renderer")]
                for lane in lanes:
                    self.assertEqual(lane.parent, cache)
                    self.assertEqual(lane.stat().st_mode & 0o777, 0o700)
                    self.assertEqual(lane.stat().st_uid, os.getuid())
                product = lanes[-1] / "retained-build-product"
                product.write_bytes(b"compiler product, not verification evidence")
                identity = lanes[-1].stat()
                self.assertEqual(verify.build_target("coverage-renderer"), lanes[-1])
                self.assertEqual(lanes[-1].stat().st_ino, identity.st_ino)
                lanes[-1].chmod(0o775)
                with self.assertRaisesRegex(ValueError, "unsafe"):
                    verify.build_target("coverage-renderer")
                self.assertEqual(lanes[-1].stat().st_mode & 0o777, 0o775)
                self.assertEqual(product.read_bytes(), b"compiler product, not verification evidence")
                # Preserve the rejected directory; another safe lane still reuses
                # its exact existing inode without permission normalization.
                safe = lanes[0].stat()
                self.assertEqual(verify.build_target("ordinary"), lanes[0])
                self.assertEqual(lanes[0].stat().st_ino, safe.st_ino)
        finally:
            os.umask(previous)

    def test_layout_v2_preserves_the_old_unsafe_cache_instead_of_repairing_it(self):
        import hashlib
        import json
        inputs = [self.root / name for name in
                  ("Cargo.toml", "Cargo.lock", "rust-toolchain.toml", ".cargo/config.toml",
                   "scripts/rustc-coverage.py", "planning/coverage-profiles.json")]
        # This is the retained v1 fingerprint, deliberately lacking lane_layout.
        # Creating a bad old product must neither poison nor be silently repaired
        # by the newly versioned layout's fresh compiler-product namespace.
        legacy_identity = {"compiler": "rustc fixture", "platform": sys.platform,
                           "inputs": {str(path.relative_to(self.root)):
                                      hashlib.sha256(path.read_bytes()).hexdigest() for path in inputs},
                           "flags": {key: value for key, value in os.environ.items()
                                     if key.startswith(("CARGO_PROFILE_", "RUSTFLAGS", "CARGO_ENCODED_RUSTFLAGS"))
                                     or key in ("CARGO_INCREMENTAL", "RUSTC", "RUSTC_WRAPPER", "RUSTUP_TOOLCHAIN")}}
        legacy = self.cache / hashlib.sha256(json.dumps(legacy_identity, sort_keys=True).encode()).hexdigest()
        self.cache.mkdir(mode=0o700)
        legacy.mkdir(mode=0o700)
        bad = legacy / "ordinary"
        bad.mkdir(mode=0o700)
        bad.chmod(0o775)
        original = bad / "old-product"
        original.write_bytes(b"preserved v1 bytes")
        original_identity = bad.stat()
        with verify.build_cache() as current:
            self.assertNotEqual(current, legacy)
            self.assertEqual(verify.build_target("ordinary").stat().st_mode & 0o777, 0o700)
        with verify.build_cache() as repeated:
            self.assertEqual(repeated, current)
        self.assertEqual(bad.stat().st_ino, original_identity.st_ino)
        self.assertEqual(bad.stat().st_mode & 0o777, 0o775)
        self.assertEqual(original.read_bytes(), b"preserved v1 bytes")

    def test_entry_pins_toolchain_before_cache_compiler_observation(self):
        from contextlib import contextmanager
        observed = []
        @contextmanager
        def admission():
            observed.append(os.environ.get("RUSTUP_TOOLCHAIN"))
            yield self.cache
        with patch.dict(os.environ, {"RUSTUP_TOOLCHAIN": "wrong-toolchain"}), \
                patch.object(verify, "build_cache", side_effect=admission), \
                patch.object(verify, "supervise_budget"):
            os.environ.pop("GZ_VERIFY_BUDGET_CHILD", None)
            verify.budgeted_main()
        self.assertEqual(observed, ["1.97.1"])

    def test_busy_cache_and_symlinked_root_or_lane_fail_closed(self):
        with verify.build_cache():
            with self.assertRaisesRegex(ValueError, "busy"):
                # A distinct open description cannot bypass the held owner lock.
                with patch.dict(os.environ, {"GZ_VERIFY_BUILD_CACHE": str(self.cache)}):
                    with verify.build_cache():
                        self.fail("busy cache was accepted")
        link = self.cache.parent / "alias"
        link.symlink_to(self.cache, target_is_directory=True)
        with patch.dict(os.environ, {"GZ_VERIFY_BUILD_CACHE": str(link)}):
            with self.assertRaisesRegex(ValueError, "canonical"):
                with verify.build_cache():
                    self.fail("symlink cache was accepted")
        with verify.build_cache() as cache:
            (cache / "coverage-headless").symlink_to(self.root, target_is_directory=True)
            with self.assertRaisesRegex(ValueError, "canonical"):
                verify.build_target("coverage-headless")


if __name__ == "__main__":
    unittest.main()
