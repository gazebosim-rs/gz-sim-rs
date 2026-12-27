# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
import importlib.util
import json
import math
import re
import subprocess
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET
from unittest.mock import patch

SPEC = importlib.util.spec_from_file_location("qualify_rapier", Path(__file__).resolve().parents[1] / "scripts/qualify-rapier-runtime.py")
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class DisabledBackendProof(unittest.TestCase):
    def setUp(self):
        self.root = Path("/source")

    def test_native_feature_or_package_cannot_masquerade_as_a_reduced_build(self):
        for name, features in [("gz_sim_scene", ["native-backends"]),
                               ("gz_physics_dart", []), ("gz_physics_mujoco", [])]:
            event = {"reason": "compiler-artifact", "target": {"name": name}, "features": features}
            with self.assertRaises(ValueError):
                MODULE.checked_artifacts([event], Path("/target"))

    def test_missing_actual_test_objects_are_not_configuration_evidence(self):
        with self.assertRaises(ValueError):
            MODULE.checked_artifacts([], Path("/target"))

    def test_each_owning_crate_test_executable_is_required(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            target = root / "target"
            target.mkdir()
            events = []
            for name, source in MODULE.EXECUTABLE_SOURCES.items():
                binary = target / name
                binary.write_bytes(b"metadata fixture, not executable evidence")
                events.append({"reason": "compiler-artifact", "features": [],
                               "executable": str(binary),
                               "target": {"name": name, "src_path": str(root / source),
                                          "kind": ["bin" if name == "gz-sim-rs" else "test"]}})
            for name, source in MODULE.CPU_COMPANIONS.items():
                sibling = target / name
                sibling.write_bytes(b"compiler artifact fixture")
                events.append({"reason": "compiler-artifact", "features": [], "executable": str(sibling),
                               "profile": {"test": False}, "target": {"name": name,
                               "kind": ["bin"], "src_path": str(root / source)}})
            with patch.object(MODULE, "ROOT", root):
                self.assertEqual(len(MODULE.checked_artifacts(events, target)), 3)
                for missing in MODULE.EXECUTABLE_SOURCES:
                    with self.subTest(missing=missing), self.assertRaises(ValueError):
                        MODULE.checked_artifacts(
                            [event for event in events if event["target"]["name"] != missing], target)

    def test_rgb_requires_every_named_case_without_failure_or_skip(self):
        self.assertEqual(MODULE.RGB_TESTS[:9], [
            "camera_worker_flag_requires_server_mode",
            "no_configured_camera_never_starts_the_operator_worker",
            "admitted_rgb_camera_without_image_interest_keeps_its_worker_lazy",
            "camera_worker_and_calibration_errors_fail_before_a_successful_run",
            "camera_and_server_use_distinct_listeners_and_release_the_fixed_server_address",
            "camera_owner_shuts_down_when_viewer_setup_fails_and_its_listener_can_be_reused",
            "configured_camera_without_zenoh_config_uses_the_default_network_lazily",
            "actual_image_interest_bounds_silent_worker_backpressure_and_propagates_spawn_failure",
            "admitted_depth_camera_without_image_interest_keeps_its_worker_lazy",
        ])
        new_case = "cli_two_camera_path_preserves_single_and_headless_refusal"
        self.assertEqual(MODULE.RGB_TESTS[9:10], [new_case])
        self.assertEqual(len(MODULE.RGB_TESTS), 28)
        self.assertEqual(len(set(MODULE.RGB_TESTS)), 28)
        lines = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS)
        summary = f"\ntest result: ok. {len(MODULE.RGB_TESTS)} passed; 0 failed; 0 ignored;"
        MODULE.require_rgb_tests(lines + summary)
        for wrong in [lines.replace("test " + MODULE.RGB_TESTS[0] + " ... ok", ""),
                      (lines + summary).replace("0 ignored", "1 ignored")]:
            with self.assertRaises(ValueError):
                MODULE.require_rgb_tests(wrong if "test result:" in wrong else wrong + summary)
        old_only = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS[:9])
        for wrong in [
            lines.replace("test " + new_case + " ... ok", "") + summary,
            old_only + "\ntest result: ok. 9 passed; 0 failed; 0 ignored;",
            old_only + "\ntest " + new_case + " ... ignored"
            + "\ntest result: ok. 9 passed; 0 failed; 1 ignored;",
            lines + summary + summary,
        ]:
            with self.subTest(stdout=wrong), self.assertRaises(ValueError):
                MODULE.require_rgb_tests(wrong)

    def test_rgb_registry_matches_every_actual_cli_integration_case(self):
        source = (MODULE.ROOT / MODULE.RGB_SOURCES["rgb_camera"]).read_text()
        actual = re.findall(r"#\[test\]\s+(?:#\[[^\n]*\]\s+)*fn (\w+)\(", source)
        self.assertEqual(len(actual), 25)
        self.assertIn('#[path = "../../gz-camera-output/tests/support/isolated_camera.rs"]\nmod isolation;', source)
        helper = (MODULE.ROOT / "crates/gz-camera-output/tests/support/isolated_camera.rs").read_text()
        helper_tests = re.findall(r"#\[test\]\s+(?:#\[[^\n]*\]\s+)*fn (\w+)\(", helper)
        self.assertEqual(len(helper_tests), 3)
        actual += ["isolation::tests::" + name for name in helper_tests]
        self.assertEqual(len(actual), 28)
        self.assertEqual(len(set(actual)), len(actual))
        self.assertEqual(set(MODULE.RGB_TESTS), set(actual))
        rows = ["test " + name + " ... ok\n" for name in MODULE.RGB_TESTS]
        summary = "test result: ok. 28 passed; 0 failed; 0 ignored;\n"
        MODULE.require_rgb_tests("".join(rows) + summary)
        # A top-level-only census must never omit any included helper case,
        # accept an ignored/failed helper or replace it with another named row.
        for case in MODULE.RGB_TESTS[25:]:
            rest = "".join(row for row in rows if row != "test " + case + " ... ok\n")
            for bad in [rest + summary,
                        rest + "test result: ok. 27 passed; 0 failed; 0 ignored;\n",
                        rest + "test " + case + " ... ignored\n"
                        + "test result: ok. 27 passed; 0 failed; 1 ignored;\n",
                        rest + "test " + case + " ... FAILED\n"
                        + "test result: FAILED. 27 passed; 1 failed; 0 ignored;\n",
                        rest + rows[0] + summary]:
                with self.subTest(case=case, stdout=bad), self.assertRaises(ValueError):
                    MODULE.require_rgb_tests(bad)

    def test_camera_port_registry_requires_each_new_control_once_and_exact_current_summary(self):
        controls = [
            "camera_listener_port_selection_preserves_inclusive_bounds_and_distinctness",
            "camera_listener_port_selection_refuses_malformed_and_insufficient_ranges",
            "camera_listener_reservations_exclude_automatic_sources_and_release_exact_addresses",
        ]
        self.assertEqual(MODULE.RGB_TESTS[21:24], controls)
        self.assertEqual(len(MODULE.RGB_TESTS), 28)
        self.assertEqual(len(set(MODULE.RGB_TESTS)), 28)
        rows = ["test " + name + " ... ok\n" for name in MODULE.RGB_TESTS]
        summary = "test result: ok. 28 passed; 0 failed; 0 ignored;\n"
        MODULE.require_rgb_tests("".join(rows) + summary)
        for index, case in enumerate(controls, start=21):
            row = rows[index]
            rest = rows[:index] + rows[index + 1:]
            for bad in [
                "".join(rest) + summary,
                "".join(rest) + "test result: ok. 27 passed; 0 failed; 0 ignored;\n",
                "".join(rows) + row + summary,
                "".join(rest) + rows[21 + (index - 20) % 3] + summary,
                "".join(rest) + row.replace(" ... ok", " ... ignored") + summary,
                "".join(rest) + row.replace(" ... ok", " ... ignored")
                + "test result: ok. 27 passed; 0 failed; 1 ignored;\n",
                "".join(rest) + row.replace(" ... ok", " ... FAILED") + summary,
                "".join(rest) + row.replace(" ... ok", " ... FAILED")
                + "test result: FAILED. 27 passed; 1 failed; 0 ignored;\n",
            ]:
                with self.subTest(case=case, stdout=bad), self.assertRaises(ValueError):
                    MODULE.require_rgb_tests(bad)
        # A formerly complete registry or its old summary cannot qualify the
        # expanded actual Rust suite, even if every emitted row says ok.
        former_summary = "test result: ok. 21 passed; 0 failed; 0 ignored;\n"
        for bad in ["".join(rows[:21]) + former_summary,
                    "".join(rows[:21]) + summary,
                    "".join(rows) + former_summary,
                    "".join(rows) + summary + summary]:
            with self.subTest(stdout=bad), self.assertRaises(ValueError):
                MODULE.require_rgb_tests(bad)

    def test_rgbd_registry_requires_new_lazy_case_and_retains_all_prior_twenty_four(self):
        case = "synchronized_rgbd_cli_runs_both_modes_lazily_and_rejects_invalid_families_before_io"
        self.assertEqual(MODULE.RGB_TESTS[24:25], [case])
        self.assertEqual(len(MODULE.RGB_TESTS), 28)
        self.assertEqual(len(set(MODULE.RGB_TESTS)), 28)
        rows = ["test " + name + " ... ok\n" for name in MODULE.RGB_TESTS]
        old = "".join(rows[:24] + rows[25:])
        selected = rows[24]
        summary = "test result: ok. 28 passed; 0 failed; 0 ignored;\n"
        MODULE.require_rgb_tests(old + selected + summary)
        for bad in [
            old + "test result: ok. 27 passed; 0 failed; 0 ignored;\n",
            old + summary,
            old + selected.replace(" ... ok", " ... ignored") + summary,
            old + selected.replace(" ... ok", " ... ignored")
            + "test result: ok. 27 passed; 0 failed; 1 ignored;\n",
            old + selected.replace(" ... ok", " ... FAILED") + summary,
            old + selected.replace(" ... ok", " ... FAILED")
            + "test result: FAILED. 27 passed; 1 failed; 0 ignored;\n",
            old + selected + selected + summary,
            old + "test unexpected_case ... ok\n" + summary,
            old + rows[0] + summary,
            "".join(rows[1:]) + selected + summary,
            old + selected + summary + summary,
        ]:
            with self.subTest(stdout=bad), self.assertRaises(ValueError):
                MODULE.require_rgb_tests(bad)

    def test_listener_only_registry_requires_fifteenth_case_and_exact_summary(self):
        case = "listener_only_camera_cli_delivers_info_on_the_world_peer_without_a_worker"
        self.assertEqual(MODULE.RGB_TESTS[14:15], [case])
        self.assertEqual(MODULE.RGB_TESTS[10:14], [
            "cli_sphere_rgb_keeps_worker_lazy_and_depth_and_owner_refusals",
            "cli_ellipsoid_rgb_keeps_worker_lazy_and_depth_and_owner_refusals",
            "cli_primitive_depth_keeps_all_static_poses_and_worker_lazy_without_demand",
            "cli_two_depth_cameras_keep_workers_lazy_and_refuse_unowned_or_too_many_cameras",
        ])
        old = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS[:14]) + "\n"
        full = old + "test " + case + " ... ok\n"
        full += "".join("test " + name + " ... ok\n" for name in MODULE.RGB_TESTS[15:])
        summary = "test result: ok. 28 passed; 0 failed; 0 ignored;\n"
        MODULE.require_rgb_tests(full + summary)
        complement = "\n".join("test " + name + " ... ok"
                               for name in MODULE.RGB_TESTS if name != case) + "\n"
        current_bad = [
            complement + "test result: ok. 16 passed; 0 failed; 0 ignored;\n",
            complement + summary,
            complement + "test " + case + " ... FAILED\n"
            + "test result: FAILED. 16 passed; 1 failed; 0 ignored;\n",
            complement + "test " + case + " ... ignored\n"
            + "test result: ok. 16 passed; 0 failed; 1 ignored;\n",
            complement + "test unexpected_case ... ok\n" + summary,
            complement + "test " + MODULE.RGB_TESTS[0] + " ... ok\n" + summary,
        ]
        for stdout in [
            old + "test result: ok. 14 passed; 0 failed; 0 ignored;\n",
            old + summary,
            full + "test result: ok. 14 passed; 0 failed; 0 ignored;\n",
            old + "test " + case + " ... FAILED\n"
            + "test result: FAILED. 14 passed; 1 failed; 0 ignored;\n",
            old + "test " + case + " ... ignored\n"
            + "test result: ok. 14 passed; 0 failed; 1 ignored;\n",
            full + "test unexpected_case ... ok\n"
            + "test result: ok. 28 passed; 0 failed; 0 ignored;\n",
        ] + current_bad:
            with self.subTest(stdout=stdout), self.assertRaises(ValueError):
                MODULE.require_rgb_tests(stdout)

    def test_native_off_companion_rejects_a_replaced_or_duplicate_cargo_target(self):
        self.assertEqual(MODULE.CPU_COMPANIONS["gz-sim-warehouse"],
                         "crates/gz-sim-cli/src/bin/gz-sim-warehouse.rs")
        self.assertEqual(MODULE.CPU_COMPANIONS["gz-sim-wheel-course"],
                         "crates/gz-sim-cli/src/bin/gz-sim-wheel-course.rs")
        target = self.root / "target" / "private"
        events = [{"reason": "compiler-artifact", "features": [], "executable": str(target / name),
                   "profile": {"test": False}, "target": {"name": name, "kind": ["bin"],
                   "src_path": str(self.root / source)}} for name, source in MODULE.CPU_COMPANIONS.items()]
        self.assertEqual(set(MODULE.native_off_companions(events, self.root, target)), set(MODULE.CPU_COMPANIONS))
        for i, event in enumerate(events):
            siblings = events[:i] + events[i + 1:]
            for wrong in [[], [event, event], [{**event, "executable": "/outside/companion"}],
                          [{**event, "profile": {"test": True}}], [{**event, "features": ["rgb-camera"]}],
                          [{**event, "target": {**event["target"], "src_path": str(self.root / "wrong.rs")}}]]:
                with self.subTest(name=event["target"]["name"], wrong=wrong), self.assertRaises(ValueError):
                    MODULE.native_off_companions(siblings + wrong, self.root, target)

    def test_rgb_executables_bind_feature_source_and_the_tested_pair_and_companion(self):
        target = Path("/source/target/rapier-rgb-fixture")
        events = [{"reason": "compiler-artifact", "features": ["rgb-camera"],
                   "executable": str(target / name), "profile": {"test": name == "rgb_camera"},
                   "target": {"name": name, "src_path": str(self.root / source),
                              "kind": ["test" if name == "rgb_camera" else "bin"]}}
                  for name, source in MODULE.RGB_CARGO_SOURCES.items()]
        self.assertEqual(set(MODULE.rgb_artifacts(events, self.root, target)), set(MODULE.RGB_SOURCES))
        for missing in MODULE.RGB_CARGO_SOURCES:
            with self.assertRaises(ValueError):
                MODULE.rgb_artifacts([event for event in events if event["target"]["name"] != missing], self.root, target)
        for features in [[], ["native-backends", "rgb-camera"]]:
            with self.assertRaises(ValueError):
                MODULE.rgb_artifacts([{**events[0], "features": features}, *events[1:]], self.root, target)
        wrong = {**events[0], "target": {**events[0]["target"], "src_path": "/other/main.rs"}}
        with self.assertRaises(ValueError):
            MODULE.rgb_artifacts([wrong, *events[1:]], self.root, target)

        for sibling in (event for event in events if event["target"]["name"] in MODULE.CPU_COMPANIONS):
            rest = [event for event in events if event is not sibling]
            for bad in [{**sibling, "profile": {"test": True}},
                        {**sibling, "target": {**sibling["target"], "kind": ["test"]}},
                        {**sibling, "target": {**sibling["target"], "src_path": str(self.root / "foreign.rs")}}]:
                with self.assertRaises(ValueError):
                    MODULE.rgb_artifacts([*rest, bad], self.root, target)

    def test_native_or_gpu_artifacts_are_not_cpu_rgb_evidence(self):
        for name in ["gz_physics_dart", "gz_physics_mujoco", "gz_renderer", "bevy_render", "wgpu_core", "ash"]:
            event = {"reason": "compiler-artifact", "features": [], "target": {"name": name}}
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, "native/GPU dependency"):
                MODULE.rgb_artifacts([event], self.root, self.root / "target/rapier-rgb-fixture")

    def test_copied_noisy_examples_execute_once_each_and_bind_the_actual_results(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            directory = root / "artifacts/noisy-control"
            binary = directory / "objects/gz-sim-rs"
            binary.parent.mkdir(parents=True)
            binary.write_bytes(b"mocked executable bytes; this test does not launch it")
            binary.chmod(0o755)
            for source in (*MODULE.NOISY_EXAMPLES, *MODULE.NOISY_ASSETS):
                fixture = root / source
                fixture.parent.mkdir(parents=True, exist_ok=True)
                fixture.write_text("fixture Source: " + source)
                if source in MODULE.NOISY_ASSETS:
                    fixture.chmod(0o664)
            objects = [{"retained_path": "objects/gz-sim-rs", "sha256": MODULE.digest(binary),
                        "cargo_artifact": {"target": {"name": "gz-sim-rs"}}}]
            results = [subprocess.CompletedProcess([], 0, MODULE.NOISY_OUTPUT + "".join(
                name + " " + " ".join(map(str, xyz if xyz is not None else (0, 0, 0))) + "\n"
                for name, xyz in sorted(MODULE.NOISY_LINKS[source].items())), "")
                for source in MODULE.NOISY_EXAMPLES]
            with patch.object(MODULE.subprocess, "run", side_effect=results) as run:
                record = MODULE.run_noisy_examples(root, directory, objects, {"LLVM_PROFILE_FILE": "/owned/raw"})
            self.assertEqual(run.call_count, 47)
            self.assertEqual([row["source"] for row in record["runs"]], list(MODULE.NOISY_EXAMPLES))
            for call, source in zip(run.call_args_list, MODULE.NOISY_EXAMPLES):
                copied = directory / "examples" / Path(source).name
                self.assertEqual(copied.read_bytes(), (root / source).read_bytes())
                self.assertEqual(call.args[0], [str(binary), str(copied), "--physics-engine", "rapier",
                                               "--iterations", "2", "--step-ns", "1000000"])
                self.assertEqual(call.kwargs["env"], {"LLVM_PROFILE_FILE": "/owned/raw"})
                self.assertEqual(call.kwargs["timeout"], 30)
            self.assertEqual(json.loads((directory / "noisy-examples.json").read_text()), record)
            asset = directory / "examples/meshes/m16-asymmetric.obj"
            self.assertEqual(asset.read_bytes(), (root / "examples/meshes/m16-asymmetric.obj").read_bytes())
            self.assertEqual((root / "examples/meshes/m16-asymmetric.obj").stat().st_mode & 0o777, 0o664)
            self.assertEqual(asset.stat().st_mode & 0o777, 0o644)
            self.assertEqual(record["assets"], [{"source": "examples/meshes/m16-asymmetric.obj",
                              "retained_path": "examples/meshes/m16-asymmetric.obj",
                              "sha256": MODULE.digest(asset), "bytes": asset.stat().st_size, "mode": 0o644}])

    def test_failed_copied_noisy_example_retains_actual_failure_and_stops_without_later_runs(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            directory = root / "artifacts/noisy-failed"
            binary = directory / "objects/gz-sim-rs"
            binary.parent.mkdir(parents=True)
            binary.write_bytes(b"mocked executable bytes")
            binary.chmod(0o755)
            fixture = root / MODULE.NOISY_EXAMPLES[0]
            fixture.parent.mkdir()
            fixture.write_text("malformed SDF test input")
            asset = root / MODULE.NOISY_ASSETS[0]
            asset.parent.mkdir(parents=True)
            asset.write_bytes(b"owned synthetic relative OBJ")
            asset.chmod(0o644)
            objects = [{"retained_path": "objects/gz-sim-rs", "sha256": MODULE.digest(binary),
                        "cargo_artifact": {"target": {"name": "gz-sim-rs"}}}]
            result = subprocess.CompletedProcess([], 1, "", "SDF parse failed\n")
            with patch.object(MODULE.subprocess, "run", return_value=result) as run:
                with self.assertRaisesRegex(ValueError, "did not complete two exact steps"):
                    MODULE.run_noisy_examples(root, directory, objects, {})
            self.assertEqual(run.call_count, 1)
            record = json.loads((directory / "noisy-examples.json").read_text())
            self.assertEqual(len(record["runs"]), 1)
            self.assertEqual(record["runs"][0]["actual_exit_code"], 1)
            self.assertEqual(record["runs"][0]["stderr"], "SDF parse failed\n")

    def test_noisy_outputs_require_exact_headline_and_complete_sorted_link_positions(self):
        source = MODULE.NOISY_EXAMPLES[3]
        valid = MODULE.NOISY_OUTPUT + "default::scanner::body 0 0 0\ndefault::target::body 5 0 0\n"
        self.assertTrue(MODULE.noisy_output_matches(source, valid))
        for wrong in [MODULE.NOISY_OUTPUT, valid.replace("iterations=2", "iterations=1"),
                      valid.replace("default::target::body 5 0 0\n", ""),
                      valid.replace("default::target::body 5", "default::target::body NaN"),
                      valid.replace("default::target::body 5", "default::target::body 6"),
                      valid + "default::extra::body 0 0 0\n",
                      MODULE.NOISY_OUTPUT + "default::target::body 5 0 0\ndefault::scanner::body 0 0 0\n"]:
            with self.subTest(output=wrong):
                self.assertFalse(MODULE.noisy_output_matches(source, wrong))

    def test_pose_example_requires_full_sorted_finite_world_poses_with_only_its_reviewed_bound(self):
        source = "examples/m27_pose_publisher.sdf"
        headline = "simulation_ns=2000000 iterations=2\n"
        base = "default::rig::base 1 2 3\n"
        tip = "default::rig::tip 1.6602684919277426 2.4517139787160285 3\n"
        valid = headline + base + tip
        self.assertTrue(MODULE.noisy_output_matches(source, valid))
        self.assertTrue(MODULE.noisy_output_matches(source, valid.replace("base 1 2", "base 1.0000000000005 2")))
        for wrong in [valid.replace("simulation_ns=2000000", "simulation_ns=1000000"),
                      valid.replace("iterations=2", "iterations=1"), headline,
                      headline + tip + base, headline + base, headline + tip,
                      valid.replace("rig::tip", "rig::wrong"),
                      valid + "default::extra::body 0 0 0\n", valid.rstrip("\n"),
                      valid + "\n", valid.replace("base 1 2", "base 1  2")]:
            with self.subTest(output=wrong):
                self.assertFalse(MODULE.noisy_output_matches(source, wrong))
        rows = [base.split(), tip.split()]
        for row_index in range(2):
            for coordinate in range(1, 4):
                for value in ["nan", "inf", "-inf", "bad",
                              str(float(rows[row_index][coordinate]) + 2e-12),
                              str(float(rows[row_index][coordinate]) - 2e-12), "1e20"]:
                    with self.subTest(row=row_index, coordinate=coordinate, value=value):
                        changed = [list(row) for row in rows]
                        changed[row_index][coordinate] = value
                        wrong = headline + "".join(" ".join(row) + "\n" for row in changed)
                        self.assertFalse(MODULE.noisy_output_matches(source, wrong))

    def test_new_air_speed_examples_keep_exact_integer_pose_checks(self):
        valid = "simulation_ns=2000000 iterations=2\ndefault::rig::body 0 0 3\n"
        for source in ["examples/m26_air_speed.sdf", "examples/m28_air_speed_noise.sdf"]:
            with self.subTest(source=source):
                self.assertTrue(MODULE.noisy_output_matches(source, valid))
                for wrong in [valid.replace("body 0 0 3", "body 0 0 3.0000000000001"),
                              valid.replace("body 0 0 3", "body 0 0 nan"),
                              valid.replace("rig::body", "rig::base"), MODULE.NOISY_OUTPUT]:
                    self.assertFalse(MODULE.noisy_output_matches(source, wrong))

    def test_m32_appends_both_existing_scenes_without_replacing_any_control(self):
        self.assertEqual(MODULE.NOISY_EXAMPLES[:9], (
            "examples/m21_altimeter_noise.sdf", "examples/m22_air_pressure_noise.sdf",
            "examples/m23_magnetometer_noise.sdf", "examples/m24_cpu_lidar_noise.sdf",
            "examples/m26_air_speed.sdf", "examples/m27_pose_publisher.sdf",
            "examples/m28_air_speed_noise.sdf", "examples/m30_logical_camera.sdf",
            "examples/m31_pose_static_publisher.sdf",
        ))

    def test_logical_camera_output_requires_all_three_sorted_exact_model_origin_poses(self):
        source = "examples/m30_logical_camera.sdf"
        headline = "simulation_ns=2000000 iterations=2\n"
        poses = ["default::behind::body -3 0 3\n", "default::rig::body 0 0 3\n",
                 "default::target::body 4 0 3\n"]
        valid = headline + "".join(poses)
        self.assertTrue(MODULE.noisy_output_matches(source, valid))
        for wrong in [headline, valid.replace("simulation_ns=2000000", "simulation_ns=1000000"),
                      valid.replace("iterations=2", "iterations=1"),
                      headline + "".join(reversed(poses)),
                      valid.replace("target::body", "target::wrong"),
                      valid + "default::extra::body 0 0 0\n", valid.rstrip("\n"),
                      valid + "\n", valid.replace("rig::body 0 0", "rig::body 0  0")]:
            with self.subTest(output=wrong):
                self.assertFalse(MODULE.noisy_output_matches(source, wrong))
        for missing in poses:
            with self.subTest(missing=missing):
                self.assertFalse(MODULE.noisy_output_matches(source, valid.replace(missing, "")))
        rows = [row.split() for row in poses]
        for row_index in range(3):
            for coordinate in range(1, 4):
                for value in ["nan", "inf", "-inf", "bad",
                              str(float(rows[row_index][coordinate]) + 1e-13)]:
                    with self.subTest(row=row_index, coordinate=coordinate, value=value):
                        changed = [list(row) for row in rows]
                        changed[row_index][coordinate] = value
                        wrong = headline + "".join(" ".join(row) + "\n" for row in changed)
                        self.assertFalse(MODULE.noisy_output_matches(source, wrong))

    def test_static_pose_output_uses_only_the_existing_composed_geometry_bound(self):
        source = "examples/m31_pose_static_publisher.sdf"
        headline = "simulation_ns=2000000 iterations=2\n"
        base = "default::rig::base 1 2 3\n"
        tip = "default::rig::tip 1.6602684919277426 2.4517139787160285 3\n"
        valid = headline + base + tip
        self.assertTrue(MODULE.noisy_output_matches(source, valid))
        self.assertTrue(MODULE.noisy_output_matches(source, valid.replace("base 1 2", "base 1.0000000000005 2")))
        for wrong in [valid.replace("simulation_ns=2000000", "simulation_ns=1000000"),
                      valid.replace("iterations=2", "iterations=1"), headline,
                      headline + tip + base, headline + base, headline + tip,
                      valid.replace("rig::tip", "rig::wrong"),
                      valid + "default::extra::body 0 0 0\n", valid.rstrip("\n"),
                      valid + "\n", valid.replace("base 1 2", "base 1  2")]:
            with self.subTest(output=wrong):
                self.assertFalse(MODULE.noisy_output_matches(source, wrong))
        rows = [base.split(), tip.split()]
        for row_index in range(2):
            for coordinate in range(1, 4):
                for value in ["nan", "inf", "-inf", "bad",
                              str(float(rows[row_index][coordinate]) + 2e-12),
                              str(float(rows[row_index][coordinate]) - 2e-12), "1e20"]:
                    with self.subTest(row=row_index, coordinate=coordinate, value=value):
                        changed = [list(row) for row in rows]
                        changed[row_index][coordinate] = value
                        wrong = headline + "".join(" ".join(row) + "\n" for row in changed)
                        self.assertFalse(MODULE.noisy_output_matches(source, wrong))

    def test_thirteen_examples_preserve_the_literal_old_nine_prefix_and_relative_obj(self):
        self.assertEqual(MODULE.NOISY_EXAMPLES[:13], (
            "examples/m21_altimeter_noise.sdf", "examples/m22_air_pressure_noise.sdf",
            "examples/m23_magnetometer_noise.sdf", "examples/m24_cpu_lidar_noise.sdf",
            "examples/m26_air_speed.sdf", "examples/m27_pose_publisher.sdf",
            "examples/m28_air_speed_noise.sdf", "examples/m30_logical_camera.sdf",
            "examples/m31_pose_static_publisher.sdf", "examples/m33_robot_sensors.sdf",
            "examples/m34_odometry_publisher.sdf", "examples/m35_apply_link_wrench.sdf",
            "examples/m36_wrench_odometry.sdf"))
        self.assertEqual(MODULE.NOISY_EXAMPLES[13:15], (
            "examples/m38_odometry_3d.sdf", "examples/m39_odometry_translation_offsets.sdf"))
        self.assertEqual(MODULE.NOISY_EXAMPLES[15:18], (
            "examples/m41_air_speed_wind.sdf", "examples/m42_joint_force_feedback.sdf",
            "examples/m43_imu_reference_frames.sdf"))
        self.assertEqual(MODULE.NOISY_EXAMPLES[18:19], ("examples/m45_imu_custom_world.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[19:20], ("examples/m46_odometry_rotation_offsets.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[20:21], ("examples/m47_odometry_noise.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[21:22], ("examples/m48_imu_world_heading.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[22:23], ("examples/m49_multiple_altimeters.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[23:24], ("examples/m50_multiple_air_pressures.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[24:25], ("examples/m51_multiple_air_speeds.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[25:26], ("examples/m52_multiple_magnetometers.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[26:27], ("examples/m53_multiple_logical_cameras.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[27:28], ("examples/m54_multiple_lidars.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[28:29], ("examples/m55_multiple_pose_publishers.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[29:30], ("examples/m56_multiple_odometry_publishers.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[30:31], ("examples/m57_multiple_joint_state_publishers.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[31:32], ("examples/m58_multiple_joint_controllers.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[32:33], ("examples/m59_multiple_diff_drives.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[33:34], ("examples/m61_eight_diff_drives.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[34:35], ("examples/m62_eight_joint_controllers.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[35:36], ("examples/m63_two_rgb_cameras.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[36:37], ("examples/m64_rgb_cylinder.sdf",))
        self.assertEqual(MODULE.NOISY_ASSETS, ("examples/meshes/m16-asymmetric.obj",))

    def test_new_static_example_outputs_are_complete_sorted_finite_and_exact(self):
        headline = "simulation_ns=2000000 iterations=2\n"
        cases = {
            "examples/m34_odometry_publisher.sdf": "default::rig::body 2 -1 3\n",
            "examples/m35_apply_link_wrench.sdf": "default::other::body 0 3 0\ndefault::rig::body 0 0 0\n",
            "examples/m36_wrench_odometry.sdf": "default::rig::body 2 -1 3\n",
            "examples/m54_multiple_lidars.sdf": "default::left_scanner::body 0 2 0\ndefault::right_scanner::body 0 -2 0\ndefault::wall::body 5 0 0\n",
            "examples/m56_multiple_odometry_publishers.sdf": ("default::planar::body 2 -1 3\n"
                "default::spatial::body 2 8 3\n"),
            "examples/m55_multiple_pose_publishers.sdf": ("default::peer::base 1 8 3\n"
                f"default::peer::tip {1 + 0.8 * math.cos(0.6)} {8 + 0.8 * math.sin(0.6)} 3\n"
                "default::rig::base 1 2 3\n"
                f"default::rig::tip {1 + 0.8 * math.cos(0.6)} {2 + 0.8 * math.sin(0.6)} 3\n"),
        }
        for source, poses in cases.items():
            valid = headline + poses
            self.assertTrue(MODULE.noisy_output_matches(source, valid))
            rows = poses.splitlines()
            invalid = [headline, valid.rstrip("\n"), valid + "\n", valid + "default::extra::body 0 0 0\n",
                       valid.replace("iterations=2", "iterations=1"), valid.replace("2000000", "1000000"),
                       valid.replace(rows[0].split()[0], "default::wrong::body")]
            if len(rows) > 1:
                invalid += [headline + "\n".join(reversed(rows)) + "\n", headline + rows[0] + "\n"]
            for index, row in enumerate(rows):
                for coordinate in range(1, 4):
                    # M55 composes the same unforced local geometry as M27/M31.
                    # Keep its existing 1e-12 acceptance bound and test outside it.
                    delta = 1e-9 if source == "examples/m55_multiple_pose_publishers.sdf" else 1e-12
                    if source == "examples/m55_multiple_pose_publishers.sdf":
                        near = rows.copy()
                        fields = row.split()
                        fields[coordinate] = str(float(fields[coordinate]) + 0.5e-12)
                        near[index] = " ".join(fields)
                        self.assertTrue(MODULE.noisy_output_matches(source, headline + "\n".join(near) + "\n"))
                    for value in ["nan", "inf", "-inf", "bad", str(float(row.split()[coordinate]) + delta)]:
                        changed = rows.copy()
                        fields = row.split()
                        fields[coordinate] = value
                        changed[index] = " ".join(fields)
                        invalid.append(headline + "\n".join(changed) + "\n")
            for wrong in invalid:
                with self.subTest(source=source, stdout=wrong):
                    self.assertFalse(MODULE.noisy_output_matches(source, wrong))

    def test_m33_dynamic_rows_are_explicitly_finite_only_but_static_rows_stay_exact(self):
        source = "examples/m33_robot_sensors.sdf"
        headline = "simulation_ns=2000000 iterations=2\n"
        # Deliberately arbitrary dynamic coordinates show the selected limitation:
        # this output shape earns finite load/step credit, never trajectory credit.
        poses = ["default::ground::body 0 0 -0.1", "default::m33_target::body 3 0 0.55",
                 "default::obj_landmark::body 1.5 1.5 0", "default::robot::base_link 100 -200 300",
                 "default::robot::left_wheel -1e100 2e100 3e100", "default::robot::right_wheel 0 0 -0"]
        valid = headline + "\n".join(poses) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, valid))
        invalid = [headline, valid.rstrip("\n"), valid + "\n", valid + "default::extra::body 0 0 0\n",
                   headline + "\n".join(reversed(poses)) + "\n", headline + "\n".join(poses[:-1]) + "\n",
                   valid.replace("iterations=2", "iterations=1"), valid.replace("2000000", "1000000"),
                   valid.replace("robot::left_wheel", "robot::wrong")]
        for index, row in enumerate(poses):
            for coordinate in range(1, 4):
                values = ["nan", "inf", "-inf", "1e999", "bad"]
                if index < 3:
                    values.append(str(float(row.split()[coordinate]) + 1e-12))
                for value in values:
                    fields = row.split()
                    fields[coordinate] = value
                    changed = poses.copy()
                    changed[index] = " ".join(fields)
                    invalid.append(headline + "\n".join(changed) + "\n")
        for wrong in invalid:
            with self.subTest(stdout=wrong):
                self.assertFalse(MODULE.noisy_output_matches(source, wrong))

        # M57 passive gravity-driven joints retain exact link identity/order and
        # finite stepping, without a new analytical solver trajectory oracle.
        source = "examples/m57_multiple_joint_state_publishers.sdf"
        names = ["default::arm0::base", "default::arm0::tip",
                 "default::arm1::base", "default::arm1::tip"]
        self.assertEqual(MODULE.NOISY_LINKS[source], dict.fromkeys(names))
        poses = ["default::arm0::base -1.4 0 1", "default::arm0::tip -0.6 0 1",
                 "default::arm1::base 1.4 0 1", "default::arm1::tip 2.2 0 1"]
        valid = headline + "\n".join(poses) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, valid))
        self.assertTrue(MODULE.noisy_output_matches(source, valid.replace("-1.4 0 1", "-1e100 2e100 -0")))
        invalid = [headline, valid.rstrip("\n"), valid + "\n", valid + "default::extra::body 0 0 0\n",
                   headline + "\n".join(reversed(poses)) + "\n", headline + "\n".join(poses[:-1]) + "\n",
                   valid.replace("iterations=2", "iterations=1"), valid.replace("2000000", "1000000"),
                   valid.replace("default::arm0::base", "default::wrong::base")]
        for index, row in enumerate(poses):
            for coordinate in range(1, 4):
                for value in ["nan", "inf", "-inf", "1e999", "bad"]:
                    fields = row.split()
                    fields[coordinate] = value
                    changed = poses.copy()
                    changed[index] = " ".join(fields)
                    invalid.append(headline + "\n".join(changed) + "\n")
        for wrong in invalid:
            with self.subTest(source=source, stdout=wrong):
                self.assertFalse(MODULE.noisy_output_matches(source, wrong))

    def test_m58_two_controller_chains_keep_exact_identity_and_static_ground(self):
        source = "examples/m58_multiple_joint_controllers.sdf"
        headline = "simulation_ns=2000000 iterations=2\n"
        names = ["default::arm_left::base", "default::arm_left::tip",
                 "default::arm_right::base", "default::arm_right::tip"]
        self.assertEqual(MODULE.NOISY_LINKS[source], {
            **dict.fromkeys(names), "default::ground::body": (0, 0, -0.1)})
        rows = ["default::arm_left::base -1e100 2e100 -0",
                "default::arm_left::tip 0.8 -1.5 1", "default::arm_right::base 0 1.5 1",
                "default::arm_right::tip 0.8 1.5 1", "default::ground::body 0 0 -0.1"]
        valid = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, valid))
        invalid = [headline, valid.rstrip("\n"), valid + "\n",
                   headline + "\n".join(reversed(rows)) + "\n",
                   headline + "\n".join(rows[:-1]) + "\n",
                   valid + "default::extra::body 0 0 0\n",
                   valid.replace("iterations=2", "iterations=1"),
                   valid.replace("2000000", "1000000"),
                   valid.replace(names[0], names[1]),
                   valid.replace("ground::body 0 0 -0.1", "ground::body 0 0 -0.100000000001")]
        for index, row in enumerate(rows):
            for coordinate in range(1, 4):
                for value in ["nan", "inf", "-inf", "1e999", "bad"]:
                    changed = rows.copy()
                    fields = row.split()
                    fields[coordinate] = value
                    changed[index] = " ".join(fields)
                    invalid.append(headline + "\n".join(changed) + "\n")
        for wrong in invalid:
            with self.subTest(stdout=wrong):
                self.assertFalse(MODULE.noisy_output_matches(source, wrong))

    def test_m59_two_diff_drive_robots_keep_all_six_link_identities_and_static_ground(self):
        source = "examples/m59_multiple_diff_drives.sdf"
        headline = "simulation_ns=2000000 iterations=2\n"
        names = [f"default::robot_{side}::{link}" for side in ("left", "right")
                 for link in ("base_link", "left_wheel", "right_wheel")]
        self.assertEqual(MODULE.NOISY_LINKS[source], {
            **dict.fromkeys(names), "default::ground::body": (0, 0, -0.1)})
        rows = ["default::ground::body 0 0 -0.1"] + [name + " 1e100 -2e100 -0" for name in names]
        valid = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, valid))
        invalid = [headline, valid.rstrip("\n"), valid + "\n",
                   headline + "\n".join(reversed(rows)) + "\n",
                   headline + "\n".join(rows[:-1]) + "\n",
                   valid + "default::extra::body 0 0 0\n",
                   valid.replace("iterations=2", "iterations=1"),
                   valid.replace("2000000", "1000000"),
                   valid.replace(names[0], names[1]),
                   valid.replace("ground::body 0 0 -0.1", "ground::body 0 0 -0.100000000001")]
        for index, row in enumerate(rows):
            for coordinate in range(1, 4):
                for value in ["nan", "inf", "-inf", "1e999", "bad"]:
                    changed = rows.copy()
                    fields = row.split()
                    fields[coordinate] = value
                    changed[index] = " ".join(fields)
                    invalid.append(headline + "\n".join(changed) + "\n")
        for wrong in invalid:
            with self.subTest(stdout=wrong):
                self.assertFalse(MODULE.noisy_output_matches(source, wrong))

    def test_m61_eight_robots_bind_all_twenty_four_dynamic_links_and_exact_ground(self):
        source = "examples/m61_eight_diff_drives.sdf"
        headline = "simulation_ns=2000000 iterations=2\n"
        names = [f"default::robot_{index}::{link}" for index in range(8)
                 for link in ("base_link", "left_wheel", "right_wheel")]
        self.assertEqual(MODULE.NOISY_LINKS[source], {
            **dict.fromkeys(names), "default::ground::body": (0, 0, -0.1)})
        rows = ["default::ground::body 0 0 -0.1"] + [name + " 1e100 -2e100 -0" for name in names]
        valid = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, valid))
        invalid = [headline, valid.rstrip("\n"), valid + "\n",
                   headline + "\n".join(reversed(rows)) + "\n",
                   headline + "\n".join(rows[:-1]) + "\n",
                   valid + "default::extra::body 0 0 0\n",
                   valid.replace("iterations=2", "iterations=1"),
                   valid.replace("2000000", "1000000"),
                   valid.replace(names[0], names[1]),
                   valid.replace("ground::body 0 0 -0.1", "ground::body 0 0 -0.100000000001")]
        for index, row in enumerate(rows):
            for coordinate in range(1, 4):
                for value in ["nan", "inf", "-inf", "1e999", "bad"]:
                    changed = rows.copy()
                    fields = row.split()
                    fields[coordinate] = value
                    changed[index] = " ".join(fields)
                    invalid.append(headline + "\n".join(changed) + "\n")
        for wrong in invalid:
            with self.subTest(stdout=wrong):
                self.assertFalse(MODULE.noisy_output_matches(source, wrong))

    def test_m62_eight_chains_bind_all_sixteen_dynamic_links_and_exact_ground(self):
        source = "examples/m62_eight_joint_controllers.sdf"
        headline = "simulation_ns=2000000 iterations=2\n"
        names = [f"default::arm_{index}::{link}" for index in range(8)
                 for link in ("base", "tip")]
        self.assertEqual(MODULE.NOISY_LINKS[source], {
            **dict.fromkeys(names), "default::ground::body": (0, 0, -0.1)})
        rows = [name + (" 0 0 -0.1" if name == "default::ground::body" else " 1e100 -2e100 -0")
                for name in sorted([*names, "default::ground::body"])]
        valid = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, valid))
        invalid = [headline, valid.rstrip("\n"), valid + "\n",
                   headline + "\n".join(reversed(rows)) + "\n",
                   headline + "\n".join(rows[:-1]) + "\n",
                   valid + "default::extra::body 0 0 0\n",
                   valid.replace("iterations=2", "iterations=1"),
                   valid.replace("2000000", "1000000"),
                   valid.replace(names[0], names[1]),
                   valid.replace("ground::body 0 0 -0.1", "ground::body 0 0 -0.100000000001")]
        for index, row in enumerate(rows):
            for coordinate in range(1, 4):
                for value in ["nan", "inf", "-inf", "1e999", "bad"]:
                    changed = rows.copy()
                    fields = row.split()
                    fields[coordinate] = value
                    changed[index] = " ".join(fields)
                    invalid.append(headline + "\n".join(changed) + "\n")
        for wrong in invalid:
            with self.subTest(stdout=wrong):
                self.assertFalse(MODULE.noisy_output_matches(source, wrong))

    def test_relative_obj_source_refusal_precedes_execution_and_post_run_tamper_is_retained(self):
        for fault in ["missing", "linked", "executable", "oversized", "post-run"]:
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary)
                directory = root / "artifacts/asset-control"
                binary = directory / "objects/gz-sim-rs"
                binary.parent.mkdir(parents=True)
                binary.write_bytes(b"synthetic CLI identity, not an executable")
                binary.chmod(0o755)
                first = root / MODULE.NOISY_EXAMPLES[0]
                first.parent.mkdir()
                first.write_text("synthetic SDF metadata")
                asset = root / "examples/meshes/m16-asymmetric.obj"
                asset.parent.mkdir()
                asset.write_bytes(b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
                asset.chmod(0o644)
                if fault == "missing":
                    asset.unlink()
                elif fault == "linked":
                    real = root / "real.obj"
                    asset.rename(real)
                    asset.symlink_to(real)
                elif fault == "executable":
                    asset.chmod(0o744)
                elif fault == "oversized":
                    asset.write_bytes(b"x" * (1024**2 + 1))
                objects = [{"retained_path": "objects/gz-sim-rs", "sha256": MODULE.digest(binary),
                            "cargo_artifact": {"target": {"name": "gz-sim-rs"}}}]
                def completed(*args, **kwargs):
                    (directory / "examples/meshes/m16-asymmetric.obj").write_bytes(b"changed while CLI was running")
                    return subprocess.CompletedProcess([], 0, "simulation_ns=2000000 iterations=2\ndefault::rig::body 0 0 3\n", "")
                with patch.object(MODULE.subprocess, "run", side_effect=completed) as run:
                    with self.assertRaisesRegex(ValueError, "noisy-example asset"):
                        MODULE.run_noisy_examples(root, directory, objects, {})
                self.assertEqual(run.call_count, 1 if fault == "post-run" else 0)
                if fault == "post-run":
                    record = json.loads((directory / "noisy-examples.json").read_text())
                    self.assertEqual(len(record["runs"]), 1)
                    self.assertEqual(record["runs"][0]["actual_exit_code"], 0)

    def test_m40_odometry_commands_require_complete_exact_raw_body_positions(self):
        headline = "simulation_ns=2000000 iterations=2\n"
        body = "default::rig::body 2 -1 3\n"
        for source in ("examples/m38_odometry_3d.sdf", "examples/m39_odometry_translation_offsets.sdf"):
            self.assertTrue(MODULE.noisy_output_matches(source, headline + body))
            wrong = [headline, headline + body.rstrip("\n"), headline + body + body,
                     headline + body.replace("rig::body", "rig::point"),
                     headline + body.replace(" 2 -1 3", " 2.4 -1.3 3.2"),
                     headline.replace("iterations=2", "iterations=1") + body]
            for coordinate in range(1, 4):
                for value in ("nan", "inf", "-inf", "bad", str(float(body.split()[coordinate]) + 1e-13)):
                    fields = body.split()
                    fields[coordinate] = value
                    wrong.append(headline + " ".join(fields) + "\n")
            for stdout in wrong:
                with self.subTest(source=source, stdout=stdout):
                    self.assertFalse(MODULE.noisy_output_matches(source, stdout))

    def test_wind_and_force_examples_require_their_own_complete_raw_body_output(self):
        headline = "simulation_ns=2000000 iterations=2\n"
        for source, body in (
            ("examples/m41_air_speed_wind.sdf", "default::rig::body 0 0 3\n"),
            ("examples/m42_joint_force_feedback.sdf", "default::rotor::body 0 0 0\n"),
            ("examples/m43_imu_reference_frames.sdf", "default::rig::body 2 -1 3\n"),
            ("examples/m45_imu_custom_world.sdf", "default::rig::body 2 -1 3\n"),
            ("examples/m46_odometry_rotation_offsets.sdf", "default::rig::body 2 -1 3\n"),
            ("examples/m47_odometry_noise.sdf", "default::rig::body 2 -1 3\n"),
            ("examples/m48_imu_world_heading.sdf", "default::rig::body 2 -1 3\n"),
            ("examples/m49_multiple_altimeters.sdf", "default::rig::body 0 0 3\n"),
            ("examples/m50_multiple_air_pressures.sdf", "default::rig::body 0 0 3\n"),
            ("examples/m51_multiple_air_speeds.sdf", "default::rig::body 0 0 3\n"),
            ("examples/m52_multiple_magnetometers.sdf", "default::rig::body 0 0 3\n"),
            ("examples/m53_multiple_logical_cameras.sdf", "default::rig::body 0 0 3\n"),
        ):
            self.assertTrue(MODULE.noisy_output_matches(source, headline + body))
            wrong = [headline, headline + body + body,
                     headline + body.replace("::body", "::other"),
                     headline + body.replace(" 0 0 ", " 0.1 0 ").replace(" 2 -1 3", " 2.1 -1 3")]
            for coordinate in range(1, 4):
                for value in ("nan", "inf", "bad", str(float(body.split()[coordinate]) + 1e-13)):
                    fields = body.split()
                    fields[coordinate] = value
                    wrong.append(headline + " ".join(fields) + "\n")
            for stdout in wrong:
                with self.subTest(source=source, stdout=stdout):
                    self.assertFalse(MODULE.noisy_output_matches(source, stdout))


    def test_two_rgb_example_requires_both_rigs_and_targets_at_exact_static_poses(self):
        source = "examples/m63_two_rgb_cameras.sdf"
        headline = "simulation_ns=2000000 iterations=2\n"
        poses = {"default::rig_a::body": (0, -2, 1), "default::rig_b::body": (0, 2, 1),
                 "default::target_a::body": (4, -2, 1), "default::target_b::body": (4, 2, 1)}
        self.assertEqual(MODULE.NOISY_LINKS[source], poses)
        rows = [name + " " + " ".join(map(str, xyz)) for name, xyz in sorted(poses.items())]
        valid = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, valid))
        wrong = [headline, valid.rstrip("\n"), valid + "\n", headline + "\n".join(rows[:-1]) + "\n",
                 headline + "\n".join(reversed(rows)) + "\n", valid.replace("iterations=2", "iterations=1"),
                 valid.replace("target_b::body", "target_a::body"), valid + "default::extra::body 0 0 0\n"]
        for index, row in enumerate(rows):
            for coordinate in range(1, 4):
                fields = row.split()
                for value in ("nan", "inf", "-inf", "bad", str(float(fields[coordinate]) + 1e-13)):
                    changed = fields.copy()
                    changed[coordinate] = value
                    altered = rows.copy()
                    altered[index] = " ".join(changed)
                    wrong.append(headline + "\n".join(altered) + "\n")
        for stdout in wrong:
            with self.subTest(stdout=stdout):
                self.assertFalse(MODULE.noisy_output_matches(source, stdout))


    def test_sphere_rgb_registry_requires_its_actual_control_not_just_old_ten(self):
        case = "cli_sphere_rgb_keeps_worker_lazy_and_depth_and_owner_refusals"
        self.assertEqual(MODULE.RGB_TESTS[10:11], [case])
        old = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS[:10])
        for stdout in (old + "\ntest result: ok. 10 passed; 0 failed; 0 ignored;\n",
                       old + "\ntest " + case + " ... ignored\n"
                       + "test result: ok. 10 passed; 0 failed; 1 ignored;\n"):
            with self.subTest(stdout=stdout), self.assertRaises(ValueError):
                MODULE.require_rgb_tests(stdout)
        full = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS) + "\n"
        MODULE.require_rgb_tests(full + "test result: ok. 28 passed; 0 failed; 0 ignored;\n")

    def test_sphere_finite_registry_preserves_prior_37_and_exact_four_static_poses(self):
        source = "examples/m66_rgb_sphere.sdf"
        self.assertEqual(len(MODULE.NOISY_EXAMPLES), 47)
        self.assertEqual(MODULE.NOISY_EXAMPLES[36:37], ("examples/m64_rgb_cylinder.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[37:38], (source,))
        poses = {"default::backdrop::body": (7, 0, 0),
                 "default::occluder::body": (2, 0, 0),
                 "default::rig::body": (0, 0, 0), "default::sphere::body": (4, 0, 0)}
        self.assertEqual(MODULE.NOISY_LINKS[source], poses)
        headline = "simulation_ns=2000000 iterations=2\n"
        rows = [name + " " + " ".join(map(str, xyz)) for name, xyz in sorted(poses.items())]
        good = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, good))
        bad = [headline, good.rstrip("\n"), good + "\n",
               headline + "\n".join(reversed(rows)) + "\n",
               good.replace("sphere::body", "cylinder::body"),
               good.replace("iterations=2", "iterations=1"),
               good.replace("simulation_ns=2000000", "simulation_ns=1000000")]
        for index, row in enumerate(rows):
            for coordinate in range(1, 4):
                for value in ("nan", "inf", "-inf", "bad", str(float(row.split()[coordinate]) + 2e-12)):
                    fields = row.split()
                    fields[coordinate] = value
                    altered = rows.copy()
                    altered[index] = " ".join(fields)
                    bad.append(headline + "\n".join(altered) + "\n")
        for stdout in bad:
            with self.subTest(stdout=stdout):
                self.assertFalse(MODULE.noisy_output_matches(source, stdout))

    def test_ellipsoid_rgb_registry_requires_its_actual_control_not_just_old_eleven(self):
        case = "cli_ellipsoid_rgb_keeps_worker_lazy_and_depth_and_owner_refusals"
        self.assertEqual(MODULE.RGB_TESTS[11:12], [case])
        old = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS[:11])
        for stdout in (old + "\ntest result: ok. 11 passed; 0 failed; 0 ignored;\n",
                       old + "\ntest " + case + " ... ignored\n"
                       + "test result: ok. 11 passed; 0 failed; 1 ignored;\n"):
            with self.subTest(stdout=stdout), self.assertRaises(ValueError):
                MODULE.require_rgb_tests(stdout)
        full = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS) + "\n"
        MODULE.require_rgb_tests(full + "test result: ok. 28 passed; 0 failed; 0 ignored;\n")

    def test_ellipsoid_finite_registry_preserves_prior_38_and_exact_four_static_poses(self):
        source = "examples/m67_rgb_ellipsoid.sdf"
        self.assertEqual(len(MODULE.NOISY_EXAMPLES), 47)
        self.assertEqual(MODULE.NOISY_EXAMPLES[37:38], ("examples/m66_rgb_sphere.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[38:39], (source,))
        poses = {"default::backdrop::body": (7, 0, 0),
                 "default::occluder::body": (2, 0, 0),
                 "default::rig::body": (0, 0, 0), "default::ellipsoid::body": (4, 0, 0)}
        self.assertEqual(MODULE.NOISY_LINKS[source], poses)
        headline = "simulation_ns=2000000 iterations=2\n"
        rows = [name + " " + " ".join(map(str, xyz)) for name, xyz in sorted(poses.items())]
        good = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, good))
        bad = [headline, good.rstrip("\n"), good + "\n",
               headline + "\n".join(reversed(rows)) + "\n",
               good.replace("ellipsoid::body", "cylinder::body"),
               good.replace("iterations=2", "iterations=1"),
               good.replace("simulation_ns=2000000", "simulation_ns=1000000")]
        for index, row in enumerate(rows):
            for coordinate in range(1, 4):
                for value in ("nan", "inf", "-inf", "bad", str(float(row.split()[coordinate]) + 2e-12)):
                    fields = row.split()
                    fields[coordinate] = value
                    altered = rows.copy()
                    altered[index] = " ".join(fields)
                    bad.append(headline + "\n".join(altered) + "\n")
        for stdout in bad:
            with self.subTest(stdout=stdout):
                self.assertFalse(MODULE.noisy_output_matches(source, stdout))


    def test_primitive_depth_registry_requires_thirteenth_real_case(self):
        case = "cli_primitive_depth_keeps_all_static_poses_and_worker_lazy_without_demand"
        self.assertEqual(MODULE.RGB_TESTS[12:13], [case])
        old = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS[:12])
        for stdout in (old + "\ntest result: ok. 12 passed; 0 failed; 0 ignored;\n",
                       old + "\ntest " + case + " ... ignored\n"
                       + "test result: ok. 12 passed; 0 failed; 1 ignored;\n"):
            with self.subTest(stdout=stdout), self.assertRaises(ValueError):
                MODULE.require_rgb_tests(stdout)
        full = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS) + "\n"
        MODULE.require_rgb_tests(full + "test result: ok. 28 passed; 0 failed; 0 ignored;\n")

    def test_primitive_depth_finite_registry_requires_six_exact_static_body_poses(self):
        source = "examples/m68_depth_primitives.sdf"
        self.assertEqual(len(MODULE.NOISY_EXAMPLES), 47)
        self.assertEqual(MODULE.NOISY_EXAMPLES[38:39], ("examples/m67_rgb_ellipsoid.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[39:40], (source,))
        poses = {"default::backdrop::body": (7, 0, 0), "default::cylinder::body": (4, -1.5, 0),
                 "default::ellipsoid::body": (4, 1.5, 0), "default::occluder::body": (2, 0, 0),
                 "default::rig::body": (0, 0, 0), "default::sphere::body": (4, 0, 0)}
        self.assertEqual(MODULE.NOISY_LINKS[source], poses)
        headline = "simulation_ns=2000000 iterations=2\n"
        rows = [name + " " + " ".join(map(str, xyz)) for name, xyz in sorted(poses.items())]
        good = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, good))
        bad = [headline, good.rstrip("\n"), good + "\n", headline + "\n".join(reversed(rows)) + "\n",
               good.replace("iterations=2", "iterations=1"), good.replace("simulation_ns=2000000", "simulation_ns=1000000")]
        for index, row in enumerate(rows):
            bad.append(headline + "\n".join(rows[:index] + rows[index + 1:]) + "\n")
            bad.append(good + row + "\n")
            for coordinate in range(1, 4):
                for value in ("nan", "inf", "-inf", "bad", str(float(row.split()[coordinate]) + 2e-12)):
                    fields = row.split(); fields[coordinate] = value
                    altered = rows.copy(); altered[index] = " ".join(fields)
                    bad.append(headline + "\n".join(altered) + "\n")
        for stdout in bad:
            with self.subTest(stdout=stdout):
                self.assertFalse(MODULE.noisy_output_matches(source, stdout))

    def test_two_depth_registry_requires_fourteenth_actual_case_without_skips(self):
        case = "cli_two_depth_cameras_keep_workers_lazy_and_refuse_unowned_or_too_many_cameras"
        self.assertEqual(MODULE.RGB_TESTS[13:14], [case])
        old = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS[:13])
        for stdout in (old + "\ntest result: ok. 13 passed; 0 failed; 0 ignored;\n",
                       old + "\ntest " + case + " ... ignored\n"
                       + "test result: ok. 13 passed; 0 failed; 1 ignored;\n"):
            with self.subTest(stdout=stdout), self.assertRaises(ValueError):
                MODULE.require_rgb_tests(stdout)
        full = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS) + "\n"
        MODULE.require_rgb_tests(full + "test result: ok. 28 passed; 0 failed; 0 ignored;\n")

    def test_two_depth_finite_registry_preserves_40_and_exact_five_static_poses(self):
        source = "examples/m69_two_depth_cameras.sdf"
        self.assertEqual(len(MODULE.NOISY_EXAMPLES), 47)
        self.assertEqual(MODULE.NOISY_EXAMPLES[39:40], ("examples/m68_depth_primitives.sdf",))
        self.assertEqual(MODULE.NOISY_EXAMPLES[40:41], (source,))
        poses = {"default::backdrop::body": (6, 0, 1),
                 "default::occluder_a::body": (2, -2, 1),
                 "default::occluder_b::body": (3, 2, 1),
                 "default::rig_a::body": (0, -2, 1), "default::rig_b::body": (0, 2, 1)}
        self.assertEqual(MODULE.NOISY_LINKS[source], poses)
        headline = "simulation_ns=2000000 iterations=2\n"
        rows = [name + " " + " ".join(map(str, xyz)) for name, xyz in sorted(poses.items())]
        good = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, good))
        bad = [headline, good.rstrip("\n"), good + "\n",
               headline + "\n".join(reversed(rows)) + "\n",
               good.replace("iterations=2", "iterations=1"),
               good.replace("simulation_ns=2000000", "simulation_ns=1000000")]
        for index, row in enumerate(rows):
            bad.append(headline + "\n".join(rows[:index] + rows[index + 1:]) + "\n")
            bad.append(good + row + "\n")
            for coordinate in range(1, 4):
                for value in ("nan", "inf", "-inf", "bad", str(float(row.split()[coordinate]) + 2e-12)):
                    fields = row.split(); fields[coordinate] = value
                    altered = rows.copy(); altered[index] = " ".join(fields)
                    bad.append(headline + "\n".join(altered) + "\n")
        for stdout in bad:
            with self.subTest(stdout=stdout):
                self.assertFalse(MODULE.noisy_output_matches(source, stdout))


class MixedCameraQualification(unittest.TestCase):
    def test_mixed_camera_case_cannot_be_omitted_failed_or_skipped(self):
        case = "mixed_camera_opt_in_preserves_default_refusal_and_lazy_workers"
        self.assertEqual(MODULE.RGB_TESTS[15:16], [case])
        old = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS if name != case) + "\n"
        full = old + "test " + case + " ... ok\n"
        MODULE.require_rgb_tests(full + "test result: ok. 28 passed; 0 failed; 0 ignored;\n")
        for bad in [
            old + "test result: ok. 16 passed; 0 failed; 0 ignored;\n",
            old + "test result: ok. 28 passed; 0 failed; 0 ignored;\n",
            full + "test unexpected_case ... ok\n"
            + "test result: ok. 28 passed; 0 failed; 0 ignored;\n",
            full + "test " + case + " ... ok\n"
            + "test result: ok. 28 passed; 0 failed; 0 ignored;\n",
            old + "test " + case + " ... ignored\n"
            + "test result: ok. 16 passed; 0 failed; 1 ignored;\n",
            old + "test " + case + " ... FAILED\n"
            + "test result: FAILED. 16 passed; 1 failed; 0 ignored;\n",
        ]:
            with self.subTest(stdout=bad), self.assertRaises(ValueError):
                MODULE.require_rgb_tests(bad)

    def test_mixed_fixture_retains_every_static_pose_and_exact_finite_output(self):
        source = "examples/m71_mixed_cameras.sdf"
        self.assertEqual(MODULE.NOISY_EXAMPLES[41:42], (source,))
        poses = {"default::backdrop::body": (6, 0, 1),
                 "default::occluder_a::body": (2, -2, 1),
                 "default::occluder_b::body": (3, 2, 1),
                 "default::rig_a::body": (0, -2, 1), "default::rig_b::body": (0, 2, 1)}
        self.assertEqual(MODULE.NOISY_LINKS[source], poses)
        head = "simulation_ns=2000000 iterations=2\n"
        rows = [name + " " + " ".join(map(str, xyz)) for name, xyz in sorted(poses.items())]
        good = head + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, good))
        for index, row in enumerate(rows):
            for bad in [head + "\n".join(rows[:index] + rows[index + 1:]) + "\n",
                        good + row + "\n", good.replace(row, row + " 0"),
                        good.replace(row, row.rsplit(" ", 1)[0] + " nan")]:
                with self.subTest(stdout=bad):
                    self.assertFalse(MODULE.noisy_output_matches(source, bad))
        self.assertFalse(MODULE.noisy_output_matches(source, good.replace("iterations=2", "iterations=1")))


class ExplicitIntrinsicsQualification(unittest.TestCase):
    def test_intrinsics_cli_case_requires_the_complete_once_only_registry(self):
        case = "explicit_intrinsics_keep_workers_lazy_and_refuse_invalid_calibration"
        self.assertEqual(MODULE.RGB_TESTS[16:17], [case])
        old = "\n".join("test " + name + " ... ok" for name in MODULE.RGB_TESTS if name != case) + "\n"
        full = old + "test " + case + " ... ok\n"
        summary = "test result: ok. 28 passed; 0 failed; 0 ignored;\n"
        MODULE.require_rgb_tests(full + summary)
        for bad in [
            old + "test result: ok. 16 passed; 0 failed; 0 ignored;\n",
            old + summary,
            full + "test result: ok. 16 passed; 0 failed; 0 ignored;\n",
            full + "test unexpected_case ... ok\n" + summary,
            full + "test unexpected_case ... FAILED\n" + summary,
            full + "test unexpected_case ... ignored\n" + summary,
            full + "test " + case + " ... ok\n" + summary,
            old + "test unexpected_case ... ok\n" + summary,
            old + "test " + MODULE.RGB_TESTS[0] + " ... ok\n" + summary,
            old + "test " + case + " ... FAILED\n" + summary,
            old + "test " + case + " ... ignored\n" + summary,
        ]:
            with self.subTest(stdout=bad), self.assertRaises(ValueError):
                MODULE.require_rgb_tests(bad)

    def test_intrinsics_fixture_preserves_exact_calibration_and_finite_geometry(self):
        source = "examples/m72_camera_intrinsics.sdf"
        self.assertEqual(MODULE.NOISY_EXAMPLES[42:43], (source,))
        poses = {"default::backdrop::body": (6, 0, 1),
                 "default::occluder_a::body": (2, -2, 1),
                 "default::occluder_b::body": (3, 2, 1),
                 "default::rig_a::body": (0, -2, 1), "default::rig_b::body": (0, 2, 1)}
        self.assertEqual(MODULE.NOISY_LINKS[source], poses)
        root = ET.parse(MODULE.ROOT / source).getroot()
        for model, expected in [("rig_a", [40.0, 48.0, 20.0, 25.0, 0.0]),
                                ("rig_b", [20.0, 24.0, 42.0, 20.0, 0.0])]:
            lens = root.find(f"./world/model[@name='{model}']/link/sensor/camera/lens")
            self.assertIsNotNone(lens)
            self.assertIsNone(lens.find("projection"))
            self.assertEqual([float(lens.findtext(f"intrinsics/{key}"))
                              for key in ("fx", "fy", "cx", "cy", "s")], expected)
        headline = "simulation_ns=2000000 iterations=2\n"
        rows = [name + " " + " ".join(map(str, xyz)) for name, xyz in sorted(poses.items())]
        good = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, good))
        bad = [headline, good.rstrip("\n"), good + "\n",
               headline + "\n".join(reversed(rows)) + "\n",
               good.replace("iterations=2", "iterations=1")]
        for index, row in enumerate(rows):
            bad.extend([headline + "\n".join(rows[:index] + rows[index + 1:]) + "\n",
                        good + row + "\n", good.replace(row, row + " 0"),
                        good.replace(row, row.rsplit(" ", 1)[0] + " nan")])
        for stdout in bad:
            with self.subTest(stdout=stdout):
                self.assertFalse(MODULE.noisy_output_matches(source, stdout))


class ExplicitProjectionQualification(unittest.TestCase):
    def test_projection_registry_requires_every_exact_case_once_with_its_outcome(self):
        case = "explicit_projection_keeps_workers_lazy_and_refuses_invalid_selected_matrices"
        self.assertEqual(MODULE.RGB_TESTS[17:18], [case])
        self.assertEqual(len(MODULE.RGB_TESTS), 28)
        rows = ["test " + name + " ... ok\n" for name in MODULE.RGB_TESTS]
        summary = "test result: ok. 28 passed; 0 failed; 0 ignored;\n"
        MODULE.require_rgb_tests("".join(rows) + summary)
        for index, row in enumerate(rows):
            rest = rows[:index] + rows[index + 1:]
            for bad in ["".join(rest) + summary,
                        "".join(rest) + row.replace(" ... ok", " ... FAILED") + summary,
                        "".join(rest) + row.replace(" ... ok", " ... ignored") + summary,
                        "".join(rest) + "test unexpected_case ... ok\n" + summary,
                        "".join(rest) + rows[(index + 1) % len(rows)] + summary,
                        "".join(rows) + row + summary]:
                with self.subTest(stdout=bad), self.assertRaises(ValueError):
                    MODULE.require_rgb_tests(bad)
        with self.assertRaises(ValueError):
            MODULE.require_rgb_tests("".join(rows) + summary.replace("28 passed", "18 passed"))

    def test_projection_fixture_keeps_distinct_matrices_and_exact_finite_poses(self):
        source = "examples/m73_camera_projection.sdf"
        self.assertEqual(MODULE.NOISY_EXAMPLES[43:44], (source,))
        poses = {"default::backdrop::body": (6, 0, 1),
                 "default::occluder_a::body": (2, -2, 1),
                 "default::occluder_b::body": (3, 2, 1),
                 "default::rig_a::body": (0, -2, 1), "default::rig_b::body": (0, 2, 1)}
        self.assertEqual(MODULE.NOISY_LINKS[source], poses)
        root = ET.parse(MODULE.ROOT / source).getroot()
        for model, k, p in [("rig_a", [52, 44, 34, 29, 0], [40, 48, 20, 25, 0, 0]),
                            ("rig_b", [36, 42, 26, 38, 0], [20, 24, 42, 20, 0, 0])]:
            lens = root.find(f"./world/model[@name='{model}']/link/sensor/camera/lens")
            self.assertIsNotNone(lens)
            self.assertEqual([float(lens.findtext(f"intrinsics/{key}"))
                              for key in ("fx", "fy", "cx", "cy", "s")], k)
            self.assertEqual([float(lens.findtext(f"projection/{key}"))
                              for key in ("p_fx", "p_fy", "p_cx", "p_cy", "tx", "ty")], p)
            self.assertNotEqual(k[:4], p[:4])
        headline = "simulation_ns=2000000 iterations=2\n"
        rows = [name + " " + " ".join(map(str, xyz)) for name, xyz in sorted(poses.items())]
        good = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, good))
        for index, row in enumerate(rows):
            for bad in [headline + "\n".join(rows[:index] + rows[index + 1:]) + "\n",
                        good + row + "\n", good.replace(row, row + " 0"),
                        good.replace(row, row.rsplit(" ", 1)[0] + " nan")]:
                with self.subTest(stdout=bad):
                    self.assertFalse(MODULE.noisy_output_matches(source, bad))
        for bad in [headline, good.rstrip("\n"), good + "\n",
                    headline + "\n".join(reversed(rows)) + "\n",
                    good.replace("iterations=2", "iterations=1")]:
            with self.subTest(stdout=bad):
                self.assertFalse(MODULE.noisy_output_matches(source, bad))


class SignedSkewQualification(unittest.TestCase):
    def test_skew_registry_keeps_every_case_once_and_rejects_all_bad_outcomes(self):
        case="signed_skew_keeps_workers_lazy_and_preserves_projection_refusals"
        self.assertEqual(MODULE.RGB_TESTS[18:19],[case])
        self.assertEqual(len(MODULE.RGB_TESTS),28)
        rows=["test "+name+" ... ok\n" for name in MODULE.RGB_TESTS]
        summary="test result: ok. 28 passed; 0 failed; 0 ignored;\n"
        MODULE.require_rgb_tests("".join(rows)+summary)
        for index,row in enumerate(rows):
            rest=rows[:index]+rows[index+1:]
            for bad in ["".join(rest)+summary,
                        "".join(rest)+row.replace(" ... ok"," ... FAILED")+summary,
                        "".join(rest)+row.replace(" ... ok"," ... ignored")+summary,
                        "".join(rest)+"test unexpected_case ... ok\n"+summary,
                        "".join(rest)+rows[(index+1)%len(rows)]+summary,
                        "".join(rows)+row+summary]:
                with self.subTest(stdout=bad),self.assertRaises(ValueError):MODULE.require_rgb_tests(bad)
        with self.assertRaises(ValueError):MODULE.require_rgb_tests("".join(rows)+summary.replace("28 passed","18 passed"))

    def test_skew_fixture_retains_signed_intrinsics_and_exact_finite_geometry(self):
        source="examples/m74_camera_skew.sdf"
        self.assertEqual(MODULE.NOISY_EXAMPLES[44:45],(source,))
        poses={"default::backdrop::body":(6,0,1),"default::occluder_a::body":(2,-2,1),
               "default::occluder_b::body":(3,2,1),"default::rig_a::body":(0,-2,1),"default::rig_b::body":(0,2,1)}
        self.assertEqual(MODULE.NOISY_LINKS[source],poses)
        root=ET.parse(MODULE.ROOT/source).getroot()
        for model,expected in [("rig_a",[52,44,34,29,36]),("rig_b",[36,42,26,38,-48])]:
            lens=root.find(f"./world/model[@name='{model}']/link/sensor/camera/lens")
            self.assertIsNotNone(lens);self.assertIsNone(lens.find("projection"))
            self.assertEqual([float(lens.findtext(f"intrinsics/{key}"))for key in ("fx","fy","cx","cy","s")],expected)
        headline="simulation_ns=2000000 iterations=2\n"
        rows=[name+" "+" ".join(map(str,xyz))for name,xyz in sorted(poses.items())]
        good=headline+"\n".join(rows)+"\n";self.assertTrue(MODULE.noisy_output_matches(source,good))
        for index,row in enumerate(rows):
            for bad in [headline+"\n".join(rows[:index]+rows[index+1:])+"\n",good+row+"\n",good.replace(row,row+" 0"),good.replace(row,row.rsplit(" ",1)[0]+" nan")]:
                with self.subTest(stdout=bad):self.assertFalse(MODULE.noisy_output_matches(source,bad))
        for bad in [headline,good.rstrip("\n"),good+"\n",headline+"\n".join(reversed(rows))+"\n",good.replace("iterations=2","iterations=1")]:
            with self.subTest(stdout=bad):self.assertFalse(MODULE.noisy_output_matches(source,bad))


class CameraVisibilityQualification(unittest.TestCase):
    def test_visibility_registry_preserves_exact_names_once_and_rejects_each_bad_outcome(self):
        case = "visibility_masks_keep_workers_lazy_and_refuse_reserved_camera_bits"
        self.assertEqual(MODULE.RGB_TESTS[19:20], [case])
        self.assertEqual(len(MODULE.RGB_TESTS), 28)
        rows = ["test " + name + " ... ok\n" for name in MODULE.RGB_TESTS]
        summary = "test result: ok. 28 passed; 0 failed; 0 ignored;\n"
        MODULE.require_rgb_tests("".join(rows) + summary)
        for index, row in enumerate(rows):
            rest = rows[:index] + rows[index + 1:]
            for bad in ["".join(rest) + summary,
                        "".join(rest) + row.replace(" ... ok", " ... FAILED") + summary,
                        "".join(rest) + row.replace(" ... ok", " ... ignored") + summary,
                        "".join(rest) + "test unexpected_case ... ok\n" + summary,
                        "".join(rest) + rows[(index + 1) % len(rows)] + summary,
                        "".join(rows) + row + summary]:
                with self.subTest(stdout=bad), self.assertRaises(ValueError):
                    MODULE.require_rgb_tests(bad)
        with self.assertRaises(ValueError):
            MODULE.require_rgb_tests("".join(rows) + summary.replace("28 passed", "19 passed"))

    def test_visibility_fixture_pins_camera_masks_visual_flags_and_exact_finite_geometry(self):
        source = "examples/m75_camera_visibility.sdf"
        self.assertEqual(MODULE.NOISY_EXAMPLES[45:46], (source,))
        self.assertEqual(len(MODULE.NOISY_EXAMPLES), 47)
        poses = {"default::backdrop::body": (6, 0, 1),
                 "default::occluder_a::body": (2, -2, 1),
                 "default::occluder_b::body": (3, 2, 1),
                 "default::rig_a::body": (0, -2, 1),
                 "default::rig_b::body": (0, 2, 1)}
        self.assertEqual(MODULE.NOISY_LINKS[source], poses)
        root = ET.parse(MODULE.ROOT / source).getroot()
        for model, kind, mask in [("rig_a", "camera", 5), ("rig_b", "depth_camera", 6)]:
            sensor = root.find(f"./world/model[@name='{model}']/link/sensor")
            self.assertEqual(sensor.get("type"), kind)
            self.assertEqual(int(sensor.findtext("camera/visibility_mask")), mask)
        for model, flags in [("backdrop", 4), ("occluder_a", 1), ("occluder_b", 2)]:
            visual = root.find(f"./world/model[@name='{model}']/link/visual")
            self.assertEqual(int(visual.findtext("visibility_flags")), flags)
        headline = "simulation_ns=2000000 iterations=2\n"
        rows = [name + " " + " ".join(map(str, xyz)) for name, xyz in sorted(poses.items())]
        good = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, good))
        for index, row in enumerate(rows):
            for bad in [headline + "\n".join(rows[:index] + rows[index + 1:]) + "\n",
                        good + row + "\n", good.replace(row, row + " 0"),
                        good.replace(row, row.rsplit(" ", 1)[0] + " nan")]:
                with self.subTest(stdout=bad):
                    self.assertFalse(MODULE.noisy_output_matches(source, bad))
        for bad in [headline, good.rstrip("\n"), good + "\n",
                    headline + "\n".join(reversed(rows)) + "\n",
                    good.replace("iterations=2", "iterations=1")]:
            with self.subTest(stdout=bad):
                self.assertFalse(MODULE.noisy_output_matches(source, bad))


class ProjectionOffsetsQualification(unittest.TestCase):
    def test_projection_offsets_registry_requires_every_case_once_and_each_outcome(self):
        case = "projection_offsets_keep_workers_lazy_and_refuse_nonfinite_selected_offsets"
        self.assertEqual(MODULE.RGB_TESTS[20:21], [case])
        self.assertEqual(len(MODULE.RGB_TESTS), 28)
        rows = ["test " + name + " ... ok\n" for name in MODULE.RGB_TESTS]
        summary = "test result: ok. 28 passed; 0 failed; 0 ignored;\n"
        MODULE.require_rgb_tests("".join(rows) + summary)
        for index, row in enumerate(rows):
            rest = rows[:index] + rows[index + 1:]
            for bad in ["".join(rest) + summary,
                        "".join(rest) + row.replace(" ... ok", " ... FAILED") + summary,
                        "".join(rest) + row.replace(" ... ok", " ... ignored") + summary,
                        "".join(rest) + "test unexpected_case ... ok\n" + summary,
                        "".join(rest) + rows[(index + 1) % len(rows)] + summary,
                        "".join(rows) + row + summary,
                        "".join(rows) + summary + summary]:
                with self.subTest(stdout=bad), self.assertRaises(ValueError):
                    MODULE.require_rgb_tests(bad)
        with self.assertRaises(ValueError):
            MODULE.require_rgb_tests("".join(rows) + summary.replace("28 passed", "20 passed"))

    def test_projection_offsets_fixture_pins_metadata_and_finite_world_without_images(self):
        source = "examples/m76_camera_projection_offsets.sdf"
        self.assertEqual(MODULE.NOISY_EXAMPLES[46:], (source,))
        self.assertEqual(len(MODULE.NOISY_EXAMPLES), 47)
        poses = {"default::backdrop::body": (6, 0, 1),
                 "default::occluder_a::body": (2, -2, 1),
                 "default::occluder_b::body": (3, 2, 1),
                 "default::rig_a::body": (0, -2, 1),
                 "default::rig_b::body": (0, 2, 1)}
        self.assertEqual(MODULE.NOISY_LINKS[source], poses)
        root = ET.parse(MODULE.ROOT / source).getroot()
        for model, kind, rate, topic, mask, k, p in [
            ("rig_a", "camera", 10, "rgb", 5, [30, 31, 20, 21, 0], [52, 36, 11, 45, -0.125, 0.25]),
            ("rig_b", "depth_camera", 20, "depth", 6, [36, 42, 26, 38, 0], [20, 24, 42, 20, 0.5, -0.75]),
        ]:
            sensor = root.find(f"./world/model[@name='{model}']/link/sensor")
            self.assertEqual(sensor.get("type"), kind)
            self.assertEqual(float(sensor.findtext("update_rate")), rate)
            self.assertEqual(sensor.findtext("topic"), f"/m76/{topic}/image")
            self.assertEqual(sensor.findtext("camera/camera_info_topic"), f"/m76/{topic}/camera_info")
            self.assertEqual(int(sensor.findtext("camera/visibility_mask")), mask)
            lens = sensor.find("camera/lens")
            self.assertEqual([float(lens.findtext("intrinsics/" + name)) for name in ("fx", "fy", "cx", "cy", "s")], k)
            self.assertEqual([float(lens.findtext("projection/" + name)) for name in ("p_fx", "p_fy", "p_cx", "p_cy", "tx", "ty")], p)
            self.assertEqual([int(sensor.findtext("camera/image/" + name)) for name in ("width", "height")], [64, 64])
        headline = "simulation_ns=2000000 iterations=2\n"
        rows = [name + " " + " ".join(map(str, xyz)) for name, xyz in sorted(poses.items())]
        good = headline + "\n".join(rows) + "\n"
        self.assertTrue(MODULE.noisy_output_matches(source, good))
        for index, row in enumerate(rows):
            for bad in [headline + "\n".join(rows[:index] + rows[index + 1:]) + "\n",
                        good + row + "\n", good.replace(row, row + " 0"),
                        good.replace(row, row.rsplit(" ", 1)[0] + " nan")]:
                with self.subTest(stdout=bad):
                    self.assertFalse(MODULE.noisy_output_matches(source, bad))
        for bad in [headline, good.rstrip("\n"), good + "\n",
                    headline + "\n".join(reversed(rows)) + "\n",
                    good.replace("iterations=2", "iterations=1")]:
            with self.subTest(stdout=bad):
                self.assertFalse(MODULE.noisy_output_matches(source, bad))
