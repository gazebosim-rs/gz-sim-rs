#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Additional native-off execution proof; never replaces the full coverage profiles.

Forty-one copied example SDFs run once each through the retained actual CLI. These
finite load/step controls are separate from Rust test counts and canonical wire
or statistical/native-model evidence; clean installed runs remain separate.
"""
import argparse
from contextlib import ExitStack, contextmanager
import fcntl
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
import verify

ROOT = Path(__file__).resolve().parents[1]
SCENE = "crates/gz-sim-scene/src/lib.rs"
NOISY_EXAMPLES = (
    "examples/m21_altimeter_noise.sdf",
    "examples/m22_air_pressure_noise.sdf",
    "examples/m23_magnetometer_noise.sdf",
    "examples/m24_cpu_lidar_noise.sdf",
    "examples/m26_air_speed.sdf",
    "examples/m27_pose_publisher.sdf",
    "examples/m28_air_speed_noise.sdf",
    "examples/m30_logical_camera.sdf",
    "examples/m31_pose_static_publisher.sdf",
    "examples/m33_robot_sensors.sdf",
    "examples/m34_odometry_publisher.sdf",
    "examples/m35_apply_link_wrench.sdf",
    "examples/m36_wrench_odometry.sdf",
    "examples/m38_odometry_3d.sdf",
    "examples/m39_odometry_translation_offsets.sdf",
    "examples/m41_air_speed_wind.sdf",
    "examples/m42_joint_force_feedback.sdf",
    "examples/m43_imu_reference_frames.sdf",
    "examples/m45_imu_custom_world.sdf",
    "examples/m46_odometry_rotation_offsets.sdf",
    "examples/m47_odometry_noise.sdf",
    "examples/m48_imu_world_heading.sdf",
    "examples/m49_multiple_altimeters.sdf",
    "examples/m50_multiple_air_pressures.sdf",
    "examples/m51_multiple_air_speeds.sdf",
    "examples/m52_multiple_magnetometers.sdf",
    "examples/m53_multiple_logical_cameras.sdf",
    "examples/m54_multiple_lidars.sdf",
    "examples/m55_multiple_pose_publishers.sdf",
    "examples/m56_multiple_odometry_publishers.sdf",
    "examples/m57_multiple_joint_state_publishers.sdf",
    "examples/m58_multiple_joint_controllers.sdf",
    "examples/m59_multiple_diff_drives.sdf",
    "examples/m61_eight_diff_drives.sdf",
    "examples/m62_eight_joint_controllers.sdf",
    "examples/m63_two_rgb_cameras.sdf",
    "examples/m64_rgb_cylinder.sdf",
    "examples/m66_rgb_sphere.sdf",
    "examples/m67_rgb_ellipsoid.sdf",
    "examples/m68_depth_primitives.sdf",
    "examples/m69_two_depth_cameras.sdf",
    "examples/m71_mixed_cameras.sdf",
    "examples/m72_camera_intrinsics.sdf",
    "examples/m73_camera_projection.sdf",
    "examples/m74_camera_skew.sdf",
    "examples/m75_camera_visibility.sdf",
    "examples/m76_camera_projection_offsets.sdf",
)
NOISY_ASSETS = ("examples/meshes/m16-asymmetric.obj",)
NOISY_OUTPUT = "simulation_ns=2000000 iterations=2\n"
NOISY_LINKS = {
    **{source: {"default::rig::body": (0, 0, 3)} for source in NOISY_EXAMPLES[:3]},
    NOISY_EXAMPLES[3]: {"default::scanner::body": (0, 0, 0), "default::target::body": (5, 0, 0)},
    "examples/m26_air_speed.sdf": {"default::rig::body": (0, 0, 3)},
    "examples/m27_pose_publisher.sdf": {
        "default::rig::base": (1, 2, 3),
        "default::rig::tip": (1 + 0.8 * math.cos(0.6), 2 + 0.8 * math.sin(0.6), 3),
    },
    "examples/m28_air_speed_noise.sdf": {"default::rig::body": (0, 0, 3)},
    "examples/m30_logical_camera.sdf": {
        "default::behind::body": (-3, 0, 3),
        "default::rig::body": (0, 0, 3),
        "default::target::body": (4, 0, 3),
    },
    "examples/m31_pose_static_publisher.sdf": {
        "default::rig::base": (1, 2, 3),
        "default::rig::tip": (1 + 0.8 * math.cos(0.6), 2 + 0.8 * math.sin(0.6), 3),
    },
    "examples/m33_robot_sensors.sdf": {
        "default::ground::body": (0, 0, -0.1),
        "default::m33_target::body": (3, 0, 0.55),
        "default::obj_landmark::body": (1.5, 1.5, 0),
        # Gravity/contact-dependent robot poses have finite load/step credit only.
        "default::robot::base_link": None,
        "default::robot::left_wheel": None,
        "default::robot::right_wheel": None,
    },
    "examples/m34_odometry_publisher.sdf": {"default::rig::body": (2, -1, 3)},
    "examples/m35_apply_link_wrench.sdf": {
        "default::other::body": (0, 3, 0),
        "default::rig::body": (0, 0, 0),
    },
    "examples/m36_wrench_odometry.sdf": {"default::rig::body": (2, -1, 3)},
    "examples/m38_odometry_3d.sdf": {"default::rig::body": (2, -1, 3)},
    "examples/m39_odometry_translation_offsets.sdf": {"default::rig::body": (2, -1, 3)},
    "examples/m41_air_speed_wind.sdf": {"default::rig::body": (0, 0, 3)},
    "examples/m42_joint_force_feedback.sdf": {"default::rotor::body": (0, 0, 0)},
    "examples/m43_imu_reference_frames.sdf": {"default::rig::body": (2, -1, 3)},
    "examples/m45_imu_custom_world.sdf": {"default::rig::body": (2, -1, 3)},
    "examples/m46_odometry_rotation_offsets.sdf": {"default::rig::body": (2, -1, 3)},
    "examples/m47_odometry_noise.sdf": {"default::rig::body": (2, -1, 3)},
    "examples/m48_imu_world_heading.sdf": {"default::rig::body": (2, -1, 3)},
    "examples/m49_multiple_altimeters.sdf": {"default::rig::body": (0, 0, 3)},
    "examples/m50_multiple_air_pressures.sdf": {"default::rig::body": (0, 0, 3)},
    "examples/m51_multiple_air_speeds.sdf": {"default::rig::body": (0, 0, 3)},
    "examples/m52_multiple_magnetometers.sdf": {"default::rig::body": (0, 0, 3)},
    "examples/m53_multiple_logical_cameras.sdf": {"default::rig::body": (0, 0, 3)},
    "examples/m54_multiple_lidars.sdf": {
        "default::left_scanner::body": (0, 2, 0),
        "default::right_scanner::body": (0, -2, 0),
        "default::wall::body": (5, 0, 0),
    },
    "examples/m55_multiple_pose_publishers.sdf": {
        "default::rig::base": (1, 2, 3),
        "default::rig::tip": (1 + 0.8 * math.cos(0.6), 2 + 0.8 * math.sin(0.6), 3),
        "default::peer::base": (1, 8, 3),
        "default::peer::tip": (1 + 0.8 * math.cos(0.6), 8 + 0.8 * math.sin(0.6), 3),
    },
    "examples/m56_multiple_odometry_publishers.sdf": {
        "default::planar::body": (2, -1, 3),
        "default::spatial::body": (2, 8, 3),
    },
    "examples/m57_multiple_joint_state_publishers.sdf": {
        # Passive gravity-driven joints earn finite load/step credit only.
        "default::arm0::base": None,
        "default::arm0::tip": None,
        "default::arm1::base": None,
        "default::arm1::tip": None,
    },
    "examples/m58_multiple_joint_controllers.sdf": {
        "default::arm_left::base": None,
        "default::arm_left::tip": None,
        "default::arm_right::base": None,
        "default::arm_right::tip": None,
        "default::ground::body": (0, 0, -0.1),
    },
    "examples/m59_multiple_diff_drives.sdf": {
        # Native wheel/body dynamics earn finite load/step credit, not a trajectory claim.
        "default::robot_left::base_link": None,
        "default::robot_left::left_wheel": None,
        "default::robot_left::right_wheel": None,
        "default::robot_right::base_link": None,
        "default::robot_right::left_wheel": None,
        "default::robot_right::right_wheel": None,
        "default::ground::body": (0, 0, -0.1),
    },
    "examples/m61_eight_diff_drives.sdf": {
        **{f"default::robot_{index}::{link}": None
           for index in range(8) for link in ("base_link", "left_wheel", "right_wheel")},
        "default::ground::body": (0, 0, -0.1),
    },
    "examples/m62_eight_joint_controllers.sdf": {
        **{f"default::arm_{index}::{link}": None
           for index in range(8) for link in ("base", "tip")},
        "default::ground::body": (0, 0, -0.1),
    },
    "examples/m63_two_rgb_cameras.sdf": {
        "default::rig_a::body": (0, -2, 1),
        "default::rig_b::body": (0, 2, 1),
        "default::target_a::body": (4, -2, 1),
        "default::target_b::body": (4, 2, 1),
    },
    "examples/m64_rgb_cylinder.sdf": {
        "default::rig::body": (0, 0, 0),
        "default::cylinder::body": (4, 0, 0),
        "default::backdrop::body": (7, 0, 0),
        "default::occluder::body": (2, 0, 0),
    },
    "examples/m66_rgb_sphere.sdf": {
        "default::rig::body": (0, 0, 0),
        "default::sphere::body": (4, 0, 0),
        "default::backdrop::body": (7, 0, 0),
        "default::occluder::body": (2, 0, 0),
    },
    "examples/m67_rgb_ellipsoid.sdf": {
        "default::rig::body": (0, 0, 0),
        "default::ellipsoid::body": (4, 0, 0),
        "default::backdrop::body": (7, 0, 0),
        "default::occluder::body": (2, 0, 0),
    },
    "examples/m68_depth_primitives.sdf": {
        "default::backdrop::body": (7, 0, 0),
        "default::cylinder::body": (4, -1.5, 0),
        "default::ellipsoid::body": (4, 1.5, 0),
        "default::occluder::body": (2, 0, 0),
        "default::rig::body": (0, 0, 0),
        "default::sphere::body": (4, 0, 0),
    },
    "examples/m69_two_depth_cameras.sdf": {
        "default::rig_a::body": (0, -2, 1),
        "default::rig_b::body": (0, 2, 1),
        "default::backdrop::body": (6, 0, 1),
        "default::occluder_a::body": (2, -2, 1),
        "default::occluder_b::body": (3, 2, 1),
    },
    "examples/m71_mixed_cameras.sdf": {
        "default::rig_a::body": (0, -2, 1),
        "default::rig_b::body": (0, 2, 1),
        "default::backdrop::body": (6, 0, 1),
        "default::occluder_a::body": (2, -2, 1),
        "default::occluder_b::body": (3, 2, 1),
    },
    "examples/m72_camera_intrinsics.sdf": {
        "default::rig_a::body": (0, -2, 1),
        "default::rig_b::body": (0, 2, 1),
        "default::backdrop::body": (6, 0, 1),
        "default::occluder_a::body": (2, -2, 1),
        "default::occluder_b::body": (3, 2, 1),
    },
    "examples/m73_camera_projection.sdf": {
        "default::rig_a::body": (0, -2, 1),
        "default::rig_b::body": (0, 2, 1),
        "default::backdrop::body": (6, 0, 1),
        "default::occluder_a::body": (2, -2, 1),
        "default::occluder_b::body": (3, 2, 1),
    },
    "examples/m74_camera_skew.sdf": {
        "default::rig_a::body": (0, -2, 1),
        "default::rig_b::body": (0, 2, 1),
        "default::backdrop::body": (6, 0, 1),
        "default::occluder_a::body": (2, -2, 1),
        "default::occluder_b::body": (3, 2, 1),
    },
    "examples/m75_camera_visibility.sdf": {
        "default::rig_a::body": (0, -2, 1),
        "default::rig_b::body": (0, 2, 1),
        "default::backdrop::body": (6, 0, 1),
        "default::occluder_a::body": (2, -2, 1),
        "default::occluder_b::body": (3, 2, 1),
    },
    "examples/m76_camera_projection_offsets.sdf": {
        "default::rig_a::body": (0, -2, 1),
        "default::rig_b::body": (0, 2, 1),
        "default::backdrop::body": (6, 0, 1),
        "default::occluder_a::body": (2, -2, 1),
        "default::occluder_b::body": (3, 2, 1),
    },
}
TARGETS = {
    "gz-sim-scene": ("no_native_backends", [
        "rapier_and_tpe_still_load_and_step_without_native_engines",
    ]),
    "gz-sim-cli": ("no_native_runtime", [
        "non_native_executable_runs_rapier_and_tpe",
        "native_short_names_and_plugin_aliases_fail_instead_of_falling_back",
    ]),
}
EXECUTABLE_SOURCES = {
    "gz-sim-rs": "crates/gz-sim-cli/src/main.rs",
    "no_native_backends": "crates/gz-sim-scene/tests/no_native_backends.rs",
    "no_native_runtime": "crates/gz-sim-cli/tests/no_native_runtime.rs",
}
RGB_TESTS = [
    "camera_worker_flag_requires_server_mode",
    "no_configured_camera_never_starts_the_operator_worker",
    "admitted_rgb_camera_without_image_interest_keeps_its_worker_lazy",
    "camera_worker_and_calibration_errors_fail_before_a_successful_run",
    "camera_and_server_use_distinct_listeners_and_release_the_fixed_server_address",
    "camera_owner_shuts_down_when_viewer_setup_fails_and_its_listener_can_be_reused",
    "configured_camera_without_zenoh_config_uses_the_default_network_lazily",
    "actual_image_interest_bounds_silent_worker_backpressure_and_propagates_spawn_failure",
    "admitted_depth_camera_without_image_interest_keeps_its_worker_lazy",
    "cli_two_camera_path_preserves_single_and_headless_refusal",
    "cli_sphere_rgb_keeps_worker_lazy_and_depth_and_owner_refusals",
    "cli_ellipsoid_rgb_keeps_worker_lazy_and_depth_and_owner_refusals",
    "cli_primitive_depth_keeps_all_static_poses_and_worker_lazy_without_demand",
    "cli_two_depth_cameras_keep_workers_lazy_and_refuse_unowned_or_too_many_cameras",
    "listener_only_camera_cli_delivers_info_on_the_world_peer_without_a_worker",
    "mixed_camera_opt_in_preserves_default_refusal_and_lazy_workers",
    "explicit_intrinsics_keep_workers_lazy_and_refuse_invalid_calibration",
    "explicit_projection_keeps_workers_lazy_and_refuses_invalid_selected_matrices",
    "signed_skew_keeps_workers_lazy_and_preserves_projection_refusals",
    "visibility_masks_keep_workers_lazy_and_refuse_reserved_camera_bits",
    "projection_offsets_keep_workers_lazy_and_refuse_nonfinite_selected_offsets",
    "camera_listener_port_selection_preserves_inclusive_bounds_and_distinctness",
    "camera_listener_port_selection_refuses_malformed_and_insufficient_ranges",
    "camera_listener_reservations_exclude_automatic_sources_and_release_exact_addresses",
    "synchronized_rgbd_cli_runs_both_modes_lazily_and_rejects_invalid_families_before_io",
    # The included isolation module contributes these real libtest cases too.
    "isolation::tests::actual_nocapture_child_diagnostics_preserve_exact_single_test_proof",
    "isolation::tests::child_protocol_rejects_other_missing_failed_or_duplicate_results",
    "isolation::tests::selected_success_allows_owned_diagnostics_before_the_completion",
]
# The retained directory and feature names stay RGB for compatibility. This
# CPU-only proof also covers loaded depth admission without demand or GPU images.
RGB_SOURCES = {"gz-sim-rs": EXECUTABLE_SOURCES["gz-sim-rs"],
               "rgb_camera": "crates/gz-sim-cli/tests/rgb_camera.rs"}
# Cargo builds ordinary sibling binaries while compiling the CLI integration test.
# Attest their feature, source and role separately from the two exercised RGB objects.
CPU_COMPANIONS = {
    "gz-sim-local-replay": "crates/gz-sim-cli/src/bin/gz-sim-local-replay.rs",
    "gz-sim-control": "crates/gz-sim-cli/src/bin/gz-sim-control.rs",
    "gz-sim-wheel-course": "crates/gz-sim-cli/src/bin/gz-sim-wheel-course.rs",
    "gz-sim-warehouse": "crates/gz-sim-cli/src/bin/gz-sim-warehouse.rs",
}
RGB_CARGO_SOURCES = {**RGB_SOURCES, **CPU_COMPANIONS}
GPU_PACKAGES = {"gz-renderer", "gz-render-worker", "bevy_render", "bevy_window", "bevy_winit",
                "bevy_core_pipeline", "bevy_pbr", "bevy_shader", "ash", "naga", "vulkano",
                "winit", "raw-window-handle"}
GPU_LIBRARIES = ("libvulkan", "libEGL", "libGL.so", "libGLX", "libOpenGL", "libwgpu")


CACHE_POLICY = "retained-exclusive-cache-v1"


@contextmanager
def runtime_targets():
    """Only build products persist; each invocation owns fresh proof directories."""
    if not os.environ.get("GZ_VERIFY_BUILD_CACHE"):
        yield None  # Preserve the standalone private-target interface.
        return
    if not re.fullmatch(r"[0-9a-f]{64}", Path(os.environ["GZ_VERIFY_BUILD_CACHE"]).name):
        raise ValueError("runtime compiler cache must use an admitted namespace")
    with ExitStack() as stack:
        targets = {}
        for lane in ("coverage-headless",):
            target = verify.build_target(lane)
            descriptor = os.open(target / ".qualification-lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
            stack.callback(os.close, descriptor)
            info = os.fstat(descriptor)
            if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
                    or info.st_nlink != 1 or info.st_mode & 0o022):
                raise ValueError("unsafe runtime compiler lane lock")
            try:
                fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise ValueError("runtime compiler lane is busy") from error
            targets[lane] = target
        yield {"rapier-runtime": targets["coverage-headless"], "rapier-rgb": targets["coverage-headless"]}


def target_policy(target, cached):
    if not cached:
        return {"private_target_removed": True}
    return {"private_target_removed": False, "build_target_policy": CACHE_POLICY,
            "build_cache_namespace": str(target.parent), "test_profile": verify.test_profile_policy(),
            "instrumentation_wrapper": {"path": str(target.parent / "wrappers" /
                ("rustc-coverage-" + digest(ROOT / "scripts/rustc-coverage.py"))),
                "sha256": digest(ROOT / "scripts/rustc-coverage.py")}}


def validate_target_policy(report, source, lane, wrapper_sha):
    """Validate attribution, never consume mutable compiler products as evidence."""
    text = report.get("target_root", "")
    target = Path(text)
    if not target.is_absolute() or ".." in target.parts or str(target) != text:
        raise ValueError("unsafe original runtime target attribution")
    if "build_target_policy" not in report:
        if (report.get("private_target_removed") is not True or target.parent != source / "target"
                or not target.name.startswith(lane + "-")):
            raise ValueError("unsafe private runtime target attribution")
    elif (report.get("build_target_policy") != CACHE_POLICY
          or report.get("private_target_removed") is not False
          or report.get("build_cache_namespace") != str(target.parent)
          or not re.fullmatch(r"[0-9a-f]{64}", target.parent.name)
          or target.name != "coverage-headless" or report.get("test_profile") != verify.test_profile_policy()
          or report.get("instrumentation_wrapper") != {"path": str(target.parent / "wrappers" /
              ("rustc-coverage-" + wrapper_sha)), "sha256": wrapper_sha}):
        raise ValueError("unsafe retained runtime compiler policy")
    return target


def runtime_environment(target, wrapper, raw):
    env = dict(os.environ, CARGO_TARGET_DIR=str(target), CARGO_INCREMENTAL="0",
               CARGO_PROFILE_DEV_DEBUG="0", CARGO_PROFILE_TEST_DEBUG="0", RUSTFLAGS="",
               CARGO_PROFILE_TEST_OPT_LEVEL="1", CARGO_PROFILE_TEST_DEBUG_ASSERTIONS="true",
               CARGO_PROFILE_TEST_OVERFLOW_CHECKS="true",
               CARGO_PROFILE_TEST_CODEGEN_UNITS=str(verify.TEST_CODEGEN_UNITS),
               RUSTC_WORKSPACE_WRAPPER=str(wrapper), LLVM_PROFILE_FILE=str(raw / "%p-%m.profraw"))
    env.pop("CARGO_ENCODED_RUSTFLAGS", None)
    verify.cpu_environment_defaults(env)
    return env


def check_runtime_profiles(events, metadata):
    packages = verify.test_package_profiles(metadata)
    manifests = {row["id"]: row["manifest_path"] for row in metadata["packages"]}
    artifacts = [row for row in events if row.get("reason") == "compiler-artifact"
                 and row.get("executable") and "custom-build" not in row.get("target", {}).get("kind", [])]
    verify.check_test_artifact_profiles(artifacts, packages)
    if any(row.get("manifest_path") != manifests[row["package_id"]] for row in artifacts):
        raise ValueError("runtime artifact manifest differs from locked Cargo metadata")


def runtime_metadata(directory, command):
    verify.profile_package_metadata(directory, command)
    return json.loads((directory / "cargo-metadata.json").read_text())


def rgb_command():
    return ["cargo", "test", "--locked", "--offline", "-p", "gz-sim-cli",
            "--no-default-features", "--features", "rgb-camera", "--test", "rgb_camera",
            "--message-format=json", *verify.test_profile_config(), "--", "--nocapture", "--test-threads=1"]


def require_rgb_tests(stdout):
    totals = re.findall(r"test result: ok\. (\d+) passed; (\d+) failed; (\d+) ignored;", stdout)
    results = re.findall(r"^test (\S+) \.\.\. ([^\r\n]+)\r?$", stdout, re.M)
    if (len(totals) != 1 or tuple(map(int, totals[0])) != (len(RGB_TESTS), 0, 0)
            or len(results) != len(RGB_TESTS)
            or {name for name, _ in results} != set(RGB_TESTS)
            or any(result != "ok" for _, result in results)):
        raise ValueError("missing/failed/skipped native-free RGB cases")


def rgb_artifacts(events, source_root, target):
    objects = {}
    for event in events:
        if event.get("reason") != "compiler-artifact":
            continue
        name = event["target"]["name"]
        package = name.replace("_", "-")
        if (package in {"gz-physics-dart", "gz-physics-mujoco"}
                or name in GPU_PACKAGES or package in GPU_PACKAGES or package.startswith("wgpu")
                or "native-backends" in event["features"]):
            raise ValueError("native/GPU dependency in native-free RGB artifacts")
        if not event.get("executable"):
            continue
        original = event["executable"]
        path = Path(original)
        if (not path.is_absolute() or ".." in path.parts or str(path) != original
                or not path.is_relative_to(target) or name not in RGB_CARGO_SOURCES
                or name in objects or event["features"] != ["rgb-camera"]
                or event["target"]["kind"] != ["test" if name == "rgb_camera" else "bin"]
                or event["profile"]["test"] != (name == "rgb_camera")
                or event["target"]["src_path"] != str(source_root / RGB_CARGO_SOURCES[name])):
            raise ValueError("RGB executable is not its actual feature/target/source")
        objects[name] = event
    if set(objects) != set(RGB_CARGO_SOURCES):
        raise ValueError("missing native-free RGB Cargo executable")
    return {name: objects[name] for name in RGB_SOURCES}


def validate_rgb_closure(root, closure, binary):
    spec = importlib.util.spec_from_file_location("rgb_runtime_closure", root / "scripts/check-rapier-runtime.py")
    checker = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(checker)
    packages = set(closure.get("packages", []))
    libraries = closure.get("libraries", "")
    command = ["cargo", "tree", "--locked", "--offline", "-p", "gz-sim-cli", "--no-default-features",
               "--edges", "normal,build", "--prefix", "none", "--format", "{p}", "--features", "rgb-camera"]
    if (closure.get("binary") != binary or closure.get("cargo_command") != command
            or checker.validate_closure("\n".join(sorted(packages)), libraries) != sorted(packages)
            or not {"gz-camera-output", "gz-render-client", "gz-render-protocol", "gz-render-scene", "gz-render-frame"} <= packages
            or packages & GPU_PACKAGES or any(name.startswith("wgpu") for name in packages)
            or not libraries.strip() or any(name in libraries for name in GPU_LIBRARIES)):
        raise ValueError("native-free RGB closure is missing, mislabeled or includes GPU dependencies")


def validate_rgb_evidence(root, directory, report, observed_root, hashes):
    if (not isinstance(report, dict) or report.get("state") != "passed"
            or report.get("features") != ["rgb-camera"]):
        raise ValueError("missing or incomplete native-free RGB evidence")
    target = validate_target_policy(report, observed_root, "rapier-rgb", inputs(root)["scripts/rustc-coverage.py"])
    rgb = directory / "rgb-camera"
    if (rgb / "target").exists():
        raise ValueError("RGB compilation cache was not retired")
    required = {"inputs.json", "command.json", "stdout", "stderr", "cargo-events.json", "objects.json",
                "closure.stdout", "closure.stderr", "coverage.json", "coverage.lcov", "merged.profdata"}
    if (not {"rgb-camera/" + name for name in required} <= hashes.keys()
            or not any(name.startswith("rgb-camera/raw/") and name.endswith(".profraw") for name in hashes)):
        raise ValueError("missing native-free RGB raw/report evidence")
    if json.loads((rgb / "inputs.json").read_text()) != inputs(root):
        raise ValueError("native-free RGB source/input binding differs")
    if json.loads((rgb / "command.json").read_text()) != rgb_command():
        raise ValueError("native-free RGB command differs")
    require_rgb_tests((rgb / "stdout").read_text())
    coverage = json.loads((rgb / "coverage.json").read_text())
    names = {entry["filename"] for data in coverage.get("data", []) for entry in data.get("files", [])}
    lcov = (rgb / "coverage.lcov").read_text()
    for source in ["crates/gz-sim-cli/src/main.rs", "crates/gz-sim-cli/src/live.rs"]:
        name = str(observed_root / source)
        if name not in names or f"SF:{name}\n" not in lcov:
            raise ValueError("native-free RGB reports lack their actual CLI source")
    events = json.loads((rgb / "cargo-events.json").read_text())
    if "build_target_policy" in report:
        if "rgb-camera/cargo-metadata.json" not in hashes:
            raise ValueError("missing RGB locked Cargo metadata")
        check_runtime_profiles(events, json.loads((rgb / "cargo-metadata.json").read_text()))
    objects = rgb_artifacts(events, observed_root, target)
    bindings = report.get("objects_bound_after_execution")
    if not bindings or json.loads((rgb / "objects.json").read_text()) != bindings:
        raise ValueError("missing retained native-free RGB object bindings")
    seen, saved_names = set(), set()
    for item in bindings:
        event = item.get("cargo_artifact", {})
        name = event.get("target", {}).get("name")
        saved = item.get("retained_path", "")
        if (name in seen or saved in saved_names or objects.get(name) != event or item.get("original_path") != event.get("executable")
                or not saved.startswith("rgb-camera/objects/") or hashes.get(saved) != item.get("sha256")):
            raise ValueError("unbound native-free RGB object copy")
        seen.add(name)
        saved_names.add(saved)
    if seen != set(RGB_SOURCES):
        raise ValueError("missing retained native-free RGB executable")
    validate_rgb_closure(root, json.loads((rgb / "closure.stdout").read_text()), objects["gz-sim-rs"]["executable"])


def digest(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def noisy_command(binary, fixture):
    return [str(binary), str(fixture), "--physics-engine", "rapier", "--iterations", "2",
            "--step-ns", "1000000"]


def noisy_output_matches(source, stdout):
    rows = stdout.splitlines()
    links = sorted(NOISY_LINKS[source].items())
    if not stdout.endswith("\n") or not rows or rows[0] != NOISY_OUTPUT.rstrip("\n") or len(rows) != len(links) + 1:
        return False
    for row, (name, position) in zip(rows[1:], links):
        fields = row.split(" ")
        if len(fields) != 4 or fields[0] != name:
            return False
        try:
            actual = tuple(float(value) for value in fields[1:])
        except ValueError:
            return False
        if position is None:
            # Only explicitly listed M33 dynamic and M57/M58/M59/M61/M62 articulated links use this policy.
            # This is finite stepping, not a trajectory expectation or tolerance.
            if not all(math.isfinite(value) for value in actual):
                return False
        elif source in {"examples/m27_pose_publisher.sdf", "examples/m31_pose_static_publisher.sdf",
                       "examples/m55_multiple_pose_publishers.sdf"}:
            # These fixtures share the same unforced, zero-gravity articulated geometry.
            # Keep the existing 1e-12 native component bound for f64 composition;
            # all other fixtures, including LogicalCamera, stay exact.
            if not all(math.isfinite(value) and math.isclose(value, expected, rel_tol=0, abs_tol=1e-12)
                       for value, expected in zip(actual, position)):
                return False
        elif actual != position:
            return False
    return True


def noisy_asset_bindings(root, directory):
    bindings = []
    for source in NOISY_ASSETS:
        original = root / source
        retained = directory / source
        for base, path, is_source in [(root, original, True), (directory, retained, False)]:
            if (not path.is_file() or path.is_symlink()
                    or any((base / parent).is_symlink() for parent in Path(source).parents)
                    or not 0 < path.stat().st_size <= 1024**2
                    or (path.stat().st_mode & 0o111 if is_source
                        else path.stat().st_mode & 0o777 != 0o644)):
                raise ValueError("missing or unsafe relative noisy-example asset: " + source)
        # Source POSIX write bits may differ (e.g. 0664 locally, 0644 in a
        # SourceZIP). The caller binds Git mode 100644 separately; this record's
        # mode describes only the newly normalized owned retained copy.
        expected = {"source": source, "retained_path": source,
                    "sha256": digest(original), "bytes": original.stat().st_size, "mode": 0o644}
        if digest(retained) != expected["sha256"] or retained.stat().st_size != expected["bytes"]:
            raise ValueError("relative noisy-example asset differs: " + source)
        bindings.append(expected)
    return bindings


def validate_noisy_examples(root, directory, record, observed_root, objects):
    """Require every declared copied-binary control, not Rust test-count credit."""
    if not isinstance(record, dict) or record.get("schema_version") != 1:
        raise ValueError("missing copied noisy-example executions")
    if json.loads((directory / "noisy-examples.json").read_text()) != record:
        raise ValueError("noisy-example execution record differs")
    origin_text = record.get("source_directory", "")
    origin = Path(origin_text)
    if (not origin.is_absolute() or ".." in origin.parts or str(origin) != origin_text
            or not origin.is_relative_to(observed_root / "artifacts")):
        raise ValueError("invalid original noisy-example directory")
    cli = [item for item in objects if item["cargo_artifact"]["target"]["name"] == "gz-sim-rs"]
    if len(cli) != 1:
        raise ValueError("no unique actual copied CLI for noisy examples")
    cli = cli[0]
    mode = (directory / cli["retained_path"]).stat().st_mode & 0o777
    if record.get("binary") != {"retained_path": cli["retained_path"], "sha256": cli["sha256"], "mode": mode} or not mode & 0o111:
        raise ValueError("noisy-example copied CLI identity differs")
    if record.get("assets") != noisy_asset_bindings(root, directory):
        raise ValueError("relative noisy-example asset bindings differ")
    runs = record.get("runs")
    if not isinstance(runs, list) or len(runs) != len(NOISY_EXAMPLES):
        raise ValueError("missing or duplicate noisy-example executions")
    for source, run in zip(NOISY_EXAMPLES, runs):
        saved = "examples/" + Path(source).name
        fixture = directory / saved
        source_mode = (root / source).stat().st_mode & 0o777
        if (run.get("source") != source or run.get("retained_fixture") != saved
                or run.get("fixture_sha256") != digest(root / source)
                or not fixture.is_file() or fixture.is_symlink() or digest(fixture) != run["fixture_sha256"]
                or fixture.stat().st_mode & 0o777 != source_mode or run.get("fixture_mode") != source_mode):
            raise ValueError("noisy-example fixture identity differs: " + source)
        if (run.get("argv") != noisy_command(origin / cli["retained_path"], origin / saved)
                or run.get("actual_exit_code") != 0 or not noisy_output_matches(source, run.get("stdout", ""))
                or run.get("stderr") != ""):
            raise ValueError("failed or mislabeled copied noisy-example execution: " + source)


def run_noisy_examples(root, directory, objects, env):
    cli = [item for item in objects if item["cargo_artifact"]["target"]["name"] == "gz-sim-rs"]
    if len(cli) != 1:
        raise ValueError("no unique actual copied CLI for noisy examples")
    cli = cli[0]; binary = directory / cli["retained_path"]
    if digest(binary) != cli["sha256"]:
        raise ValueError("copied CLI changed before noisy examples")
    record = {"schema_version": 1, "source_directory": str(directory),
              "binary": {"retained_path": cli["retained_path"], "sha256": cli["sha256"],
                         "mode": binary.stat().st_mode & 0o777}, "runs": []}
    (directory / "examples").mkdir()
    for source in NOISY_ASSETS:
        original = root / source
        if (not original.is_file() or original.is_symlink()
                or any((root / parent).is_symlink() for parent in Path(source).parents)
                or not 0 < original.stat().st_size <= 1024**2
                or original.stat().st_mode & 0o111):
            raise ValueError("missing or unsafe source noisy-example asset: " + source)
        retained = directory / source
        retained.parent.mkdir(parents=True)
        shutil.copy2(original, retained)
        retained.chmod(0o644)
    record["assets"] = noisy_asset_bindings(root, directory)
    (directory / "noisy-examples.json").write_text(json.dumps(record, indent=2) + "\n")
    for source in NOISY_EXAMPLES:
        original = root / source; saved = "examples/" + original.name; fixture = directory / saved
        expected = digest(original); mode = original.stat().st_mode & 0o777
        shutil.copy2(original, fixture)
        if digest(fixture) != expected or fixture.stat().st_mode & 0o777 != mode:
            raise ValueError("noisy-example copy differs: " + source)
        command = noisy_command(binary, fixture)
        result = subprocess.run(command, cwd=directory, env=env, capture_output=True, text=True, timeout=30)
        record["runs"].append({"source": source, "retained_fixture": saved, "fixture_sha256": expected,
                               "fixture_mode": mode, "argv": command, "actual_exit_code": result.returncode,
                               "stdout": result.stdout, "stderr": result.stderr})
        (directory / "noisy-examples.json").write_text(json.dumps(record, indent=2) + "\n")
        if result.returncode != 0 or not noisy_output_matches(source, result.stdout) or result.stderr:
            raise ValueError("copied noisy example did not complete two exact steps: " + source)
        if record["assets"] != noisy_asset_bindings(root, directory):
            raise ValueError("relative noisy-example asset changed during execution")
        if digest(binary) != cli["sha256"] or digest(original) != expected or digest(fixture) != expected:
            raise ValueError("noisy-example binary/source/copy changed during execution")
    validate_noisy_examples(root, directory, record, root, objects)
    return record


def inputs(root=ROOT):
    paths = [root / name for name in ["Cargo.toml", "Cargo.lock", "rust-toolchain.toml",
             ".cargo/config.toml", "scripts/rustc-coverage.py", "scripts/verify.py",
             "scripts/qualify-rapier-runtime.py", "scripts/check-rapier-runtime.py",
             "crates/gz-sim-cli/tests/empty.sdf", "crates/gz-camera-output/tests/fixtures/m5-rgb.sdf",
             "crates/gz-camera-output/tests/fixtures/m6-depth.sdf", *NOISY_EXAMPLES, *NOISY_ASSETS]]
    paths += sorted((root / "crates").rglob("*.rs"))
    paths += sorted((root / "crates").glob("*/Cargo.toml"))
    paths += sorted((root / "crates/gz-sim-proto/schemas").rglob("*.proto"))
    paths += [root / "crates/gz-sim-proto/schema-source.json",
              root / "crates/gz-sim-proto/schemas/manifest.json"]
    for crate in ("prost-derive-0.14.4", "rapier3d-f64-0.36.1"):
        patched = root / "third_party" / crate
        paths += [patched / "Cargo.toml", patched / "LICENSE", *sorted((patched / "src").rglob("*.rs"))]
    if any(path.is_symlink() or not path.resolve().is_relative_to(root.resolve()) for path in paths):
        raise ValueError("unsafe native-off source/input")
    return {str(path.relative_to(root)): digest(path) for path in paths}


def validate_evidence(root, directory, report=None):
    """Validate only this auxiliary proof, without invoking a workload or compiler."""
    if (directory.is_symlink() or not directory.is_dir()
            or not directory.resolve().is_relative_to(root.resolve())):
        raise ValueError("missing or unsafe native-off evidence directory")
    entries = list(directory.rglob("*"))
    if any(path.is_symlink() or not path.resolve().is_relative_to(directory.resolve()) for path in entries):
        raise ValueError("unsafe native-off evidence path")
    report = report if report is not None else json.loads((directory / "result.json").read_text())
    if report.get("state") != "passed":
        raise ValueError("incomplete native-off evidence")
    if (directory / "target").exists():
        raise ValueError("private compilation cache was not retired")
    if report.get("sources_and_inputs") != inputs(root):
        raise ValueError("native-off source/input binding differs")
    observed_root = Path(report.get("source_root", ""))
    if not observed_root.is_absolute() or ".." in observed_root.parts:
        raise ValueError("missing original native-off source attribution")
    target_root = validate_target_policy(report, observed_root, "rapier-runtime", inputs(root)["scripts/rustc-coverage.py"])
    hashes = report.get("artifacts_sha256")
    if not isinstance(hashes, dict) or not hashes:
        raise ValueError("missing native-off artifact bindings")
    required = {"inputs.json", "commands.json", "cargo-events.json", "objects.json", "rustc-coverage.py",
                "closure.stdout", "closure.stderr", "coverage.json", "coverage.lcov", "merged.profdata", "noisy-examples.json", *NOISY_ASSETS}
    required |= {test + "." + stream for test, _ in TARGETS.values() for stream in ["stdout", "stderr"]}
    if not required <= hashes.keys() or not any(name.startswith("raw/") and name.endswith(".profraw") for name in hashes):
        raise ValueError("missing required native-off raw/report evidence")
    actual = {str(path.relative_to(directory)) for path in entries if path.is_file()} - {"result.json"}
    if actual != set(hashes):
        raise ValueError("missing or undeclared native-off artifact")
    for name, expected in hashes.items():
        path = Path(name)
        if path.is_absolute() or ".." in path.parts or str(path) != name or name == "result.json":
            raise ValueError("unsafe native-off manifest path")
        if digest(directory / path) != expected:
            raise ValueError("tampered native-off artifact: " + name)
    if json.loads((directory / "inputs.json").read_text()) != report["sources_and_inputs"]:
        raise ValueError("native-off input record differs")
    objects = report.get("objects_bound_after_execution")
    if not objects or json.loads((directory / "objects.json").read_text()) != objects:
        raise ValueError("missing native-off retained objects")
    events = json.loads((directory / "cargo-events.json").read_text())
    if "build_target_policy" in report:
        if "cargo-metadata.json" not in hashes:
            raise ValueError("missing runtime locked Cargo metadata")
        check_runtime_profiles(events, json.loads((directory / "cargo-metadata.json").read_text()))
    native_off_companions(events, observed_root, target_root)
    object_names, retained_names = set(), set()
    for item in objects:
        name = item.get("retained_path", "")
        if not name.startswith("objects/") or hashes.get(name) != item.get("sha256"):
            raise ValueError("unbound native-off object copy")
        artifact = item.get("cargo_artifact", {})
        target_name = artifact.get("target", {}).get("name")
        original_text = item.get("original_path", "")
        original = Path(original_text)
        if (not original.is_absolute() or ".." in original.parts
                or str(original) != original_text):
            raise ValueError("unsafe original Cargo executable path")
        if (artifact not in events or artifact.get("reason") != "compiler-artifact"
                or target_name not in EXECUTABLE_SOURCES or target_name in object_names
                or name in retained_names or not original.is_relative_to(target_root)
                or artifact.get("executable") != str(original)
                or Path(artifact["target"]["src_path"]) != observed_root / EXECUTABLE_SOURCES[target_name]
                or artifact["profile"]["test"] != (target_name != "gz-sim-rs")):
            raise ValueError("retained object is not its actual Cargo target/source")
        object_names.add(target_name)
        retained_names.add(name)
    if object_names != set(EXECUTABLE_SOURCES):
        raise ValueError("missing retained CLI or targeted test object")
    for event in events:
        if event.get("reason") == "compiler-artifact":
            if (event["target"]["name"].replace("_", "-") in {"gz-physics-dart", "gz-physics-mujoco"}
                    or "native-backends" in event["features"]):
                raise ValueError("native artifact in reduced proof")
    validate_noisy_examples(root, directory, report.get("noisy_examples"), observed_root, objects)
    validate_rgb_evidence(root, directory, report.get("rgb_camera"), observed_root, hashes)
    return report


def native_off_companions(events, root, target):
    """Require each regular CLI sibling independently from the exercised proof binaries."""
    companions = {}
    for row in events:
        name = row.get("target", {}).get("name")
        if row.get("reason") != "compiler-artifact" or not row.get("executable") or name not in CPU_COMPANIONS:
            continue
        path = Path(row["executable"])
        if (name in companions or not path.is_absolute() or str(path) != row["executable"]
                or ".." in path.parts or not path.is_relative_to(target) or row.get("features") != []
                or row.get("profile", {}).get("test") is not False or row["target"].get("kind") != ["bin"]
                or row["target"].get("src_path") != str(root / CPU_COMPANIONS[name])):
            raise ValueError(f"invalid native-off companion identity for {name}")
        companions[name] = row
    if companions.keys() != CPU_COMPANIONS.keys():
        raise ValueError("missing native-off CLI companion")
    return companions


def checked_artifacts(events, target):
    artifacts = [event for event in events if event.get("reason") == "compiler-artifact"]
    for item in artifacts:
        name = item["target"]["name"].replace("_", "-")
        if name in {"gz-physics-dart", "gz-physics-mujoco"} or "native-backends" in item["features"]:
            raise ValueError("native backend or enabled native feature in actual Cargo artifacts")
    companions = native_off_companions(artifacts, ROOT, target)
    executables = {}
    for item in artifacts:
        if (not item.get("executable")
                or not {"bin", "test"}.intersection(item["target"]["kind"])):
            continue
        path = Path(item["executable"]).resolve()
        if not path.is_relative_to(target.resolve()) or not path.is_file():
            raise ValueError("Cargo executable outside the independent target")
        source = Path(item["target"]["src_path"]).resolve()
        if not source.is_relative_to(ROOT / "crates"):
            raise ValueError("Cargo executable source outside the workspace")
        if item["target"]["name"] not in companions:
            executables[str(path)] = item
    names = {item["target"]["name"] for item in executables.values()}
    if not set(EXECUTABLE_SOURCES) <= names:
        raise ValueError("missing actual CLI or no-native test executable")
    for item in executables.values():
        name = item["target"]["name"]
        if name in EXECUTABLE_SOURCES and Path(item["target"]["src_path"]).resolve() != ROOT / EXECUTABLE_SOURCES[name]:
            raise ValueError("target name does not bind its actual owned source")
    return executables


def qualify_rgb(out, environment, version, source_hashes, llvm, targets=None):
    rgb = out / "rgb-camera"
    rgb.mkdir()
    raw = rgb / "raw"
    raw.mkdir()
    cache_root = ROOT / "target"
    target = targets["rapier-rgb"] if targets else Path(tempfile.mkdtemp(prefix="rapier-rgb-", dir=cache_root))
    env = dict(environment, CARGO_TARGET_DIR=str(target), LLVM_PROFILE_FILE=str(raw / "%p-%m.profraw"))
    wrapper = Path(env["RUSTC_WORKSPACE_WRAPPER"])
    if digest(wrapper) != source_hashes["scripts/rustc-coverage.py"]:
        raise ValueError("native-free RGB instrumentation wrapper differs")
    command = rgb_command()
    metadata = runtime_metadata(rgb, command)
    (rgb / "command.json").write_text(json.dumps(command, indent=2) + "\n")
    (rgb / "inputs.json").write_text(json.dumps(source_hashes, indent=2) + "\n")
    result = subprocess.run(command, cwd=ROOT, env=env, capture_output=True, text=True)
    (rgb / "stdout").write_text(result.stdout)
    (rgb / "stderr").write_text(result.stderr)
    if result.returncode:
        raise subprocess.CalledProcessError(result.returncode, command)
    require_rgb_tests(result.stdout)
    events = [json.loads(line) for line in result.stdout.splitlines() if line.startswith("{")]
    (rgb / "cargo-events.json").write_text(json.dumps(events, indent=2) + "\n")
    check_runtime_profiles(events, metadata)
    objects = rgb_artifacts(events, ROOT, target)
    binary = objects["gz-sim-rs"]["executable"]
    closure = subprocess.run([sys.executable, str(ROOT / "scripts/check-rapier-runtime.py"),
                              "--binary", binary, "--features", "rgb-camera"],
                             cwd=ROOT, env=env, capture_output=True, text=True)
    (rgb / "closure.stdout").write_text(closure.stdout)
    (rgb / "closure.stderr").write_text(closure.stderr)
    closure.check_returncode()
    validate_rgb_closure(ROOT, json.loads(closure.stdout), binary)
    profiles = sorted(raw.glob("*.profraw"))
    if not profiles:
        raise ValueError("no actual native-free RGB raw profiles")
    merged = rgb / "merged.profdata"
    subprocess.run([str(llvm / "llvm-profdata"), "merge", "-sparse", *map(str, profiles),
                    "-o", str(merged)], cwd=ROOT, check=True)
    export = [str(llvm / "llvm-cov"), "export", "--fatal-warnings", "-instr-profile=" + str(merged)]
    for event in objects.values():
        export += ["-object", event["executable"]]
    with (rgb / "coverage.json").open("w") as stream:
        subprocess.run(export, cwd=ROOT, stdout=stream, check=True)
    with (rgb / "coverage.lcov").open("w") as stream:
        subprocess.run([*export, "-format=lcov"], cwd=ROOT, stdout=stream, check=True)
    if (inputs() != source_hashes or digest(wrapper) != source_hashes["scripts/rustc-coverage.py"]
            or subprocess.check_output(["rustc", "-vV"], cwd=ROOT, text=True) != version):
        raise ValueError("native-free RGB source/input/compiler changed")
    copies = rgb / "objects"
    copies.mkdir()
    bindings = []
    for name, event in sorted(objects.items()):
        original = Path(event["executable"])
        saved = copies / name
        expected = digest(original)
        shutil.copy2(original, saved)
        if digest(saved) != expected or digest(original) != expected:
            raise ValueError("native-free RGB executable changed while preserving it")
        bindings.append({"original_path": str(original), "retained_path": str(saved.relative_to(out)),
                         "sha256": expected, "cargo_artifact": event})
    (rgb / "objects.json").write_text(json.dumps(bindings, indent=2) + "\n")
    if not targets:
        if (target.is_symlink() or not target.is_dir() or target.parent != cache_root
                or not target.name.startswith("rapier-rgb-")):
            raise ValueError("refuse cleanup outside the private native-free RGB target")
        shutil.rmtree(target)
    return {"state": "passed", "features": ["rgb-camera"], "target_root": str(target),
            **target_policy(target, targets is not None), "objects_bound_after_execution": bindings}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "artifacts/coverage/rapier-runtime")
    args = parser.parse_args()
    with runtime_targets() as targets:
        qualify(args.output, targets)


def qualify(output, targets):
    out = output.resolve()
    if not out.is_relative_to(ROOT / "artifacts"):
        raise ValueError("native-off output must stay under this source tree's artifacts")
    out.mkdir(parents=True, exist_ok=False)
    version = subprocess.check_output(["rustc", "-vV"], cwd=ROOT, text=True)
    verify.require_toolchain(version, os.environ)
    source_hashes = inputs()
    (out / "inputs.json").write_text(json.dumps(source_hashes, indent=2) + "\n")
    cache_root = ROOT / "target"
    cache_root.mkdir(exist_ok=True)
    target = targets["rapier-runtime"] if targets else Path(tempfile.mkdtemp(prefix="rapier-runtime-", dir=cache_root))
    raw = out / "raw"
    raw.mkdir()
    wrapper = out / "rustc-coverage.py"
    wrapper.write_bytes((ROOT / "scripts/rustc-coverage.py").read_bytes())
    wrapper.chmod(0o755)
    build_wrapper = verify.coverage_wrapper() if targets else wrapper
    env = runtime_environment(target, build_wrapper, raw)
    metadata = runtime_metadata(out, ["cargo", "test", "--no-default-features"])
    events, commands = [], []
    for package, (test, names) in TARGETS.items():
        command = ["cargo", "test", "--locked", "--offline", "-p", package,
                   "--no-default-features", "--test", test, "--message-format=json",
                   *verify.test_profile_config(), "--", "--nocapture", "--test-threads=1"]
        commands.append(command)
        (out / "commands.json").write_text(json.dumps(commands, indent=2) + "\n")
        result = subprocess.run(command, cwd=ROOT, env=env, capture_output=True, text=True)
        (out / (test + ".stdout")).write_text(result.stdout)
        (out / (test + ".stderr")).write_text(result.stderr)
        if result.returncode:
            raise subprocess.CalledProcessError(result.returncode, command)
        totals = re.findall(r"test result: ok\. (\d+) passed; (\d+) failed; (\d+) ignored;", result.stdout)
        if len(totals) != 1 or tuple(map(int, totals[0])) != (len(names), 0, 0):
            raise ValueError("missing/failed/skipped targeted no-native tests")
        if any(f"test {name} ... ok" not in result.stdout for name in names):
            raise ValueError("targeted no-native case missing")
        events += [json.loads(line) for line in result.stdout.splitlines() if line.startswith("{")]
    (out / "cargo-events.json").write_text(json.dumps(events, indent=2) + "\n")
    check_runtime_profiles(events, metadata)
    objects = checked_artifacts(events, target)
    binary = [path for path, item in objects.items()
              if item["target"]["name"] == "gz-sim-rs" and not item["profile"]["test"]]
    if len(binary) != 1:
        raise ValueError("expected actual non-test CLI executable")
    closure = subprocess.run([sys.executable, str(ROOT / "scripts/check-rapier-runtime.py"),
                              "--binary", binary[0]], cwd=ROOT, env=env, capture_output=True, text=True)
    (out / "closure.stdout").write_text(closure.stdout)
    (out / "closure.stderr").write_text(closure.stderr)
    closure.check_returncode()
    copies = out / "objects"
    copies.mkdir()
    bindings = []
    for number, (path, item) in enumerate(sorted(objects.items())):
        saved = copies / f"{number:03d}-{Path(path).name}"
        expected = digest(path)
        shutil.copy2(path, saved)
        if digest(saved) != expected or digest(path) != expected:
            raise ValueError("native-off executable changed while preserving it")
        bindings.append({"original_path": path, "retained_path": str(saved.relative_to(out)),
                         "sha256": expected, "cargo_artifact": item})
    (out / "objects.json").write_text(json.dumps(bindings, indent=2) + "\n")
    noisy_examples = run_noisy_examples(ROOT, out, bindings, env)
    sysroot = Path(subprocess.check_output(["rustc", "--print", "sysroot"], cwd=ROOT, text=True).strip())
    host = next(line.split(": ", 1)[1] for line in version.splitlines() if line.startswith("host: "))
    llvm = sysroot / "lib/rustlib" / host / "bin"
    profiles = sorted(raw.glob("*.profraw"))
    if not profiles:
        raise ValueError("no actual no-native raw profiles")
    merged = out / "merged.profdata"
    subprocess.run([str(llvm / "llvm-profdata"), "merge", "-sparse", *map(str, profiles),
                    "-o", str(merged)], cwd=ROOT, check=True)
    export = [str(llvm / "llvm-cov"), "export", "--fatal-warnings", "-instr-profile=" + str(merged)]
    for path in objects:
        export += ["-object", path]
    with (out / "coverage.json").open("w") as stream:
        subprocess.run(export, cwd=ROOT, stdout=stream, check=True)
    with (out / "coverage.lcov").open("w") as stream:
        subprocess.run([*export, "-format=lcov"], cwd=ROOT, stdout=stream, check=True)
    if inputs() != source_hashes or digest(wrapper) != source_hashes["scripts/rustc-coverage.py"]:
        raise ValueError("no-native sources/inputs changed during qualification")
    if subprocess.check_output(["rustc", "-vV"], cwd=ROOT, text=True) != version:
        raise ValueError("compiler changed during no-native qualification")
    if not targets:
        if (target.is_symlink() or not target.is_dir() or target.parent != cache_root
                or not target.name.startswith("rapier-runtime-")):
            raise ValueError("refuse cleanup outside the private native-off target")
        shutil.rmtree(target)
    # The complete CPU proof is copied before the independently selected RGB
    # graph builds. Cargo revalidates features; no mutable ELF is reused as proof.
    rgb = qualify_rgb(out, env, version, source_hashes, llvm, targets)
    report = {"state": "passed", "scope": "Additional Rapier/TPE runtime and retired-engine refusal evidence only",
              "source_root": str(ROOT),
              "target_root": str(target),
              "rustc": version, "sources_and_inputs": source_hashes, "commands": commands,
              "objects_bound_after_execution": bindings,
              "noisy_examples": noisy_examples,
              "raw_profiles": {str(p.relative_to(out)): digest(p) for p in profiles},
              "coverage_json_sha256": digest(out / "coverage.json"),
              "coverage_lcov_sha256": digest(out / "coverage.lcov"),
              "closure_sha256": digest(out / "closure.stdout"),
              **target_policy(target, targets is not None),
              "rgb_camera": rgb,
              "limits": "Unfiltered report retained. No whole-native-off >95% claim or report union; unchanged full headless/renderer gates remain mandatory."}
    report["artifacts_sha256"] = {str(path.relative_to(out)): digest(path)
                                 for path in sorted(out.rglob("*")) if path.is_file()}
    validate_evidence(ROOT, out, report)
    (out / "result.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
