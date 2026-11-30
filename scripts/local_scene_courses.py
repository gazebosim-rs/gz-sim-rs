# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Exercise the local contact courses using the coverage profile's own examples."""
import json
from pathlib import Path

import profile_process


COURSES = {
    "support_edge_course": ["edge.json"],
    "rocking_foot": ["rock"],
    "two_support_foot": ["feet"],
    "humanoid_terrain": ["humanoid", "--push-n=-120", "--continuous", "--ticks", "8000",
                         "--reference-substeps", "4", "--auto-landing"],
    "moving_grip_catch": ["miss", "gripper", "--refine-landing", "--landing-steps", "200",
                          "--reference-steps", "200"],
    "traction_course": ["traction"],
}

# Multiple physical cases share each ordinary executable and its coverage map.
HEADLESS_FOOT_COURSES = {
    ("gz-sim-scene", "local_primary_settling"): [
        ("foot-edge", ["foot-edge", "--native-opening-edge"]),
        ("foot-face", ["foot-face", "--native-face-pressure"]),
    ],
    ("gz-sim-cli", "support_reacquisition"): [
        *((f"foot-span-{stroke}", ["foot-span", "--internal-interval-view", "62",
                                  "--survey-stroke", str(stroke)]) for stroke in (1, 2, 3)),
        ("foot-timing", ["foot-timing", "--prospective-box-timing"]),
    ],
}


def targets(profile):
    selected = {("gz-sim-cli", name): [(name, args)] for name, args in COURSES.items()}
    if profile == "headless":
        selected.update(HEADLESS_FOOT_COURSES)
    elif profile != "renderer":
        raise ValueError(f"unknown local scene profile: {profile}")
    return selected


FIXTURES = ("examples/multifidelity_rocking_foot.sdf", "examples/multifidelity_two_support_foot.sdf",
            "examples/replay/course_foot_edge.json", "examples/replay/course_paused_support.json",
            "examples/humanoid_stand.sdf", "examples/worlds/local_offset_gripper_carry.sdf",
            "examples/worlds/upstream_diff_drive.sdf", *(
                f"examples/multifidelity_{name}.sdf" for name in (
                    "primary_settling", "support_reacquisition", "primary_endurance", "mixed_edge",
                    "sliding_edge", "locked_sliding_corner", "parked_shared_tier", "local_prospective_timing",
                    "registered_corner", "local_primary", "local_box_features", "finite_primary")))


def sources(root):
    yield root / "crates/gz-sim-cli/tests/private/local_scene_courses.rs"
    examples = root / "crates/gz-sim-cli/examples"
    for package, name in targets("headless"):
        directory = root / "crates" / package / "examples"
        yield directory / f"{name}.rs"
        yield from sorted((directory / name).rglob("*.rs"))
    settle = root / "crates/gz-sim-scene/examples/support"
    for module in ("settle_angular.rs", "settle_departure.rs", "settle_microtilt.rs"):
        yield settle / module
    yield from sorted((settle / "microtilt").rglob("*.rs"))
    for support in ("closed_loop_carry/interval.rs", "closed_loop_carry/payload.rs", "regrasp_setdown/rig.rs"):
        yield examples / support
    for fixture in FIXTURES:
        yield root / fixture


def require(check, message):
    if not check:
        raise ValueError(f"local scene qualification: {message}")


def qualify(root, directory, env, command, artifacts, profile):
    """Return the ordinary executables to include in the llvm-cov object list."""
    output = directory / "local-scene-courses"
    output.mkdir()
    selection = [arg for arg in command[2:] if arg not in ("--all-targets", "--no-fail-fast")]
    selected = targets(profile)
    examples = [arg for _, name in selected for arg in ("--example", name)]
    build = profile_process.run(["cargo", "build", "--profile", "test", *selection, *examples,
                                 "--message-format=json"], cwd=root, env=env, directory=directory,
                                label="local-scene-build")
    build.check_returncode()
    built = [json.loads(line) for line in build.stdout.splitlines()]
    target_root = Path(env["CARGO_TARGET_DIR"]).resolve()
    records = []
    raw = Path(env["LLVM_PROFILE_FILE"]).parent
    for (package, name), courses in selected.items():
        source = str(root / "crates" / package / "examples" / f"{name}.rs")
        harness, = [item for item in artifacts if item["target"]["src_path"] == source
                    and item["profile"]["test"] is True and item["target"]["kind"] == ["example"]]
        artifact, = [item for item in built if item.get("reason") == "compiler-artifact"
                     and item["target"] == harness["target"] and item["features"] == harness["features"]
                     and item["package_id"] == harness["package_id"] and item["profile"]["test"] is False]
        executable = Path(artifact["executable"])
        require(executable == executable.resolve() and executable.is_relative_to(target_root)
                and str(executable) in artifact["filenames"], f"unbound example {name}")
        for label, args in courses:
            course_env = dict(env, LLVM_PROFILE_FILE=str(raw / f"course-{label}-%p-%m.profraw"))
            result = profile_process.run([str(executable), *args], cwd=output, env=course_env,
                                         directory=directory, label=f"local-scene-{label}")
            result.check_returncode()
            require(any(path.stat().st_size > 0 for path in raw.glob(f"course-{label}-*.profraw")),
                    f"{label} did not emit coverage counters")
        records.append(artifact)
    # The native archive reader and physics assertions live in the CLI crate's Rust test harness.
    library = str(root / "crates/gz-sim-cli/src/lib.rs")
    harness, = [item for item in artifacts if item["target"]["src_path"] == library
                and item["profile"]["test"] is True and item["target"]["kind"] == ["lib"]]
    checker = Path(harness["executable"])
    require(checker == checker.resolve() and checker.is_relative_to(target_root)
            and str(checker) in harness["filenames"], "unbound result checker")
    check = profile_process.run([str(checker), "--ignored", "--exact",
                                 "web::recording::local_scene_courses::measured_local_courses"],
                                cwd=root, env=dict(env, GZ_LOCAL_SCENE_COURSES=str(output),
                                                   GZ_LOCAL_SCENE_PROFILE=profile),
                                directory=directory, label="local-scene-results")
    check.check_returncode()
    require((output / "verified-replays.json").is_file(), "missing Rust result receipt")
    if profile == "headless":
        require((output / "verified-foot-contacts.json").is_file(), "missing Rust foot contact receipt")
    return records
