# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Exercise six local contact courses using the coverage profile's own examples."""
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

FIXTURES = ("examples/multifidelity_rocking_foot.sdf", "examples/multifidelity_two_support_foot.sdf",
            "examples/replay/course_foot_edge.json", "examples/replay/course_paused_support.json",
            "examples/humanoid_stand.sdf", "examples/worlds/local_offset_gripper_carry.sdf",
            "examples/worlds/upstream_diff_drive.sdf")


def sources(root):
    yield root / "crates/gz-sim-cli/tests/private/local_scene_courses.rs"
    examples = root / "crates/gz-sim-cli/examples"
    for name in COURSES:
        yield examples / f"{name}.rs"
        yield from sorted((examples / name).rglob("*.rs"))
    for support in ("closed_loop_carry/interval.rs", "closed_loop_carry/payload.rs", "regrasp_setdown/rig.rs"):
        yield examples / support
    for fixture in FIXTURES:
        yield root / fixture


def require(check, message):
    if not check:
        raise ValueError(f"local scene qualification: {message}")


def qualify(root, directory, env, command, artifacts):
    """Return the ordinary executables to include in the llvm-cov object list."""
    output = directory / "local-scene-courses"
    output.mkdir()
    selection = [arg for arg in command[2:] if arg not in ("--all-targets", "--no-fail-fast")]
    examples = [arg for name in COURSES for arg in ("--example", name)]
    build = profile_process.run(["cargo", "build", "--profile", "test", *selection, *examples,
                                 "--message-format=json"], cwd=root, env=env, directory=directory,
                                label="local-scene-build")
    build.check_returncode()
    built = [json.loads(line) for line in build.stdout.splitlines()]
    target_root = Path(env["CARGO_TARGET_DIR"]).resolve()
    records = []
    raw = Path(env["LLVM_PROFILE_FILE"]).parent
    for name, args in COURSES.items():
        source = str(root / "crates/gz-sim-cli/examples" / f"{name}.rs")
        harness, = [item for item in artifacts if item["target"]["src_path"] == source
                    and item["profile"]["test"] is True and item["target"]["kind"] == ["example"]]
        artifact, = [item for item in built if item.get("reason") == "compiler-artifact"
                     and item["target"] == harness["target"] and item["features"] == harness["features"]
                     and item["package_id"] == harness["package_id"] and item["profile"]["test"] is False]
        executable = Path(artifact["executable"])
        require(executable == executable.resolve() and executable.is_relative_to(target_root)
                and str(executable) in artifact["filenames"], f"unbound example {name}")
        course_env = dict(env, LLVM_PROFILE_FILE=str(raw / f"course-{name}-%p-%m.profraw"))
        result = profile_process.run([str(executable), *args], cwd=output, env=course_env,
                                     directory=directory, label=f"local-scene-{name}")
        result.check_returncode()
        require(any(path.stat().st_size > 0 for path in raw.glob(f"course-{name}-*.profraw")),
                f"{name} did not emit coverage counters")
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
                                cwd=root, env=dict(env, GZ_LOCAL_SCENE_COURSES=str(output)),
                                directory=directory, label="local-scene-results")
    check.check_returncode()
    require((output / "verified-replays.json").is_file(), "missing Rust result receipt")
    return records
