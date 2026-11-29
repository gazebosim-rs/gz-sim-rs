# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Exercise six local contact courses using the coverage profile's own examples."""
import hashlib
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


def replay(directory):
    manifest = json.loads((directory / "manifest.json").read_text())
    data = (directory / "frames.jsonl").read_bytes()
    frames = [json.loads(line) for line in data.splitlines()]
    count = manifest["frames"]
    require(manifest["complete"] is True and count > 1 and len(data) == manifest["stream_bytes"]
            and list(hashlib.sha256(data).digest()) == manifest["stream_sha256"]
            and len(frames) == count + 2 and frames[0]["kind"] == "header"
            and frames[-1] == {"kind": "footer", "frames": count}, f"incomplete replay {directory}")
    previous_time = -1
    for ordinal, frame in enumerate(frames[1:-1], 1):
        scene = json.loads(frame["scene"])
        time = scene["seconds"] * 1_000_000_000 + scene["nanoseconds"]
        require(frame["kind"] == "frame" and frame["ordinal"] == ordinal and scene["visuals"]
                and time > previous_time, f"invalid replay frame {directory}/{ordinal}")
        previous_time = time


def check_results(directory):
    def read(name):
        return json.loads((directory / name).read_text())

    edge = read("edge.json")
    crossing = edge["edge"]
    resumed = crossing["first_resumed_impulse"]
    require(0 < crossing["toe_crossing_tick"] == crossing["edge_seed_expiry_tick"] < resumed["tick"]
            and crossing["cache_at_edit_or_promotion"]["expiry"] == "AnchorOutsideFace"
            and min(resumed["switched_ns"][0], resumed["dynamic_ns"][0]) > 0,
            "edge crossing did not retire and resolve contact")
    paused = edge["paused_removal"]
    cache = paused["cache_at_edit_or_promotion"]
    require(paused["paused_updates"] > 0 and cache["before"][0]["normal_ns"] > 0
            and cache["after"] == [cache["before"][0], None]
            and cache["before"][1]["normal_ns"] > 0, "paused removal lost the wrong contact")

    for name in ("rock", "feet"):
        summary = read(f"{name}/summary.json")
        frames = read(f"{name}/trajectory.json")["frames"]
        require(len(frames) == summary["end_tick"] + 1 and all(frame["tick"] == tick
                for tick, frame in enumerate(frames)), f"incomplete {name} trajectory")
        if name == "rock":
            tick = summary["crossing_tick"]
            require(0 < tick == summary["expiry_tick"] < summary["promotion_tick"]
                    and frames[tick - 1]["switched"]["edge_distance_m"] <= 0
                    < frames[tick]["switched"]["edge_distance_m"]
                    and summary["promotion"]["after_cache"]["points"] == 0,
                    "rocking foot retained an expired edge")
        else:
            tick = summary["loss_tick"]
            loss = summary["loss"]
            require(frames[tick - 1]["support_b_present"] and not frames[tick]["support_b_present"]
                    and loss["switched_before"][1]["normal_ns"] > 0
                    and loss["switched_after"] == [loss["switched_before"][0], None]
                    and summary["lost_pad_total_normal_ns_after_removal_switched_reference"] == [0, 0],
                    "two-support foot did not selectively unload the removed pad")

    robot = read("humanoid/result.json")
    touchdown = robot["placements"][0]["landing_tick"]
    windows = read("humanoid/landing.json")["refined_intervals"]
    require(robot["last"]["tick"] == 8000 and robot["first_fall"] is None
            and robot["placements"][0]["unloaded_ticks"] > 0
            and any(w["start"] <= touchdown < w["end"] for w in windows)
            and min(robot["peak_foot_vertical_impulse_ns"]) > 0, "humanoid missed its refined landing")
    miss = read("gripper/summary.json")
    require(miss["case"] == "miss" and miss["comparison"]["pass"] is True
            and read("gripper/adaptive/landing.json")["refined_ticks"] > 0
            and all(miss[k]["airborne_ticks"] > 0 and miss[k]["final_phase"] == "Missed"
                    and miss[k]["last_basin_force_n"] > 0 for k in ("adaptive", "fine")),
            "gripper miss did not land in the receiver in both lanes")
    drive = read("traction/result.json")
    require(drive["surface"] == "dry-to-ice" and min(drive["first_exit_load_ms"]) > 0
            and min(drive["wheel_normal_impulse_ns"]) > 0 and min(drive["loaded_slip_path_m"]) > 0
            and drive["axle_path_m"] > drive["braking_path_m"] > 0, "wheels did not slip and brake")
    for name in ("humanoid/replay", "traction/replay", "gripper/adaptive/replay", "gripper/fine/replay",
                 "gripper/adaptive/landing-replay", "gripper/fine/landing-replay"):
        replay(directory / name)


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
    check_results(output)
    return records
