#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Read retained R9 protobuf evidence; never import or invoke the client."""
import argparse
import base64
import gzip
import hashlib
import importlib
import io
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import stat
import sys
import tarfile
import time
import zipfile

MIB = 1024 * 1024
STEP_NS = 1_000_000
COURSE_MOTION_NS = {"forward": 5_000_000_000, "turn": 3_000_000_000, "braking": 1_000_000_000}
NAMES = ("boolean", "clock", "header", "pose", "pose_v", "quaternion", "time",
         "twist", "vector3d", "world_control", "world_reset")
ARTIFACT_SHA = {"zenoh": "cd3c922c9f018568f9c7c8747f1aad81b646f5d8e98cc24bfa4aa160f35cdb96",
                "protobuf": "cbf16ba3350fb7b889fca858fb215967792dc125b35c7976ca4818bee3521cf0",
                "protoc": "24e58fb231d50306ee28491f33a170301e99540f7e29ca461e0e80fd1239f8d1"}
LIVE_NAMES = (
    "test_invalid_twist_submissions_preserve_observed_braked_state",
    "test_oversized_valid_twist_submission_has_no_observed_motion",
    "test_oversized_world_control_has_no_application_reply_not_false_boolean",
    "test_wrong_partition_and_wrong_key_are_isolation_unknowns_not_refusals",
)


def need(condition, message):
    if not condition:
        raise ValueError(message)


def integer(value, minimum=0):
    need(type(value) is int and value >= minimum, "invalid integer evidence")
    return value


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        need(key not in result, "duplicate JSON key")
        result[key] = value
    return result


def json_data(raw):
    def nonfinite(_):
        raise ValueError("nonfinite JSON number")
    return json.loads(raw, object_pairs_hook=unique_object, parse_constant=nonfinite)


def relative(name):
    p = PurePosixPath(name)
    need(isinstance(name, str) and name and p.as_posix() == name
         and not p.is_absolute() and all(part not in ("", ".", "..") for part in p.parts)
         and all(ord(c) >= 32 and c not in "\\:" for c in name), "unsafe retained relative path")
    return p


class Inputs:
    def __init__(self, original_root, retained_root):
        self.original = Path(original_root)
        self.retained = Path(retained_root)
        need(self.original.is_absolute() and self.retained.is_absolute(), "absolute proof roots required")
        self.snapshots = {}
        self.deadline = time.monotonic() + 180
        self.read_bytes = 0
        self.cards = {}
        self.identities = {}

    def guard(self):
        need(time.monotonic() < self.deadline and self.read_bytes <= 1024 * MIB,
             "retained read time/byte budget exceeded")

    def path(self, original):
        path = Path(original)
        need(path.is_absolute(), "retained card path must be absolute")
        if str(path) in self.snapshots:
            return self.retained / relative(self.snapshots[str(path)])
        if path.is_relative_to(self.original):
            return self.retained / relative(path.relative_to(self.original).as_posix())
        need(str(path) in self.snapshots, "outside-output input lacks a retained Source snapshot")
        return self.retained / relative(self.snapshots[str(path)])

    @staticmethod
    def identity(value):
        return (value.st_dev, value.st_ino, value.st_uid, value.st_gid, value.st_nlink,
                value.st_size, value.st_mode, value.st_mtime_ns, value.st_ctime_ns)

    def read(self, path, limit):
        self.guard()
        path = Path(path)
        before = path.lstat()
        need(stat.S_ISREG(before.st_mode) and before.st_size <= limit, "bounded regular retained file required")
        identity = self.identity
        need(str(path) not in self.identities or self.identities[str(path)] == identity(before),
             "retained input identity changed between reads")
        value = bytearray()
        with path.open("rb") as stream:
            need(identity(os.fstat(stream.fileno())) == identity(before), "retained descriptor changed")
            while True:
                self.guard()
                chunk = stream.read(min(65536, limit + 1 - len(value)))
                if not chunk:
                    break
                self.read_bytes += len(chunk)
                value.extend(chunk)
                need(len(value) <= limit, "retained file exceeded actual byte bound")
            need(identity(os.fstat(stream.fileno())) == identity(before), "retained file changed during read")
        need(identity(path.lstat()) == identity(before), "retained path changed during read")
        card = {"bytes": len(value), "mode": stat.S_IMODE(before.st_mode),
                "sha256": hashlib.sha256(value).hexdigest()}
        prior = self.cards.setdefault(str(path), card)
        need(card == prior, "retained input changed between reads")
        prior_identity = self.identities.setdefault(str(path), identity(before))
        need(prior_identity == identity(before), "retained input identity changed between reads")
        self.guard()
        return bytes(value)

    def checked(self, card, limit=128 * MIB):
        need(type(card["bytes"]) is int and 0 <= card["bytes"] <= limit
             and type(card["mode"]) is int and 0 <= card["mode"] <= 0o7777
             and re.fullmatch(r"[0-9a-f]{64}", card["sha256"]), "invalid retained file card")
        path = self.path(card["path"])
        raw = self.read(path, limit)
        need(self.cards[str(path)] == {k: card[k] for k in ("bytes", "mode", "sha256")}, "retained file card mismatch")
        return raw

    def verified_card(self, path, limit):
        """Reuse this call's byte hash only while its original file identity holds."""
        self.guard()
        path = Path(path)
        before = path.lstat()
        need(stat.S_ISREG(before.st_mode) and before.st_size <= limit,
             "bounded regular retained file required")
        if str(path) not in self.cards:
            self.read(path, limit)
        else:
            need(self.identities[str(path)] == self.identity(before),
                 "retained input identity changed before card reuse")
            need(self.cards[str(path)]["bytes"] == before.st_size,
                 "retained input size differs before card reuse")
        self.guard()
        return self.cards[str(path)]

    def checked_card(self, card, limit=128 * MIB):
        need(type(card["bytes"]) is int and 0 <= card["bytes"] <= limit
             and type(card["mode"]) is int and 0 <= card["mode"] <= 0o7777
             and re.fullmatch(r"[0-9a-f]{64}", card["sha256"]), "invalid retained file card")
        actual = self.verified_card(self.path(card["path"]), limit)
        need(actual == {k: card[k] for k in ("bytes", "mode", "sha256")},
             "retained file card mismatch")
        return actual

    def close(self):
        # Always freshly hash every distinct input at closing, including reused cards.
        for name, expected in list(self.cards.items()):
            self.read(Path(name), expected["bytes"])
        self.guard()


def raw_bytes(event, limit):
    text = event["payload_b64"]
    need(isinstance(text, str) and len(text) <= 4 * ((limit + 2) // 3), "payload encoding exceeds bound")
    raw = base64.b64decode(text, validate=True)
    need(len(raw) <= limit, "payload exceeds bound")
    return raw


def attachment(event):
    text = event["attachment_b64"]
    if text is None:
        return None
    need(isinstance(text, str) and len(text) <= 88, "attachment encoding exceeds bound")
    raw = base64.b64decode(text, validate=True)
    need(len(raw) <= 64, "attachment exceeds bound")
    return raw


def nanoseconds(sec, nsec):
    integer(sec)
    need(integer(nsec) < 1_000_000_000, "invalid timestamp fraction")
    return sec * 1_000_000_000 + nsec


def rotation(q):
    need(len(q) == 4 and all(math.isfinite(v) for v in q)
         and abs(sum(v * v for v in q) - 1) <= 1e-12, "nonfinite/nonunit orientation")
    x, y, z, w = q
    return ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
            (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
            (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))


def physical(rows, ids=None):
    need(0 < len(rows) <= 128 and len({r[0] for r in rows}) == len(rows), "invalid pose roster")
    for identifier, name, position, quaternion in rows:
        integer(identifier, 1)
        need(isinstance(name, str) and len(name) <= 256 and len(position) == 3
             and all(math.isfinite(v) for v in position), "invalid pose identity/position")
        rotation(quaternion)
    matches = [[r for r in rows if r[1] == name] for name in ("robot", "base_link")]
    need(all(len(m) == 1 for m in matches), "M8 model/link name is missing or ambiguous")
    model, link = (m[0] for m in matches)
    selected = (model[0], link[0])
    need(ids is None or selected == ids, "M8 model/link identity drift")
    a, b = rotation(model[3]), rotation(link[3])
    position = tuple(model[2][i] + sum(a[i][j] * link[2][j] for j in range(3)) for i in range(3))
    matrix = tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))
    need(all(math.isfinite(v) for v in position), "physical pose composition overflow")
    return {"ids": selected, "position": position, "rotation": matrix,
            "yaw": math.atan2(matrix[1][0], matrix[0][0])}


def displacement(start, end):
    delta = tuple(b-a for a, b in zip(start["position"], end["position"]))
    heading = (start["rotation"][0][0], start["rotation"][1][0])
    norm = math.hypot(*heading)
    need(norm > 0.9, "forward heading is not horizontal")
    turn = end["yaw"] - start["yaw"]
    return {"delta_m": delta, "distance_m": math.sqrt(sum(x*x for x in delta)),
            "forward_m": sum(delta[i]*heading[i] for i in range(2))/norm,
            "turn_rad": math.atan2(math.sin(turn), math.cos(turn))}


def query_kind(raw, types):
    WorldControl = types["WorldControl"]
    if raw == b"\x80":
        try:
            WorldControl.FromString(raw)
        except types["DecodeError"]:
            return "malformed"
        raise ValueError("malformed control unexpectedly decoded")
    message = WorldControl.FromString(raw)
    if len(raw) > 16 * MIB:
        need(len(raw) == 16 * MIB + 1 and message.HasField("header") and not message.pause,
             "oversized control is not the selected valid boundary")
        return "oversized"
    candidates = {}
    for kind in ("run", "pause", "reset", "step", "seed", "run_to"):
        value = WorldControl(pause=kind != "run")
        if kind == "reset":
            value.reset.all = True
        elif kind == "step":
            value.multi_step = 1
        elif kind == "seed":
            value.seed = 1
        elif kind == "run_to":
            value.run_to_sim_time.sec = -1
        candidates[value.SerializeToString()] = kind
    need(raw in candidates, "unexpected control command bytes")
    return candidates[raw]


def twist_kind(raw, tag, types):
    if raw == b"\x80":
        need(tag == b"gz.msgs.Twist", "malformed negative lacks canonical type")
        try:
            types["Twist"].FromString(raw)
        except types["DecodeError"]:
            return "malformed", None
        raise ValueError("malformed Twist unexpectedly decoded")
    message = types["Twist"].FromString(raw)
    values = (message.linear.x, message.linear.y, message.linear.z,
              message.angular.x, message.angular.y, message.angular.z)
    if len(raw) > 16 * MIB:
        need(tag == b"gz.msgs.Twist", "oversized negative lacks canonical type")
        need(len(raw) == 16 * MIB + 1 and values == (0.4, 0, 0, 0, 0, 0), "oversized Twist boundary differs")
        return "oversized", values
    if not all(math.isfinite(v) for v in values):
        need(tag == b"gz.msgs.Twist", "nonfinite negative lacks canonical type")
        return "nonfinite", values
    if values[1:5] != (0, 0, 0, 0):
        need(tag == b"gz.msgs.Twist", "nonplanar negative lacks canonical type")
        return "nonplanar", values
    if tag != b"gz.msgs.Twist":
        need(values == (0.4, 0, 0, 0, 0, 0), "wrong-type negative payload differs")
        need(tag in (None, b"gz.msgs.Double"), "unexpected negative type")
        return "missing_type" if tag is None else "wrong_type", values
    expected = types["Twist"]()
    expected.linear.x, expected.angular.z = values[0], values[5]
    need(raw == expected.SerializeToString() and (values[0], values[5]) in ((0.0, 0.0), (0.4, 0.0), (0.0, 0.8)),
         "outgoing Twist bytes/units differ from finite course")
    return "valid", values


class Journal:
    """The fixed R9 event language and its original protobuf samples."""
    def __init__(self, raw, types, partition):
        need(len(raw) <= 64*MIB and raw.endswith(b"\n"), "journal byte bound or final newline violated")
        self.events, self.samples, self.queries, self.puts, self.phases = [], {}, {}, {}, {}
        self.keys = {"root": f"@/{partition}@/clock", "world": f"@/{partition}@/world/default/clock",
                     "poses": f"@/{partition}@/world/default/pose/info", "control": f"@/{partition}@/world/default/control",
                     "twist": f"@/{partition}@/model/robot/cmd_vel"}
        phase, ids, roster = "connect", None, None
        for line in io.BytesIO(raw):
            need(len(line) <= 24*MIB and len(self.events) < 100000, "journal line/event bound violated")
            e = json_data(line)
            i = len(self.events)
            need(type(e["index"]) is int and e["index"] == i and isinstance(e["kind"], str), "event indexes are not contiguous")
            need(type(e["wall_time"]) in (int, float) and math.isfinite(e["wall_time"]), "invalid event wall time")
            need(e["kind"] in {"configuration", "phase", "sample", "query", "reply", "reply_error", "query_outcome",
                               "put_attempt", "put_returned", "negative_put_attempt", "negative_put_returned", "negative_case",
                               "motion_submission", "motion_interval_start", "forward", "turn", "braking", "paused_stable",
                               "step_observed", "reset_observed", "callback_admission_retired", "callback_failure",
                               "failure_zero_attempt", "session_close_returned", "invalid_submission_observation",
                               "negative_fresh_postcondition"}, "unknown R9 event kind")
            self.events.append(e)
            if e["kind"] == "phase":
                phase = e["name"]
            self.phases[i] = phase
            if e["kind"] == "sample":
                label = e["label"]
                need(label in ("root", "world", "poses") and e["key"] == self.keys[label], "publication key/label differs")
                need(isinstance(e["encoding"], str) and len(e["encoding"]) <= 128, "invalid retained encoding")
                value = raw_bytes(e, 65536 if label == "poses" else 256)
                need(attachment(e) == (b"gz.msgs.Pose_V" if label == "poses" else b"gz.msgs.Clock"), "publication type attachment differs")
                sample = {"label": label, "payload": value, "arrived": integer(e["arrived_ns"], 1)}
                if label == "poses":
                    message = types["Pose_V"].FromString(value)
                    need(message.HasField("header") and message.header.HasField("stamp"), "Pose_V stamp absent")
                    sample["stamp"] = nanoseconds(message.header.stamp.sec, message.header.stamp.nsec)
                    rows = []
                    for p in message.pose:
                        need(p.HasField("position") and p.HasField("orientation"), "incomplete pose transform")
                        rows.append((p.id, p.name, (p.position.x, p.position.y, p.position.z),
                                     (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)))
                    sample["rows"] = tuple(rows)
                    sample["body"] = physical(rows, ids)
                    ids = sample["body"]["ids"]
                    current = tuple((r[0], r[1]) for r in rows)
                    need(roster is None or current == roster, "M8 pose roster changed")
                    roster = current
                else:
                    message = types["Clock"].FromString(value)
                    need(all(message.HasField(k) for k in ("sim", "real", "system")), "incomplete Clock")
                    sample["stamp"] = nanoseconds(message.sim.sec, message.sim.nsec)
                    nanoseconds(message.real.sec, message.real.nsec)
                    nanoseconds(message.system.sec, message.system.nsec)
                self.samples[i] = sample
            elif e["kind"] in ("put_attempt", "negative_put_attempt"):
                need(e["key"] == self.keys["twist"], "Twist key differs")
                payload = raw_bytes(e, 16*MIB+1)
                kind, values = twist_kind(payload, attachment(e), types)
                need(e["kind"] == "negative_put_attempt" or kind == "valid", "ordinary course command is invalid")
                self.puts[i] = {"kind": kind, "values": values, "phase": phase, "returns": []}
            elif e["kind"] in ("put_returned", "negative_put_returned"):
                attempt = integer(e["attempt"])
                need(attempt < i and attempt in self.puts, "put return has no prior attempt")
                self.puts[attempt]["returns"].append(i)
            elif e["kind"] == "query":
                need(attachment(e) is None, "control query has an invented type attachment")
                payload = raw_bytes(e, 16*MIB+1)
                self.queries[i] = {"kind": query_kind(payload, types), "key": e["key"],
                                   "sent": e.get("sent_ns"), "replies": [], "outcomes": []}
            elif e["kind"] == "reply":
                q = self.queries.get(integer(e["request"]))
                need(q is not None and e["key"] == q["key"] == self.keys["control"] and attachment(e) is None,
                     "reply key/type differs")
                payload = raw_bytes(e, 65536)
                value = types["Boolean"].FromString(payload).data
                need(payload == types["Boolean"](data=value).SerializeToString(), "noncanonical Boolean reply")
                q["replies"].append((i, value))
            elif e["kind"] == "query_outcome":
                q = self.queries.get(integer(e["request"]))
                need(q is not None, "query outcome lacks request")
                q["outcomes"].append(e)
        for put in self.puts.values():
            need(len(put["returns"]) == 1, "put has no unique returned submission")
        for q in self.queries.values():
            need(len(q["outcomes"]) == 1, "query has no unique outcome")
            outcome = q["outcomes"][0]
            if outcome["outcome"] == "unknown":
                need(not q["replies"] and type(outcome.get("application_replies")) is int
                     and outcome["application_replies"] == 0, "unknown query credited as a refusal")
            else:
                need(len(q["replies"]) == 1 and outcome["outcome"] == ("accepted" if q["replies"][0][1] else "refused"),
                     "outcome does not match actual Boolean")
        need(not any(e["kind"] in ("callback_failure", "reply_error", "failure_zero_attempt") for e in self.events),
             "successful workload contains a callback/query/cleanup failure")

    def of(self, kind):
        return [e for e in self.events if e["kind"] == kind]

    def pose(self, index, before):
        need(type(index) is int and index < before and index in self.samples
             and self.samples[index]["label"] == "poses", "invalid prior pose reference")
        return self.samples[index]

    def cut(self, pose_index, clocks, before, after=0):
        pose = self.pose(pose_index, before)
        need(len(clocks) == 2 and clocks[0] != clocks[1], "paired Clock references required")
        a, b = (self.samples.get(i) for i in clocks)
        need(a is not None and b is not None and all(type(i) is int and i < before for i in clocks), "invalid Clock references")
        need((a["label"], b["label"]) == ("root", "world") and a["payload"] == b["payload"]
             and a["stamp"] == b["stamp"] == pose["stamp"], "root/world Clock bytes or pose stamp differ")
        need(all(s["arrived"] >= after for s in (pose, a, b)), "cut reuses a pre-command/cache sample")
        return pose

    def pair_for(self, pose_index, before, after=0):
        pose = self.pose(pose_index, before)
        world = {s["payload"]: i for i, s in self.samples.items() if i < before and s["label"] == "world"
                 and s["stamp"] == pose["stamp"] and s["arrived"] >= after}
        roots = [(i, world[s["payload"]]) for i, s in self.samples.items() if i < before and s["label"] == "root"
                 and s["stamp"] == pose["stamp"] and s["arrived"] >= after and s["payload"] in world]
        need(roots, "no actual byte-identical paired Clock for selected physical cut")
        return self.cut(pose_index, roots[-1], before, after)

    def stable_pause(self, event):
        before = event["index"]
        first = self.cut(event["start_pose_event"], event["start_clock_events"], before)
        last = self.cut(event["end_pose_event"], event["end_clock_events"], before)
        started = integer(event["start_monotonic_ns"], 1)
        need(last["arrived"] - started >= 2_000_000_000 and last["arrived"] - first["arrived"] >= 2_000_000_000,
             "paused window lacks two seconds and a fresh end cut")
        need(first["stamp"] == last["stamp"] == event["simulation_ns"] and first["rows"] == last["rows"], "paused pose/time changed")
        need(event["start_arrived_ns"] == first["arrived"] and event["end_arrived_ns"] == last["arrived"], "pause arrival reference differs")
        for s in self.samples.values():
            if started <= s["arrived"] <= last["arrived"]:
                need(s["stamp"] == first["stamp"] and (s["label"] != "poses" or s["rows"] == first["rows"]),
                     "raw publication changed inside paused interval")
        for i in event["end_clock_events"]:
            need(self.samples[i]["arrived"] - started >= 2_000_000_000, "paused end Clock is cached")
        return last

    def motion_endpoints(self, event, start_record, after):
        need(event["kind"] in ("forward", "turn")
             and event["start_pose_event"] == start_record["pose_event"]
             and event["start_clock_events"] == start_record["clock_events"], "motion start references differ")
        start = self.cut(event["start_pose_event"], event["start_clock_events"], event["index"], after)
        end = self.cut(event["end_pose_event"], event["end_clock_events"], event["index"], after)
        for field in ("start_simulation_ns", "end_simulation_ns", "start_arrived_ns", "end_arrived_ns"):
            integer(event[field])
        need(event["start_simulation_ns"] == start["stamp"] and event["end_simulation_ns"] == end["stamp"]
             and event["start_arrived_ns"] == start["arrived"] and event["end_arrived_ns"] == end["arrived"],
             "motion raw timestamp/arrival references differ")
        wall = event["observed_wall_seconds"]
        need(type(wall) in (int, float) and math.isfinite(wall) and wall >= 0
             and wall == (end["arrived"]-start["arrived"])/1e9, "motion observed wall interval differs")
        need(end["stamp"]-start["stamp"] >= COURSE_MOTION_NS[event["kind"]], "selected motion simulation interval too short")
        return start, end


def course_oracles(journal):
    j = journal
    need([q["kind"] for q in j.queries.values()] == ["reset", "run", "pause", "seed", "run_to", "malformed", "step", "step", "step", "reset"],
         "course command sequence differs or mutation was retried")
    for q in j.queries.values():
        expected = q["kind"] not in ("seed", "run_to", "malformed")
        need(q["key"] == j.keys["control"] and q["replies"][0][1] is expected, "course admission/refusal lacks actual Boolean")
    metrics = {}
    for kind in ("forward", "turn", "braking"):
        selected = j.of(kind)
        need(len(selected) == (2 if kind == "braking" else 1), "course physical observation count differs")
        metrics[kind] = []
        for e in selected:
            phase = j.phases[e["index"]]
            starts = [s for s in j.of("motion_interval_start") if s["index"] < e["index"] and j.phases[s["index"]] == phase]
            need(starts, "motion lacks raw interval-start record")
            start_record = starts[-1]
            attempt = start_record["submission_attempt"]
            submission = [s for s in j.of("motion_submission") if s["attempt"] == attempt]
            need(len(submission) == 1 and attempt in j.puts and j.puts[attempt]["returns"][0] < submission[0]["index"], "motion starts before successful put return")
            marker = integer(submission[0]["after_ns"], 1)
            if kind == "braking":
                start = j.cut(start_record["pose_event"], start_record["clock_events"], e["index"], marker)
                end = j.pair_for(e["end_pose_event"], e["index"], marker)
            else:
                start, end = j.motion_endpoints(e, start_record, marker)
            need(start_record["simulation_ns"] == start["stamp"] and start_record["arrived_ns"] == start["arrived"], "motion-start raw reference differs")
            need(end["stamp"] - start["stamp"] >= COURSE_MOTION_NS[kind], "motion simulation interval too short")
            if kind != "braking":
                need(e["start_pose_event"] == start_record["pose_event"], "physical interval start differs")
            else:
                start = j.pair_for(e["start_pose_event"], e["index"], marker)
                need(end["stamp"] - start["stamp"] >= 250_000_000, "braking comparison interval too short")
            value = displacement(start["body"], end["body"])
            need(e["simulation_ns"] == end["stamp"] - start["stamp"], "reported simulation interval differs")
            if kind == "forward":
                need(value["forward_m"] > 0.1 and abs(value["delta_m"][2]) < 0.05, "no physical forward motion")
            elif kind == "turn":
                need(0.25 < value["turn_rad"] < math.pi, "no physical positive turn")
            else:
                need(value["distance_m"] < 0.03 and abs(value["turn_rad"]) < 0.05, "no physical braking")
            expected = (0.4, 0.0) if kind == "forward" else (0.0, 0.8) if kind == "turn" else (0.0, 0.0)
            need(j.puts[attempt]["values"][::5] == expected, "motion command units/values differ")
            measured = dict(value, simulation_ns=end["stamp"]-start["stamp"])
            if kind != "braking":
                measured["observed_wall_seconds"] = (end["arrived"]-start["arrived"])/1e9
            metrics[kind].append(measured)
    for p in j.puts.values():
        expected = {"forward": (0.4, 0.0), "turn": (0.0, 0.8), "brake": (0.0, 0.0)}
        need(p["phase"] in expected and p["values"][::5] == expected[p["phase"]], "unexpected course Twist or missing braking phase")
    pauses = j.of("paused_stable")
    need(len(pauses) == 1, "course paused observation differs")
    baseline = j.stable_pause(pauses[0])
    steps = j.of("step_observed")
    queries = [(i, q) for i, q in j.queries.items() if q["kind"] == "step"]
    need(len(steps) == len(queries) == 3, "three actual single-step queries/cuts required")
    reset_query = list(j.queries)[-1]
    for n, (e, (qi, q)) in enumerate(zip(steps, queries), 1):
        marker = integer(q["sent"], 1)
        value = j.cut(e["pose_event"], e["clock_events"], e["index"], marker)
        need(qi < e["index"] and (n == 1 or steps[n-2]["index"] < qi), "step query issued before previous cut")
        expected = baseline["stamp"] + n*STEP_NS
        need(value["stamp"] == e["simulation_ns"] == expected, "single-step cut is not exact next millisecond")
        until = integer(queries[n][1]["sent"], 1) if n < 3 else integer(j.queries[reset_query]["sent"], 1)
        need(all(s["stamp"] <= expected for s in j.samples.values() if s["label"] != "poses" and marker <= s["arrived"] < until),
             "raw Clock overshot a single step before next mutation")
    resets = j.of("reset_observed")
    need(len(resets) == 1, "reset observation missing")
    e = resets[0]
    first = j.pair_for(e["initial_pose_event"], e["index"], integer(next(iter(j.queries.values()))["sent"], 1))
    last = j.cut(e["reset_pose_event"], e["clock_events"], e["index"], integer(j.queries[reset_query]["sent"], 1))
    need(first["stamp"] == last["stamp"] == 0 and first["rows"] == last["rows"], "reset did not restore exact initial state/identities")
    retired = j.of("callback_admission_retired")
    need(len(retired) == 1 and all(s["arrived"] <= integer(retired[0]["monotonic_ns"], 1) for s in j.samples.values()),
         "sample admitted after callback retirement")
    return dict(metrics, actual_false_control_replies=3, exact_steps=3, reset_equal=True,
                pause_seconds=(baseline["arrived"]-j.samples[pauses[0]["start_pose_event"]]["arrived"])/1e9)


def negative_oracles(j, name):
    need(all(p["kind"] != "valid" or p["values"][::5] == (0.0, 0.0) for p in j.puts.values()),
         "negative course contains an unexpected valid motion command")
    for pause in j.of("paused_stable"):
        j.stable_pause(pause)
    invalid = [p["kind"] for p in j.puts.values() if p["kind"] != "valid"]
    unknown = [(i, q) for i, q in j.queries.items() if q["outcomes"][0]["outcome"] == "unknown"]
    observations = j.of("invalid_submission_observation")
    attempts = [(i, p) for i, p in j.puts.items() if p["kind"] != "valid"]
    need(len(attempts) == len(observations), "negative submissions lack distinct physical observations")
    for (attempt, submitted), e in zip(attempts, observations):
        a = j.pair_for(e["start_pose_event"], e["index"])
        returned = submitted["returns"][0]
        need(e["start_pose_event"] < attempt < returned < e["end_pose_event"] < e["index"], "negative observation is not after submission")
        runs = [q for i, q in j.queries.items() if returned < i < e["end_pose_event"] and q["kind"] == "run"
                and len(q["replies"]) == 1 and q["replies"][0][1] is True]
        need(runs, "negative motion observation lacks actual unpause")
        b = j.pair_for(e["end_pose_event"], e["index"], integer(runs[0]["sent"], 1))
        value = displacement(a["body"], b["body"])
        need(b["stamp"]-a["stamp"] >= 600_000_000 and value["distance_m"] < 0.03 and abs(value["turn_rad"]) < 0.05,
             "invalid Twist submission changed observed braked state")
        need(e["ingress_rejection_receipt_observed"] is False, "submission silently credited as ingress refusal")
    fresh = j.of("negative_fresh_postcondition")
    for e in fresh:
        a = j.pose(e["baseline_pose_event"], e["index"])
        b = j.cut(e["fresh_pose_event"], e["fresh_clock_events"], e["index"], integer(e["after_ns"], 1))
        need(a["stamp"] == b["stamp"] and a["rows"] == b["rows"] and b["arrived"] == e["fresh_arrived_ns"],
             "unknown query lacks a fresh unchanged postcondition")
        need(e["operation"] in dict(unknown), "unknown postcondition is not tied to actual no-reply query")
        q = dict(unknown)[e["operation"]]
        need(e["baseline_pose_event"] < e["operation"] < q["outcomes"][0]["index"] < e["fresh_pose_event"], "unknown postcondition is stale or precedes query completion")
    if name == LIVE_NAMES[0]:
        need(invalid == ["wrong_type", "missing_type", "malformed", "nonfinite", "nonplanar"]
             and len(observations) == 5 and not unknown, "invalid Twist negative cohort differs")
        need([e["name"] for e in j.of("negative_case")] == invalid, "negative labels differ from decoded bytes")
    elif name == LIVE_NAMES[1]:
        need(invalid == ["oversized"] and len(observations) == 1 and not unknown, "oversized Twist cohort differs")
    elif name == LIVE_NAMES[2]:
        need(not invalid and len(unknown) == len(fresh) == 1 and unknown[0][1]["kind"] == "oversized"
             and unknown[0][1]["key"] == j.keys["control"], "oversized control is not actual no-reply evidence")
    else:
        need(name == LIVE_NAMES[3] and not invalid and len(unknown) == len(fresh) == 2, "isolation cohort differs")
        expected = [j.keys["control"].rsplit("@", 1)[0] + "_absent@/world/default/control",
                    j.keys["control"].replace("/control", "/r9_missing_control")]
        need([q["key"] for _, q in unknown] == expected and all(q["kind"] == "run" for _, q in unknown),
             "wrong-partition/key isolation differs")
    closes = j.of("session_close_returned")
    need(len(closes) == 1 and closes[0]["is_closed"] is True, "negative session close not observed")
    return {"submitted_invalid_twists": invalid, "unchanged_physical_postconditions": len(observations),
            "actual_no_application_reply_queries": len(unknown), "ingress_refusal_receipt_claimed": False}


def actual_zero(row, observed=True):
    need(type(row["actual_exit_code"]) is int and row["actual_exit_code"] == 0
         and row["invocation_returned"] is True and row["reaped"] is True, "actual returned/reaped zero required")
    if observed:
        p = row["process"]
        for name in ("pid", "starttime", "pgid", "sid"):
            integer(p[name], 1)
        integer(p["uid"])
        need(p["pgid"] == p["sid"] == p["pid"] and p["cmdline"] == row["command"]
             and p["same_identity_present_after_wait"] is False, "owned process receipt differs")
        need(p["environment"] == row["environment"], "actual process environment differs")


def checked_tree(inputs, root, manifest):
    files, directories = {}, {}
    for current, dirs, names in os.walk(root, followlinks=False):
        inputs.guard()
        p = Path(current)
        need(not p.is_symlink(), "ordinary environment directory required")
        rel = p.relative_to(root).as_posix()
        directories["" if rel == "." else rel] = stat.S_IMODE(p.stat().st_mode)
        for name in dirs:
            need(not (p / name).is_symlink(), "environment directory symlink refused")
        for name in names:
            path = p / name
            rel = path.relative_to(root).as_posix()
            relative(rel)
            inputs.read(path, 64*MIB)
            files[rel] = inputs.cards[str(path)]
            need(len(files)+len(directories) <= 20000, "retained environment entry bound")
    need(files == manifest["files"] and directories == manifest["directories"], "ordinary environment membership/modes differ")


class ArchiveStream:
    """Bound reads before TAR extended-header allocation and charge inflation."""
    def __init__(self, stream, inputs, charge):
        self.stream, self.inputs, self.charge = stream, inputs, charge
        self.total = 0

    def read(self, size):
        need(type(size) is int and 0 <= size <= MIB, "archive read request exceeds bound")
        self.inputs.guard()
        body = self.stream.read(size)
        need(len(body) <= size, "archive transport returned too many bytes")
        if self.charge:
            self.total += len(body)
            self.inputs.read_bytes += len(body)
            need(self.total <= 512*MIB, "archive decompressed byte bound exceeded")
        self.inputs.guard()
        return body

    def tell(self):
        return self.stream.tell()

    def seek(self, offset, whence=0):
        need(whence == 0 and type(offset) is int and 0 <= offset <= 512*MIB,
             "archive seek exceeds bound")
        self.inputs.guard()
        return self.stream.seek(offset)

    def close(self):
        self.stream.close()


def archive_members(inputs, raw, manifest):
    """Check the one fixed two-root runtime archive without extracting anything."""
    files, dirs, links = (manifest[k] for k in ("files", "directories", "symlinks"))
    expected = set(files) | set(dirs) | set(links)
    need(len(expected) == len(files)+len(dirs)+len(links) <= 20000, "archive manifest membership overlap/bound")
    for name in expected:
        need(relative(name).parts[0] in ("prefix", "prepare-work"), "unexpected runtime archive root")
    seen = set()

    class BoundedTarInfo(tarfile.TarInfo):
        @classmethod
        def fromtarfile(cls, archive):
            # TarFile reads its first member during construction. Install the
            # request bound before even that first GNU/PAX header is processed.
            if not isinstance(archive.fileobj, ArchiveStream):
                archive.fileobj = ArchiveStream(archive.fileobj, inputs, False)
            return super().fromtarfile(archive)

    with gzip.GzipFile(fileobj=io.BytesIO(raw)) as compressed:
        transport = ArchiveStream(compressed, inputs, True)
        with tarfile.open(fileobj=transport, mode="r|", tarinfo=BoundedTarInfo) as archive:
            for entry in archive:
                inputs.guard()
                name = entry.name
                need(name in expected and name not in seen, "archive member missing/duplicate/unexpected")
                seen.add(name)
                if name in dirs:
                    need(entry.isdir() and entry.mode == dirs[name], "archive directory mode differs")
                elif name in links:
                    target = links[name]["target"]
                    need(entry.issym() and entry.linkname == target and entry.mode == links[name]["mode"], "archive link differs")
                    need(not PurePosixPath(target).is_absolute() and "\\" not in target, "absolute/foreign archive link")
                    normalized = os.path.normpath(str(PurePosixPath(name).parent / target))
                    need(normalized in expected and PurePosixPath(normalized).parts[0] == PurePosixPath(name).parts[0], "archive link escapes its runtime root")
                else:
                    card = files[name]
                    need(entry.isfile() and entry.size == card["bytes"] <= 512*MIB and entry.mode == card["mode"], "archive regular member differs")
                    digest, count = hashlib.sha256(), 0
                    with archive.extractfile(entry) as stream:
                        while chunk := stream.read(65536):
                            count += len(chunk)
                            inputs.guard()
                            need(count <= card["bytes"], "archive actual member bytes exceeded bound")
                            digest.update(chunk)
                    need(count == card["bytes"] and digest.hexdigest() == card["sha256"], "archive member SHA differs")
            # Drain the TAR-facing stream, including its read-ahead buffer,
            # before close. Reaching gzip EOF also checks its trailer/CRC.
            trailing = 0
            while chunk := archive.fileobj.read(65536):
                trailing += len(chunk)
                need(trailing <= MIB and not any(chunk), "nonzero/unbounded trailing archive content")
    need(seen == expected, "runtime archive membership is not closed")


def codecs(inputs, snapshot, preparation):
    need("client" not in sys.modules and "zenoh" not in sys.modules, "pure reader must not import client/transport")
    manifest = json_data(inputs.checked(snapshot["environment_manifest"], 8*MIB))
    need(manifest["original_prefix"] == snapshot["prefix"]
         and not any(n.endswith(".pyc") or "__pycache__" in PurePosixPath(n).parts for n in manifest["files"]), "decoder snapshot has stale bytecode or another prefix")
    environment = inputs.retained / "environment"
    checked_tree(inputs, environment, manifest)
    generated = {n: manifest["files"][f"generated/gz/msgs/{n}_pb2.py"] for n in NAMES}
    need({n.removeprefix("generated/") for n in manifest["files"] if n.startswith("generated/")}
         == {f"gz/msgs/{n}_pb2.py" for n in NAMES}, "eleven generated module closure differs")
    for n, expected in generated.items():
        need(expected == {k: preparation["generated"][f"gz/msgs/{n}_pb2.py"][k] for k in ("sha256", "bytes", "mode")}, "generated bytes differ from actual compiler outputs")
    wheel = preparation["artifacts"]["protobuf"]["original"]
    need(wheel["sha256"] == "cbf16ba3350fb7b889fca858fb215967792dc125b35c7976ca4818bee3521cf0", "protobuf wheel pin differs")
    with zipfile.ZipFile(io.BytesIO(inputs.checked(wheel, MIB))) as original:
        for name, expected in manifest["files"].items():
            if name.startswith("site-packages/google/") and name.endswith((".py", ".so", ".pyi")):
                member = name.removeprefix("site-packages/")
                rows = [i for i in original.infolist() if i.orig_filename == i.filename == member]
                need(len(rows) == 1 and rows[0].file_size == expected["bytes"] <= 64*MIB, "runtime module lacks original wheel member")
                with original.open(rows[0]) as stream:
                    value = stream.read(64*MIB+1)
                inputs.read_bytes += len(value)
                inputs.guard()
                need(hashlib.sha256(value).hexdigest() == expected["sha256"], "decoder runtime differs from pinned wheel")
    sys.path[:0] = [str(environment / "generated"), str(environment / "site-packages")]
    sys.dont_write_bytecode = True
    protobuf = importlib.import_module("google.protobuf")
    need(protobuf.__version__ == "6.33.5", "actual protobuf runtime version differs")
    modules = {n: importlib.import_module(f"gz.msgs.{n}_pb2") for n in NAMES}
    decode_error = importlib.import_module("google.protobuf.message").DecodeError
    for n, module in modules.items():
        need(Path(module.__file__) == environment / "generated/gz/msgs" / f"{n}_pb2.py"
             and module.DESCRIPTOR.name == f"gz/msgs/{n}.proto", "actual generated import differs")
    imported = {}
    for name, module in sorted(sys.modules.items()):
        if name.startswith(("google.protobuf", "google._upb", "gz.msgs")) and getattr(module, "__file__", None):
            path = Path(module.__file__)
            need(path.is_relative_to(environment), "protobuf import escaped retained ordinary snapshot")
            inputs.read(path, 64*MIB)
            imported[name] = dict(inputs.cards[str(path)], path=str(path.relative_to(inputs.retained)))
    need(any(n.startswith("google._upb") for n in imported), "actual pinned native protobuf extension was not loaded")
    need("client" not in sys.modules and "zenoh" not in sys.modules, "product import occurred in pure parser")
    types = {name: getattr(modules[module], name) for module, name in
             (("boolean", "Boolean"), ("clock", "Clock"), ("pose_v", "Pose_V"), ("twist", "Twist"), ("world_control", "WorldControl"))}
    types["DecodeError"] = decode_error
    return types, imported


def source_card_limit(snapshot, card):
    selected = snapshot["server_selection"]["binary"]
    need(snapshot["source_inputs"].get(selected["path"]) == selected, "selected server is not the captured Source role")
    return 256*MIB if card == selected else 128*MIB


def retained_file_limit(inputs, snapshot, path):
    path = Path(path)
    if path == inputs.path(snapshot["server_selection"]["binary"]["path"]):
        return 256*MIB
    return 512*MIB


def snapshot_facts(inputs, snapshot):
    need(snapshot["schema_version"] == 1 and snapshot["state"] == "R9_WORKLOADS_AND_OWNED_LIFECYCLE_COMPLETE_READER_PENDING"
         and snapshot["errors"] == [] and snapshot["signal"] is None, "workload snapshot is not complete")
    need(Path(snapshot["original_output_root"]) == inputs.original and not os.path.lexists(inputs.retained / "stopped.json"), "output root/stopped marker differs")
    inputs.snapshots = snapshot["source_snapshot"]
    for old, saved in inputs.snapshots.items():
        need(Path(old).is_absolute(), "snapshot alias is not absolute")
        relative(saved)
    for name, expected in snapshot["source_inputs"].items():
        need(expected["path"] == name, "Source input key/path differ")
        inputs.checked(expected, source_card_limit(snapshot, expected))
    stages = snapshot["stages"]
    need([s["label"] for s in stages] == ["prepare", "unit", "course", "live"], "workload stage roster differs")
    for row in stages:
        actual_zero(row)
        for label in ("stdout", "stderr"):
            inputs.checked(row[label], 8*MIB)
    for label, count in (("unit", 23), ("live", 5)):
        row = next(s for s in stages if s["label"] == label)
        text = inputs.checked(row["stderr"], 8*MIB).decode()
        need(re.findall(r"^Ran (\d+) tests? in [0-9.]+s$", text, re.M) == [str(count)]
             and re.search(r"^OK$", text, re.M) and not re.search(r"^FAILED\b|^OK \(|^ERROR:|^FAIL:", text, re.M), "unit/live aggregate is not exact success")
    server = snapshot["server"]
    need(type(server["actual_exit_code"]) is int and server["actual_exit_code"] == 0
         and server["reaped"] is True and server["pid_absent"] is True and server["listeners_after"] == [], "server did not retire/reap")
    need(server["listeners_before"] and snapshot["protected_listeners_before"] == snapshot["protected_listeners_after"], "listener ownership/retirement evidence differs")
    need(re.fullmatch(r"[A-Za-z0-9_-]{1,128}", snapshot["partition"])
         and re.fullmatch(r"tcp/127\.0\.0\.1:[1-9][0-9]{0,4}", snapshot["endpoint"]), "explicit private endpoint/partition required")
    port = int(snapshot["endpoint"].rsplit(":", 1)[1])
    need(1024 <= port <= 65535 and server["port"] == port
         and all(r["port"] == port and r["address"] == "0100007F" for r in server["listeners_before"]), "private listener port/address differs")
    need(server["environment"]["GZ_PARTITION"] == snapshot["partition"]
         and server["process"]["cmdline"] == server["command"]
         and server["process"]["environment"] == server["environment"], "owned server command/environment differs")
    selection = snapshot["server_selection"]
    binary = inputs.checked(selection["binary"], 256*MIB)
    need(binary.startswith(b"\x7fELF") and selection["binary"]["path"] == server["command"][0], "selected server ELF/command differs")
    need(selection["fixture"]["path"] in server["command"] and "--server" in server["command"]
         and "--web-viewer" not in server["command"], "server fixture/direct mode differs")
    inputs.checked(selection["fixture"], MIB)
    for label in ("stdout", "stderr"):
        inputs.checked(server[label], MIB)
    for expected in server["new_profiles"].values():
        inputs.checked(expected)
    need(snapshot["native_closure"], "native closure is absent")
    for row in snapshot["native_closure"]:
        actual_zero(row, observed=False)
        need(inputs.checked(row["binary"], 128*MIB).startswith(b"\x7fELF"), "native closure target is not ELF")
        need(b"not found" not in inputs.checked(row["stdout"], 8*MIB)
             and inputs.checked(row["stderr"], 8*MIB) == b"", "actual native dependency resolution failed")
    preparation = json_data(inputs.checked(snapshot["preparation"], 8*MIB))
    need(preparation["state"] == "PREPARED_NOT_QUALIFIED" and preparation["qualified"] is False, "preparation was not successful/unqualified")
    need(preparation["prefix"] == snapshot["prefix"] and preparation["work"] == snapshot["work"], "preparation path identity differs")
    for source in preparation["input_sources"].values():
        inputs.checked(source)
    manifests = [c for n, c in preparation["input_sources"].items() if n.endswith("/crates/gz-sim-proto/schemas/manifest.json")]
    need(len(manifests) == 1 and manifests[0]["sha256"] == "4762e2101674aa2cdd3a6518f8a71a50acde2ce417452e46b44f42e9d02c1d39",
         "canonical schema inventory pin differs")
    inventory = json_data(inputs.checked(manifests[0], MIB))
    schema_hashes = {r["path"]: r["sha256"] for r in inventory["schemas"]}
    need(len(schema_hashes) == len(inventory["schemas"]) == 216, "canonical schema inventory count differs")
    for name in NAMES:
        suffix = f"/crates/gz-sim-proto/schemas/gz/msgs/{name}.proto"
        chosen = [c for p, c in preparation["input_sources"].items() if p.endswith(suffix)]
        need(len(chosen) == 1 and chosen[0]["sha256"] == schema_hashes[f"schemas/gz/msgs/{name}.proto"], "selected schema bytes differ")
    need(set(preparation["artifacts"]) == set(ARTIFACT_SHA), "artifact role closure differs")
    for role, artifact in preparation["artifacts"].items():
        actual = inputs.checked(artifact["original"], 32*MIB)
        need(hashlib.sha256(actual).hexdigest() == artifact["sha256"] == ARTIFACT_SHA[role], "original acquisition pin differs")
    inputs.checked(preparation["compiler"], 64*MIB)
    inputs.checked(preparation["venv_python"], 64*MIB)
    for expected in preparation["copied_runtime_inputs"].values():
        inputs.checked(expected)
    for row in preparation["commands"]:
        need(type(row["actual_exit_code"]) is int and row["actual_exit_code"] == 0
             and row["invocation_returned"] is True, "preparation has an unknown/failed child")
        for expected in row["channels"].values():
            inputs.checked(expected, MIB)
        if row["label"] == "protoc-version":
            need(inputs.checked(row["channels"]["stdout"], MIB) == b"libprotoc 33.5\n", "actual generator version differs")
    return preparation


def course_receipt(inputs, snapshot):
    receipt = json_data(inputs.checked(snapshot["course_receipt"], MIB))
    need(type(receipt["schema_version"]) is int and receipt["schema_version"] == 1
         and receipt["role"] == "R9_ACTUAL_STANDALONE_CLI_COURSE"
         and type(receipt["actual_exit_code"]) is int and receipt["actual_exit_code"] == 0
         and receipt["reaped"] is True, "actual standalone course receipt differs")
    course = next(s for s in snapshot["stages"] if s["label"] == "course")
    need(receipt["process"] == course["process"] and receipt["stdout"] == course["stdout"]
         and receipt["stderr"] == course["stderr"], "course receipt is not the actual observed stage")
    command = course["command"]
    need(command == [str(Path(snapshot["prefix"]) / "venv/bin/python"), "-s", "-B",
                     str(Path(snapshot["prefix"]) / "client.py"), "--endpoint", snapshot["endpoint"],
                     "--partition", snapshot["partition"], "--output", receipt["evidence_root"], "--timeout", "60"], "standalone invocation is not the selected command")
    need(receipt["process"]["exe"] == command[0], "actual standalone interpreter differs")
    for option, value in (("--endpoint", snapshot["endpoint"]), ("--partition", snapshot["partition"]),
                          ("--output", receipt["evidence_root"])):
        need(command.count(option) == 1 and command[command.index(option)+1] == value, "standalone CLI input differs")
    need(receipt["installed_client"]["path"] == str(Path(snapshot["prefix"]) / "client.py")
         and command.count(receipt["installed_client"]["path"]) == 1, "actual installed product was not invoked")
    source = inputs.checked(receipt["source_client"], 512*1024)
    need(source == inputs.checked(receipt["installed_client"], 512*1024), "installed client differs from reviewed Source")
    need(snapshot["source_inputs"][receipt["source_client"]["path"]] == receipt["source_client"], "course Source not joined to qualification Source")
    for key, name in (("events", "events.jsonl"), ("result", "result.json")):
        need(receipt[key]["path"] == str(Path(receipt["evidence_root"]) / name), "course evidence path differs")
    raw = inputs.checked(receipt["events"], 64*MIB)
    result = json_data(inputs.checked(receipt["result"], 65536))
    need(json_data(inputs.checked(receipt["stdout"], 8*MIB)) == result, "actual course stdout differs from retained result")
    need(result["outcome"] == "success" and result["course_completed"] is True and result["errors"] == []
         and result["cleanup"]["session_closed"] is True and result["cleanup"]["callback_admission_retired"] is True
         and result["cleanup"]["failure_zero_attempt"] == "not_needed" and result["server_stop_requested"] is False
         and result["process_exit_status"] == "external_owner_must_observe", "course did not close successfully")
    need(type(result["event_count"]) is int and result["event_count"] == raw.count(b"\n")
         and type(result["event_bytes"]) is int and result["event_bytes"] == len(raw), "course event count/bytes differ")
    return raw


def inspect_evidence(snapshot_path, expected_sha, original_root, retained_root):
    inputs = Inputs(original_root, retained_root)
    raw = inputs.read(snapshot_path, 8*MIB)
    need(hashlib.sha256(raw).hexdigest() == expected_sha, "qualification inputs SHA differs")
    snapshot = json_data(raw)
    preparation = snapshot_facts(inputs, snapshot)
    archive_manifest = json_data(inputs.checked(snapshot["runtime_archive_manifest"], 16*MIB))
    archive_members(inputs, inputs.checked(snapshot["environment_archive"], 512*MIB), archive_manifest)
    types, imported = codecs(inputs, snapshot, preparation)
    course = Journal(course_receipt(inputs, snapshot), types, snapshot["partition"])
    config = course.of("configuration")
    need(len(config) == 1 and config[0]["endpoint"] == snapshot["endpoint"] and config[0]["partition"] == snapshot["partition"]
         and config[0]["server_owned"] is False and config[0]["fixed_fixture"] == "m8_diff_drive.sdf"
         and config[0]["step_ns"] == STEP_NS and config[0]["timeout"] == 60.0, "course configuration differs")
    metrics = course_oracles(course)
    negatives = {}
    live = inputs.path(snapshot["live_root"])
    need({p.name for p in live.iterdir()} == set(LIVE_NAMES), "live journal cohort differs")
    for name in LIVE_NAMES:
        negative = Journal(inputs.read(live / name / "events.jsonl", 64*MIB), types, snapshot["partition"])
        negatives[name] = negative_oracles(negative, name)
    need(sys.version_info[:2] == (3, 12), "retained parser requires selected Python3.12")
    inputs.close()
    return {"state": "R9_PURE_WIRE_DATA_CLEAR", "errors": [], "signal": None,
            "application_or_network_replayed": False, "product_client_imported": False,
            "course": metrics, "negatives": negatives, "actual_imported_modules": imported,
            "read_bytes": inputs.read_bytes, "input_cards": inputs.cards,
            "original_output_root": str(inputs.original), "retained_proof_root": str(inputs.retained),
            "qualification_inputs_sha256": expected_sha,
            "parser_python": sys.version, "protobuf_version": "6.33.5",
            "limitations": "Requires actual reader and qualifier returned/reaped exit0. Unknown no-reply and submitted Twist negatives are not ingress refusal receipts. No current acceptance or portable-venv claim."}


EXCLUDED = {"prefix", "prepare-work", "cwd", "tmp", "cache"}


def reviewed_inputs(inputs, review, snapshot_sha, snapshot=None):
    need(review["qualification_inputs_sha256"] == snapshot_sha
         and review["original_output_root"] == str(inputs.original)
         and review["retained_proof_root"] == str(inputs.original), "reader input/root mapping differs")
    cards = review["input_cards"]
    snapshot_path = str(inputs.original / "qualification-inputs.json")
    need(snapshot_path in cards and cards[snapshot_path]["sha256"] == snapshot_sha,
         "reader did not close the actual qualification snapshot")
    for original, expected in cards.items():
        need(Path(original).is_relative_to(inputs.original), "reader consumed an unretained outside-root file")
        limit = retained_file_limit(inputs, snapshot, inputs.path(original)) if snapshot is not None else 512*MIB
        inputs.checked_card(dict(expected, path=original), limit)


def validate_evidence(root, directory):
    """Stdlib-only admission of the completed, closed ordinary retained proof."""
    directory, root = Path(directory).resolve(), Path(root).resolve()
    inputs = Inputs(directory, directory)
    result = json_data(inputs.read(directory / "result.json", 16*MIB))
    need(result["state"] == "R9_PYTHON_WIRE_CLIENT_QUALIFICATION_CLEAR" and result["errors"] == []
         and result["signal"] is None and not result.get("faults") and not os.path.lexists(directory / "stopped.json"), "qualification is incomplete/failed")
    inputs.original = Path(result["original_output_root"])
    inputs.snapshots = result["source_snapshot"]
    actual_zero(result["reader"])
    snapshot = json_data(inputs.checked(result["qualification_inputs"], 8*MIB))
    need(snapshot["source_inputs"] == result["source_inputs"] and snapshot["source_snapshot"] == result["source_snapshot"], "final Source/input snapshot changed")
    review = json_data(inputs.checked(result["data_review"], 16*MIB))
    need(review["state"] == "R9_PURE_WIRE_DATA_CLEAR" and review["errors"] == [] and review["signal"] is None
         and review["application_or_network_replayed"] is False and review["product_client_imported"] is False,
         "pure data review is not clear")
    need(review["original_output_root"] == snapshot["original_output_root"], "reader snapshot root differs")
    reviewed_inputs(inputs, review, result["qualification_inputs"]["sha256"], snapshot)
    original_source = Path(snapshot["source_root"])
    for original, expected in snapshot["source_inputs"].items():
        need(expected["path"] == original, "Source input key/path differ")
        inputs.checked_card(expected, source_card_limit(snapshot, expected))
        path = Path(original)
        if path.is_relative_to(original_source):
            name = path.relative_to(original_source)
            if name.parts[0] not in ("artifacts", "target"):
                current_card = inputs.verified_card(root / name, 128*MIB)
                need(current_card == {k: expected[k] for k in ("sha256", "bytes", "mode")},
                     "current Source differs from executed Source")
    retention = json_data(inputs.read(directory / "retention.json", 16*MIB))
    need(retention["schema_version"] == 1 and retention["state"] == "passed", "retention manifest incomplete")
    found = {}
    for current, dirs, files in os.walk(directory, followlinks=False):
        if Path(current) == directory:
            dirs[:] = [d for d in dirs if d not in EXCLUDED]
        for name in dirs:
            need(not (Path(current) / name).is_symlink(), "retained proof directory symlink")
        for name in files:
            path = Path(current) / name
            rel = path.relative_to(directory).as_posix()
            relative(rel)
            card = inputs.verified_card(path, retained_file_limit(inputs, snapshot, path))
            found[rel] = card["sha256"]
            need(len(found) <= 40000, "retained proof file count exceeded")
    need({n: h for n, h in found.items() if n != "retention.json"} == retention["artifacts_sha256"], "retained proof is not closed/byte exact")
    inputs.close()
    return {"artifacts_sha256": found, "state": result["state"], "server_mode": result["server_mode"]}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qualification-inputs", required=True, type=Path)
    parser.add_argument("--qualification-inputs-sha256", required=True)
    parser.add_argument("--original-output-root", type=Path)
    parser.add_argument("--retained-proof-root", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args(argv)
    result = {"state": "FAILED", "errors": [], "signal": None}
    try:
        need(re.fullmatch(r"[0-9a-f]{64}", args.qualification_inputs_sha256), "explicit inputs SHA required")
        # Root arguments are explicit for retained review. Live qualifier uses the
        # snapshot's containing output directory, which is its original root.
        original = args.original_output_root or args.qualification_inputs.parent
        retained = args.retained_proof_root or args.qualification_inputs.parent
        result = inspect_evidence(args.qualification_inputs, args.qualification_inputs_sha256, original, retained)
    except (Exception, KeyboardInterrupt) as error:
        result["errors"].append(repr(error))
    with args.output.open("x") as output:
        json.dump(result, output, indent=2, allow_nan=False)
        output.write("\n")
    return 0 if result["state"] == "R9_PURE_WIRE_DATA_CLEAR" else 1


if __name__ == "__main__":
    raise SystemExit(main())
