#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Finite M8 example using upstream Zenoh and canonical generated protobufs."""

import argparse
import base64
from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import queue
import re
import sys
import threading
import time

# The preparation helper installs ordinary generated modules beside this file.
sys.path.insert(0, str(Path(__file__).resolve().parent / "generated"))
import zenoh
from zenoh.handlers import FifoChannel
from gz.msgs import boolean_pb2, clock_pb2, pose_v_pb2, twist_pb2, world_control_pb2

STEP_NS = 1_000_000
QUEUE_CAPACITY = 8192
QUEUE_BYTES = 8 * 1024 * 1024
EVENT_LIMIT = 100_000
OUTPUT_LIMIT = 64 * 1024 * 1024 - 64 * 1024
QUERY_SECONDS = 3.0


class Failure(RuntimeError):
    """An observed refusal, invalid sample or unmet finite oracle."""


class UnknownMutation(Failure):
    """A sent control has no single valid admission reply; never retry it."""


def require(condition, message):
    if not condition:
        raise Failure(message)


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--endpoint", required=True, help="tcp/127.0.0.1:PORT")
    parser.add_argument("--partition", required=True, help="unique private nonempty partition")
    parser.add_argument("--output", required=True, type=Path, help="new evidence directory")
    parser.add_argument("--timeout", type=float, default=60.0, help="whole-course seconds, 15..120")
    args = parser.parse_args(argv)
    endpoint = re.fullmatch(r"tcp/127\.0\.0\.1:([1-9][0-9]{0,4})", args.endpoint)
    if not endpoint or not 1 <= int(endpoint[1]) <= 65535:
        parser.error("endpoint must be an explicit IPv4 loopback TCP port")
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", args.partition):
        parser.error("partition must contain 1..128 ASCII letters, digits, '_' or '-'")
    if not math.isfinite(args.timeout) or not 15 <= args.timeout <= 120:
        parser.error("timeout must be finite and within 15..120 seconds")
    return args


def nanoseconds(value):
    require(value.sec >= 0 and 0 <= value.nsec < 1_000_000_000, "invalid nonnegative simulation time")
    return value.sec * 1_000_000_000 + value.nsec


def multiply(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return (w*X + x*W + y*Z - z*Y, w*Y - x*Z + y*W + z*X,
            w*Z + x*Y - y*X + z*W, w*W - x*X - y*Y - z*Z)


def rotate(q, p):
    return multiply(multiply(q, (*p, 0.0)), (-q[0], -q[1], -q[2], q[3]))[:3]


def yaw(q):
    x, y, z, w = q
    return math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))


def wrapped_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def pose_rows(message):
    require(message.HasField("header") and message.header.HasField("stamp"), "Pose_V has no aggregate stamp")
    stamp = nanoseconds(message.header.stamp)
    require(0 < len(message.pose) <= 128, "M8 pose count outside 1..128")
    rows = []
    for pose in message.pose:
        require(pose.id > 0 and pose.HasField("position") and pose.HasField("orientation"), "incomplete pose identity/transform")
        p = (pose.position.x, pose.position.y, pose.position.z)
        q = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        require(all(math.isfinite(x) for x in (*p, *q)), "nonfinite pose")
        require(abs(sum(x*x for x in q) - 1) <= 1e-12, "nonunit pose quaternion")
        rows.append((pose.id, pose.name, p, q))
    require(len({r[0] for r in rows}) == len(rows), "duplicate pose ID")
    return stamp, tuple(rows)


def compose_m8(rows, identities=None):
    selected = []
    for name in ("robot", "base_link"):
        matches = [r for r in rows if r[1] == name]
        require(len(matches) == 1, "missing/ambiguous M8 leaf: " + name)
        selected.append(matches[0])
    model, link = selected
    ids = (model[0], link[0])
    require(identities is None or ids == identities, "M8 model/link identity changed")
    offset = rotate(model[3], link[2])
    position = tuple(a+b for a, b in zip(model[2], offset))
    orientation = multiply(model[3], link[3])
    require(all(math.isfinite(x) for x in (*position, *orientation)), "M8 composition overflow")
    return ids, position, orientation


class Evidence:
    def __init__(self, directory):
        directory.mkdir(parents=False, exist_ok=False)
        self.path = directory
        self.stream = (directory / "events.jsonl").open("x", encoding="utf-8")
        self.index = 0
        self.bytes = 0

    def record(self, kind, **fields):
        record = dict(index=self.index, kind=kind, wall_time=time.time(), **fields)
        wire = (json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n").encode()
        require(self.index < EVENT_LIMIT and self.bytes + len(wire) <= OUTPUT_LIMIT, "evidence output bound exhausted")
        self.stream.write(wire.decode())
        self.stream.flush()
        self.bytes += len(wire)
        self.index += 1
        return record["index"]


def raw_fields(payload, attachment=None):
    return {"payload_b64": base64.b64encode(payload).decode(),
            "attachment_b64": None if attachment is None else base64.b64encode(attachment).decode()}


@dataclass(frozen=True)
class Sample:
    label: str
    key: str
    payload: bytes
    attachment: bytes
    encoding: str
    arrived_ns: int
    phase: str


@dataclass(frozen=True)
class Snapshot:
    stamp: int
    identities: tuple
    position: tuple
    orientation: tuple
    rows: tuple
    pose_event: int
    clock_events: tuple
    arrived_ns: int = 0


class Client:
    def __init__(self, session, partition, evidence, timeout):
        self.session, self.evidence = session, evidence
        self.deadline = time.monotonic() + timeout
        prefix = "@/" + partition + "@"
        self.keys = {"root": prefix + "/clock", "world": prefix + "/world/default/clock",
                     "poses": prefix + "/world/default/pose/info", "control": prefix + "/world/default/control",
                     "twist": prefix + "/model/robot/cmd_vel"}
        self.incoming = queue.Queue(QUEUE_CAPACITY)
        self.lock = threading.Lock()
        self.queued_bytes = 0
        self.callback_error = None
        self.callbacks_open = True
        self.phase = "connect"
        self.clocks = {"root": deque(maxlen=512), "world": deque(maxlen=512)}
        self.poses = deque(maxlen=512)
        self.identities = None
        self.motion_attempted = False
        self.publisher = None
        self.querier = None
        self.subscriptions = []

    def prepare(self):
        for label in ("root", "world", "poses"):
            self.subscriptions.append(self.session.declare_subscriber(
                self.keys[label], lambda sample, label=label: self.receive(label, sample)))
        self.publisher = self.session.declare_publisher(self.keys["twist"], congestion_control=zenoh.CongestionControl.DROP)
        self.querier = self.session.declare_querier(self.keys["control"], timeout=QUERY_SECONDS)
        self.wait(lambda: self.publisher.matching_status and self.querier.matching_status,
                  "Twist subscriber/world-control queryable did not match", 5)

    def receive(self, label, sample):
        # Serialize admission through bounded conversion/enqueue. Retirement takes
        # this same lock; no admitted callback can finish after it returns.
        with self.lock:
            if not self.callbacks_open:
                return
            details = dict(label=label, phase=self.phase)
            try:
                maximum = 64 * 1024 if label == "poses" else 256
                details["payload_bytes"] = len(sample.payload)
                details["attachment_bytes"] = None if sample.attachment is None else len(sample.attachment)
                require(sample.kind == zenoh.SampleKind.PUT, "unexpected sample kind")
                require(str(sample.key_expr) == self.keys[label], "unexpected sample key")
                require(len(sample.payload) <= maximum, "incoming payload exceeds selected bound")
                require(sample.attachment is not None and len(sample.attachment) <= 64, "missing/oversized type attachment")
                payload, attachment = sample.payload.to_bytes(), sample.attachment.to_bytes()
                encoding = str(sample.encoding)
                require(len(encoding) <= 256, "oversized encoding label")
                value = Sample(label, str(sample.key_expr), payload, attachment, encoding, time.monotonic_ns(), self.phase)
                size = len(payload) + len(attachment) + 512
                require(self.queued_bytes + size <= QUEUE_BYTES, "callback byte bound exhausted")
                self.incoming.put_nowait(value)
                self.queued_bytes += size
            except Exception as error:
                if self.callback_error is None:
                    self.callback_error = dict(details, error=type(error).__name__ + ": " + str(error))

    def retire_callbacks(self):
        with self.lock:
            self.callbacks_open = False
        self.evidence.record("callback_admission_retired", monotonic_ns=time.monotonic_ns())

    def pump(self, delay=0.01):
        with self.lock:
            error = self.callback_error
        if error is not None:
            self.evidence.record("callback_failure", **error)
            raise Failure("callback failed: " + str(error))
        try:
            sample = self.incoming.get(timeout=delay)
        except queue.Empty:
            return
        with self.lock:
            self.queued_bytes -= len(sample.payload) + len(sample.attachment) + 512
        event = self.evidence.record("sample", label=sample.label, key=sample.key, encoding=sample.encoding,
                                     arrived_ns=sample.arrived_ns, phase=sample.phase, **raw_fields(sample.payload, sample.attachment))
        expected = b"gz.msgs.Pose_V" if sample.label == "poses" else b"gz.msgs.Clock"
        require(sample.attachment == expected, "wrong publication type attachment")
        if sample.label == "poses":
            message = pose_v_pb2.Pose_V.FromString(sample.payload)
            stamp, rows = pose_rows(message)
            ids, p, q = compose_m8(rows, self.identities)
            self.identities = ids
            self.poses.append((stamp, rows, p, q, event, sample.arrived_ns))
        else:
            message = clock_pb2.Clock.FromString(sample.payload)
            require(all(message.HasField(k) for k in ("sim", "real", "system")), "incomplete Clock")
            stamp = nanoseconds(message.sim)
            nanoseconds(message.real)
            nanoseconds(message.system)
            self.clocks[sample.label].append((stamp, sample.payload, event, sample.arrived_ns))

    def wait(self, predicate, reason, seconds=None):
        end = self.deadline if seconds is None else min(self.deadline, time.monotonic() + seconds)
        while True:
            require(time.monotonic() < end, reason)
            self.pump()
            result = predicate()
            if result:
                return result

    def snapshot(self, *, after=0, exact=None, minimum=0):
        worlds = {(stamp, payload): event for stamp, payload, event, arrived in self.clocks["world"] if arrived >= after}
        pairs = {}
        for stamp, payload, event, arrived in self.clocks["root"]:
            if arrived >= after and (stamp, payload) in worlds:
                pairs[stamp] = (event, worlds[(stamp, payload)])
        for stamp, rows, p, q, event, arrived in reversed(self.poses):
            if arrived >= after and stamp >= minimum and (exact is None or stamp == exact) and stamp in pairs:
                return Snapshot(stamp, self.identities, p, q, rows, event, pairs[stamp], arrived)
        return None

    def observe(self, *, after=0, exact=None, minimum=0):
        return self.wait(lambda: self.snapshot(after=after, exact=exact, minimum=minimum), "paired Clock/Pose_V cut missing", 5)

    def control(self, message=None, *, raw=None, accepted=True):
        require((message is None) != (raw is None), "supply exactly one control representation")
        self.check_deadline()
        payload = message.SerializeToString() if message is not None else raw
        require(len(payload) <= 64 * 1024, "control payload exceeds selected bound")
        marker = time.monotonic_ns()
        request = self.evidence.record("query", phase=self.phase, key=self.keys["control"], sent_ns=marker,
                                       **raw_fields(payload))
        try:
            replies = self.session.get(self.keys["control"], handler=FifoChannel(4), payload=payload,
                                       timeout=min(QUERY_SECONDS, self.deadline - time.monotonic()))
            values = []
            for reply in replies:
                require(len(values) < 4, "too many control replies")
                if reply.err is not None:
                    require(len(reply.err.payload) <= 64 * 1024, "oversized transport error reply")
                    self.evidence.record("reply_error", request=request, encoding=str(reply.err.encoding),
                                         **raw_fields(reply.err.payload.to_bytes()))
                require(reply.ok is not None and reply.err is None, "control returned transport error")
                sample = reply.ok
                require(str(sample.key_expr) == self.keys["control"], "control reply key differs")
                require(len(sample.payload) <= 64 * 1024, "oversized Boolean reply")
                require(sample.attachment is None or len(sample.attachment) <= 64, "oversized reply attachment")
                attachment = None if sample.attachment is None else sample.attachment.to_bytes()
                data = sample.payload.to_bytes()
                self.evidence.record("reply", phase=self.phase, request=request, key=str(sample.key_expr),
                                     encoding=str(sample.encoding), **raw_fields(data, attachment))
                values.append(boolean_pb2.Boolean.FromString(data).data)
            require(len(values) == 1, "control has no unique admission reply")
        except Exception as error:
            detail = "control outcome unknown; mutation must not be retried"
            try:
                self.evidence.record("query_outcome", request=request, outcome="unknown", error=str(error))
            except Exception as recording_error:
                detail += "; evidence failure: " + str(recording_error)
            raise UnknownMutation(detail) from error
        self.evidence.record("query_outcome", request=request, outcome="accepted" if values[0] else "refused")
        require(values[0] == accepted, "unexpected Boolean admission")
        self.check_deadline()
        return marker

    def check_deadline(self):
        require(time.monotonic() < self.deadline, "whole-course deadline expired")

    def put(self, linear, angular, *, cleanup=False):
        require(all(math.isfinite(x) for x in (linear, angular)), "nonfinite outgoing Twist")
        require(abs(linear) <= 0.4 and abs(angular) <= 0.8, "Twist exceeds finite example limits")
        if not cleanup:
            self.check_deadline()
        message = twist_pb2.Twist()
        message.linear.x, message.linear.y, message.linear.z = linear, 0.0, 0.0
        message.angular.x, message.angular.y, message.angular.z = 0.0, 0.0, angular
        data = message.SerializeToString()
        if linear != 0 or angular != 0:
            self.motion_attempted = True
        event = self.evidence.record("put_attempt", phase=self.phase, key=self.keys["twist"], **raw_fields(data, b"gz.msgs.Twist"))
        self.publisher.put(data, attachment=b"gz.msgs.Twist")
        self.evidence.record("put_returned", attempt=event, phase=self.phase)
        return event

    def phase_start(self, name):
        self.phase = name
        self.evidence.record("phase", name=name)

    def motion(self, linear, angular, duration_ns):
        attempt = self.put(linear, angular)
        marker = time.monotonic_ns()
        self.evidence.record("motion_submission", attempt=attempt, after_ns=marker)
        start = None
        next_put = time.monotonic() + 0.05
        while True:
            if time.monotonic() >= next_put:
                self.put(linear, angular)
                next_put = time.monotonic() + 0.05
            self.pump()
            self.check_deadline()
            if start is None:
                start = self.snapshot(after=marker)
                if start is not None:
                    self.evidence.record("motion_interval_start", pose_event=start.pose_event,
                                         clock_events=start.clock_events, simulation_ns=start.stamp,
                                         arrived_ns=start.arrived_ns, submission_attempt=attempt)
                continue
            end = self.snapshot(after=marker, minimum=start.stamp + duration_ns)
            if end is not None:
                return start, end

    def brake(self):
        self.phase_start("brake")
        self.put(0, 0)
        start, end = self.motion(0, 0, 1_000_000_000)
        recent = [row for row in self.poses if row[0] <= end.stamp - 250_000_000 and row[0] >= start.stamp]
        require(recent, "braking comparison interval missing")
        earlier = recent[-1]
        distance = math.dist(end.position, earlier[2])
        angle = abs(wrapped_angle(yaw(end.orientation)-yaw(earlier[3])))
        require(distance < 0.03 and angle < 0.05, "physical braking not observed")
        self.evidence.record("braking", start_pose_event=earlier[4], end_pose_event=end.pose_event,
                             simulation_ns=end.stamp-earlier[0], distance_m=distance, yaw_rad=angle)
        return end

    def paused(self):
        self.phase_start("pause")
        marker = self.control(world_control_pb2.WorldControl(pause=True))
        # Drain in-flight pre-pause publications before selecting the stable cut.
        settle = time.monotonic() + 0.15
        while time.monotonic() < settle:
            self.check_deadline()
            self.pump()
        baseline = self.observe(after=marker)
        started = time.monotonic_ns()
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            self.check_deadline()
            self.pump()
            require(all(stamp == baseline.stamp for label in self.clocks.values()
                        for stamp, _, _, arrived in label if arrived >= started), "clock advanced while paused")
            current = self.snapshot(after=marker)
            require(current is None or current.rows == baseline.rows, "physical pose changed while paused")
        finished = self.observe(after=time.monotonic_ns(), exact=baseline.stamp)
        require(finished.rows == baseline.rows, "physical pose changed at fresh paused end cut")
        elapsed = (finished.arrived_ns-baseline.arrived_ns)/1e9
        require(elapsed >= 2.0, "paused endpoint interval shorter than two seconds")
        self.evidence.record("paused_stable", start_pose_event=baseline.pose_event, end_pose_event=finished.pose_event,
                             start_clock_events=baseline.clock_events, end_clock_events=finished.clock_events,
                             simulation_ns=baseline.stamp, start_monotonic_ns=started,
                             start_arrived_ns=baseline.arrived_ns, end_arrived_ns=finished.arrived_ns,
                             observed_wall_seconds=elapsed)
        return finished

    def step_once(self, baseline):
        self.phase_start("single_step")
        marker = self.control(world_control_pb2.WorldControl(pause=True, multi_step=1))
        expected = baseline.stamp + STEP_NS
        result = self.observe(after=marker, exact=expected)
        end = time.monotonic() + 0.05
        while time.monotonic() < end:
            self.check_deadline()
            self.pump()
            require(not any(stamp > expected for rows in self.clocks.values() for stamp, _, _, arrived in rows
                            if arrived >= marker), "single step overshot expected clock")
        self.evidence.record("step_observed", simulation_ns=result.stamp, pose_event=result.pose_event,
                             clock_events=result.clock_events)
        return result

    def reset(self):
        self.phase_start("reset")
        self.clocks["root"].clear()
        self.clocks["world"].clear()
        self.poses.clear()
        control = world_control_pb2.WorldControl(pause=True)
        control.reset.all = True
        marker = self.control(control)
        return self.observe(after=marker, exact=0)

    def course(self):
        self.prepare()
        initial = self.reset()
        self.phase_start("settle")
        self.control(world_control_pb2.WorldControl(pause=False))
        self.observe(minimum=500_000_000)
        self.phase_start("forward")
        first, forward = self.motion(0.4, 0, 5_000_000_000)
        delta = tuple(b-a for a, b in zip(first.position, forward.position))
        heading = rotate(first.orientation, (1.0, 0.0, 0.0))
        norm = math.hypot(heading[0], heading[1])
        require(norm > 0.9, "M8 initial heading is not horizontal")
        signed = (delta[0]*heading[0] + delta[1]*heading[1]) / norm
        self.evidence.record("forward", start_pose_event=first.pose_event, end_pose_event=forward.pose_event,
                             start_clock_events=first.clock_events, end_clock_events=forward.clock_events,
                             start_simulation_ns=first.stamp, end_simulation_ns=forward.stamp,
                             start_arrived_ns=first.arrived_ns, end_arrived_ns=forward.arrived_ns,
                             observed_wall_seconds=(forward.arrived_ns-first.arrived_ns)/1e9,
                             signed_horizontal_m=signed, delta_m=delta, simulation_ns=forward.stamp-first.stamp)
        require(signed > 0.1 and abs(delta[2]) < 0.05, "physical forward motion not observed")
        self.brake()
        self.phase_start("turn")
        first, turned = self.motion(0, 0.8, 3_000_000_000)
        angle = wrapped_angle(yaw(turned.orientation)-yaw(first.orientation))
        self.evidence.record("turn", start_pose_event=first.pose_event, end_pose_event=turned.pose_event,
                             start_clock_events=first.clock_events, end_clock_events=turned.clock_events,
                             start_simulation_ns=first.stamp, end_simulation_ns=turned.stamp,
                             start_arrived_ns=first.arrived_ns, end_arrived_ns=turned.arrived_ns,
                             observed_wall_seconds=(turned.arrived_ns-first.arrived_ns)/1e9,
                             yaw_rad=angle, simulation_ns=turned.stamp-first.stamp)
        require(0.25 < angle < math.pi, "physical positive turn not observed")
        self.brake()
        baseline = self.paused()
        self.phase_start("control_refusals")
        self.control(world_control_pb2.WorldControl(pause=True, seed=1), accepted=False)
        control = world_control_pb2.WorldControl(pause=True)
        control.run_to_sim_time.sec = -1
        self.control(control, accepted=False)
        self.control(raw=b"\x80", accepted=False)
        for _ in range(3):
            baseline = self.step_once(baseline)
        reset = self.reset()
        require(reset.rows == initial.rows, "reset did not restore exact initial poses/identities")
        self.evidence.record("reset_observed", initial_pose_event=initial.pose_event,
                             reset_pose_event=reset.pose_event, clock_events=reset.clock_events)


def configuration(endpoint):
    config = zenoh.Config()
    for key, value in {"listen/endpoints": [], "connect/endpoints": [endpoint],
                       "scouting/multicast/enabled": False, "scouting/gossip/enabled": False}.items():
        config.insert_json5(key, json.dumps(value))
    return config


def main(argv=None):
    args = arguments(argv)
    evidence = Evidence(args.output)
    session, client = None, None
    errors, cleanup = [], {"failure_zero_attempt": "not_needed", "callback_admission_retired": False,
                          "session_closed": False}
    outcome = "error"
    try:
        evidence.record("configuration", endpoint=args.endpoint, partition=args.partition, timeout=args.timeout,
                        server_owned=False, fixed_fixture="m8_diff_drive.sdf", step_ns=STEP_NS)
        session = zenoh.open(configuration(args.endpoint))
        client = Client(session, args.partition, evidence, args.timeout)
        client.course()
        outcome = "success"
    except (Exception, KeyboardInterrupt) as error:
        errors.append(error_entry(error))
        outcome = "unknown" if isinstance(error, UnknownMutation) else "error"
    finally:
        if client is not None and client.motion_attempted and outcome != "success":
            # A distinct compensating zero is not a replay of an uncertain mutation.
            try:
                client.phase = "failure_zero"
                message = twist_pb2.Twist()
                message.linear.x = message.linear.y = message.linear.z = 0.0
                message.angular.x = message.angular.y = message.angular.z = 0.0
                wire = message.SerializeToString()
                try:
                    evidence.record("failure_zero_attempt", key=client.keys["twist"], **raw_fields(wire, b"gz.msgs.Twist"))
                except Exception as error:
                    errors.append(error_entry(error, "zero evidence: "))
                client.publisher.put(wire, attachment=b"gz.msgs.Twist")
                cleanup["failure_zero_attempt"] = "put_returned_braking_unconfirmed"
            except (Exception, KeyboardInterrupt) as error:
                cleanup["failure_zero_attempt"] = "unknown"
                errors.append(error_entry(error, "zero attempt: "))
        if client is not None:
            try:
                client.retire_callbacks()
            except (Exception, KeyboardInterrupt) as error:
                errors.append(error_entry(error, "callback retirement: "))
            cleanup["callback_admission_retired"] = not client.callbacks_open
        if session is not None:
            try:
                session.close()
                cleanup["session_closed"] = session.is_closed()
                require(cleanup["session_closed"], "session remained open")
            except (Exception, KeyboardInterrupt) as error:
                errors.append(error_entry(error, "session close: "))
        if client is not None:
            try:
                while not client.incoming.empty():
                    client.pump(0)
                client.pump(0)
            except Exception as error:
                errors.append(error_entry(error, "closing samples: "))
        evidence.stream.close()
    result = dict(outcome=outcome if not errors else ("unknown" if outcome == "unknown" else "error"),
                  course_completed=outcome == "success", errors=errors, cleanup=cleanup,
                  event_count=evidence.index, event_bytes=evidence.bytes,
                  process_exit_status="external_owner_must_observe", server_stop_requested=False)
    wire = json.dumps(result, indent=2, allow_nan=False) + "\n"
    require(len(wire.encode()) <= 64 * 1024, "result output bound exhausted")
    with (evidence.path / "result.json").open("x", encoding="utf-8") as output:
        output.write(wire)
    print(json.dumps(result, allow_nan=False))
    return 0 if result["outcome"] == "success" else 1


def error_entry(error, prefix=""):
    message = prefix + str(error)
    return dict(type=type(error).__name__, message=message[:2048], message_truncated=len(message) > 2048)


if __name__ == "__main__":
    raise SystemExit(main())
