# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Dependency-backed controls; doubles here make no real-wire success claim."""
import base64
import hashlib
import json
import math
from pathlib import Path
import queue
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import client
from google.protobuf import descriptor_pb2
from google.protobuf.message import DecodeError
from gz.msgs import clock_pb2, pose_v_pb2, twist_pb2, vector3d_pb2, world_control_pb2


class Bytes:
    def __init__(self, value):
        self.value = value

    def __len__(self):
        return len(self.value)

    def to_bytes(self):
        return self.value


class Publisher:
    matching_status = True

    def __init__(self):
        self.writes = []

    def put(self, payload, **options):
        self.writes.append((payload, options))


class Session:
    def __init__(self):
        self.publisher = Publisher()
        self.replies = []
        self.queries = []
        self.closed = False

    def declare_subscriber(self, key, callback):
        return (key, callback)

    def declare_publisher(self, key, **options):
        return self.publisher

    def declare_querier(self, key, **options):
        return SimpleNamespace(matching_status=True)

    def get(self, key, **options):
        self.queries.append((key, options))
        return iter(self.replies)

    def close(self):
        self.closed = True

    def is_closed(self):
        return self.closed


def clock(stamp, system=10):
    message = clock_pb2.Clock()
    message.sim.sec, message.sim.nsec = divmod(stamp, 1_000_000_000)
    message.real.sec = 1
    message.system.sec = system
    return message.SerializeToString()


def poses(stamp=0):
    message = pose_v_pb2.Pose_V()
    message.header.stamp.sec, message.header.stamp.nsec = divmod(stamp, 1_000_000_000)
    for identity, name, position, orientation in [
        (7, "robot", (1, 2, 0.2), (0, 0, math.sqrt(0.5), math.sqrt(0.5))),
        (8, "base_link", (2, 0, 0), (0, 0, 0, 1)),
        (9, "chassis", (123, 456, 789), (0, 0, 0, 1)),
    ]:
        row = message.pose.add(id=identity, name=name)
        row.position.x, row.position.y, row.position.z = position
        row.orientation.x, row.orientation.y, row.orientation.z, row.orientation.w = orientation
    return message


def sample(key, wire, attachment):
    return SimpleNamespace(kind=client.zenoh.SampleKind.PUT, key_expr=key, payload=Bytes(wire),
                           attachment=None if attachment is None else Bytes(attachment), encoding="zenoh/bytes")


class ClientControls(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.evidence = client.Evidence(self.root / "evidence")
        self.addCleanup(self.evidence.stream.close)
        self.session = Session()
        self.app = client.Client(self.session, "r9_test", self.evidence, 15)
        self.app.publisher = self.session.publisher

    def incoming(self, label, wire, attachment=None):
        if attachment is None:
            attachment = b"gz.msgs.Pose_V" if label == "poses" else b"gz.msgs.Clock"
        self.app.receive(label, sample(self.app.keys[label], wire, attachment))
        self.app.pump(0)

    def events(self):
        return [json.loads(line) for line in (self.evidence.path / "events.jsonl").read_text().splitlines()]

    def reply(self, payload):
        return SimpleNamespace(ok=sample(self.app.keys["control"], payload, None), err=None)

    def test_explicit_loopback_identity_and_finite_deadline_are_required(self):
        valid = ["--endpoint", "tcp/127.0.0.1:17001", "--partition", "r9_test", "--output", "new"]
        self.assertEqual(client.arguments(valid).partition, "r9_test")
        for endpoint in ("tcp/localhost:17001", "tcp/0.0.0.0:17001", "tcp/127.0.0.1:0", "tcp/127.0.0.1:65536"):
            with self.subTest(endpoint=endpoint), self.assertRaises(SystemExit):
                client.arguments(["--endpoint", endpoint, *valid[2:]])
        for partition in ("", "a/b", "a*", "a b", "a" * 129):
            with self.subTest(partition=partition), self.assertRaises(SystemExit):
                client.arguments([*valid[:2], "--partition", partition, *valid[4:]])
        for timeout in ("nan", "inf", "14.9", "120.1"):
            with self.subTest(timeout=timeout), self.assertRaises(SystemExit):
                client.arguments([*valid, "--timeout", timeout])
        with self.assertRaises(SystemExit):
            client.arguments(["--output", "new"])

    def test_upstream_config_has_one_explicit_peer_and_no_listeners_or_scouting(self):
        config = client.configuration("tcp/127.0.0.1:17001")
        for key, expected in {"listen/endpoints": [], "connect/endpoints": ["tcp/127.0.0.1:17001"],
                              "scouting/multicast/enabled": False, "scouting/gossip/enabled": False}.items():
            self.assertEqual(json.loads(config.get_json(key)), expected)

    def test_selected_proto3_zero_and_false_semantics_and_retained_clock(self):
        descriptor = descriptor_pb2.FileDescriptorProto.FromString(twist_pb2.DESCRIPTOR.serialized_pb)
        self.assertEqual(descriptor.syntax, "proto3")
        self.assertFalse(client.boolean_pb2.Boolean.FromString(b"").data)
        self.app.put(0, 0)
        wire, options = self.session.publisher.writes[-1]
        self.assertEqual(wire, b"\x12\x00\x1a\x00")
        self.assertEqual(options, {"attachment": b"gz.msgs.Twist"})
        self.app.put(0.4, -0.8)
        actual = twist_pb2.Twist.FromString(self.session.publisher.writes[-1][0])
        self.assertTrue(actual.HasField("linear") and actual.HasField("angular"))
        self.assertEqual((actual.linear.x, actual.linear.y, actual.linear.z), (0.4, 0, 0))
        self.assertEqual((actual.angular.x, actual.angular.y, actual.angular.z), (0, 0, -0.8))
        fixture = Path(__file__).resolve().parents[3] / "crates/gz-sim-proto/tests/fixtures/clock.bin"
        wire = fixture.read_bytes()
        self.assertEqual(hashlib.sha256(wire).hexdigest(), "efc5a63f029652cf079702da3a67abc8be02b28a598c7c65c5cf9b4aa78c6e5a")
        actual = clock_pb2.Clock.FromString(wire)
        self.assertTrue(all(actual.HasField(name) for name in ("sim", "real", "system")))
        self.assertEqual(clock_pb2.Clock.FromString(actual.SerializeToString()), actual)
        zero = vector3d_pb2.Vector3d.FromString(b"")
        self.assertEqual((zero.x, zero.y, zero.z), (0, 0, 0))
        self.assertEqual(math.copysign(1, zero.x), 1)

    def test_nonfinite_or_out_of_course_commands_never_reach_publisher(self):
        for linear, angular in ((float("nan"), 0), (0, float("inf")), (0.4001, 0), (0, -0.8001)):
            with self.subTest(linear=linear, angular=angular), self.assertRaises(client.Failure):
                self.app.put(linear, angular)
        self.assertEqual(self.session.publisher.writes, [])
        self.assertFalse(self.app.motion_attempted)

    def test_local_hierarchy_composition_ignores_visual_local_transform(self):
        stamp, rows = client.pose_rows(poses())
        ids, position, orientation = client.compose_m8(rows)
        self.assertEqual(stamp, 0)
        self.assertEqual(ids, (7, 8))
        for actual, expected in zip(position, (1, 4, 0.2)):
            self.assertAlmostEqual(actual, expected, places=12)
        self.assertAlmostEqual(client.yaw(orientation), math.pi/2, places=12)
        with self.assertRaisesRegex(client.Failure, "identity changed"):
            client.compose_m8(rows, (70, 8))

    def test_incomplete_ambiguous_nonfinite_nonunit_pose_or_stamp_refused(self):
        for mutate in (
            lambda m: m.ClearField("header"),
            lambda m: setattr(m.header.stamp, "nsec", 1_000_000_000),
            lambda m: setattr(m.pose[0], "id", 0),
            lambda m: setattr(m.pose[1], "id", 7),
            lambda m: m.pose[1].ClearField("position"),
            lambda m: setattr(m.pose[1].position, "z", float("nan")),
            lambda m: setattr(m.pose[1].orientation, "w", 0),
        ):
            message = poses()
            mutate(message)
            with self.subTest(mutate=mutate), self.assertRaises(client.Failure):
                client.pose_rows(message)
        message = poses()
        message.pose[2].name = "base_link"
        with self.assertRaisesRegex(client.Failure, "ambiguous"):
            client.compose_m8(client.pose_rows(message)[1])

    def test_clock_pair_requires_same_full_payload_not_only_simulation_stamp(self):
        self.incoming("root", clock(1_000_000, system=10))
        self.incoming("world", clock(1_000_000, system=11))
        self.incoming("poses", poses(1_000_000).SerializeToString())
        self.assertIsNone(self.app.snapshot())
        self.incoming("world", clock(1_000_000, system=10))
        snapshot = self.app.snapshot(exact=1_000_000)
        self.assertIsNotNone(snapshot)
        self.assertEqual(snapshot.stamp, 1_000_000)
        self.assertIsNone(self.app.snapshot(exact=2_000_000))
        self.assertIsNone(self.app.snapshot(after=time.monotonic_ns()))
        records = self.events()
        self.assertEqual([r["index"] for r in records], list(range(4)))
        self.assertEqual(base64.b64decode(records[0]["payload_b64"]), clock(1_000_000))
        self.assertEqual(base64.b64decode(records[0]["attachment_b64"]), b"gz.msgs.Clock")

    def test_bad_type_or_malformed_clock_keeps_original_sample_then_fails(self):
        for payload, attachment, error in ((clock(0), b"gz.msgs.Twist", client.Failure),
                                           (b"\x80", b"gz.msgs.Clock", DecodeError)):
            with self.subTest(payload=payload), self.assertRaises(error):
                self.incoming("root", payload, attachment)
        self.assertEqual(len(self.events()), 2)
        self.assertEqual(base64.b64decode(self.events()[1]["payload_b64"]), b"\x80")

    def test_callback_count_byte_and_sample_bounds_fail_loudly(self):
        self.app.incoming = queue.Queue(1)
        value = sample(self.app.keys["root"], clock(0), b"gz.msgs.Clock")
        self.app.receive("root", value)
        self.app.receive("root", value)
        self.assertIsNotNone(self.app.callback_error)
        with self.assertRaisesRegex(client.Failure, "callback failed"):
            self.app.pump(0)
        self.assertEqual(self.events()[0]["kind"], "callback_failure")
        self.app.callback_error = None
        self.app.queued_bytes = client.QUEUE_BYTES
        self.app.receive("root", value)
        self.assertIn("byte bound", self.app.callback_error["error"])
        self.app.callback_error = None
        self.app.receive("root", sample(self.app.keys["root"], b"x" * 257, b"gz.msgs.Clock"))
        self.assertEqual(self.app.callback_error["payload_bytes"], 257)

    def test_false_empty_reply_is_refusal_but_missing_duplicate_or_wrong_key_is_unknown(self):
        message = world_control_pb2.WorldControl(pause=True, seed=1)
        self.session.replies = [self.reply(b"")]
        self.app.control(message, accepted=False)
        self.assertEqual(self.events()[-1]["outcome"], "refused")
        for replies in ([], [self.reply(b""), self.reply(b"")],
                        [SimpleNamespace(ok=sample("wrong", b"", None), err=None)],
                        [SimpleNamespace(ok=None, err=SimpleNamespace(payload=Bytes(b"error"), encoding="text/plain"))],
                        [self.reply(b"\x80")]):
            self.session.replies = replies
            before = len(self.session.queries)
            with self.subTest(replies=replies), self.assertRaises(client.UnknownMutation):
                self.app.control(message)
            self.assertEqual(len(self.session.queries), before+1)
            self.assertEqual(self.events()[-1]["outcome"], "unknown")

    def test_expired_operation_and_output_bounds_prevent_new_mutations(self):
        self.app.deadline = time.monotonic()-1
        with self.assertRaises(client.Failure):
            self.app.control(world_control_pb2.WorldControl(pause=True))
        self.assertEqual(self.session.queries, [])
        with patch.object(client, "OUTPUT_LIMIT", 1), self.assertRaises(client.Failure):
            self.evidence.record("would_exceed_bound")
        self.assertEqual(self.evidence.index, 0)

    def test_step_requires_observed_exact_cut_and_rejects_later_overshoot(self):
        baseline = client.Snapshot(0, (7, 8), (0, 0, 0), (0, 0, 0, 1), (), -1, ())

        def acknowledged(message):
            self.assertTrue(message.pause)
            self.assertEqual(message.multi_step, 1)
            marker = time.monotonic_ns()
            for stamp in (client.STEP_NS, 2*client.STEP_NS):
                for label in ("root", "world"):
                    self.app.receive(label, sample(self.app.keys[label], clock(stamp), b"gz.msgs.Clock"))
                self.app.receive("poses", sample(self.app.keys["poses"], poses(stamp).SerializeToString(), b"gz.msgs.Pose_V"))
            return marker

        with patch.object(self.app, "control", side_effect=acknowledged) as control:
            with self.assertRaisesRegex(client.Failure, "overshot"):
                self.app.step_once(baseline)
            self.assertEqual(control.call_count, 1)

    def test_existing_output_and_event_limit_refuse_without_overwrite(self):
        with self.assertRaises(FileExistsError):
            client.Evidence(self.evidence.path)
        with patch.object(client, "EVENT_LIMIT", 1):
            self.evidence.record("retained")
            with self.assertRaisesRegex(client.Failure, "bound exhausted"):
                self.evidence.record("overflow")
        self.assertEqual([row["kind"] for row in self.events()], ["retained"])

    def test_motion_interval_starts_at_fresh_post_put_cut_not_cached_observation(self):
        start = client.Snapshot(100, (7, 8), (0, 0, 0), (0, 0, 0, 1), (), 11, (9, 10), 1)
        end = client.Snapshot(2_000_000_100, (7, 8), (0.8, 0, 0), (0, 0, 0, 1), (), 14, (12, 13), 2)
        calls = []

        def fresh(**options):
            self.assertEqual(len(self.session.publisher.writes), 1)
            self.assertGreater(options["after"], 0)
            calls.append(options)
            return (None, start, end)[len(calls)-1]

        with patch.object(client.time, "monotonic", return_value=0), \
                patch.object(self.app, "observe", side_effect=AssertionError("cached observe must not select motion start")), \
                patch.object(self.app, "snapshot", side_effect=fresh), patch.object(self.app, "pump"):
            actual_start, actual_end = self.app.motion(0.4, 0, 2_000_000_000)
        self.assertEqual((actual_start, actual_end), (start, end))
        self.assertEqual(calls[-1]["minimum"], start.stamp + 2_000_000_000)
        self.assertEqual(self.events()[-1]["kind"], "motion_interval_start")
        self.assertEqual(self.events()[-1]["pose_event"], 11)

    def test_forward_refusal_retains_raw_cut_measurements_with_selected_five_second_pulse(self):
        start = client.Snapshot(500_000_000, (7, 8), (0, 0, 0.2), (0, 0, 0, 1), (), 11, (9, 10), 1_000_000_000)
        end = client.Snapshot(5_500_000_000, (7, 8), (0.05, 0, 0.2), (0, 0, 0, 1), (), 14, (12, 13), 9_000_000_000)
        with patch.object(self.app, "prepare"), patch.object(self.app, "reset", return_value=start), \
                patch.object(self.app, "control"), patch.object(self.app, "observe", return_value=start), \
                patch.object(self.app, "motion", return_value=(start, end)) as motion, \
                patch.object(self.app, "brake") as brake:
            with self.assertRaisesRegex(client.Failure, "physical forward motion not observed"):
                self.app.course()
        motion.assert_called_once_with(0.4, 0, 5_000_000_000)
        brake.assert_not_called()
        event = self.events()[-1]
        self.assertEqual(event["kind"], "forward")
        self.assertEqual((event["start_pose_event"], event["end_pose_event"]), (11, 14))
        self.assertEqual((event["start_clock_events"], event["end_clock_events"]), ([9, 10], [12, 13]))
        self.assertEqual((event["start_simulation_ns"], event["end_simulation_ns"], event["simulation_ns"]),
                         (500_000_000, 5_500_000_000, 5_000_000_000))
        self.assertEqual((event["start_arrived_ns"], event["end_arrived_ns"], event["observed_wall_seconds"]),
                         (1_000_000_000, 9_000_000_000, 8.0))
        self.assertEqual((event["signed_horizontal_m"], event["delta_m"]), (0.05, [0.05, 0, 0.0]))

    def test_turn_refusal_retains_raw_cut_measurements_with_selected_three_second_pulse(self):
        initial = client.Snapshot(0, (7, 8), (0, 0, 0.2), (0, 0, 0, 1), (), 3, (1, 2), 100_000_000)
        forward_start = client.Snapshot(500_000_000, (7, 8), (0, 0, 0.2), (0, 0, 0, 1), (), 6, (4, 5), 1_000_000_000)
        forward_end = client.Snapshot(5_500_000_000, (7, 8), (1, 0, 0.2), (0, 0, 0, 1), (), 9, (7, 8), 9_000_000_000)
        turn_start = client.Snapshot(6_500_000_000, (7, 8), (1, 0, 0.2), (0, 0, 0, 1), (), 12, (10, 11), 11_000_000_000)
        turn_end = client.Snapshot(9_500_000_000, (7, 8), (1, 0, 0.2),
                                   (0, 0, math.sin(0.1), math.cos(0.1)), (), 15, (13, 14), 16_000_000_000)
        with patch.object(self.app, "prepare"), patch.object(self.app, "reset", return_value=initial), \
                patch.object(self.app, "control"), patch.object(self.app, "observe", return_value=forward_start), \
                patch.object(self.app, "motion", side_effect=[(forward_start, forward_end), (turn_start, turn_end)]) as motion, \
                patch.object(self.app, "brake") as brake:
            with self.assertRaisesRegex(client.Failure, "physical positive turn not observed"):
                self.app.course()
        self.assertEqual([call.args for call in motion.call_args_list], [(0.4, 0, 5_000_000_000), (0, 0.8, 3_000_000_000)])
        brake.assert_called_once_with()
        event = self.events()[-1]
        self.assertEqual(event["kind"], "turn")
        self.assertEqual((event["start_pose_event"], event["end_pose_event"]), (12, 15))
        self.assertEqual((event["start_clock_events"], event["end_clock_events"]), ([10, 11], [13, 14]))
        self.assertEqual((event["start_simulation_ns"], event["end_simulation_ns"], event["simulation_ns"]),
                         (6_500_000_000, 9_500_000_000, 3_000_000_000))
        self.assertEqual((event["start_arrived_ns"], event["end_arrived_ns"], event["observed_wall_seconds"]),
                         (11_000_000_000, 16_000_000_000, 5.0))
        self.assertAlmostEqual(event["yaw_rad"], 0.2)
        self.assertEqual([e["kind"] for e in self.events() if e["kind"] in ("forward", "turn")], ["forward", "turn"])

    def test_disconnected_pause_cannot_pass_using_cached_rows(self):
        baseline = client.Snapshot(0, (7, 8), (0, 0, 0), (0, 0, 0, 1), (), 3, (1, 2), 0)
        now = [0.0]

        def advance(*unused):
            now[0] += 0.1

        self.app.deadline = 100
        with patch.object(client.time, "monotonic", side_effect=lambda: now[0]), \
                patch.object(client.time, "monotonic_ns", side_effect=lambda: int(now[0]*1e9)), \
                patch.object(self.app, "control", return_value=0), \
                patch.object(self.app, "pump", side_effect=advance), \
                patch.object(self.app, "snapshot", return_value=baseline), \
                patch.object(self.app, "observe", side_effect=[baseline, client.Failure("fresh cut missing")]) as observe:
            with self.assertRaisesRegex(client.Failure, "fresh cut missing"):
                self.app.paused()
        self.assertEqual(observe.call_count, 2)
        self.assertGreaterEqual(observe.call_args.kwargs["after"], 2_000_000_000)
        self.assertFalse(any(row["kind"] == "paused_stable" for row in self.events()))

    def test_fresh_paused_endpoint_rows_and_actual_interval_are_retained(self):
        baseline = client.Snapshot(0, (7, 8), (0, 0, 0), (0, 0, 0, 1), (), 3, (1, 2), 0)
        finished = client.Snapshot(0, (7, 8), (0, 0, 0), (0, 0, 0, 1), (), 6, (4, 5), 2_500_000_000)
        now = [0.0]

        def advance(*unused):
            now[0] += 0.1

        self.app.deadline = 100
        with patch.object(client.time, "monotonic", side_effect=lambda: now[0]), \
                patch.object(client.time, "monotonic_ns", side_effect=lambda: int(now[0]*1e9)), \
                patch.object(self.app, "control", return_value=0), \
                patch.object(self.app, "pump", side_effect=advance), \
                patch.object(self.app, "snapshot", return_value=baseline), \
                patch.object(self.app, "observe", side_effect=[baseline, finished]):
            self.assertEqual(self.app.paused(), finished)
        event = self.events()[-1]
        self.assertEqual((event["start_pose_event"], event["end_pose_event"]), (3, 6))
        self.assertEqual((event["start_clock_events"], event["end_clock_events"]), ([1, 2], [4, 5]))
        self.assertEqual(event["observed_wall_seconds"], 2.5)

    def test_callback_retirement_waits_for_admitted_conversion_and_excludes_late_calls(self):
        entered, release, attempted, retired = (threading.Event() for _ in range(4))
        errors = []

        class HeldBytes(Bytes):
            def to_bytes(self):
                entered.set()
                if not release.wait(2):
                    raise RuntimeError("held conversion timed out")
                return super().to_bytes()

        value = sample(self.app.keys["root"], clock(0), b"gz.msgs.Clock")
        value.payload = HeldBytes(clock(0))
        receiver = threading.Thread(target=self.app.receive, args=("root", value))

        def retire():
            try:
                attempted.set()
                self.app.retire_callbacks()
            except Exception as error:
                errors.append(error)
            finally:
                retired.set()

        retirement = threading.Thread(target=retire)
        receiver.start()
        try:
            self.assertTrue(entered.wait(1))
            retirement.start()
            self.assertTrue(attempted.wait(1))
            self.assertFalse(retired.wait(0.02), "retirement passed a still-admitted callback")
        finally:
            release.set()
            receiver.join(3)
            if retirement.ident is not None:
                retirement.join(3)
        self.assertFalse(receiver.is_alive())
        self.assertFalse(retirement.is_alive())
        self.assertEqual(errors, [])
        self.assertFalse(self.app.callbacks_open)
        self.app.pump(0)
        self.assertTrue(self.app.incoming.empty())
        before = (self.app.queued_bytes, self.app.callback_error, self.evidence.index)
        self.app.receive("root", sample("wrong key", b"x" * 257, b"bad"))
        self.assertEqual((self.app.queued_bytes, self.app.callback_error, self.evidence.index), before)

    def test_uncertain_course_attempts_zero_once_closes_session_and_never_claims_os_exit(self):
        def failed_course(app):
            app.publisher = app.session.publisher
            app.put(0.4, 0)
            raise client.UnknownMutation("lost mutation reply")

        destination = self.root / "main-result"
        with patch.object(client.zenoh, "open", return_value=self.session), patch.object(client.Client, "course", failed_course):
            self.assertEqual(client.main(["--endpoint", "tcp/127.0.0.1:17001", "--partition", "r9_test",
                                          "--output", str(destination)]), 1)
        self.assertTrue(self.session.closed)
        self.assertEqual(len(self.session.publisher.writes), 2)
        final = twist_pb2.Twist.FromString(self.session.publisher.writes[-1][0])
        self.assertEqual((final.linear.x, final.linear.y, final.linear.z, final.angular.x, final.angular.y, final.angular.z), (0,)*6)
        result = json.loads((destination / "result.json").read_text())
        self.assertEqual(result["outcome"], "unknown")
        self.assertFalse(result["course_completed"])
        self.assertEqual(result["cleanup"]["failure_zero_attempt"], "put_returned_braking_unconfirmed")
        self.assertEqual(result["process_exit_status"], "external_owner_must_observe")
        self.assertFalse(result["server_stop_requested"])

    def test_journal_exhaustion_does_not_prevent_compensating_zero(self):
        def failed_course(app):
            app.publisher = app.session.publisher
            app.put(0.4, 0)
            app.evidence.bytes = client.OUTPUT_LIMIT
            raise client.Failure("output exhausted after motion")

        destination = self.root / "full-journal"
        with patch.object(client.zenoh, "open", return_value=self.session), patch.object(client.Client, "course", failed_course):
            self.assertEqual(client.main(["--endpoint", "tcp/127.0.0.1:17001", "--partition", "r9_test",
                                          "--output", str(destination)]), 1)
        self.assertEqual(len(self.session.publisher.writes), 2)
        self.assertEqual(self.session.publisher.writes[-1][0], b"\x12\x00\x1a\x00")
        result = json.loads((destination / "result.json").read_text())
        self.assertEqual(result["cleanup"]["failure_zero_attempt"], "put_returned_braking_unconfirmed")
        self.assertTrue(any("zero evidence" in row["message"] for row in result["errors"]))

    def test_close_failure_vetoes_clear_even_after_course_returned(self):
        destination = self.root / "close-failure"
        with patch.object(client.zenoh, "open", return_value=self.session), \
                patch.object(client.Client, "course", lambda app: None), \
                patch.object(self.session, "close", side_effect=RuntimeError("close failed")):
            self.assertEqual(client.main(["--endpoint", "tcp/127.0.0.1:17001", "--partition", "r9_test",
                                          "--output", str(destination)]), 1)
        result = json.loads((destination / "result.json").read_text())
        self.assertEqual(result["outcome"], "error")
        self.assertTrue(result["course_completed"])
        self.assertFalse(result["cleanup"]["session_closed"])

    def test_late_callback_failure_vetoes_clear_after_course_returned(self):
        def late_failure(app):
            app.receive("root", sample(app.keys["root"], b"x" * 257, b"gz.msgs.Clock"))

        destination = self.root / "late-callback"
        with patch.object(client.zenoh, "open", return_value=self.session), \
                patch.object(client.Client, "course", late_failure):
            self.assertEqual(client.main(["--endpoint", "tcp/127.0.0.1:17001", "--partition", "r9_test",
                                          "--output", str(destination)]), 1)
        result = json.loads((destination / "result.json").read_text())
        self.assertEqual(result["outcome"], "error")
        self.assertTrue(result["cleanup"]["session_closed"])
        self.assertTrue(any("closing samples" in row["message"] for row in result["errors"]))


if __name__ == "__main__":
    unittest.main()
