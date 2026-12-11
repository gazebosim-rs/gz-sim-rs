# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Real private-server controls. Root supplies/owns the server and its OS proof.

Missing explicit inputs are errors, never skips. Run separately from unit tests.
"""
import json
import hashlib
import math
import os
from pathlib import Path
import time
import sys
import unittest

import client
from gz.msgs import twist_pb2, world_control_pb2


def oversized(message):
    """A valid canonical message exactly one byte beyond default server admission."""
    limit = 16 * 1024 * 1024
    field = message.header.data.add(key="r9-oversized", value=["x" * limit])
    field.value[0] = "x" * (limit - (message.ByteSize() - limit - 1))
    wire = message.SerializeToString()
    if len(wire) != limit + 1:
        raise AssertionError("generated oversized boundary differs")
    return wire


class PrivateServer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.endpoint = os.environ["R9_ENDPOINT"]
        cls.partition = os.environ["R9_PARTITION"]
        cls.output = Path(os.environ["R9_EVIDENCE_ROOT"])
        if not cls.output.is_absolute() or not cls.output.is_dir():
            raise AssertionError("R9_EVIDENCE_ROOT must be an existing owned absolute directory")
        # Reuse the product's exact endpoint/partition admission before any network work.
        client.arguments(["--endpoint", cls.endpoint, "--partition", cls.partition,
                          "--output", str(cls.output / "validation-only")])

    def connected(self):
        evidence = client.Evidence(self.output / self._testMethodName)
        self.addCleanup(evidence.stream.close)
        session = client.zenoh.open(client.configuration(self.endpoint))

        def close():
            session.close()
            self.assertTrue(session.is_closed())
            evidence.record("session_close_returned", is_closed=True)

        self.addCleanup(close)
        app = client.Client(session, self.partition, evidence, 60)
        app.prepare()
        self.addCleanup(lambda: app.put(0, 0, cleanup=True))
        app.reset()
        app.control(world_control_pb2.WorldControl(pause=False))
        app.brake()
        return app

    def assert_still_braked(self, app, baseline):
        app.control(world_control_pb2.WorldControl(pause=False))
        observed = app.observe(minimum=baseline.stamp + 600_000_000)
        distance = math.dist(baseline.position, observed.position)
        angle = abs(client.wrapped_angle(client.yaw(observed.orientation) - client.yaw(baseline.orientation)))
        self.assertLess(distance, 0.03)
        self.assertLess(angle, 0.05)
        app.evidence.record("invalid_submission_observation", start_pose_event=baseline.pose_event,
                            end_pose_event=observed.pose_event, distance_m=distance, yaw_rad=angle,
                            simulation_ns=observed.stamp-baseline.stamp,
                            ingress_rejection_receipt_observed=False)
        app.put(0, 0)

    def submit(self, app, payload, attachment):
        app.phase_start("negative_submission")
        self.assertTrue(app.publisher.matching_status)
        event = app.evidence.record("negative_put_attempt", key=app.keys["twist"],
                                    **client.raw_fields(payload, attachment))
        options = {} if attachment is None else {"attachment": attachment}
        app.publisher.put(payload, **options)
        app.evidence.record("negative_put_returned", attempt=event,
                            meaning="submission_only_no_private_counter_or_ingress_receipt")

    def assert_fresh_unchanged(self, app, baseline, operation):
        marker = time.monotonic_ns()
        observed = app.observe(after=marker)
        self.assertEqual(observed.stamp, baseline.stamp)
        self.assertEqual(observed.rows, baseline.rows)
        self.assertGreaterEqual(observed.arrived_ns, marker)
        app.evidence.record("negative_fresh_postcondition", operation=operation, after_ns=marker,
                            baseline_pose_event=baseline.pose_event, fresh_pose_event=observed.pose_event,
                            fresh_clock_events=observed.clock_events, fresh_arrived_ns=observed.arrived_ns)

    def retained_card(self, card, limit):
        self.assertIs(type(card["bytes"]), int)
        self.assertGreaterEqual(card["bytes"], 0)
        self.assertLessEqual(card["bytes"], limit)
        path = Path(card["path"])
        self.assertTrue(path.is_absolute())
        with path.open("rb") as stream:
            data = stream.read(limit+1)
        self.assertEqual(len(data), card["bytes"])
        self.assertEqual(hashlib.sha256(data).hexdigest(), card["sha256"])
        return data

    def test_00_retained_actual_standalone_cli_course_consistency(self):
        # Root already ran the real CLI and waited/reaped it. Do not replay it.
        destination_text = os.environ["R9_COURSE_EVIDENCE"]
        destination = Path(destination_text)
        self.assertTrue(destination.is_absolute())
        receipt_path = Path(os.environ["R9_COURSE_RECEIPT"])
        self.assertTrue(receipt_path.is_absolute())
        with receipt_path.open("rb") as stream:
            raw_receipt = stream.read(1024*1024+1)
        self.assertLessEqual(len(raw_receipt), 1024*1024)
        receipt = json.loads(raw_receipt)
        self.assertIs(type(receipt["schema_version"]), int)
        self.assertEqual(receipt["schema_version"], 1)
        self.assertEqual(receipt["role"], "R9_ACTUAL_STANDALONE_CLI_COURSE")
        self.assertIs(type(receipt["actual_exit_code"]), int)
        self.assertEqual(receipt["actual_exit_code"], 0)
        self.assertIs(receipt["reaped"], True)
        self.assertEqual(receipt["evidence_root"], destination_text)
        imported = Path(client.__file__).resolve()
        expected_source = Path(__file__).resolve().parents[1] / "client.py"
        self.assertEqual(Path(receipt["source_client"]["path"]), expected_source)
        self.assertEqual(Path(receipt["installed_client"]["path"]), imported)
        with imported.open("rb") as stream:
            imported_bytes = stream.read(512*1024+1)
        self.assertLessEqual(len(imported_bytes), 512*1024)
        for label in ("source_client", "installed_client"):
            self.assertEqual(self.retained_card(receipt[label], 512*1024), imported_bytes)
        for label, name in (("result", "result.json"), ("events", "events.jsonl")):
            self.assertEqual(receipt[label]["path"], str(destination / name))
        result = json.loads(self.retained_card(receipt["result"], 64*1024))
        events = self.retained_card(receipt["events"], 64*1024*1024)
        self.assertEqual(len(events), result["event_bytes"])
        self.assertEqual(len(events.splitlines()), result["event_count"])
        self.retained_card(receipt["stdout"], 128*1024*1024)
        self.retained_card(receipt["stderr"], 128*1024*1024)
        process = receipt["process"]
        for label in ("pid", "starttime", "uid", "pgid", "sid"):
            self.assertIs(type(process[label]), int)
            self.assertGreaterEqual(process[label], 0 if label == "uid" else 1)
        self.assertEqual(process["pgid"], process["pid"])
        self.assertEqual(process["sid"], process["pid"])
        self.assertIs(process["same_identity_present_after_wait"], False)
        self.assertEqual(Path(process["exe"]).resolve(), Path(sys.executable).resolve())
        command = process["cmdline"]
        self.assertIsInstance(command, list)
        self.assertTrue(command and all(isinstance(arg, str) for arg in command))
        self.assertEqual(Path(command[0]).resolve(), Path(sys.executable).resolve())
        self.assertIn(str(imported), command)
        for option, value in (("--endpoint", self.endpoint), ("--partition", self.partition),
                              ("--output", destination_text)):
            self.assertEqual(command.count(option), 1)
            self.assertEqual(command[command.index(option)+1], value)
        self.assertEqual(result["outcome"], "success")
        self.assertIs(result["course_completed"], True)
        self.assertIs(result["cleanup"]["session_closed"], True)
        self.assertEqual(result["process_exit_status"], "external_owner_must_observe")
        self.assertIs(result["cleanup"]["callback_admission_retired"], True)
        self.assertEqual(result["errors"], [])

    def test_invalid_twist_submissions_preserve_observed_braked_state(self):
        app = self.connected()
        normal = twist_pb2.Twist()
        normal.linear.x = 0.4
        normal.angular.z = 0.0
        bad_finite = twist_pb2.Twist()
        bad_finite.linear.y = 0.4
        bad_finite.angular.z = 0.0
        bad_number = twist_pb2.Twist()
        bad_number.linear.x = float("nan")
        bad_number.angular.z = 0.0
        for label, payload, attachment in (
            ("wrong_type", normal.SerializeToString(), b"gz.msgs.Double"),
            ("missing_type", normal.SerializeToString(), None),
            ("malformed", b"\x80", b"gz.msgs.Twist"),
            ("nonfinite", bad_number.SerializeToString(), b"gz.msgs.Twist"),
            ("nonplanar", bad_finite.SerializeToString(), b"gz.msgs.Twist"),
        ):
            with self.subTest(label=label):
                baseline = app.paused()
                app.evidence.record("negative_case", name=label)
                self.submit(app, payload, attachment)
                self.assert_still_braked(app, baseline)

    def test_oversized_valid_twist_submission_has_no_observed_motion(self):
        app = self.connected()
        baseline = app.paused()
        message = twist_pb2.Twist()
        message.linear.x, message.angular.z = 0.4, 0.0
        payload = oversized(message)
        decoded = twist_pb2.Twist.FromString(payload)
        self.assertEqual(decoded.linear.x, 0.4)
        self.submit(app, payload, b"gz.msgs.Twist")
        self.assert_still_braked(app, baseline)

    def test_oversized_world_control_has_no_application_reply_not_false_boolean(self):
        app = self.connected()
        baseline = app.paused()
        payload = oversized(world_control_pb2.WorldControl(pause=False))
        app.phase_start("oversized_query")
        event = app.evidence.record("query", key=app.keys["control"], **client.raw_fields(payload))
        replies = list(app.session.get(app.keys["control"], handler=client.FifoChannel(4), payload=payload, timeout=1.0))
        self.assertEqual(replies, [])
        app.evidence.record("query_outcome", request=event, outcome="unknown", application_replies=0,
                            meaning="no_boolean_received_source_size_drop_is_not_a_false_receipt")
        # No replay. The oversized pause=false request must not be credited as executed.
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            app.pump()
        self.assert_fresh_unchanged(app, baseline, event)

    def test_wrong_partition_and_wrong_key_are_isolation_unknowns_not_refusals(self):
        app = self.connected()
        baseline = app.paused()
        for label, key in (("wrong_partition", "@/" + self.partition + "_absent@/world/default/control"),
                           ("wrong_key", "@/" + self.partition + "@/world/default/r9_missing_control")):
            with self.subTest(label=label):
                payload = world_control_pb2.WorldControl(pause=False).SerializeToString()
                event = app.evidence.record("query", key=key, phase=label, **client.raw_fields(payload))
                replies = list(app.session.get(key, handler=client.FifoChannel(4), payload=payload, timeout=0.5))
                self.assertEqual(replies, [])
                app.evidence.record("query_outcome", request=event, outcome="unknown", application_replies=0,
                                    meaning="isolation_no_refusal_receipt_and_no_retry")
                self.assert_fresh_unchanged(app, baseline, event)


if __name__ == "__main__":
    unittest.main()
