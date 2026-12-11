# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Stdlib-only retained-policy regressions, not fabricated runtime proof."""
import base64
import gzip
import hashlib
import importlib.util
import io
import json
import math
from pathlib import Path
import stat
import sys
import tarfile
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
BEFORE_IMPORT = set(sys.modules)
SPEC = importlib.util.spec_from_file_location("r9_retained_data", ROOT / "scripts/python_wire_client_evidence.py")
data = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(data)
IMPORT_ADDITIONS = set(sys.modules) - BEFORE_IMPORT


def file_card(path):
    body = path.read_bytes()
    return {"path": str(path), "bytes": len(body), "mode": stat.S_IMODE(path.stat().st_mode),
            "sha256": hashlib.sha256(body).hexdigest()}


def write_json(path, value):
    path.write_text(json.dumps(value))
    return file_card(path)


class RetainedPolicies(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)

    def test_global_import_requires_no_client_generated_modules_or_transport(self):
        self.assertFalse(any(name == "client" or name.startswith(("zenoh", "google.protobuf", "gz.msgs"))
                             for name in IMPORT_ADDITIONS))

    def test_snapshot_alias_and_root_remapping_survive_dead_original_paths(self):
        original = Path("/removed/staged-export/output")
        inputs = data.Inputs(original, self.root)
        source = self.root / "source-snapshot/client.py"
        source.parent.mkdir()
        source.write_bytes(b"unchanged source snapshot")
        inputs.snapshots = {"/removed/source/client.py": "source-snapshot/client.py",
                            str(original / "prefix/client.py"): "source-snapshot/client.py"}
        expected = file_card(source)
        expected["path"] = "/removed/source/client.py"
        self.assertEqual(inputs.checked(expected), b"unchanged source snapshot")
        self.assertEqual(inputs.path(original / "prefix/client.py"), source)
        with self.assertRaises(ValueError):
            inputs.path(original / "../escape")
        with self.assertRaises(ValueError):
            inputs.path("/outside/unrecorded")
        inputs.snapshots["/outside/alias"] = "../escape"
        with self.assertRaises(ValueError):
            inputs.path("/outside/alias")

    def test_byte_mode_symlink_and_post_read_change_are_not_silently_admitted(self):
        file = self.root / "events.jsonl"
        file.write_bytes(b"original\n")
        expected = file_card(file)
        inputs = data.Inputs(self.root, self.root)
        self.assertEqual(inputs.checked(expected), b"original\n")
        file.write_bytes(b"modified\n")
        with self.assertRaises(ValueError):
            inputs.close()
        new_inputs = data.Inputs(self.root, self.root)
        with self.assertRaises(ValueError):
            new_inputs.checked(expected)
        link = self.root / "link"
        link.symlink_to(file)
        with self.assertRaises(ValueError):
            new_inputs.read(link, 100)
        expected = file_card(file)
        expected["mode"] = False
        with self.assertRaises(ValueError):
            new_inputs.checked(expected)
        with self.assertRaises(ValueError):
            new_inputs.read(file, 1)

    def test_json_timestamp_and_base64_bounds_are_explicit(self):
        for body in (b'{"key":1,"key":2}', b'{"value":NaN}', b'{"value":Infinity}'):
            with self.assertRaises(ValueError):
                data.json_data(body)
        for values in ((False, 0), (-1, 0), (1, 1_000_000_000)):
            with self.assertRaises(ValueError):
                data.nanoseconds(*values)
        self.assertEqual(data.nanoseconds(2, 3), 2_000_000_003)
        event = {"payload_b64": base64.b64encode(b"abc").decode(), "attachment_b64": None}
        self.assertEqual(data.raw_bytes(event, 3), b"abc")
        with self.assertRaises(ValueError):
            data.raw_bytes(event, 2)
        with self.assertRaises(ValueError):
            data.raw_bytes({"payload_b64": "not!base64"}, 10)
        self.assertIsNone(data.attachment(event))

    def test_post_reader_event_mutation_cannot_be_blessed_by_a_new_retention_deck(self):
        original = Path("/removed/output")
        event = self.root / "events.jsonl"
        event.write_bytes(b"reader observed these original bytes\n")
        snapshot = self.root / "qualification-inputs.json"
        snapshot.write_text('{"immutable":"snapshot"}')
        cards = {str(original / p.name): {k: file_card(p)[k] for k in ("sha256", "bytes", "mode")}
                 for p in (event, snapshot)}
        review = {"qualification_inputs_sha256": file_card(snapshot)["sha256"],
                  "original_output_root": str(original), "retained_proof_root": str(original), "input_cards": cards}
        data.reviewed_inputs(data.Inputs(original, self.root), review, file_card(snapshot)["sha256"])
        event.write_bytes(b"different bytes after reader\n")
        write_json(self.root / "retention.json", {"state": "passed", "artifacts_sha256": {"events.jsonl": file_card(event)["sha256"]}})
        with self.assertRaises(ValueError):
            data.reviewed_inputs(data.Inputs(original, self.root), review, file_card(snapshot)["sha256"])
        review["retained_proof_root"] = "/different/output"
        with self.assertRaises(ValueError):
            data.reviewed_inputs(data.Inputs(original, self.root), review, file_card(snapshot)["sha256"])

    def test_repeated_source_and_deck_aliases_share_one_hash_before_fresh_closing_hash(self):
        original = Path("/removed/output")
        source = self.root / "source-snapshot/server"
        source.parent.mkdir()
        source.write_bytes(b"source role and retained deck must bind these exact bytes" * 2048)
        expected = file_card(source)
        expected["path"] = "/removed/source/server"
        alias = dict(expected, path=str(original / "installed-server"))
        inputs = data.Inputs(original, self.root)
        inputs.snapshots = {expected["path"]: "source-snapshot/server",
                            alias["path"]: "source-snapshot/server"}
        wanted = {k: expected[k] for k in ("sha256", "bytes", "mode")}
        self.assertEqual(inputs.checked_card(expected), wanted)
        self.assertEqual(inputs.checked_card(alias), wanted)
        self.assertEqual(inputs.verified_card(source, expected["bytes"]), wanted)
        self.assertEqual(inputs.read_bytes, expected["bytes"])
        inputs.close()
        self.assertEqual(inputs.read_bytes, 2 * expected["bytes"])
        self.assertEqual(inputs.cards, {str(source): wanted})

    def test_reused_cards_keep_expected_hash_mode_size_and_per_role_bounds(self):
        path = self.root / "source"
        path.write_bytes(b"unchanged source")
        expected = file_card(path)
        inputs = data.Inputs(self.root, self.root)
        inputs.checked_card(expected)
        for wrong in (dict(expected, sha256="0"*64), dict(expected, mode=expected["mode"] ^ 0o100),
                      dict(expected, bytes=expected["bytes"] - 1), dict(expected, bytes=False)):
            with self.subTest(wrong=wrong), self.assertRaises(ValueError):
                inputs.checked_card(wrong)
        with self.assertRaises(ValueError):
            inputs.checked_card(expected, expected["bytes"] - 1)
        with self.assertRaises(ValueError):
            inputs.verified_card(path, expected["bytes"] - 1)
        self.assertEqual(inputs.read_bytes, expected["bytes"])
        inputs.close()
        self.assertEqual(inputs.read_bytes, 2 * expected["bytes"])

    def test_card_reuse_refuses_replacement_and_symlink_even_with_identical_bytes(self):
        path = self.root / "source"
        path.write_bytes(b"same bytes cannot hide a different file identity")
        expected = file_card(path)
        inputs = data.Inputs(self.root, self.root)
        inputs.checked_card(expected)
        replacement = self.root / "replacement"
        replacement.write_bytes(path.read_bytes())
        replacement.chmod(expected["mode"])
        replacement.replace(path)
        self.assertEqual(file_card(path), expected)
        with self.assertRaisesRegex(ValueError, "identity changed"):
            inputs.checked_card(expected)
        with self.assertRaisesRegex(ValueError, "identity changed"):
            inputs.close()
        fresh = data.Inputs(self.root, self.root)
        fresh.checked_card(expected)
        target = self.root / "target"
        path.replace(target)
        path.symlink_to(target)
        with self.assertRaisesRegex(ValueError, "regular retained file"):
            fresh.checked_card(expected)
        with self.assertRaises(ValueError):
            fresh.close()

    def test_large_selected_server_bound_requires_exact_source_role_and_retained_alias(self):
        original = Path("/removed/output")
        selected = {"path": "/removed/server", "bytes": 142975488, "mode": 0o775, "sha256": "a"*64}
        snapshot = {"server_selection": {"binary": selected}, "source_inputs": {selected["path"]: selected}}
        inputs = data.Inputs(original, self.root)
        inputs.snapshots = {selected["path"]: "source-snapshot/server"}
        self.assertEqual(data.source_card_limit(snapshot, selected), 256*data.MIB)
        self.assertEqual(data.retained_file_limit(inputs, snapshot, self.root / "source-snapshot/server"), 256*data.MIB)
        general = dict(selected, path=str(original / "unselected"))
        self.assertEqual(data.source_card_limit(snapshot, general), 128*data.MIB)
        with self.assertRaisesRegex(ValueError, "invalid retained file card"):
            inputs.checked(general, data.source_card_limit(snapshot, general))
        self.assertEqual(data.retained_file_limit(inputs, snapshot, self.root / "runtime-environment.tar.gz"), 512*data.MIB)
        snapshot["source_inputs"][selected["path"]] = dict(selected, sha256="b"*64)
        with self.assertRaisesRegex(ValueError, "captured Source role"):
            data.source_card_limit(snapshot, selected)

    def rows(self, model_position=(10, 20, 0), model_rotation=None, link_rotation=(0, 0, 0, 1)):
        q = model_rotation or (0, 0, math.sqrt(0.5), math.sqrt(0.5))
        return ((10, "robot", model_position, q),
                (11, "base_link", (2, 0, 1), link_rotation),
                (12, "chassis", (0, 0, 0), (0, 0, 0, 1)))

    def test_physical_hierarchy_uses_model_and_link_not_visual_or_world_assumptions(self):
        first = data.physical(self.rows())
        self.assertAlmostEqual(first["position"][0], 10)
        self.assertAlmostEqual(first["position"][1], 22)
        self.assertEqual(first["position"][2], 1)
        final = data.physical(self.rows(model_position=(10, 20.5, 0)), first["ids"])
        measured = data.displacement(first, final)
        self.assertAlmostEqual(measured["forward_m"], 0.5)
        self.assertAlmostEqual(measured["turn_rad"], 0)
        altered = list(self.rows())
        altered[-1] = (12, "chassis", (1000, 1000, 1000), (0, 0, 0, 1))
        self.assertEqual(data.physical(altered)["position"], first["position"])
        rotated_link = data.physical(self.rows(link_rotation=(0, 0, math.sqrt(0.5), math.sqrt(0.5))))
        self.assertAlmostEqual(abs(rotated_link["yaw"]), math.pi)

    def test_physical_missing_duplicate_changed_identity_and_invalid_transform_fail(self):
        rows = self.rows()
        for bad in (rows[1:], rows + ((13, "robot", (0, 0, 0), (0, 0, 0, 1)),),
                    ((10, "robot", (0, 0, 0), (0, 0, 0, 2)),) + rows[1:],
                    ((10, "robot", (float("nan"), 0, 0), (0, 0, 0, 1)),) + rows[1:]):
            with self.assertRaises(ValueError):
                data.physical(bad)
        with self.assertRaises(ValueError):
            data.physical(rows, (10, 99))

    def journal(self):
        j = data.Journal.__new__(data.Journal)
        rows = self.rows()
        j.samples = {
            0: {"label": "poses", "stamp": 7, "payload": b"pose", "arrived": 999, "rows": rows},
            1: {"label": "root", "stamp": 7, "payload": b"first clock", "arrived": 999},
            2: {"label": "world", "stamp": 7, "payload": b"first clock", "arrived": 999},
            3: {"label": "poses", "stamp": 7, "payload": b"pose", "arrived": 2_000_001_000, "rows": rows},
            4: {"label": "root", "stamp": 7, "payload": b"fresh clock", "arrived": 2_000_001_000},
            5: {"label": "world", "stamp": 7, "payload": b"fresh clock", "arrived": 2_000_001_000},
        }
        return j

    def test_clock_pairs_require_full_original_identity_and_fresh_arrivals(self):
        j = self.journal()
        self.assertEqual(j.cut(0, [1, 2], 6)["stamp"], 7)
        j.samples[2]["payload"] = b"different clock at same simulation stamp"
        with self.assertRaises(ValueError):
            j.cut(0, [1, 2], 6)
        j.samples[2]["payload"] = j.samples[1]["payload"]
        with self.assertRaises(ValueError):
            j.cut(0, [1, 2], 6, after=1000)
        with self.assertRaises(ValueError):
            j.cut(0, [2, 1], 6)

    def test_pause_needs_fresh_endpoint_window_and_every_intermediate_sample(self):
        j = self.journal()
        event = {"index": 10, "start_pose_event": 0, "end_pose_event": 3,
                 "start_clock_events": [1, 2], "end_clock_events": [4, 5],
                 "start_monotonic_ns": 1000, "simulation_ns": 7,
                 "start_arrived_ns": 999, "end_arrived_ns": 2_000_001_000}
        self.assertEqual(j.stable_pause(event)["stamp"], 7)
        j.samples[6] = {"label": "root", "stamp": 8, "arrived": 1_000_000_000, "payload": b"overshoot"}
        with self.assertRaises(ValueError):
            j.stable_pause(event)
        del j.samples[6]
        j.samples[4]["arrived"] = 1001
        with self.assertRaises(ValueError):
            j.stable_pause(event)

    def test_selected_motion_intervals_bind_raw_clock_pose_arrival_and_wall_endpoints(self):
        for kind, duration in (("forward", 5_000_000_000), ("turn", 3_000_000_000)):
            with self.subTest(kind=kind):
                j = self.journal()
                for i in (3, 4, 5):
                    j.samples[i]["stamp"] = 7+duration
                    j.samples[i]["arrived"] = 999+duration
                event = {"kind": kind, "index": 10, "start_pose_event": 0, "end_pose_event": 3,
                         "start_clock_events": [1, 2], "end_clock_events": [4, 5],
                         "start_simulation_ns": 7, "end_simulation_ns": 7+duration,
                         "start_arrived_ns": 999, "end_arrived_ns": 999+duration,
                         "observed_wall_seconds": duration/1e9}
                start_record = {"pose_event": 0, "clock_events": [1, 2]}
                self.assertEqual(j.motion_endpoints(event, start_record, 999), (j.samples[0], j.samples[3]))
                for field, wrong in (("end_clock_events", [5, 4]), ("start_simulation_ns", 8),
                                     ("end_arrived_ns", 998+duration), ("observed_wall_seconds", duration/1e9+1)):
                    with self.subTest(field=field), self.assertRaises(ValueError):
                        j.motion_endpoints(dict(event, **{field: wrong}), start_record, 999)
                for i in (3, 4, 5):
                    j.samples[i]["stamp"] = 7+2_000_000_000
                    j.samples[i]["arrived"] = 999+2_000_000_000
                old = dict(event, end_simulation_ns=7+2_000_000_000, end_arrived_ns=999+2_000_000_000,
                           observed_wall_seconds=2.0)
                with self.assertRaisesRegex(ValueError, "selected motion simulation interval too short"):
                    j.motion_endpoints(old, start_record, 999)

    def test_actual_exit_requires_integer_zero_and_owned_return_reap_facts(self):
        row = {"actual_exit_code": 0, "invocation_returned": True, "reaped": True,
               "command": ["python", "reader"], "environment": {"PATH": "/usr/bin"},
               "process": {"pid": 42, "pgid": 42, "sid": 42, "starttime": 123, "uid": 1000,
                           "same_identity_present_after_wait": False, "cmdline": ["python", "reader"],
                           "environment": {"PATH": "/usr/bin"}}}
        data.actual_zero(row)
        for wrong in (False, "UNKNOWN", -15, 1):
            row["actual_exit_code"] = wrong
            with self.assertRaises(ValueError):
                data.actual_zero(row)
        row["actual_exit_code"] = 0
        row["process"]["same_identity_present_after_wait"] = True
        with self.assertRaises(ValueError):
            data.actual_zero(row)

    def archive(self, extra=False, changed=False):
        body = b"abc"
        manifest = {"files": {"prefix/data": {"sha256": hashlib.sha256(body).hexdigest(), "bytes": 3, "mode": 0o644}},
                    "directories": {"prefix": 0o700, "prepare-work": 0o700}, "symlinks": {}}
        value = io.BytesIO()
        with tarfile.open(fileobj=value, mode="w") as archive:
            for name in manifest["directories"]:
                entry = tarfile.TarInfo(name)
                entry.type, entry.mode = tarfile.DIRTYPE, 0o700
                archive.addfile(entry)
            entry = tarfile.TarInfo("prefix/data")
            entry.size, entry.mode = 3, 0o644
            archive.addfile(entry, io.BytesIO(b"abd" if changed else body))
            if extra:
                entry = tarfile.TarInfo("prefix/unlisted")
                entry.size = 1
                archive.addfile(entry, io.BytesIO(b"x"))
        return gzip.compress(value.getvalue()), manifest

    def test_archive_fixed_members_and_body_hashes_without_extraction(self):
        raw, manifest = self.archive()
        data.archive_members(data.Inputs(self.root, self.root), raw, manifest)
        for flags in ({"extra": True}, {"changed": True}):
            raw, manifest = self.archive(**flags)
            with self.assertRaises(ValueError):
                data.archive_members(data.Inputs(self.root, self.root), raw, manifest)
        self.assertEqual(list(self.root.iterdir()), [])

    def test_archive_buffered_nonzero_trailer_is_not_hidden_by_tar_read_ahead(self):
        raw, manifest = self.archive()
        body = bytearray(gzip.decompress(raw))
        # Three headers plus the file's padded data occupy four blocks. Put
        # hidden content after the first EOF block, within one read-ahead record.
        body[5*512:5*512+6] = b"hidden"
        with self.assertRaisesRegex(ValueError, "trailing archive content"):
            data.archive_members(data.Inputs(self.root, self.root), gzip.compress(body), manifest)

    def test_archive_extended_header_requests_are_refused_before_body_allocation(self):
        for kind in (tarfile.GNUTYPE_LONGNAME, tarfile.XHDTYPE):
            with self.subTest(kind=kind):
                header = tarfile.TarInfo("extended")
                header.type, header.size = kind, 512*data.MIB
                raw = gzip.compress(header.tobuf(format=tarfile.GNU_FORMAT))
                inputs = data.Inputs(self.root, self.root)
                with self.assertRaisesRegex(ValueError, "archive read request exceeds bound"):
                    data.archive_members(inputs, raw, {"files": {}, "directories": {}, "symlinks": {}})
                self.assertLessEqual(inputs.read_bytes, 10240)
        self.assertEqual(list(self.root.iterdir()), [])


if __name__ == "__main__":
    unittest.main()
