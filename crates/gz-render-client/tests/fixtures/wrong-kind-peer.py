#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
# Fault fixture: valid framing and data, deliberately wrong captured frame kind.
import json
import struct
import sys

def send(value):
    raw = json.dumps(value, separators=(",", ":")).encode()
    if len(raw) > 2 * 1024 * 1024:
        raise SystemExit(2)
    sys.stdout.buffer.write(struct.pack("<I", len(raw)) + raw)
    sys.stdout.buffer.flush()

send({"Ready": {"version": 8}})
stamp = None
depth = False
width = height = 64
while True:
    header = sys.stdin.buffer.read(4)
    if not header:
        break
    if len(header) != 4:
        raise SystemExit(2)
    size, = struct.unpack("<I", header)
    if size > 128 * 1024:
        raise SystemExit(2)
    raw = sys.stdin.buffer.read(size)
    if len(raw) != size:
        raise SystemExit(2)
    request = json.loads(raw)
    if request == "Shutdown":
        break
    kind, fields = next(iter(request.items()))
    if kind in ("Snapshot", "CalibratedSnapshot", "CalibratedDepthSnapshot",
                "CalibratedShapeSnapshot", "CalibratedDepthShapeSnapshot"):
        stamp = fields["stamp"]
        depth = kind in ("CalibratedDepthSnapshot", "CalibratedDepthShapeSnapshot")
        camera = fields.get("camera", {})
        width, height = camera.get("width", 64), camera.get("height", 64)
        if (width, height) not in ((64, 64), (320, 240)):
            raise SystemExit(2)
        send({"SnapshotAccepted": {"request_id": fields["request_id"]}})
    elif kind == "Capture":
        fields = {"request_id": fields["request_id"], "stamp": stamp}
        # Correct request/stamp/length/dimensions isolate the wrong-kind fault.
        sized = (width, height) == (320, 240)
        if sized:
            fields.update(width=width, height=height)
        if depth:
            fields["rgba"] = [0] * (width * height * 4)
            send({"SizedFrame" if sized else "Frame": fields})
        else:
            fields["metres_le"] = list(struct.pack("<f", 1.25) * (width * height))
            send({"SizedDepthFrame" if sized else "DepthFrame": fields})
