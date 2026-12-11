#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
# Correlation fixture only: known bytes, not a renderer or image-quality oracle.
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
accepted = None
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
    if kind in ("CalibratedShapeSnapshot", "CalibratedDepthShapeSnapshot"):
        camera = fields["camera"]
        width, height = camera["width"], camera["height"]
        if (width, height) not in ((64, 64), (320, 240)):
            raise SystemExit(2)
        accepted = (fields["stamp"], kind == "CalibratedDepthShapeSnapshot", width, height)
        send({"SnapshotAccepted": {"request_id": fields["request_id"]}})
    elif kind == "Capture" and accepted is not None:
        stamp, depth, width, height = accepted
        frame = {"request_id": fields["request_id"], "stamp": stamp}
        sized = (width, height) == (320, 240)
        if sized:
            frame.update(width=width, height=height)
        if depth:
            frame["metres_le"] = list(struct.pack("<f", 1.25) * (width * height))
            send({"SizedDepthFrame" if sized else "DepthFrame": frame})
        else:
            frame["rgba"] = [17, 34, 51, 255] * (width * height)
            send({"SizedFrame" if sized else "Frame": frame})
    else:
        raise SystemExit(2)
