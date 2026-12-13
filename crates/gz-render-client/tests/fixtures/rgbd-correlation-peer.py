#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
# Correlation/fault fixture only; these authored planes are not renderer proof.
import json
import struct
import sys


def send(value):
    data = json.dumps(value, separators=(",", ":")).encode()
    if len(data) > 2 * 1024 * 1024:
        raise SystemExit(2)
    sys.stdout.buffer.write(struct.pack("<I", len(data)) + data)
    sys.stdout.buffer.flush()


send({"Ready": {"version": 9}})
accepted = None
waiting = None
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
    if kind in ("CalibratedRgbdShapeSnapshot", "CalibratedShapeSnapshot",
                "CalibratedDepthShapeSnapshot"):
        accepted = fields["stamp"], int(fields["origin"][0])
        send({"SnapshotAccepted": {"request_id": fields["request_id"]}})
    elif kind == "Capture":
        stamp, fault = accepted
        waiting = fields["request_id"]
        if fault in (11, 12):
            continue
        frame = {"request_id": waiting, "stamp": dict(stamp),
                 "rgba": [17, 34, 51, 255] * 4096,
                 "metres_le": list(struct.pack("<f", 1.25)) * 4096}
        reply = "RgbdFrame"
        if fault == 1:
            reply = "Frame"
            del frame["metres_le"]
        elif fault == 2:
            reply = "DepthFrame"
            del frame["rgba"]
        elif fault == 3:
            frame["request_id"] += 7
        elif fault == 4:
            frame["stamp"]["nanoseconds"] += 1
        elif fault == 5:
            frame["rgba"].pop()
        elif fault == 6:
            frame["metres_le"] = frame["metres_le"][:-4]
        elif fault == 7:
            frame["metres_le"][:4] = list(struct.pack("<f", float("nan")))
        elif fault == 8:
            frame["metres_le"][:4] = list(struct.pack("<f", -1.0))
        elif fault == 9:
            frame["metres_le"].pop()
        send({reply: frame})
    elif kind == "Cancel":
        if waiting != fields["request_id"]:
            raise SystemExit(2)
        send({"CancelAccepted": {"request_id": waiting}})
        send({"Cancelled": {"request_id": waiting}})
        if accepted[1] == 12:
            send({"RgbdFrame": {"request_id": waiting, "stamp": accepted[0],
                                "rgba": [17, 34, 51, 255] * 4096,
                                "metres_le": list(struct.pack("<f", 1.25)) * 4096}})
        waiting = None
