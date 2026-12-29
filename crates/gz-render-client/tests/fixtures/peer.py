# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Replies of the fixture workers in this directory."""
import json
import struct
import sys

VERSION = 10


def send(value):
    """Write a reply, its pixels as raw bytes after the message."""
    planes = []
    for fields in value.values():
        for name in ("rgba", "metres_le"):
            if name in fields:
                planes.append(bytes(fields[name]))
                fields[name] = len(planes[-1])
    raw = json.dumps(value, separators=(",", ":")).encode()
    sys.stdout.buffer.write(struct.pack("<I", len(raw)) + raw + b"".join(planes))
    sys.stdout.buffer.flush()
