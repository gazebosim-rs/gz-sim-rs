#!/bin/sh
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
# Accept the client's parent PID without greeting or consuming protocol input.
[ "$#" -eq 1 ] || exit 64
case "$1" in
    ''|*[!0-9]*) exit 64 ;;
esac
# exec preserves the owned PID; retirement kills/reaps it before this finite cap.
exec /bin/sleep 60
