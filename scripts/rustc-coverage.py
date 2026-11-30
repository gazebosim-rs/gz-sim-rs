#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Cargo invokes this only for owned workspace crates."""
import os
import sys

command = [*sys.argv[1:], "-C", "instrument-coverage"]
if sys.platform == "linux":
    # Map process-local counters so recovery can kill a worker without losing its profile.
    command += ["-C", "llvm-args=-runtime-counter-relocation"]
if "--crate-name" in command and command[command.index("--crate-name") + 1] == "gz_physics_gpu":
    # This cfg exists only in the qualified, instrumented library. Ordinary
    # Cargo builds (including --all-features) retain the hardware-only API.
    command += ["--cfg", "gz_physics_coverage_vulkan"]
os.execvp(command[0], command)
