# Copyright 2026 A Team
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""
The bench-wheel-torque image's protocol, and its telemetry as frames.

No ROS here. The header values are checked against software-communication by
test/test_bench_constants.py; the board limits are copies of
control-board/src/bin/bench-wheel-torque/main.rs.
"""

from dataclasses import dataclass

import numpy as np

# ParameterName (robot_parameters.h)
BENCH_WHEEL_TORQUE = 32
BENCH_WHEEL_PROFILE = 33
MOTOR_CURRENT_PI = 34
BENCH_COMMUTATION_LOCK = 35
# BenchMode, BenchProfile and BenchTelemetry::state bits (bench.h)
MODE_OFF, MODE_CURRENT = 0, 1
PROFILE_HOLD, PROFILE_STEP_TRAIN = 0, 1
STATE_ARMED = 1 << 0
STATE_DISARMED_ON_ERROR = 1 << 3
# CcmCurrentSenseTelemetry::cs_flags (stspin_current.h)
CS_FLAG_COMMUTATION_LOCK = 1 << 1
COMMUTATION_LOCK_MAX_CURRENT_MA = 2400

# the bench image's own limits
MAX_FREE_SETPOINT_MA = 400
ARMED_TIMEOUT_MAX_MS = 60_000
LOCKED_ARMED_TIMEOUT_MAX_MS = 10_000
# a write of MOTOR_CURRENT_PI needs the bench off this long first
OFF_SETTLE_S = 0.05

WHEEL_NAMES = ('FL', 'BL', 'BR', 'FR')
ALL_WHEELS = 0b1111


def torque_command(wheel_mask: int, mode: int, arm: bool, setpoints=(0, 0, 0, 0)) -> list:
    """BENCH_WHEEL_TORQUE values: wheel mask, mode, arm, a setpoint per wheel."""
    return [wheel_mask, mode, int(arm)] + [float(s) for s in setpoints]


MODE_OFF_COMMAND = torque_command(ALL_WHEELS, MODE_OFF, False)


def profile_command(profile: int, period_ms: int, cycles: int, timeout_ms: int,
                    base_ma: float = 0.0) -> list:
    """BENCH_WHEEL_PROFILE values."""
    return [profile, period_ms, cycles, timeout_ms, base_ma]


@dataclass
class WheelFrame:
    """One extended telemetry frame, the four wheels."""

    timestamp_us: int
    samples: np.ndarray          # (4, 20) mA
    setpoint_ma: np.ndarray      # (4,) each motor's echo of the setpoint it applied
    vcmd_mv: np.ndarray          # (4,)
    speed_rads: np.ndarray       # (4,)
    locked: np.ndarray           # (4,) bool


@dataclass
class BenchFrame:
    """One bench telemetry frame; it shares its timestamp with a WheelFrame."""

    timestamp_us: int
    mode: int
    state: int
    applied: tuple
