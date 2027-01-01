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

"""A bench that answers like bench-wheel-torque, with a first order current loop."""

import math

from ateam_calibration import bench
from ateam_controls_analysis import step_analysis as sa
import numpy as np


class FakeBench:

    def __init__(self, robot=1, resistance_ohm=0.8, resistance_rise_per_hold=0.0,
                 speed_rads=0.0, tau_s=0.15e-3, disarm_on_error=False, has_base=True,
                 stop_on_arm=None):
        self.robot = robot
        self.resistance_ohm = resistance_ohm
        self.resistance_rise_per_hold = resistance_rise_per_hold
        self.speed_rads = speed_rads
        self.tau_s = tau_s
        self.disarm_on_error = disarm_on_error
        # False: an image without the profile base, whose steps fall to 0
        self.has_base = has_base
        # an Event to set when the wheel is armed, as STOP would be pressed
        self.stop_on_arm = stop_on_arm
        self.gains = {w: [w, 421, 225, 4095, 0, 16] for w in range(4)}
        self.lock_hall = {w: 0 for w in range(4)}
        self.profile = [bench.PROFILE_HOLD, 100, 0, 1000, 0]
        self.calls = []
        self.async_offs = 0
        self.capture = None
        self.state_queue = []
        self.timestamp_us = 1_000_000

    # BenchClient methods a sweep uses

    def set_param(self, robot, param, values):
        values = [float(v) for v in values]
        self.calls.append((param, values))
        if param == bench.BENCH_WHEEL_PROFILE:
            self.profile = values
        elif param == bench.MOTOR_CURRENT_PI:
            self.gains[int(values[0])] = values
        elif param == bench.BENCH_COMMUTATION_LOCK:
            self.lock_hall[int(values[0])] = int(values[1])
        elif param == bench.BENCH_WHEEL_TORQUE and values[2]:
            self._run_profile(int(values[0]), values[3:7])
        return True, ''

    def get_param(self, robot, param, selectors=()):
        if param == bench.MOTOR_CURRENT_PI:
            return list(self.gains[int(selectors[0])]), ''
        return None, 'unsupported'

    def mode_off(self, robot):
        self.calls.append((bench.BENCH_WHEEL_TORQUE, list(bench.MODE_OFF_COMMAND)))
        return True

    def mode_off_async(self, robot):
        self.async_offs += 1

    def start_capture(self, robot, on_frame):
        self.capture = ([], on_frame)

    def stop_capture(self):
        frames = self.capture[0] if self.capture else []
        self.capture = None
        return frames

    def latest_bench(self, robot):
        state = self.state_queue.pop(0) if self.state_queue else 0
        return bench.BenchFrame(self.timestamp_us, 0, state, (0, 0, 0, 0))

    # the plant

    def _setpoints(self, amplitude):
        profile, period, cycles, timeout, base = self.profile
        base = math.copysign(min(abs(base), abs(amplitude)), amplitude) if self.has_base else 0
        if int(profile) == bench.PROFILE_STEP_TRAIN:
            half = int(period) // 2
            return [amplitude if k % int(period) < half else base
                    for k in range(int(period * cycles))]
        return [amplitude] * int(timeout)

    def _run_profile(self, mask, setpoints):
        w = mask.bit_length() - 1
        if self.stop_on_arm is not None:
            self.stop_on_arm.set()
        sp = self._setpoints(setpoints[w])
        if int(self.profile[0]) == bench.PROFILE_HOLD:
            self.resistance_ohm *= 1 + self.resistance_rise_per_hold
        alpha = 1 - math.exp(-1 / (sa.SAMPLE_RATE_HZ * self.tau_s))
        x, prev_block = 0.0, np.zeros(sa.SAMPLES_PER_FRAME)
        for target in sp + [0]:
            block = np.zeros(sa.SAMPLES_PER_FRAME)
            for i in range(sa.SAMPLES_PER_FRAME):
                x += (target - x) * alpha
                block[i] = x
            self._frame(w, target, prev_block)
            prev_block = block
        self.state_queue = ([bench.STATE_ARMED | bench.STATE_DISARMED_ON_ERROR]
                            if self.disarm_on_error else [bench.STATE_ARMED, 0])

    def _frame(self, w, echo, samples):
        setpoint = np.zeros(4, int)
        setpoint[w] = int(echo)
        all_samples = np.zeros((4, sa.SAMPLES_PER_FRAME))
        all_samples[w] = samples
        vcmd = np.zeros(4)
        vcmd[w] = samples.mean() * self.resistance_ohm
        speed = np.zeros(4)
        speed[w] = self.speed_rads
        locked = np.array([self.lock_hall[i] != 0 for i in range(4)])
        f = bench.WheelFrame(self.timestamp_us, all_samples, setpoint, vcmd, speed, locked)
        self.timestamp_us += sa.FRAME_US
        if self.capture is not None:
            self.capture[0].append(f)
            self.capture[1](f)
