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

"""bench.py's copies of software-communication values match the headers."""

import os
import re

from ament_index_python.packages import get_package_prefix
from ateam_calibration import bench


def header(name):
    prefix = get_package_prefix('ateam_software_communication')
    path = os.path.join(prefix, 'include', 'ateam_software_communication', 'packets', name)
    with open(path) as f:
        return f.read()


def value(text, name):
    m = re.search(rf'\b{name}\s*(?:=\s*)?\(?\s*(\d+)U?\s*(?:<<\s*(\d+))?', text)
    assert m, name
    v = int(m.group(1))
    return v << int(m.group(2)) if m.group(2) else v


def test_parameter_names():
    h = header('robot_parameters.h')
    for name in ('BENCH_WHEEL_TORQUE', 'BENCH_WHEEL_PROFILE', 'MOTOR_CURRENT_PI',
                 'BENCH_COMMUTATION_LOCK'):
        assert getattr(bench, name) == value(h, name), name


def test_bench_modes_profiles_and_state():
    h = header('bench.h')
    assert bench.MODE_OFF == value(h, 'BENCH_MODE_OFF')
    assert bench.MODE_CURRENT == value(h, 'BENCH_MODE_CURRENT')
    assert bench.PROFILE_HOLD == value(h, 'BENCH_PROFILE_HOLD')
    assert bench.PROFILE_STEP_TRAIN == value(h, 'BENCH_PROFILE_STEP_TRAIN')
    assert bench.STATE_ARMED == value(h, 'BENCH_STATE_ARMED')
    assert bench.STATE_DISARMED_ON_ERROR == value(h, 'BENCH_STATE_DISARMED_ON_ERROR')


def test_current_sense():
    h = header('stspin_current.h')
    assert bench.CS_FLAG_COMMUTATION_LOCK == value(h, 'CCM_CS_FLAG_COMMUTATION_LOCK')
    assert bench.COMMUTATION_LOCK_MAX_CURRENT_MA == value(h, 'CCM_COMMUTATION_LOCK_MAX_CURRENT_MA')
