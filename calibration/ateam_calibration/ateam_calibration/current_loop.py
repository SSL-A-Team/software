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

"""Wheel motor current loop: physical units <-> the motor's raw fixed point.

The single place the conversion and bounds live on the software side. The
firmware's scripts/current_pi.py holds the same arithmetic for bench scripts;
the board and the motor check the bounds again.

The current loop (motor-controller common/pid.c) runs at 40 kHz on 12 bit
quantities: current counts are 9000/4096 mA, output counts 25200/4096 mV, so
1 count per count is 2.8 V/A.

  kp          S07F10  Kp = kp / 1024 * 2.8                 V/A
  ki          S05F13  Ki = ki / 8192 * 40000 * 2.8         V/(A s)
  ilim        S12F0   integrator clamp, output counts      (4095 = 25.2 V)
  anti_jitter S12F0   current counts                       (455 = 1 A)
  filter_len          moving average length, 40 kHz samples, power of two
"""

from dataclasses import dataclass
import math

CURRENT_LSB_A = 9.0 / 4096
VOLTAGE_LSB_V = 25.2 / 4096
COUNT_RATIO_V_PER_A = VOLTAGE_LSB_V / CURRENT_LSB_A  # 2.8
LOOP_RATE_HZ = 40_000

KP_SCALE = 1 << 10
KI_SCALE = 1 << 13

# CURRENT_PI_* in motor-controller 6step_current.h, PI_* in bench-wheel-torque,
# CCM_CURRENT_FILTER_LEN_MIN/MAX in stspin_current.h
BOUNDS = {
    'kp': (0, 2048),
    'ki': (0, 2048),
    'ilim': (0, 4095),
    'anti_jitter': (0, 455),
    'filter_len': (2, 32),
}
FILTER_LENS = (2, 4, 8, 16, 32)
FILTER_LEN_DEFAULT = 32

# Model: inductance from the firmware comments; loop resistance measured in
# commutation lock (0.87 ohm at 800 mA, 2026-12-20).
DEFAULT_INDUCTANCE_H = 0.33e-3
DEFAULT_RESISTANCE_OHM = 0.88


def loop_delay_s(filter_len: int) -> float:
    """(N - 1) / 2 samples of moving average plus about 1.5 of compute and PWM update."""
    return ((filter_len - 1) / 2 + 1.5) / LOOP_RATE_HZ


@dataclass
class RawGains:
    kp: int
    ki: int
    ilim: int = 4095
    anti_jitter: int = 0
    filter_len: int = FILTER_LEN_DEFAULT

    def bounds_error(self) -> str:
        """Empty if the motor would take these, else why not."""
        for name, (lo, hi) in BOUNDS.items():
            v = getattr(self, name)
            if not lo <= v <= hi:
                return f'{name} {v} outside [{lo}, {hi}]'
        if self.filter_len not in FILTER_LENS:
            return f'filter_len {self.filter_len} is not a power of two'
        return ''

    def as_param_values(self, motor_index: int) -> list:
        """A MOTOR_CURRENT_PI write: [MOTOR, KP, KI, ILIM, ANTIJITTER, FILTER_LEN]."""
        return [float(motor_index), float(self.kp), float(self.ki), float(self.ilim),
                float(self.anti_jitter), float(self.filter_len)]

    @staticmethod
    def from_param_values(values) -> 'RawGains':
        return RawGains(*(int(round(v)) for v in values[1:6]))


@dataclass
class PhysicalGains:
    kp_v_per_a: float
    ki_v_per_as: float
    ilim_v: float = 4095 * VOLTAGE_LSB_V
    anti_jitter_ma: float = 0.0
    filter_len: int = FILTER_LEN_DEFAULT

    @property
    def pi_zero_hz(self) -> float:
        if self.kp_v_per_a <= 0:
            return float('nan')
        return self.ki_v_per_as / self.kp_v_per_a / (2 * math.pi)


def to_raw(p: PhysicalGains) -> RawGains:
    """Nearest raw constants. Not range checked: see RawGains.bounds_error()."""
    return RawGains(
        kp=round(p.kp_v_per_a / COUNT_RATIO_V_PER_A * KP_SCALE),
        ki=round(p.ki_v_per_as / COUNT_RATIO_V_PER_A / LOOP_RATE_HZ * KI_SCALE),
        ilim=round(p.ilim_v / VOLTAGE_LSB_V),
        anti_jitter=round(p.anti_jitter_ma / 1000 / CURRENT_LSB_A),
        filter_len=p.filter_len,
    )


def to_physical(r: RawGains) -> PhysicalGains:
    return PhysicalGains(
        kp_v_per_a=r.kp / KP_SCALE * COUNT_RATIO_V_PER_A,
        ki_v_per_as=r.ki / KI_SCALE * LOOP_RATE_HZ * COUNT_RATIO_V_PER_A,
        ilim_v=r.ilim * VOLTAGE_LSB_V,
        anti_jitter_ma=r.anti_jitter * CURRENT_LSB_A * 1000,
        filter_len=r.filter_len,
    )


@dataclass
class Model:
    inductance_h: float = DEFAULT_INDUCTANCE_H
    resistance_ohm: float = DEFAULT_RESISTANCE_OHM

    @property
    def plant_pole_hz(self) -> float:
        return self.resistance_ohm / self.inductance_h / (2 * math.pi)

    def evaluate(self, r: RawGains) -> dict:
        p = to_physical(r)
        delay = loop_delay_s(r.filter_len)
        wc = p.kp_v_per_a / self.inductance_h
        return dict(
            inductance_mh=self.inductance_h * 1e3,
            resistance_ohm=self.resistance_ohm,
            loop_delay_us=delay * 1e6,
            plant_pole_hz=self.plant_pole_hz,
            crossover_hz=wc / (2 * math.pi),
            phase_margin_deg=90 - math.degrees(wc * delay),
        )

    def kp_for_phase_margin(self, phase_margin_deg: float, filter_len: int) -> float:
        """Kp (V/A) whose crossover leaves this phase margin after the loop delay."""
        wc = math.radians(90 - phase_margin_deg) / loop_delay_s(filter_len)
        return wc * self.inductance_h


def gains_from(kp_v_per_a: float, pi_zero_hz: float, filter_len: int, model: Model,
               ilim_v: float = 0.0, anti_jitter_ma: float = 0.0) -> RawGains:
    """Raw constants for Kp with the PI zero at pi_zero_hz (0: on the model R/L pole)."""
    zero = pi_zero_hz if pi_zero_hz > 0 else model.plant_pole_hz
    return to_raw(PhysicalGains(
        kp_v_per_a=kp_v_per_a,
        ki_v_per_as=kp_v_per_a * 2 * math.pi * zero,
        ilim_v=ilim_v if ilim_v > 0 else 4095 * VOLTAGE_LSB_V,
        anti_jitter_ma=anti_jitter_ma,
        filter_len=filter_len,
    ))


def quantization_pct(requested: float, raw_value: float) -> float:
    if requested == 0:
        return 0.0
    return 100.0 * (raw_value / requested - 1)
