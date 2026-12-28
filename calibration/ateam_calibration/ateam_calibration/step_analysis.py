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

"""Current loop step response and noise from bench telemetry.

Each 1 ms frame carries 20 current samples at 20 kHz (each the mean of two
40 kHz samples of the filtered current the loop runs on) and the setpoint the
motor echoed: the one it applied that millisecond, after its own clamps.

Steps are timed from that echo, not from the bench's applied setpoint, which
reaches the motor some milliseconds later. The motor's samples are double
buffered: a frame carries the last completed 20-sample block, so the frame
whose echo first shows the new setpoint still holds samples from before it,
and the step begins inside the next frame's block. Windows therefore start at
the echo's edge frame and time zero is the start of the following block; the
delay includes where in that block the motor applied the setpoint (up to
1 ms, fixed for a boot, as the block and the motor's loop are not in phase).

Steps come from the bench's STEP_TRAIN profile (0 to the setpoint) or, with
a step base, from the node writing the two levels itself; either way every
edge is a frame boundary in the echo and the steps can be averaged sample for
sample. With a base the falling edges are measured too: the loop can only
lower its voltage to 0, so a fall is at best the winding's own L/R decay.
"""

from dataclasses import dataclass, field
import math

import numpy as np

SAMPLES_PER_FRAME = 20
SAMPLE_RATE_HZ = 20_000
FRAME_US = 1000
# the board stamps each frame from its own loop, which wanders by a few us
# (seen up to +-9 us, in bursts); a lost frame shows as a 2000 us step
FRAME_JITTER_US = 250
SETTLE_BAND = 0.05
# the hold's first part is still settling from the step into it
HOLD_SKIP_MS = 50
SPECTRUM_SEGMENT = 2048
SPECTRUM_MAX_BINS = 512
RIPPLE_MIN_HZ = 20.0


@dataclass
class Frame:
    timestamp_us: int
    setpoint_ma: int            # motor's echoed setpoint (see the module doc)
    samples_ma: np.ndarray      # 20 samples
    vcmd_mv: float = 0.0
    speed_rads: float = 0.0


@dataclass
class StepResult:
    steps: int = 0
    delay_ms: float = math.nan
    rise_ms: float = math.nan
    overshoot_pct: float = math.nan
    settle_ms: float = math.nan
    peak_ma: float = math.nan
    bandwidth_hz: float = math.nan
    est_phase_margin_deg: float = math.nan
    rise_ms_sd: float = math.nan
    overshoot_pct_sd: float = math.nan
    # the level the motor ran the steps at: the request unless it clamped it
    target_ma: float = math.nan
    base_ma: float = 0.0
    trace_setpoint_ma: np.ndarray = field(default_factory=lambda: np.zeros(0))
    trace_measured_ma: np.ndarray = field(default_factory=lambda: np.zeros(0))
    # falling steps, setpoint to base (only with a base above 0)
    fall_steps: int = 0
    fall_delay_ms: float = math.nan
    fall_ms: float = math.nan
    fall_overshoot_pct: float = math.nan
    fall_settle_ms: float = math.nan
    trace_fall_setpoint_ma: np.ndarray = field(default_factory=lambda: np.zeros(0))
    trace_fall_measured_ma: np.ndarray = field(default_factory=lambda: np.zeros(0))


@dataclass
class HoldResult:
    mean_ma: float = math.nan
    error_ma: float = math.nan
    noise_sd_ma: float = math.nan
    noise_sd_1ms_ma: float = math.nan
    ripple_hz: float = math.nan
    ripple_ma: float = math.nan
    vcmd_mv: float = math.nan
    resistance_ohm: float = math.nan
    spectrum_freq_hz: np.ndarray = field(default_factory=lambda: np.zeros(0))
    spectrum_amp_ma: np.ndarray = field(default_factory=lambda: np.zeros(0))


def phase_margin_from_overshoot(overshoot_pct: float) -> float:
    """Phase margin of a second-order loop with this step overshoot; NaN without overshoot."""
    if not math.isfinite(overshoot_pct) or overshoot_pct <= 0.1:
        return math.nan
    mp = min(overshoot_pct / 100.0, 0.99)
    ln = math.log(mp)
    zeta = -ln / math.sqrt(math.pi ** 2 + ln ** 2)
    return math.degrees(math.atan(
        2 * zeta / math.sqrt(math.sqrt(1 + 4 * zeta ** 4) - 2 * zeta ** 2)))


def _single_step(x: np.ndarray, target: float, t0: int) -> dict:
    """Metrics of one step; x[t0] is the first sample of the commanding frame."""
    out = dict(delay_ms=math.nan, rise_ms=math.nan, overshoot_pct=math.nan,
               settle_ms=math.nan, peak_ma=math.nan)
    after = x[t0:]
    above10 = np.nonzero(after >= 0.1 * target)[0]
    above90 = np.nonzero(after >= 0.9 * target)[0]
    if len(above10) == 0:
        return out
    i10 = int(above10[0])
    out['delay_ms'] = i10 / SAMPLE_RATE_HZ * 1e3
    if len(above90):
        out['rise_ms'] = (int(above90[0]) - i10) / SAMPLE_RATE_HZ * 1e3
    tail = after[i10:]
    peak = float(np.max(tail))
    out['peak_ma'] = peak
    out['overshoot_pct'] = (peak / target - 1) * 100
    # settle against the steady value the step ends at; its error from the
    # setpoint is reported separately
    final = float(np.mean(tail[-max(4, len(tail) // 4):]))
    outside = np.nonzero(np.abs(tail - final) > SETTLE_BAND * target)[0]
    if len(outside) == 0:
        out['settle_ms'] = 0.0
    elif outside[-1] < len(tail) - max(4, len(tail) // 8):
        out['settle_ms'] = (int(outside[-1]) + 1) / SAMPLE_RATE_HZ * 1e3
    return out


def _next_frame(a: int, b: int) -> bool:
    return abs(b - a - FRAME_US) <= FRAME_JITTER_US


def _contiguous(frames, start: int, count: int) -> bool:
    if start < 0 or start + count > len(frames):
        return False
    ts = [frames[i].timestamp_us for i in range(start, start + count)]
    return all(_next_frame(a, b) for a, b in zip(ts, ts[1:]))


def _step_levels(sp: list, target_ma: float, base_ma: float):
    """Rising edges into a step, and the levels the motor ran them between."""
    want_up = target_ma > base_ma
    rising = [k for k in range(1, len(sp)) if sp[k] != sp[k - 1]
              and (sp[k] > sp[k - 1]) == want_up]
    if base_ma == 0:
        rising = [k for k in rising if sp[k - 1] == 0]
        base = 0
    else:
        # the echo of the base: the value nearest the request that edges start from
        # (an arm's first edge, 0 to the base, is one of the rising edges too)
        starts = sorted({sp[k - 1] for k in rising}, key=lambda v: abs(v - base_ma))
        if not starts:
            return [], math.nan, math.nan
        base = starts[0]
        rising = [k for k in rising if sp[k - 1] == base]
    if not rising:
        return [], math.nan, math.nan
    # the motor echoes what it applied, so a clamped step shows its real level
    level = int(np.median([sp[k] for k in rising]))
    return [k for k in rising if sp[k] == level], level, base


def _plateau(sp: list, k: int, value) -> int:
    n = 0
    while k + n < len(sp) and sp[k + n] == value:
        n += 1
    return n


def _average(frames, sp, edges, value):
    """Mean window over the edges whose plateau at `value` is long enough.

    Frame k (the echo's edge) still holds samples from before the step; the
    plateau's samples are in frames k+1 .. k+length. The last plateau may be
    cut short by the end of the capture, so the window is the typical plateau
    and shorter ones are dropped.
    """
    if not edges:
        return np.zeros((0, 0)), 0
    plateaus = [_plateau(sp, k, value) for k in edges]
    length = int(np.median(plateaus))
    if length < 2:
        return np.zeros((0, 0)), 0
    full = [k for k, n in zip(edges, plateaus)
            if n >= length and _contiguous(frames, k, length + 1)]
    if not full:
        return np.zeros((0, 0)), 0
    windows = np.array([
        np.concatenate([frames[i].samples_ma for i in range(k, k + length + 1)]).astype(float)
        for k in full])
    return windows, length


def _summary(windows: np.ndarray, height: float) -> dict:
    """Metrics of the averaged step and the spread of the single steps."""
    t0 = SAMPLES_PER_FRAME
    singles = [_single_step(w, height, t0) for w in windows]
    m = _single_step(windows.mean(axis=0), height, t0)
    rises = [x['rise_ms'] for x in singles if math.isfinite(x['rise_ms'])]
    overs = [x['overshoot_pct'] for x in singles if math.isfinite(x['overshoot_pct'])]
    m['rise_ms_sd'] = float(np.std(rises)) if len(rises) > 1 else math.nan
    m['overshoot_pct_sd'] = float(np.std(overs)) if len(overs) > 1 else math.nan
    return m


def analyze_steps(frames: list, target_ma: float, base_ma: float = 0.0) -> StepResult:
    """Average every rising edge base -> step over its plateau, and with a base the falls."""
    result = StepResult()
    sp = [f.setpoint_ma for f in frames]
    edges, level, base = _step_levels(sp, target_ma, base_ma)
    if not edges:
        return result
    height = level - base

    windows, length = _average(frames, sp, edges, level)
    if not len(windows):
        return result
    m = _summary(windows - base, height)
    result.steps = len(windows)
    result.target_ma = float(level)
    result.base_ma = float(base)
    result.delay_ms = m['delay_ms']
    result.rise_ms = m['rise_ms']
    result.overshoot_pct = m['overshoot_pct']
    result.settle_ms = m['settle_ms']
    result.peak_ma = m['peak_ma'] + base if math.isfinite(m['peak_ma']) else math.nan
    if math.isfinite(m['rise_ms']) and m['rise_ms'] > 0:
        result.bandwidth_hz = 0.35 / (m['rise_ms'] / 1e3)
    result.est_phase_margin_deg = phase_margin_from_overshoot(m['overshoot_pct'])
    result.rise_ms_sd = m['rise_ms_sd']
    result.overshoot_pct_sd = m['overshoot_pct_sd']
    result.trace_measured_ma = windows.mean(axis=0)
    result.trace_setpoint_ma = np.concatenate([
        np.full(SAMPLES_PER_FRAME, float(base)),
        np.full(length * SAMPLES_PER_FRAME, float(level))])

    if base_ma == 0:
        return result
    falls = [k for k in range(1, len(sp)) if sp[k - 1] == level and sp[k] == base]
    fwin, flen = _average(frames, sp, falls, base)
    if not len(fwin):
        return result
    # mirrored, the fall is a rising step of the same height
    f = _summary(level - fwin, height)
    avg = fwin.mean(axis=0)
    result.fall_steps = len(fwin)
    result.fall_delay_ms = f['delay_ms']
    result.fall_ms = f['rise_ms']
    result.fall_overshoot_pct = f['overshoot_pct']
    result.fall_settle_ms = f['settle_ms']
    result.trace_fall_measured_ma = avg
    result.trace_fall_setpoint_ma = np.concatenate([
        np.full(SAMPLES_PER_FRAME, float(level)),
        np.full(flen * SAMPLES_PER_FRAME, float(base))])
    return result


def amplitude_spectrum(x: np.ndarray, segment: int = SPECTRUM_SEGMENT):
    """Welch-averaged peak-amplitude spectrum (Hann window); frequencies in Hz."""
    x = np.asarray(x, dtype=float)
    n = min(segment, 1 << int(math.floor(math.log2(max(len(x), 2)))))
    if n < 64:
        return np.zeros(0), np.zeros(0)
    window = np.hanning(n)
    step = n // 2
    spectra = []
    for start in range(0, len(x) - n + 1, step):
        seg = x[start:start + n]
        seg = seg - seg.mean()
        spectra.append(np.abs(np.fft.rfft(seg * window)) * 2 / window.sum())
    amp = np.mean(spectra, axis=0)
    freq = np.fft.rfftfreq(n, 1 / SAMPLE_RATE_HZ)
    return freq, amp


def _reduce_bins(freq: np.ndarray, amp: np.ndarray, max_bins: int):
    """Keep at most max_bins, taking each group's peak so narrow lines survive."""
    if len(amp) <= max_bins:
        return freq, amp
    group = math.ceil(len(amp) / max_bins)
    n = len(amp) // group * group
    a = amp[:n].reshape(-1, group)
    idx = np.argmax(a, axis=1) + np.arange(a.shape[0]) * group
    return freq[idx], amp[idx]


def analyze_hold(frames: list, target_ma: float, locked: bool) -> HoldResult:
    """Noise, spectrum and steady error over the longest run of frames at the setpoint."""
    result = HoldResult()
    sp = [f.setpoint_ma for f in frames]
    if target_ma not in sp:
        # the motor clamped the request: hold at what it echoed instead
        held = [v for v in sp if v != 0]
        if held:
            target_ma = max(set(held), key=held.count)
    best, run = [], []
    for f in frames:
        contiguous = run and _next_frame(run[-1].timestamp_us, f.timestamp_us)
        if f.setpoint_ma == target_ma and (contiguous or not run):
            run.append(f)
        else:
            if len(run) > len(best):
                best = run
            run = [f] if f.setpoint_ma == target_ma else []
    if len(run) > len(best):
        best = run
    best = best[HOLD_SKIP_MS:]
    if len(best) < 10:
        return result

    x = np.concatenate([f.samples_ma for f in best]).astype(float)
    means = np.array([f.samples_ma.mean() for f in best])
    result.mean_ma = float(x.mean())
    result.error_ma = result.mean_ma - target_ma
    result.noise_sd_ma = float(x.std())
    result.noise_sd_1ms_ma = float(means.std())
    result.vcmd_mv = float(np.mean([f.vcmd_mv for f in best]))
    if locked and result.mean_ma > 50:
        result.resistance_ohm = result.vcmd_mv / result.mean_ma

    freq, amp = amplitude_spectrum(x)
    if len(amp):
        sel = freq >= RIPPLE_MIN_HZ
        if np.any(sel):
            i = int(np.argmax(np.where(sel, amp, -1)))
            result.ripple_hz = float(freq[i])
            result.ripple_ma = float(amp[i])
        result.spectrum_freq_hz, result.spectrum_amp_ma = _reduce_bins(freq, amp, SPECTRUM_MAX_BINS)
    return result
