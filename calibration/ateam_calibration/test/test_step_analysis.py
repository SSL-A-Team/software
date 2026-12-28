import math

import numpy as np

from ateam_calibration import step_analysis as sa


def second_order_step(t_s, zeta, wn):
    wd = wn * math.sqrt(1 - zeta ** 2)
    phi = math.acos(zeta)
    y = 1 - np.exp(-zeta * wn * t_s) / math.sqrt(1 - zeta ** 2) * np.sin(wd * t_s + phi)
    return np.where(t_s >= 0, y, 0.0)


def step_train_frames(target, period_ms, cycles, zeta, wn, delay_s=0.0005):
    frames = []
    ts = 1_000_000
    t_frame = np.arange(sa.SAMPLES_PER_FRAME) / sa.SAMPLE_RATE_HZ
    for c in range(cycles):
        for k in range(period_ms):
            on = k >= period_ms // 2
            t_since = (k - period_ms // 2) / 1000.0 + t_frame - delay_s
            x = target * second_order_step(t_since, zeta, wn) if on else np.zeros(sa.SAMPLES_PER_FRAME)
            frames.append(sa.Frame(ts, target if on else 0, x))
            ts += sa.FRAME_US
    # as the motor reports it: each frame's samples are the previous
    # millisecond's block, so the step shows one frame after its echo (and the
    # capture runs on past the last step until the bench disarms)
    frames.append(sa.Frame(ts, 0, np.zeros(sa.SAMPLES_PER_FRAME)))
    for f, prev in zip(reversed(frames), reversed([None] + frames[:-1])):
        f.samples_ma = prev.samples_ma if prev is not None else np.zeros(sa.SAMPLES_PER_FRAME)
    return frames


def test_phase_margin_from_overshoot():
    # zeta 0.5: 16.3 % overshoot, 51.8 deg phase margin
    assert abs(sa.phase_margin_from_overshoot(16.3) - 51.8) < 0.3
    assert math.isnan(sa.phase_margin_from_overshoot(0.0))


def test_steps_of_a_known_second_order_loop():
    zeta, wn = 0.5, 2 * math.pi * 800
    frames = step_train_frames(800, 20, 10, zeta, wn)
    r = sa.analyze_steps(frames, 800)
    assert r.steps == 10
    assert abs(r.overshoot_pct - 16.3) < 1.0
    assert abs(r.est_phase_margin_deg - 51.8) < 2.0
    # 10-90 % rise of this loop: about 0.33 ms
    assert abs(r.rise_ms - 0.33) < 0.08
    assert abs(r.delay_ms - 0.5 - 0.06) < 0.1
    assert r.rise_ms_sd < 1e-9
    assert len(r.trace_measured_ma) == len(r.trace_setpoint_ma) == 11 * sa.SAMPLES_PER_FRAME


def test_cut_short_last_plateau_is_dropped():
    frames = step_train_frames(500, 20, 5, 0.7, 2 * math.pi * 600)[:-4]
    r = sa.analyze_steps(frames, 500)
    assert r.steps == 4


def test_board_timestamp_jitter_is_tolerated():
    # the board's frame stamps wander by a few us in bursts (+-9 us seen)
    frames = step_train_frames(800, 20, 10, 0.5, 2 * math.pi * 800)
    for i, f in enumerate(frames):
        f.timestamp_us += (3, -3, 9, -9, 0)[i % 5]
    assert sa.analyze_steps(frames, 800).steps == 10


def test_step_with_a_lost_frame_is_dropped():
    frames = step_train_frames(800, 20, 10, 0.5, 2 * math.pi * 800)
    # lose one frame inside the third plateau
    lost = next(k for k in range(len(frames)) if frames[k].setpoint_ma == 800) + 2 * 20 + 3
    del frames[lost]
    r = sa.analyze_steps(frames, 800)
    assert r.steps == 9
    assert len(r.trace_measured_ma) == 11 * sa.SAMPLES_PER_FRAME


def test_step_clamped_by_the_motor_uses_its_echo():
    # asked for 900, the motor's lock clamp ran 800 and echoed 800
    frames = step_train_frames(800, 20, 10, 0.5, 2 * math.pi * 800)
    r = sa.analyze_steps(frames, 900)
    assert r.steps == 10
    assert r.target_ma == 800
    assert abs(r.overshoot_pct - 16.3) < 1.0


def test_hold_noise_and_ripple():
    rng = np.random.default_rng(1)
    frames = []
    for k in range(600):
        t = (k * sa.SAMPLES_PER_FRAME + np.arange(sa.SAMPLES_PER_FRAME)) / sa.SAMPLE_RATE_HZ
        x = 800 + 20 * np.sin(2 * math.pi * 740 * t) + rng.normal(0, 2, sa.SAMPLES_PER_FRAME)
        frames.append(sa.Frame(1000 * k, 800, x, vcmd_mv=700.0))
    r = sa.analyze_hold(frames, 800, locked=True)
    assert abs(r.mean_ma - 800) < 1
    assert abs(r.ripple_hz - 740) < 15
    assert abs(r.ripple_ma - 20) < 3
    assert abs(r.resistance_ohm - 0.875) < 0.01
    assert len(r.spectrum_amp_ma) <= sa.SPECTRUM_MAX_BINS


def test_hold_clamped_by_the_motor_uses_its_echo():
    frames = [sa.Frame(1000 * k, 800, np.full(sa.SAMPLES_PER_FRAME, 801.0)) for k in range(200)]
    r = sa.analyze_hold(frames, 900, locked=False)
    assert abs(r.mean_ma - 801) < 1e-9
    assert abs(r.error_ma - 1) < 1e-9


def based_frames(base, top, half, periods, rise, fall):
    """
    The bench's STEP_TRAIN with a base, as the motor reports it: from 0, each
    period top for `half` frames then base for `half`, then 0 at disarm.

    rise / fall: f(t_s) -> fraction of the step done t_s after it.
    """
    frames, ts = [], 1_000_000
    t_frame = np.arange(sa.SAMPLES_PER_FRAME) / sa.SAMPLE_RATE_HZ
    for _ in range(5):
        frames.append(sa.Frame(ts, 0, np.zeros(sa.SAMPLES_PER_FRAME)))
        ts += sa.FRAME_US
    for p in range(periods):
        for up in (True, False):
            for k in range(half):
                t = k / 1000.0 + t_frame
                if up:
                    lo = 0 if p == 0 else base
                    x = lo + (top - lo) * rise(t)
                else:
                    x = top - (top - base) * fall(t)
                frames.append(sa.Frame(ts, top if up else base, x))
                ts += sa.FRAME_US
    frames.append(sa.Frame(ts, 0, np.full(sa.SAMPLES_PER_FRAME, float(base))))
    # each frame's samples are the previous millisecond's block
    for f, prev in zip(reversed(frames), reversed([None] + frames[:-1])):
        f.samples_ma = prev.samples_ma if prev is not None else np.zeros(sa.SAMPLES_PER_FRAME)
    return frames


def test_steps_from_a_base_measure_rise_and_fall():
    zeta, wn = 0.5, 2 * math.pi * 800

    def step(t):
        return second_order_step(t - 0.0005, zeta, wn)

    frames = based_frames(200, 600, 10, 6, step, step)
    r = sa.analyze_steps(frames, 600, base_ma=200)
    assert r.base_ma == 200 and r.target_ma == 600
    # the first rise is from 0, not the base
    assert r.steps == 5
    assert abs(r.overshoot_pct - 16.3) < 1.0
    assert abs(r.rise_ms - 0.33) < 0.08
    assert abs(r.peak_ma - (200 + 400 * 1.163)) < 5
    assert r.fall_steps == 6
    assert abs(r.fall_overshoot_pct - 16.3) < 1.0
    assert abs(r.fall_ms - 0.33) < 0.08
    assert r.trace_setpoint_ma[0] == 200 and r.trace_fall_setpoint_ma[0] == 600
    assert len(r.trace_fall_measured_ma) == len(r.trace_fall_setpoint_ma)


def test_zero_base_has_no_fall_metrics():
    frames = step_train_frames(800, 20, 10, 0.5, 2 * math.pi * 800)
    r = sa.analyze_steps(frames, 800)
    assert r.fall_steps == 0
