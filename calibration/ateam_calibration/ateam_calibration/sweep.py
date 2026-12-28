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
A current loop tuning sweep on one wheel: planning, the guards, and the run.

No rclpy here: a sweep runs against anything with the BenchClient methods it
uses (set_param, get_param, mode_off, mode_off_async, start_capture, stop_capture,
latest_bench), which the tests fake.

Each point is an averaged step response from the bench's step train (rising,
and with a step base falling too), then noise and its spectrum from a hold.

Safety has one owner per limit.

The bench image owns the hard limits: setpoint ceilings (400 mA free, 2400 mA
in commutation lock), armed time (the profile timeout, at most 60 s, 10 s
locked), disarm on a motor error, on a lost host, and when a profile's cycles
are done.

The sweep owns what the bench cannot see:
  - wheel speed, and a sustained current above the setpoint, on every frame;
    either one, or a lost commutation lock, sends mode OFF at once and stops
    the sweep
  - locked above 800 mA, each point's hold measures the winding resistance;
    a rise of more than 10 % over the sweep's first point (about 25 C)
    stops the sweep
  - mode OFF at the end of every phase, on stop and on any failure; the
    wheel's constants are restored and the lock released at the end

validate() checks a config against the bench limits only to say why it will
not run; the bench still enforces them.
"""

import copy
from dataclasses import dataclass
import math
import threading
import time

from ateam_calibration_msgs.msg import (
    CurrentLoopGains, CurrentLoopModel, StepMetrics, SweepConfig, SweepStatus, TuningPoint)
from ateam_controls_analysis import current_loop as cl
from ateam_controls_analysis import step_analysis as sa

from . import bench

MAX_LOCKED_SETPOINT_MA = float(bench.COMMUTATION_LOCK_MAX_CURRENT_MA)
# above this, locked, the winding resistance guard runs and needs a hold
THERMAL_GUARD_ABOVE_MA = 800.0
THERMAL_MIN_HOLD_MS = 100
# copper: +0.39 %/C, so 10 % is about 25 C
RESISTANCE_RISE_LIMIT = 0.10
COPPER_TEMPCO_PER_C = 0.0039
# arm time a sweep asks for, under the bench's caps
MAX_LOCKED_ARM_MS = 9000
MAX_FREE_ARM_MS = 30000
MAX_POINTS = 400
# a profile shorter than this can arm and disarm between two looks at the
# bench state (the arm call's round trip, then 10 ms polls)
MIN_PROFILE_MS = 50
FLOAT_FIELDS = ('setpoint_ma', 'step_base_ma', 'ilim_v', 'anti_jitter_ma', 'model_inductance_mh',
                'model_resistance_ohm', 'abort_current_ma', 'abort_speed_rads')
FLOAT_LIST_FIELDS = ('phase_margin_deg', 'kp_v_per_a', 'pi_zero_hz')
DEFAULT_LOCKED_SPEED_LIMIT_RADS = 10.0
DEFAULT_FREE_SPEED_LIMIT_RADS = 150.0
ABORT_CURRENT_FRAMES = 3
# the rotor snaps up to ~20 deg mechanical into the locked step on alignment
ALIGN_MA = 300.0
ALIGN_MS = 1000
ALIGN_SPEED_LIMIT_RADS = 40.0
ALIGN_PHASE_MARGIN_DEG = 60.0
ALIGN_FILTER_LEN = 32
# a profile's arm timeout over its own length
PROFILE_TIMEOUT_MARGIN_MS = 300
# how long past a profile's length to wait for the bench to disarm
DISARM_WAIT_MARGIN_S = 2.0


class SweepStopped(Exception):
    pass


class SweepAborted(Exception):
    pass


@dataclass
class Guard:
    """Limits checked on every telemetry frame while a wheel is armed."""

    wheel: int
    speed_limit_rads: float
    current_limit_ma: float
    expect_locked: bool
    over_current_frames: int = 0

    def check(self, f: bench.WheelFrame) -> str:
        """Why the wheel must stop now, or ''."""
        w, name = self.wheel, bench.WHEEL_NAMES[self.wheel]
        if abs(f.speed_rads[w]) > self.speed_limit_rads:
            return (f'{name} speed {f.speed_rads[w]:.1f} rad/s over the '
                    f'{self.speed_limit_rads:.0f} rad/s limit')
        if self.expect_locked and not f.locked[w]:
            return f'{name} lost commutation lock'
        mean = float(f.samples[w].mean())
        over = mean > self.current_limit_ma
        self.over_current_frames = self.over_current_frames + 1 if over else 0
        if self.over_current_frames >= ABORT_CURRENT_FRAMES:
            return (f'{name} current {mean:.0f} mA over the {self.current_limit_ma:.0f} mA '
                    f'limit for {ABORT_CURRENT_FRAMES} ms')
        return ''


# ---------------------------------------------------------------------- planning

def model_from(inductance_mh: float, resistance_ohm: float) -> cl.Model:
    """Return the loop model, with the defaults for any value of 0 or less."""
    return cl.Model(
        inductance_h=inductance_mh / 1e3 if inductance_mh > 0 else cl.DEFAULT_INDUCTANCE_H,
        resistance_ohm=resistance_ohm if resistance_ohm > 0 else cl.DEFAULT_RESISTANCE_OHM)


def config_model(cfg: SweepConfig) -> cl.Model:
    return model_from(cfg.model_inductance_mh, cfg.model_resistance_ohm)


def train_cycles(cfg: SweepConfig) -> int:
    """
    Step train periods to run.

    With a base, the first rise starts from 0 rather than the base and is not
    used, so the train runs one more period.
    """
    return cfg.step_cycles + (1 if cfg.step_base_ma > 0 else 0)


def train_ms(cfg: SweepConfig) -> float:
    """How long the step train keeps the wheel armed."""
    return cfg.step_period_ms * train_cycles(cfg)


def estimate_s(cfg: SweepConfig, runnable: int) -> float:
    per_point = (0.4 + train_ms(cfg) / 1000 + cfg.rest_ms / 1000
                 + (cfg.hold_ms / 1000 + 0.2 if cfg.hold_ms else 0))
    align = (ALIGN_MS / 1000 + 0.5) if cfg.commutation_lock_hall else 0
    return align + 1.0 + runnable * max(cfg.repeats, 1) * per_point


def validate(cfg: SweepConfig) -> str:
    """Why cfg cannot run, or ''."""
    for name in FLOAT_FIELDS:
        if not math.isfinite(getattr(cfg, name)):
            return f'{name} is not a number'
    for name in FLOAT_LIST_FIELDS:
        if not all(math.isfinite(v) for v in getattr(cfg, name)):
            return f'{name} has a value that is not a number'
    locked = cfg.commutation_lock_hall != 0
    if not 0 <= cfg.robot_id < 16:
        return f'robot_id {cfg.robot_id} outside 0..15'
    if cfg.wheel > 3:
        return f'wheel {cfg.wheel} outside 0..3'
    if cfg.commutation_lock_hall > 6:
        return f'commutation_lock_hall {cfg.commutation_lock_hall} outside 0..6'
    ceiling = MAX_LOCKED_SETPOINT_MA if locked else float(bench.MAX_FREE_SETPOINT_MA)
    if not 0 < cfg.setpoint_ma <= ceiling:
        return (f'setpoint {cfg.setpoint_ma:.0f} mA outside (0, {ceiling:.0f}] '
                f'({"locked" if locked else "free"})')
    if not 0 <= cfg.step_base_ma < cfg.setpoint_ma:
        return f'step_base_ma {cfg.step_base_ma:.0f} must be 0 or more and below the setpoint'
    if cfg.step_period_ms < 4 or cfg.step_period_ms % 2 or cfg.step_period_ms > 2000:
        return 'step_period_ms must be even, 4..2000'
    needs_hold = locked and cfg.setpoint_ma > THERMAL_GUARD_ABOVE_MA
    if needs_hold and cfg.hold_ms < THERMAL_MIN_HOLD_MS:
        return (f'locked above {THERMAL_GUARD_ABOVE_MA:.0f} mA, hold_ms must be at least '
                f'{THERMAL_MIN_HOLD_MS}: the hold measures the winding resistance for the '
                'heating guard')
    if not 1 <= cfg.step_cycles <= 1000:
        return 'step_cycles must be 1..1000'
    arm_cap = MAX_LOCKED_ARM_MS if locked else MAX_FREE_ARM_MS
    if train_ms(cfg) > arm_cap:
        return f'step train {train_ms(cfg):.0f} ms over the {arm_cap} ms arm limit'
    if train_ms(cfg) < MIN_PROFILE_MS:
        return f'step train {train_ms(cfg):.0f} ms; at least {MIN_PROFILE_MS} ms'
    if 0 < cfg.hold_ms < MIN_PROFILE_MS:
        return f'hold_ms must be 0 or at least {MIN_PROFILE_MS}'
    if cfg.hold_ms > arm_cap:
        return f'hold {cfg.hold_ms} ms over the {arm_cap} ms arm limit'
    if not cfg.filter_lens:
        return 'no filter_lens'
    for n in cfg.filter_lens:
        if n not in cl.FILTER_LENS:
            return f'filter_len {n} is not one of {cl.FILTER_LENS}'
    if cfg.gain_mode == SweepConfig.GAIN_MODE_PHASE_MARGIN:
        if not cfg.phase_margin_deg:
            return 'no phase_margin_deg'
        if any(not 5 <= pm <= 89 for pm in cfg.phase_margin_deg):
            return 'phase_margin_deg must be 5..89'
    elif cfg.gain_mode == SweepConfig.GAIN_MODE_GRID:
        if not cfg.kp_v_per_a:
            return 'no kp_v_per_a'
        if any(kp <= 0 for kp in cfg.kp_v_per_a):
            return 'kp_v_per_a must be positive'
    else:
        return f'unknown gain_mode {cfg.gain_mode}'
    if any(z < 0 for z in cfg.pi_zero_hz):
        return 'pi_zero_hz must be >= 0'
    if cfg.abort_current_ma < 0 or cfg.abort_speed_rads < 0:
        return 'abort limits must be >= 0'
    return ''


def gains_msg(raw: cl.RawGains) -> CurrentLoopGains:
    p = cl.to_physical(raw)
    return CurrentLoopGains(
        kp=raw.kp, ki=raw.ki, ilim=raw.ilim, anti_jitter=raw.anti_jitter,
        filter_len=raw.filter_len, kp_v_per_a=p.kp_v_per_a, ki_v_per_as=p.ki_v_per_as,
        pi_zero_hz=p.pi_zero_hz if math.isfinite(p.pi_zero_hz) else 0.0, ilim_v=p.ilim_v,
        anti_jitter_ma=p.anti_jitter_ma)


def raw_gains(g: CurrentLoopGains) -> cl.RawGains:
    return cl.RawGains(g.kp, g.ki, g.ilim, g.anti_jitter, g.filter_len)


def plan(cfg: SweepConfig) -> list:
    """Every point of the grid; those outside the firmware bounds come back skipped."""
    model = config_model(cfg)
    zeros = list(cfg.pi_zero_hz) or [0.0]
    points = []
    for n in cfg.filter_lens:
        if cfg.gain_mode == SweepConfig.GAIN_MODE_PHASE_MARGIN:
            kps = [model.kp_for_phase_margin(pm, n) for pm in cfg.phase_margin_deg]
        else:
            kps = list(cfg.kp_v_per_a)
        for kp in kps:
            for zero in zeros:
                raw = cl.gains_from(kp, zero, n, model, cfg.ilim_v, cfg.anti_jitter_ma)
                point = TuningPoint(index=len(points), status=TuningPoint.STATUS_PENDING)
                point.gains = gains_msg(raw)
                point.model = CurrentLoopModel(**model.evaluate(raw))
                err = raw.bounds_error()
                if err:
                    point.status = TuningPoint.STATUS_SKIPPED
                    point.reason = err
                points.append(point)
    return points


# ---------------------------------------------------------------------- run

STEP_FIELDS = ('steps', 'delay_ms', 'rise_ms', 'overshoot_pct', 'settle_ms', 'peak_ma',
               'bandwidth_hz', 'est_phase_margin_deg', 'rise_ms_sd', 'overshoot_pct_sd',
               'fall_steps', 'fall_delay_ms', 'fall_ms', 'fall_overshoot_pct', 'fall_settle_ms')
HOLD_FIELDS = ('mean_ma', 'error_ma', 'noise_sd_ma', 'noise_sd_1ms_ma', 'ripple_hz',
               'ripple_ma', 'vcmd_mv', 'resistance_ohm')


class Sweep:
    """
    One sweep, run on its own thread by run().

    status and result are the messages the node publishes; on_result(result)
    runs after every point and at the end, stamp() gives a message time, and
    log has info and error.
    """

    def __init__(self, bench_client, cfg: SweepConfig, points: list, status: SweepStatus,
                 result, on_result, stamp, log):
        self.bench = bench_client
        self.cfg = cfg
        self.points = points
        self.status = status
        self.result = result
        self.on_result = on_result
        self.stamp = stamp
        self.log = log
        self.locked = cfg.commutation_lock_hall != 0
        self.started = time.monotonic()
        self.stop_requested = threading.Event()
        self.abort_reason = ''
        self.resistance_baseline = None

    def stop(self):
        self.stop_requested.set()

    def _abort(self, reason: str):
        """From the telemetry thread: stop the wheel now, and the sweep at its next check."""
        if not self.abort_reason:
            self.abort_reason = reason
            self.log.error(f'Abort: {reason}')
            self.bench.mode_off_async(self.cfg.robot_id)

    def _phase(self, text: str):
        self.status.phase = text

    def _check(self):
        if self.abort_reason:
            raise SweepAborted(self.abort_reason)
        if self.stop_requested.is_set():
            raise SweepStopped('stopped by request')

    def _sleep(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._check()
            time.sleep(min(0.02, max(0.0, end - time.monotonic())))

    def _set(self, param: int, values, what: str):
        ok, reason = self.bench.set_param(self.cfg.robot_id, param, values)
        if not ok:
            raise RuntimeError(f'{what}: {reason}')

    def _arm_and_capture(self, guard: Guard, profile: list, setpoint_ma: float, deadline_s: float):
        """Set the profile, arm the wheel, and capture until the bench disarms."""
        robot, w = self.cfg.robot_id, self.cfg.wheel
        self._set(bench.BENCH_WHEEL_PROFILE, profile, 'profile')
        setpoints = [0.0] * 4
        setpoints[w] = setpoint_ma

        def on_frame(f):
            reason = guard.check(f)
            if reason:
                self._abort(reason)

        self.bench.start_capture(robot, on_frame)
        try:
            self._set(bench.BENCH_WHEEL_TORQUE,
                      bench.torque_command(1 << w, bench.MODE_CURRENT, True, setpoints), 'arm')
            self._wait_for_disarm(deadline_s)
        finally:
            frames = self.bench.stop_capture()
            self.bench.mode_off(robot)
        self._check()
        # steps are timed from the motor's own echo of its setpoint, which
        # comes in the same frame as its samples (see step_analysis)
        out = [sa.Frame(f.timestamp_us, int(f.setpoint_ma[w]), f.samples[w],
                        float(f.vcmd_mv[w]), float(f.speed_rads[w])) for f in frames]
        max_speed = max((abs(f.speed_rads[w]) for f in frames), default=math.nan)
        return out, max_speed

    def _wait_for_disarm(self, deadline_s: float):
        end = time.monotonic() + deadline_s
        seen_armed = False
        while time.monotonic() < end:
            self._check()
            latest = self.bench.latest_bench(self.cfg.robot_id)
            if latest is not None:
                armed = bool(latest.state & bench.STATE_ARMED)
                seen_armed = seen_armed or armed
                if latest.state & bench.STATE_DISARMED_ON_ERROR:
                    raise SweepAborted(
                        f'the bench disarmed on a {bench.WHEEL_NAMES[self.cfg.wheel]} motor error')
                if seen_armed and not armed:
                    return
            time.sleep(0.01)
        raise RuntimeError('the bench did not finish the profile in time')

    def _guard(self) -> Guard:
        cfg = self.cfg
        speed = cfg.abort_speed_rads or (
            DEFAULT_LOCKED_SPEED_LIMIT_RADS if self.locked else DEFAULT_FREE_SPEED_LIMIT_RADS)
        current = cfg.abort_current_ma or 1.5 * cfg.setpoint_ma
        return Guard(cfg.wheel, speed, current, self.locked)

    def _write_gains(self, raw: cl.RawGains) -> tuple:
        robot = self.cfg.robot_id
        self.bench.mode_off(robot)
        self._sleep(bench.OFF_SETTLE_S)
        return self.bench.set_param(robot, bench.MOTOR_CURRENT_PI,
                                    raw.as_param_values(self.cfg.wheel))

    def _align(self):
        """Lock commutation and let the rotor snap into the step at low current."""
        cfg = self.cfg
        self._phase('aligning rotor')
        self.bench.mode_off(cfg.robot_id)
        self._sleep(bench.OFF_SETTLE_S)
        self._set(bench.BENCH_COMMUTATION_LOCK, [cfg.wheel, cfg.commutation_lock_hall],
                  'commutation lock')
        model = config_model(cfg)
        safe = cl.gains_from(model.kp_for_phase_margin(ALIGN_PHASE_MARGIN_DEG, ALIGN_FILTER_LEN),
                             0.0, ALIGN_FILTER_LEN, model)
        ok, reason = self._write_gains(safe)
        if not ok:
            raise RuntimeError(f'alignment gains: {reason}')
        align_ma = min(ALIGN_MA, cfg.setpoint_ma)
        self._arm_and_capture(
            Guard(cfg.wheel, ALIGN_SPEED_LIMIT_RADS, 2 * align_ma + 200, True),
            bench.profile_command(bench.PROFILE_HOLD, 100, 0, ALIGN_MS), align_ma,
            ALIGN_MS / 1000 + DISARM_WAIT_MARGIN_S)

    def _run_point(self, point: TuningPoint) -> bool:
        """Measure one point; return whether its hold ran."""
        cfg = self.cfg
        self._phase('writing gains')
        ok, reason = self._write_gains(raw_gains(point.gains))
        if not ok:
            point.status = TuningPoint.STATUS_FAILED
            point.reason = f'constants not taken: {reason}'
            return False
        period, cycles = cfg.step_period_ms, train_cycles(cfg)
        self._phase('step train')
        # the board steps between the setpoint (first half period) and the base
        frames, max_speed = self._arm_and_capture(
            self._guard(),
            bench.profile_command(bench.PROFILE_STEP_TRAIN, period, cycles,
                                  period * cycles + PROFILE_TIMEOUT_MARGIN_MS, cfg.step_base_ma),
            cfg.setpoint_ma, period * cycles / 1000 + DISARM_WAIT_MARGIN_S)
        steps = sa.analyze_steps(frames, cfg.setpoint_ma, cfg.step_base_ma)
        hold = sa.HoldResult()
        if cfg.hold_ms:
            self._phase('hold')
            hold_frames, hold_speed = self._arm_and_capture(
                self._guard(), bench.profile_command(bench.PROFILE_HOLD, 100, 0, cfg.hold_ms),
                cfg.setpoint_ma, cfg.hold_ms / 1000 + DISARM_WAIT_MARGIN_S)
            hold = sa.analyze_hold(hold_frames, cfg.setpoint_ma, self.locked)
            max_speed = max(max_speed, hold_speed)

        m = StepMetrics()
        for name in STEP_FIELDS:
            v = getattr(steps, name)
            setattr(m, name, v if name.endswith('steps') else float(v))
        for name in HOLD_FIELDS:
            setattr(m, name, float(getattr(hold, name)))
        m.max_speed_rads = float(max_speed)
        m.resistance_rise_pct = math.nan
        point.metrics = m
        point.trace_dt_us = 1e6 / sa.SAMPLE_RATE_HZ
        point.trace_setpoint_ma = steps.trace_setpoint_ma.astype(float).tolist()
        point.trace_measured_ma = steps.trace_measured_ma.astype(float).tolist()
        point.trace_fall_setpoint_ma = steps.trace_fall_setpoint_ma.astype(float).tolist()
        point.trace_fall_measured_ma = steps.trace_fall_measured_ma.astype(float).tolist()
        point.spectrum_freq_hz = hold.spectrum_freq_hz.astype(float).tolist()
        point.spectrum_amp_ma = hold.spectrum_amp_ma.astype(float).tolist()
        if cfg.step_base_ma > 0 and steps.steps and abs(steps.base_ma - cfg.step_base_ma) > 0.5:
            # e.g. a bench image without the profile base: its steps and
            # falls are to 0, not the base asked for
            point.status = TuningPoint.STATUS_FAILED
            point.reason = (f'the bench stepped from {steps.base_ma:.0f} mA, not the '
                            f'{cfg.step_base_ma:.0f} mA base')
        elif steps.steps == 0:
            point.status = TuningPoint.STATUS_FAILED
            point.reason = (f'no complete steps in the telemetry ({len(frames)} frames '
                            f'captured, about {period * cycles} expected)')
        else:
            point.status = TuningPoint.STATUS_OK
            if abs(steps.target_ma - cfg.setpoint_ma) > 0.5:
                point.reason = f'the motor limited the step to {steps.target_ma:.0f} mA'
        return bool(cfg.hold_ms)

    def _check_heating(self, point: TuningPoint, held: bool):
        """
        Track the winding resistance; above 800 mA locked, stop on a 10 % rise.

        Every point whose hold ran is checked, whatever its status: a failed
        point's steps and hold heated the winding just the same.
        """
        if not self.locked or not held:
            return
        guarded = self.cfg.setpoint_ma > THERMAL_GUARD_ABOVE_MA
        r = point.metrics.resistance_ohm
        if not math.isfinite(r) or r <= 0:
            if guarded:
                # the guard needs every point's resistance; without it, stop
                raise SweepAborted(
                    'no winding resistance from the hold, so heating cannot be watched')
            return
        if self.resistance_baseline is None:
            self.resistance_baseline = r
        rise = r / self.resistance_baseline - 1
        point.metrics.resistance_rise_pct = rise * 100
        if guarded and rise > RESISTANCE_RISE_LIMIT:
            base = self.resistance_baseline
            raise SweepAborted(
                f'winding resistance up {rise * 100:.0f} % ({r:.3f} against {base:.3f} ohm, '
                f'about {rise / COPPER_TEMPCO_PER_C:.0f} C of heating); let the motor cool')

    def _run_points(self):
        done = 0
        for repeat in range(max(self.cfg.repeats, 1)):
            for planned in self.points:
                point = copy.deepcopy(planned)
                point.index = len(self.result.points)
                point.repeat = repeat
                if point.status != TuningPoint.STATUS_PENDING:
                    if repeat == 0:
                        self.result.points.append(point)
                    continue
                self._check()
                self.status.point_index = done
                g = point.gains
                self.log.info(f'point {done + 1}/{self.status.point_count}: kp {g.kp} ki {g.ki} '
                              f'N {g.filter_len} ({g.kp_v_per_a:.2f} V/A, '
                              f'zero {g.pi_zero_hz:.0f} Hz)')
                try:
                    held = self._run_point(point)
                    self._check_heating(point, held)
                except SweepAborted as e:
                    point.status = TuningPoint.STATUS_ABORTED
                    point.reason = str(e)
                    raise
                except Exception as e:  # noqa: B902 -- recorded, then handled by run()
                    # stopped, or a bench call failed: the point did not complete
                    point.status = TuningPoint.STATUS_FAILED
                    point.reason = str(e)
                    raise
                finally:
                    point.stamp = self.stamp()
                    self.result.points.append(point)
                    self.on_result(self.result)
                done += 1
                elapsed = time.monotonic() - self.started
                self.status.remaining_s = elapsed / done * (self.status.point_count - done)
                if self.cfg.rest_ms and done < self.status.point_count:
                    self._phase('rest')
                    self._sleep(self.cfg.rest_ms / 1000)

    def run(self):
        cfg, robot = self.cfg, self.cfg.robot_id
        final_state, message = SweepStatus.STATE_DONE, 'done'
        original = None
        try:
            self._phase('reading constants')
            self.bench.mode_off(robot)
            self._sleep(bench.OFF_SETTLE_S)
            values, reason = self.bench.get_param(robot, bench.MOTOR_CURRENT_PI, [cfg.wheel])
            if values is None:
                raise RuntimeError(f'reading {bench.WHEEL_NAMES[cfg.wheel]} constants: {reason}')
            original = cl.RawGains.from_param_values(values)
            self.result.original_gains = gains_msg(original)
            if self.locked:
                self._align()
            self._run_points()
        except SweepStopped as e:
            final_state, message = SweepStatus.STATE_IDLE, str(e)
        except SweepAborted as e:
            final_state, message = SweepStatus.STATE_ABORTED, f'aborted: {e}'
        except Exception as e:  # noqa: B902 -- any failure must still leave the bench safe
            final_state, message = SweepStatus.STATE_FAILED, f'failed: {e}'
            self.log.error(message)
        finally:
            self._restore(original)
            self.result.complete = True
            try:
                self.on_result(self.result)
            except OSError as e:
                self.log.error(f'could not save the sweep: {e}')
            self.status.state = final_state
            self.status.message = message
            self.status.phase = ''
            self.status.remaining_s = 0.0
            self.log.info(f'sweep {self.result.sweep_id}: {message}; '
                          f'saved {self.result.saved_path}')

    def _restore(self, original):
        cfg, robot = self.cfg, self.cfg.robot_id
        self.status.state = SweepStatus.STATE_STOPPING
        self._phase('restoring')
        self.bench.stop_capture()
        if not self.bench.mode_off(robot):
            self.log.error('could not confirm mode OFF on the bench')
        time.sleep(bench.OFF_SETTLE_S)
        if original is not None and cfg.restore_gains:
            ok, reason = self.bench.set_param(robot, bench.MOTOR_CURRENT_PI,
                                              original.as_param_values(cfg.wheel))
            if not ok:
                self.log.error(f'could not restore {bench.WHEEL_NAMES[cfg.wheel]} constants: '
                               f'{reason}')
        if self.locked:
            ok, reason = self.bench.set_param(robot, bench.BENCH_COMMUTATION_LOCK, [cfg.wheel, 0])
            if not ok:
                self.log.error(f'could not release the commutation lock: {reason}')
