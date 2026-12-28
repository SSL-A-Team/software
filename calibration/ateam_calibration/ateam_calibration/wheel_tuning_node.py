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

"""Wheel current loop tuning sweeps on the bench.

Drives a robot running the bench-wheel-torque image (through the radio
bridge's USB link) over a grid of current loop constants and filter lengths on
one wheel, and measures each: an averaged step response from the bench's step
train (rising, and with a step base falling too), then noise and its spectrum
from a hold. Results publish after every
point and save to disk.

Safety, on top of the board's own limits (400 mA free, 2400 mA in commutation
lock, armed timeouts, disarm on motor error):
  - each arm is bounded by the profile's own cycle count and timeout
  - any motor error, a wheel speed or a sustained current above the limits,
    or a lost commutation lock disarms at once and stops the sweep
  - locked above 800 mA, each point's hold measures the winding resistance;
    a rise of more than 10 % over the sweep's first point (about 25 C)
    stops the sweep
  - the bench goes to mode OFF at the end of every phase, on stop, on any
    failure and on shutdown; the wheel's constants are restored and the lock
    released at the end
"""

from collections import deque
import copy
from dataclasses import dataclass
import datetime
import json
import math
import os
import threading
import time

from ateam_calibration_msgs.msg import (
    CurrentLoopGains, CurrentLoopModel, LiveTrace, StepMetrics, SweepConfig, SweepResult,
    SweepStatus, TuningPoint)
from ateam_calibration_msgs.srv import ListSweeps, LoadSweep, PreviewGains, StartSweep
from ateam_controls_analysis import current_loop as cl
from ateam_controls_analysis import step_analysis as sa
from ateam_msgs.srv import GetFirmwareParameter, SetFirmwareParameter
from ateam_radio_msgs.msg import BenchTelemetry, ExtendedTelemetry, LinkStatus
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py import message_to_ordereddict, set_message_fields
from std_srvs.srv import Trigger

# ParameterName (robot_parameters.h)
BENCH_WHEEL_TORQUE = 32
BENCH_WHEEL_PROFILE = 33
MOTOR_CURRENT_PI = 34
BENCH_COMMUTATION_LOCK = 35
# BenchMode, BenchProfile, BENCH_STATE_*
MODE_OFF, MODE_CURRENT = 0, 1
PROFILE_HOLD, PROFILE_STEP_TRAIN = 0, 1
STATE_ARMED = 1 << 0
STATE_DISARMED_ON_ERROR = 1 << 3
CS_FLAG_COMMUTATION_LOCK = 1 << 1

WHEEL_NAMES = ('FL', 'BL', 'BR', 'FR')
MOTOR_FIELDS = ('front_left_motor', 'back_left_motor', 'back_right_motor', 'front_right_motor')
MOTOR_ERROR_FIELDS = (
    'master_error', 'hall_power_error', 'hall_disconnected_error', 'bldc_transition_error',
    'bldc_commutation_watchdog_error', 'enc_disconnected_error', 'overcurrent_error',
    'undervoltage_error', 'overvoltage_error', 'control_loop_time_error')

# limits; the board enforces the same setpoint ceilings
MAX_FREE_SETPOINT_MA = 400.0
# the DF45's continuous rating (CCM_COMMUTATION_LOCK_MAX_CURRENT_MA)
MAX_LOCKED_SETPOINT_MA = 2400.0
# above this, locked, the winding resistance guard runs and needs a hold
THERMAL_GUARD_ABOVE_MA = 800.0
THERMAL_MIN_HOLD_MS = 100
# copper: +0.39 %/C, so 10 % is about 25 C
RESISTANCE_RISE_LIMIT = 0.10
COPPER_TEMPCO_PER_C = 0.0039
MAX_LOCKED_ARM_MS = 9000          # the board caps a locked arm at 10 s
MAX_FREE_ARM_MS = 30000
MAX_POINTS = 400
DEFAULT_LOCKED_SPEED_LIMIT_RADS = 10.0
DEFAULT_FREE_SPEED_LIMIT_RADS = 150.0
ABORT_CURRENT_FRAMES = 3
# the rotor snaps up to ~20 deg mechanical into the locked step on alignment
ALIGN_MA = 300.0
ALIGN_MS = 1000
ALIGN_SPEED_LIMIT_RADS = 40.0
ALIGN_PHASE_MARGIN_DEG = 60.0
# after mode OFF, before a parameter write (the bench needs 20 ms)
OFF_SETTLE_S = 0.05
TELEMETRY_STALE_S = 0.5
LIVE_FRAMES = 200
TELEMETRY_DEPTH = 200
SERVICE_TIMEOUT_S = 1.5


class SweepStopped(Exception):
    pass


class SweepAborted(Exception):
    pass


@dataclass
class WheelFrame:
    """One extended telemetry frame, the four wheels."""

    timestamp_us: int
    samples: np.ndarray          # (4, 20) mA
    setpoint_ma: np.ndarray      # (4,) each motor's echo of the setpoint it applied
    vcmd_mv: np.ndarray          # (4,)
    speed_rads: np.ndarray       # (4,)
    error: np.ndarray            # (4,) bool
    locked: np.ndarray           # (4,) bool


@dataclass
class BenchFrame:
    timestamp_us: int
    mode: int
    state: int
    applied: tuple


@dataclass
class Guard:
    """Limits checked on every telemetry frame while a wheel is armed."""

    wheel: int
    speed_limit_rads: float
    current_limit_ma: float
    expect_locked: bool
    over_current_frames: int = 0


def _now_msg(node):
    return node.get_clock().now().to_msg()


class WheelTuningNode(Node):

    def __init__(self):
        super().__init__('wheel_tuning')
        self.record_dir = os.path.expanduser(self.declare_parameter(
            'record_dir', '~/ateam_calibration/wheel_tuning').value)
        self.live_robot_param = self.declare_parameter('robot_id', -1).value
        self.live_wheel = self.declare_parameter('live_wheel', 0).value
        ext_prefix = self.declare_parameter('extended_topic', '/robot_feedback/extended/robot').value
        bench_prefix = self.declare_parameter('bench_topic', '/robot_feedback/bench/robot').value
        link_prefix = self.declare_parameter('link_status_topic', '/robot_link_status/robot').value
        os.makedirs(self.record_dir, exist_ok=True)

        self.lock = threading.Lock()
        self.frames = {i: deque(maxlen=LIVE_FRAMES) for i in range(16)}
        self.bench = {i: deque(maxlen=LIVE_FRAMES) for i in range(16)}
        self.last_frame_time = {}
        self.link_robot = -1
        self.capture = None            # (robot, list of WheelFrame)
        self.guard = None
        self.guard_robot = -1
        self.abort_reason = ''
        self.stop_requested = threading.Event()
        self.worker = None
        self.status = SweepStatus(state=SweepStatus.STATE_IDLE, robot_id=-1)
        self.status_started = 0.0
        self.result = None
        self.resistance_baseline = None

        # Telemetry arrives at 2000 messages/s (extended + bench, 1 kHz each).
        # The multithreaded executor's per-callback overhead tops out near
        # 1500/s and silently dropped half the bench messages, which left holes
        # in every capture; a single threaded executor on its own node and
        # thread keeps up with all of it.
        # (no global arguments: a launch file's name= is a process wide
        # __node remap and would give both nodes the same name; the topics
        # come from parameters anyway)
        self.telemetry_node = rclpy.create_node(
            f'{self.get_name()}_telemetry', use_global_arguments=False)
        self.telemetry_executor = SingleThreadedExecutor()
        self.telemetry_executor.add_node(self.telemetry_node)
        service_group = ReentrantCallbackGroup()
        self.client_group = ReentrantCallbackGroup()
        timer_group = MutuallyExclusiveCallbackGroup()

        tn = self.telemetry_node
        for i in range(16):
            tn.create_subscription(
                ExtendedTelemetry, f'{ext_prefix}{i}',
                lambda m, i=i: self._on_extended(i, m), TELEMETRY_DEPTH)
            tn.create_subscription(
                BenchTelemetry, f'{bench_prefix}{i}',
                lambda m, i=i: self._on_bench(i, m), TELEMETRY_DEPTH)
            tn.create_subscription(LinkStatus, f'{link_prefix}{i}', self._on_link_status, 10)
        self.telemetry_thread = threading.Thread(
            target=self._spin_telemetry, name='telemetry', daemon=True)
        self.telemetry_thread.start()

        self.set_client = self.create_client(
            SetFirmwareParameter, '/set_firmware_param', callback_group=self.client_group)
        self.get_client = self.create_client(
            GetFirmwareParameter, '/get_firmware_param', callback_group=self.client_group)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(SweepStatus, '~/status', 10)
        self.sweep_pub = self.create_publisher(SweepResult, '~/sweep', latched)
        self.live_pub = self.create_publisher(LiveTrace, '~/live', 10)

        self.create_service(StartSweep, '~/start_sweep', self._srv_start, callback_group=service_group)
        self.create_service(Trigger, '~/stop', self._srv_stop, callback_group=service_group)
        self.create_service(PreviewGains, '~/preview_gains', self._srv_preview,
                            callback_group=service_group)
        self.create_service(ListSweeps, '~/list_sweeps', self._srv_list, callback_group=service_group)
        self.create_service(LoadSweep, '~/load_sweep', self._srv_load, callback_group=service_group)

        self.create_timer(0.1, self._publish_status, callback_group=timer_group)
        self.create_timer(0.1, self._publish_live, callback_group=timer_group)
        self.get_logger().info(f'Wheel tuning ready; records in {self.record_dir}')

    # ------------------------------------------------------------------ telemetry

    def _spin_telemetry(self):
        try:
            self.telemetry_executor.spin()
        except ExternalShutdownException:
            pass

    def _on_link_status(self, msg: LinkStatus):
        if msg.port_open and msg.robot_id >= 0:
            self.link_robot = msg.robot_id

    def _on_extended(self, robot: int, msg: ExtendedTelemetry):
        motors = [getattr(msg, f) for f in MOTOR_FIELDS]
        samples = np.zeros((4, sa.SAMPLES_PER_FRAME))
        for w, m in enumerate(motors):
            s = np.asarray(m.current_telemetry.current_samples_ma, dtype=float)
            samples[w, :len(s)] = s[:sa.SAMPLES_PER_FRAME]
        locked = np.zeros(4, dtype=bool)
        for w, cs in enumerate(msg.wheel_current_sense[:4]):
            locked[w] = bool(cs.cs_flags & CS_FLAG_COMMUTATION_LOCK)
        frame = WheelFrame(
            timestamp_us=(msg.timestamp_us_hi << 32) | msg.timestamp_us_lo,
            samples=samples,
            setpoint_ma=np.array([m.current_telemetry.current_setpoint_ma for m in motors], int),
            vcmd_mv=np.array([m.current_telemetry.motor_voltage_cmd_mv for m in motors], float),
            speed_rads=np.array([m.velocity_telemetry.wheel_vel_rads for m in motors], float),
            error=np.array([any(getattr(m, f) for f in MOTOR_ERROR_FIELDS) for m in motors]),
            locked=locked,
        )
        with self.lock:
            self.frames[robot].append(frame)
            self.last_frame_time[robot] = time.monotonic()
            if self.capture is not None and self.capture[0] == robot:
                self.capture[1].append(frame)
            guard = self.guard if self.guard_robot == robot else None
        if guard is not None:
            self._check_guard(guard, frame)

    def _on_bench(self, robot: int, msg: BenchTelemetry):
        frame = BenchFrame((msg.timestamp_us_hi << 32) | msg.timestamp_us_lo, msg.mode, msg.state,
                           tuple(msg.applied_setpoint))
        with self.lock:
            self.bench[robot].append(frame)

    def _check_guard(self, g: Guard, f: WheelFrame):
        w = g.wheel
        reason = ''
        if f.error[w]:
            reason = f'{WHEEL_NAMES[w]} reported a motor error'
        elif abs(f.speed_rads[w]) > g.speed_limit_rads:
            reason = (f'{WHEEL_NAMES[w]} speed {f.speed_rads[w]:.1f} rad/s over the '
                      f'{g.speed_limit_rads:.0f} rad/s limit')
        elif g.expect_locked and not f.locked[w]:
            reason = f'{WHEEL_NAMES[w]} lost commutation lock'
        else:
            mean = float(f.samples[w].mean())
            g.over_current_frames = g.over_current_frames + 1 if mean > g.current_limit_ma else 0
            if g.over_current_frames >= ABORT_CURRENT_FRAMES:
                reason = (f'{WHEEL_NAMES[w]} current {mean:.0f} mA over the '
                          f'{g.current_limit_ma:.0f} mA limit for {ABORT_CURRENT_FRAMES} ms')
        if reason and not self.abort_reason:
            self.abort_reason = reason
            self.get_logger().error(f'Abort: {reason}')
            self._mode_off_async(self.guard_robot)

    def _telemetry_ok(self, robot: int) -> bool:
        t = self.last_frame_time.get(robot)
        return t is not None and time.monotonic() - t < TELEMETRY_STALE_S

    # ------------------------------------------------------------------ parameters

    def _call(self, client, request, timeout=SERVICE_TIMEOUT_S):
        if not client.wait_for_service(timeout_sec=1.0):
            return None
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            future.cancel()
            return None
        return future.result()

    def _set(self, robot: int, param: int, values) -> tuple:
        r = self._call(self.set_client, SetFirmwareParameter.Request(
            robot_id=robot, parameter_id=param, data=[float(v) for v in values]))
        if r is None:
            return False, 'no reply from /set_firmware_param'
        return r.success, r.reason

    def _get(self, robot: int, param: int, selectors=()) -> tuple:
        r = self._call(self.get_client, GetFirmwareParameter.Request(
            robot_id=robot, parameter_id=param, data=[float(v) for v in selectors]))
        if r is None:
            return None, 'no reply from /get_firmware_param'
        return (list(r.data) if r.success else None), r.reason

    def _mode_off_async(self, robot: int):
        if robot < 0:
            return
        self.set_client.call_async(SetFirmwareParameter.Request(
            robot_id=robot, parameter_id=BENCH_WHEEL_TORQUE, data=[15.0, 0, 0, 0, 0, 0, 0]))

    def _mode_off(self, robot: int) -> bool:
        for _ in range(3):
            ok, _ = self._set(robot, BENCH_WHEEL_TORQUE, [15, MODE_OFF, 0, 0, 0, 0, 0])
            if ok:
                return True
        return False

    # ------------------------------------------------------------------ planning

    def _model(self, cfg: SweepConfig) -> cl.Model:
        return cl.Model(
            inductance_h=cfg.model_inductance_mh / 1e3 if cfg.model_inductance_mh > 0
            else cl.DEFAULT_INDUCTANCE_H,
            resistance_ohm=cfg.model_resistance_ohm if cfg.model_resistance_ohm > 0
            else cl.DEFAULT_RESISTANCE_OHM)

    def _validate(self, cfg: SweepConfig) -> str:
        locked = cfg.commutation_lock_hall != 0
        if not 0 <= cfg.robot_id < 16:
            return f'robot_id {cfg.robot_id} outside 0..15'
        if cfg.wheel > 3:
            return f'wheel {cfg.wheel} outside 0..3'
        if cfg.commutation_lock_hall > 6:
            return f'commutation_lock_hall {cfg.commutation_lock_hall} outside 0..6'
        ceiling = MAX_LOCKED_SETPOINT_MA if locked else MAX_FREE_SETPOINT_MA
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
        if self._train_ms(cfg) > arm_cap:
            return f'step train {self._train_ms(cfg):.0f} ms over the {arm_cap} ms arm limit'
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

    def _plan(self, cfg: SweepConfig) -> list:
        model = self._model(cfg)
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
                    point.gains = self._gains_msg(raw)
                    point.model = CurrentLoopModel(**model.evaluate(raw))
                    err = raw.bounds_error()
                    if err:
                        point.status = TuningPoint.STATUS_SKIPPED
                        point.reason = err
                    points.append(point)
        return points

    @staticmethod
    def _gains_msg(raw: cl.RawGains) -> CurrentLoopGains:
        p = cl.to_physical(raw)
        return CurrentLoopGains(
            kp=raw.kp, ki=raw.ki, ilim=raw.ilim, anti_jitter=raw.anti_jitter,
            filter_len=raw.filter_len, kp_v_per_a=p.kp_v_per_a, ki_v_per_as=p.ki_v_per_as,
            pi_zero_hz=p.pi_zero_hz if math.isfinite(p.pi_zero_hz) else 0.0, ilim_v=p.ilim_v,
            anti_jitter_ma=p.anti_jitter_ma)

    @staticmethod
    def _raw(g: CurrentLoopGains) -> cl.RawGains:
        return cl.RawGains(g.kp, g.ki, g.ilim, g.anti_jitter, g.filter_len)

    @staticmethod
    def _train_cycles(cfg: SweepConfig) -> int:
        """Step train periods to run.

        With a base, the first rise starts from 0 rather than the base and is
        not used, so the train runs one more period.
        """
        return cfg.step_cycles + (1 if cfg.step_base_ma > 0 else 0)

    @classmethod
    def _train_ms(cls, cfg: SweepConfig) -> float:
        """How long the step train keeps the wheel armed."""
        return cfg.step_period_ms * cls._train_cycles(cfg)

    @classmethod
    def _estimate_s(cls, cfg: SweepConfig, runnable: int) -> float:
        per_point = (0.4 + cls._train_ms(cfg) / 1000 + cfg.rest_ms / 1000
                     + (cfg.hold_ms / 1000 + 0.2 if cfg.hold_ms else 0))
        align = (ALIGN_MS / 1000 + 0.5) if cfg.commutation_lock_hall else 0
        return align + 1.0 + runnable * max(cfg.repeats, 1) * per_point

    # ------------------------------------------------------------------ services

    def _srv_start(self, req, resp):
        cfg = req.config
        resp.reason = self._validate(cfg)
        if resp.reason:
            resp.success = False
            return resp
        plan = self._plan(cfg)
        runnable = sum(p.status == TuningPoint.STATUS_PENDING for p in plan)
        resp.plan = plan
        resp.point_count = runnable * max(cfg.repeats, 1)
        resp.skipped_count = len(plan) - runnable
        resp.estimated_duration_s = self._estimate_s(cfg, runnable)
        if resp.point_count > MAX_POINTS:
            resp.success = False
            resp.reason = f'{resp.point_count} points over the {MAX_POINTS} point limit'
            return resp
        if runnable == 0:
            resp.success = False
            resp.reason = 'every point is outside the firmware bounds'
            return resp
        if req.dry_run:
            resp.success = True
            return resp
        if self.worker is not None and self.worker.is_alive():
            resp.success = False
            resp.reason = 'a sweep is already running'
            return resp
        if not self._telemetry_ok(cfg.robot_id):
            resp.success = False
            resp.reason = f'no telemetry from robot {cfg.robot_id}; is the bench bridge running?'
            return resp

        stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
        sweep_id = f'{stamp}_r{cfg.robot_id}_{WHEEL_NAMES[cfg.wheel]}'
        self.stop_requested.clear()
        self.abort_reason = ''
        self.result = SweepResult(sweep_id=sweep_id, label=cfg.label, config=cfg,
                                  started=_now_msg(self))
        self.status = SweepStatus(state=SweepStatus.STATE_RUNNING, sweep_id=sweep_id,
                                  point_count=resp.point_count, phase='starting',
                                  robot_id=cfg.robot_id)
        self.status_started = time.monotonic()
        self.status.remaining_s = resp.estimated_duration_s
        self.worker = threading.Thread(target=self._run, args=(cfg, plan), daemon=True)
        self.worker.start()
        resp.success = True
        resp.sweep_id = sweep_id
        return resp

    def _srv_stop(self, req, resp):
        running = self.worker is not None and self.worker.is_alive()
        self.stop_requested.set()
        self._mode_off_async(self.status.robot_id if running else self.link_robot)
        resp.success = True
        resp.message = 'stopping' if running else 'not running; sent mode OFF'
        return resp

    def _srv_preview(self, req, resp):
        model = cl.Model(
            inductance_h=req.model_inductance_mh / 1e3 if req.model_inductance_mh > 0
            else cl.DEFAULT_INDUCTANCE_H,
            resistance_ohm=req.model_resistance_ohm if req.model_resistance_ohm > 0
            else cl.DEFAULT_RESISTANCE_OHM)
        n = req.filter_len if req.filter_len else cl.FILTER_LEN_DEFAULT
        raw = cl.gains_from(req.kp_v_per_a, req.pi_zero_hz, n, model, req.ilim_v, req.anti_jitter_ma)
        resp.reason = raw.bounds_error()
        resp.in_bounds = not resp.reason
        resp.gains = self._gains_msg(raw)
        resp.model = CurrentLoopModel(**model.evaluate(raw))
        zero = req.pi_zero_hz if req.pi_zero_hz > 0 else model.plant_pole_hz
        resp.kp_quantization_pct = cl.quantization_pct(req.kp_v_per_a, resp.gains.kp_v_per_a)
        resp.ki_quantization_pct = cl.quantization_pct(
            req.kp_v_per_a * 2 * math.pi * zero, resp.gains.ki_v_per_as)
        return resp

    def _srv_list(self, req, resp):
        for name in sorted(os.listdir(self.record_dir), reverse=True):
            if not name.endswith('.json'):
                continue
            try:
                with open(os.path.join(self.record_dir, name)) as f:
                    d = json.load(f)
            except (OSError, ValueError):
                continue
            resp.sweep_ids.append(name[:-5])
            resp.labels.append(d.get('label', ''))
            resp.point_counts.append(len(d.get('points', [])))
        return resp

    def _srv_load(self, req, resp):
        path = os.path.join(self.record_dir, os.path.basename(req.sweep_id) + '.json')
        try:
            with open(path) as f:
                d = json.load(f)
            msg = SweepResult()
            set_message_fields(msg, d)
        except (OSError, ValueError, AttributeError, TypeError) as e:
            resp.success = False
            resp.reason = f'cannot load {path}: {e}'
            return resp
        self.sweep_pub.publish(msg)
        resp.success = True
        return resp

    # ------------------------------------------------------------------ publishing

    def _publish_status(self):
        s = self.status
        s.robot_id = s.robot_id if s.state == SweepStatus.STATE_RUNNING else self.link_robot
        s.telemetry_ok = s.robot_id >= 0 and self._telemetry_ok(s.robot_id)
        if s.state in (SweepStatus.STATE_RUNNING, SweepStatus.STATE_STOPPING):
            s.elapsed_s = time.monotonic() - self.status_started
        self.status_pub.publish(s)

    def _publish_live(self):
        running = self.status.state == SweepStatus.STATE_RUNNING and self.result is not None
        robot = self.status.robot_id if running else (
            self.live_robot_param if self.live_robot_param >= 0 else self.link_robot)
        if robot < 0:
            return
        wheel = self.result.config.wheel if running else self.live_wheel
        with self.lock:
            frames = list(self.frames[robot])
            bench = {b.timestamp_us: b for b in self.bench[robot]}
        if not frames:
            return
        sp = []
        for f in frames:
            b = bench.get(f.timestamp_us)
            sp.extend([float(b.applied[wheel]) if b else math.nan] * sa.SAMPLES_PER_FRAME)
        last_bench = bench.get(frames[-1].timestamp_us)
        msg = LiveTrace(
            robot_id=robot, wheel=wheel, dt_us=1e6 / sa.SAMPLE_RATE_HZ,
            setpoint_ma=sp,
            measured_ma=np.concatenate([f.samples[wheel] for f in frames]).astype(float).tolist(),
            speed_rads=float(frames[-1].speed_rads[wheel]),
            vcmd_mv=float(frames[-1].vcmd_mv[wheel]),
            armed=bool(last_bench and last_bench.state & STATE_ARMED),
            commutation_locked=bool(frames[-1].locked[wheel]))
        self.live_pub.publish(msg)

    def _save(self):
        path = os.path.join(self.record_dir, self.result.sweep_id + '.json')
        self.result.saved_path = path
        tmp = path + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(message_to_ordereddict(self.result), f)
        os.replace(tmp, path)

    # ------------------------------------------------------------------ sweep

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

    def _require(self, ok_reason: tuple, what: str):
        ok, reason = ok_reason
        if not ok:
            raise RuntimeError(f'{what}: {reason}')

    def _arm_and_capture(self, cfg, guard: Guard, profile, setpoint_ma, deadline_s):
        """Set the profile, arm the wheel, and capture until the bench disarms."""
        robot, w = cfg.robot_id, cfg.wheel
        self._require(self._set(robot, BENCH_WHEEL_PROFILE, profile), 'profile')
        setpoints = [0.0] * 4
        setpoints[w] = setpoint_ma
        with self.lock:
            self.capture = (robot, [])
            self.guard = guard
            self.guard_robot = robot
        try:
            self._require(self._set(robot, BENCH_WHEEL_TORQUE,
                                    [1 << w, MODE_CURRENT, 1] + setpoints), 'arm')
            self._wait_for_disarm(robot, w, deadline_s)
        finally:
            with self.lock:
                frames = self.capture[1]
                self.capture = None
                self.guard = None
            self._mode_off(robot)
        self._check()
        # steps are timed from the motor's own echo of its setpoint, which
        # comes in the same frame as its samples (see step_analysis)
        out = [sa.Frame(f.timestamp_us, int(f.setpoint_ma[w]), f.samples[w],
                        float(f.vcmd_mv[w]), float(f.speed_rads[w])) for f in frames]
        max_speed = max((abs(f.speed_rads[w]) for f in frames), default=math.nan)
        return out, max_speed

    def _wait_for_disarm(self, robot: int, w: int, deadline_s: float):
        end = time.monotonic() + deadline_s
        seen_armed = False
        while time.monotonic() < end:
            self._check()
            with self.lock:
                latest = self.bench[robot][-1] if self.bench[robot] else None
            if latest is not None:
                armed = bool(latest.state & STATE_ARMED)
                seen_armed = seen_armed or armed
                if latest.state & STATE_DISARMED_ON_ERROR:
                    raise SweepAborted(f'the bench disarmed on a {WHEEL_NAMES[w]} motor error')
                if seen_armed and not armed:
                    return
            time.sleep(0.01)
        raise RuntimeError('the bench did not finish the profile in time')

    def _guard(self, cfg, locked: bool, speed_override=0.0, setpoint=None) -> Guard:
        sp = cfg.setpoint_ma if setpoint is None else setpoint
        speed = speed_override or cfg.abort_speed_rads or (
            DEFAULT_LOCKED_SPEED_LIMIT_RADS if locked else DEFAULT_FREE_SPEED_LIMIT_RADS)
        current = cfg.abort_current_ma if (cfg.abort_current_ma and setpoint is None) else 1.5 * sp
        return Guard(cfg.wheel, speed, current, locked)

    def _write_gains(self, cfg, raw: cl.RawGains):
        robot = cfg.robot_id
        self._mode_off(robot)
        self._sleep(OFF_SETTLE_S)
        ok, reason = self._set(robot, MOTOR_CURRENT_PI, raw.as_param_values(cfg.wheel))
        return ok, reason

    def _align(self, cfg):
        """Lock commutation and let the rotor snap into the step at low current."""
        robot, w = cfg.robot_id, cfg.wheel
        self._phase('aligning rotor')
        self._mode_off(robot)
        self._sleep(OFF_SETTLE_S)
        self._require(self._set(robot, BENCH_COMMUTATION_LOCK, [w, cfg.commutation_lock_hall]),
                      'commutation lock')
        model = self._model(cfg)
        safe = cl.gains_from(model.kp_for_phase_margin(ALIGN_PHASE_MARGIN_DEG, 32), 0.0, 32, model)
        self._require(self._write_gains(cfg, safe), 'alignment gains')
        align_ma = min(ALIGN_MA, cfg.setpoint_ma)
        self._arm_and_capture(
            cfg, Guard(w, ALIGN_SPEED_LIMIT_RADS, 2 * align_ma + 200, True),
            [PROFILE_HOLD, 100, 0, ALIGN_MS, 0], align_ma, ALIGN_MS / 1000 + 2.0)

    def _run_point(self, cfg, point: TuningPoint, locked: bool):
        raw = self._raw(point.gains)
        self._phase('writing gains')
        ok, reason = self._write_gains(cfg, raw)
        if not ok:
            point.status = TuningPoint.STATUS_FAILED
            point.reason = f'constants not taken: {reason}'
            return
        period, cycles = cfg.step_period_ms, self._train_cycles(cfg)
        self._phase('step train')
        # the board steps between the setpoint (first half period) and the base
        frames, max_speed = self._arm_and_capture(
            cfg, self._guard(cfg, locked),
            [PROFILE_STEP_TRAIN, period, cycles, period * cycles + 300, cfg.step_base_ma],
            cfg.setpoint_ma, period * cycles / 1000 + 2.0)
        steps = sa.analyze_steps(frames, cfg.setpoint_ma, cfg.step_base_ma)
        hold = sa.HoldResult()
        if cfg.hold_ms:
            self._phase('hold')
            hold_frames, hold_speed = self._arm_and_capture(
                cfg, self._guard(cfg, locked), [PROFILE_HOLD, 100, 0, cfg.hold_ms, 0],
                cfg.setpoint_ma, cfg.hold_ms / 1000 + 2.0)
            hold = sa.analyze_hold(hold_frames, cfg.setpoint_ma, locked)
            max_speed = max(max_speed, hold_speed)

        m = StepMetrics()
        for name in ('steps', 'delay_ms', 'rise_ms', 'overshoot_pct', 'settle_ms', 'peak_ma',
                     'bandwidth_hz', 'est_phase_margin_deg', 'rise_ms_sd', 'overshoot_pct_sd',
                     'fall_steps', 'fall_delay_ms', 'fall_ms', 'fall_overshoot_pct',
                     'fall_settle_ms'):
            v = getattr(steps, name)
            setattr(m, name, v if name.endswith('steps') else float(v))
        for name in ('mean_ma', 'error_ma', 'noise_sd_ma', 'noise_sd_1ms_ma', 'ripple_hz',
                     'ripple_ma', 'vcmd_mv', 'resistance_ohm'):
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
            expected = period * cycles
            point.reason = (f'no complete steps in the telemetry ({len(frames)} frames '
                            f'captured, about {expected} expected)')
        else:
            point.status = TuningPoint.STATUS_OK
            notes = []
            if abs(steps.target_ma - cfg.setpoint_ma) > 0.5:
                notes.append(f'the motor limited the step to {steps.target_ma:.0f} mA')
            point.reason = '; '.join(notes)

    def _check_heating(self, cfg, point: TuningPoint, locked: bool):
        """Track the winding resistance; above 800 mA locked, stop on a 10 % rise."""
        if not locked or point.status != TuningPoint.STATUS_OK:
            return
        r = point.metrics.resistance_ohm
        if not math.isfinite(r) or r <= 0:
            if cfg.setpoint_ma > THERMAL_GUARD_ABOVE_MA:
                # the guard needs every point's resistance; without it, stop
                raise SweepAborted(
                    'no winding resistance from the hold, so heating cannot be watched')
            return
        if self.resistance_baseline is None:
            self.resistance_baseline = r
        rise = r / self.resistance_baseline - 1
        point.metrics.resistance_rise_pct = rise * 100
        if cfg.setpoint_ma > THERMAL_GUARD_ABOVE_MA and rise > RESISTANCE_RISE_LIMIT:
            base = self.resistance_baseline
            raise SweepAborted(
                f'winding resistance up {rise * 100:.0f} % ({r:.3f} against {base:.3f} ohm, '
                f'about {rise / COPPER_TEMPCO_PER_C:.0f} C of heating); let the motor cool')

    def _run(self, cfg: SweepConfig, plan: list):
        robot = cfg.robot_id
        locked = cfg.commutation_lock_hall != 0
        log = self.get_logger()
        final_state, message = SweepStatus.STATE_DONE, 'done'
        original = None
        try:
            self._phase('reading constants')
            self._mode_off(robot)
            self._sleep(OFF_SETTLE_S)
            values, reason = self._get(robot, MOTOR_CURRENT_PI, [cfg.wheel])
            if values is None:
                raise RuntimeError(f'reading {WHEEL_NAMES[cfg.wheel]} constants: {reason}')
            original = cl.RawGains.from_param_values(values)
            self.result.original_gains = self._gains_msg(original)
            if locked:
                self._align(cfg)

            self.resistance_baseline = None
            done = 0
            for repeat in range(max(cfg.repeats, 1)):
                for planned in plan:
                    point = copy.deepcopy(planned)
                    point.index = len(self.result.points)
                    point.repeat = repeat
                    if point.status == TuningPoint.STATUS_PENDING:
                        self._check()
                        self.status.point_index = done
                        g = point.gains
                        log.info(f'point {done + 1}/{self.status.point_count}: kp {g.kp} ki {g.ki} '
                                 f'N {g.filter_len} ({g.kp_v_per_a:.2f} V/A, zero {g.pi_zero_hz:.0f} Hz)')
                        try:
                            self._run_point(cfg, point, locked)
                            self._check_heating(cfg, point, locked)
                        except SweepAborted as e:
                            point.status = TuningPoint.STATUS_ABORTED
                            point.reason = str(e)
                            raise
                        finally:
                            point.stamp = _now_msg(self)
                            self.result.points.append(point)
                            self.sweep_pub.publish(self.result)
                            self._save()
                        done += 1
                        elapsed = time.monotonic() - self.status_started
                        self.status.remaining_s = elapsed / done * (self.status.point_count - done)
                        if cfg.rest_ms and done < self.status.point_count:
                            self._phase('rest')
                            self._sleep(cfg.rest_ms / 1000)
                    elif repeat == 0:
                        self.result.points.append(point)
        except SweepStopped as e:
            final_state, message = SweepStatus.STATE_IDLE, str(e)
        except SweepAborted as e:
            final_state, message = SweepStatus.STATE_ABORTED, f'aborted: {e}'
        except Exception as e:  # noqa: B902 -- any failure must still leave the bench safe
            final_state, message = SweepStatus.STATE_FAILED, f'failed: {e}'
            log.error(message)
        finally:
            self.status.state = SweepStatus.STATE_STOPPING
            self._phase('restoring')
            with self.lock:
                self.capture = None
                self.guard = None
            if not self._mode_off(robot):
                log.error('could not confirm mode OFF on the bench')
            time.sleep(OFF_SETTLE_S)
            if original is not None and cfg.restore_gains:
                ok, reason = self._set(robot, MOTOR_CURRENT_PI, original.as_param_values(cfg.wheel))
                if not ok:
                    log.error(f'could not restore {WHEEL_NAMES[cfg.wheel]} constants: {reason}')
            if locked:
                ok, reason = self._set(robot, BENCH_COMMUTATION_LOCK, [cfg.wheel, 0])
                if not ok:
                    log.error(f'could not release the commutation lock: {reason}')
            self.result.complete = True
            self.sweep_pub.publish(self.result)
            try:
                self._save()
            except OSError as e:
                log.error(f'could not save the sweep: {e}')
            self.status.state = final_state
            self.status.message = message
            self.status.phase = ''
            self.status.remaining_s = 0.0
            log.info(f'sweep {self.result.sweep_id}: {message}; saved {self.result.saved_path}')

    def shutdown(self, executor):
        """
        Stop a running sweep and let it leave the bench off.

        The worker's mode OFF and restore calls need the executor, so keep it
        spinning while the worker finishes. If ROS is already shut down, the
        bench still disarms by itself when the armed profile's cycle count or
        timeout ends.
        """
        self.stop_requested.set()
        end = time.monotonic() + 5.0
        while self.worker is not None and self.worker.is_alive() and time.monotonic() < end:
            if rclpy.ok():
                executor.spin_once(timeout_sec=0.05)
            else:
                self.worker.join(timeout=0.05)
        # the guard reads telemetry until the worker is done, so stop it last
        self.telemetry_executor.shutdown(timeout_sec=1.0)
        self.telemetry_thread.join(timeout=1.0)
        self.telemetry_node.destroy_node()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = WheelTuningNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown(executor)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
