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
Wheel current loop tuning sweeps on the bench, as a ROS node.

Drives a robot running the bench-wheel-torque image (through the radio
bridge's USB link) over a grid of current loop constants and filter lengths on
one wheel. The sweep itself, and who owns which safety limit, is in sweep.py;
the bench link in bench_client.py. Results publish after every point and save
to disk.
"""

import datetime
import math
import os
import threading
import time

from ateam_calibration_msgs.msg import CurrentLoopModel, LiveTrace, SweepResult, SweepStatus
from ateam_calibration_msgs.srv import ListSweeps, LoadSweep, PreviewGains, StartSweep
from ateam_controls_analysis import current_loop as cl
from ateam_controls_analysis import step_analysis as sa
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

from . import bench, records, sweep
from .bench_client import BenchClient


class WheelTuningNode(Node):

    def __init__(self):
        super().__init__('wheel_tuning')
        self.record_dir = os.path.expanduser(self.declare_parameter(
            'record_dir', '~/ateam_calibration/wheel_tuning').value)
        self.live_robot_param = self.declare_parameter('robot_id', -1).value
        self.live_wheel = self.declare_parameter('live_wheel', 0).value
        ext_prefix = self.declare_parameter(
            'extended_topic', '/robot_feedback/extended/robot').value
        bench_prefix = self.declare_parameter('bench_topic', '/robot_feedback/bench/robot').value
        link_prefix = self.declare_parameter('link_status_topic', '/robot_link_status/robot').value
        os.makedirs(self.record_dir, exist_ok=True)

        self.bench = BenchClient(self, ext_prefix, bench_prefix, link_prefix)
        self.sweep = None
        self.worker = None
        # the services run on several threads: one start at a time
        self.start_lock = threading.Lock()
        self.idle_status = SweepStatus(state=SweepStatus.STATE_IDLE, robot_id=-1)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(SweepStatus, '~/status', 10)
        self.sweep_pub = self.create_publisher(SweepResult, '~/sweep', latched)
        self.live_pub = self.create_publisher(LiveTrace, '~/live', 10)

        service_group = ReentrantCallbackGroup()
        self.create_service(StartSweep, '~/start_sweep', self._srv_start,
                            callback_group=service_group)
        self.create_service(Trigger, '~/stop', self._srv_stop, callback_group=service_group)
        self.create_service(PreviewGains, '~/preview_gains', self._srv_preview,
                            callback_group=service_group)
        self.create_service(ListSweeps, '~/list_sweeps', self._srv_list,
                            callback_group=service_group)
        self.create_service(LoadSweep, '~/load_sweep', self._srv_load,
                            callback_group=service_group)

        timer_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.1, self._publish_status, callback_group=timer_group)
        self.create_timer(0.1, self._publish_live, callback_group=timer_group)
        self.get_logger().info(f'Wheel tuning ready; records in {self.record_dir}')

    def _running(self) -> bool:
        return self.worker is not None and self.worker.is_alive()

    def _stamp(self):
        return self.get_clock().now().to_msg()

    def _on_result(self, result: SweepResult):
        self.sweep_pub.publish(result)
        records.save(self.record_dir, result)

    # ------------------------------------------------------------------ services

    def _srv_start(self, req, resp):
        cfg = req.config
        resp.reason = sweep.validate(cfg)
        if resp.reason:
            resp.success = False
            return resp
        points = sweep.plan(cfg)
        runnable = sum(p.status == p.STATUS_PENDING for p in points)
        resp.plan = points
        resp.point_count = runnable * max(cfg.repeats, 1)
        resp.skipped_count = len(points) - runnable
        resp.estimated_duration_s = sweep.estimate_s(cfg, runnable)
        if resp.point_count > sweep.MAX_POINTS:
            resp.success = False
            resp.reason = f'{resp.point_count} points over the {sweep.MAX_POINTS} point limit'
            return resp
        if runnable == 0:
            resp.success = False
            resp.reason = 'every point is outside the firmware bounds'
            return resp
        if req.dry_run:
            resp.success = True
            return resp
        with self.start_lock:
            return self._start(cfg, points, resp)

    def _start(self, cfg, points, resp):
        if self._running():
            resp.success = False
            resp.reason = 'a sweep is already running'
            return resp
        if not self.bench.telemetry_ok(cfg.robot_id):
            resp.success = False
            resp.reason = f'no telemetry from robot {cfg.robot_id}; is the bench bridge running?'
            return resp

        stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
        sweep_id = f'{stamp}_r{cfg.robot_id}_{bench.WHEEL_NAMES[cfg.wheel]}'
        result = SweepResult(sweep_id=sweep_id, label=cfg.label, config=cfg,
                             started=self._stamp())
        status = SweepStatus(state=SweepStatus.STATE_RUNNING, sweep_id=sweep_id,
                             point_count=resp.point_count, phase='starting',
                             robot_id=cfg.robot_id, remaining_s=resp.estimated_duration_s)
        self.sweep = sweep.Sweep(self.bench, cfg, points, status, result, self._on_result,
                                 self._stamp, self.get_logger())
        self.worker = threading.Thread(target=self.sweep.run, daemon=True)
        self.worker.start()
        resp.success = True
        resp.sweep_id = sweep_id
        return resp

    def _srv_stop(self, req, resp):
        running = self._running()
        if running:
            self.sweep.stop()
        self.bench.mode_off_async(self.sweep.cfg.robot_id if running else self.bench.link_robot)
        resp.success = True
        resp.message = 'stopping' if running else 'not running; sent mode OFF'
        return resp

    def _srv_preview(self, req, resp):
        values = (req.kp_v_per_a, req.pi_zero_hz, req.ilim_v, req.anti_jitter_ma,
                  req.model_inductance_mh, req.model_resistance_ohm)
        if not all(math.isfinite(v) for v in values):
            resp.in_bounds = False
            resp.reason = 'a value is not a number'
            return resp
        model = sweep.model_from(req.model_inductance_mh, req.model_resistance_ohm)
        n = req.filter_len if req.filter_len else cl.FILTER_LEN_DEFAULT
        raw = cl.gains_from(req.kp_v_per_a, req.pi_zero_hz, n, model, req.ilim_v,
                            req.anti_jitter_ma)
        resp.reason = raw.bounds_error()
        resp.in_bounds = not resp.reason
        resp.gains = sweep.gains_msg(raw)
        resp.model = CurrentLoopModel(**model.evaluate(raw))
        zero = req.pi_zero_hz if req.pi_zero_hz > 0 else model.plant_pole_hz
        resp.kp_quantization_pct = cl.quantization_pct(req.kp_v_per_a, resp.gains.kp_v_per_a)
        resp.ki_quantization_pct = cl.quantization_pct(
            req.kp_v_per_a * 2 * math.pi * zero, resp.gains.ki_v_per_as)
        return resp

    def _srv_list(self, req, resp):
        for sweep_id, label, count in records.list_records(self.record_dir):
            resp.sweep_ids.append(sweep_id)
            resp.labels.append(label)
            resp.point_counts.append(count)
        return resp

    def _srv_load(self, req, resp):
        try:
            msg, dropped = records.load(self.record_dir, req.sweep_id)
        except (OSError, ValueError, AttributeError, TypeError) as e:
            resp.success = False
            resp.reason = f'cannot load {req.sweep_id}: {e}'
            return resp
        if dropped:
            self.get_logger().info(
                f'{req.sweep_id}: ignored fields the messages no longer have: '
                f'{", ".join(dropped)}')
        self.sweep_pub.publish(msg)
        resp.success = True
        return resp

    # ------------------------------------------------------------------ publishing

    def _publish_status(self):
        if self.sweep is None:
            s = self.idle_status
        else:
            s = self.sweep.status
        if s.state != SweepStatus.STATE_RUNNING:
            s.robot_id = self.bench.link_robot
        s.telemetry_ok = s.robot_id >= 0 and self.bench.telemetry_ok(s.robot_id)
        if self.sweep is not None and s.state in (SweepStatus.STATE_RUNNING,
                                                  SweepStatus.STATE_STOPPING):
            s.elapsed_s = time.monotonic() - self.sweep.started
        self.status_pub.publish(s)

    def _publish_live(self):
        running = self._running()
        if running:
            robot, wheel = self.sweep.cfg.robot_id, self.sweep.cfg.wheel
        else:
            robot = self.live_robot_param if self.live_robot_param >= 0 else self.bench.link_robot
            wheel = self.live_wheel
        if robot < 0:
            return
        frames, bench_by_time = self.bench.recent(robot)
        if not frames:
            return
        sp = []
        for f in frames:
            b = bench_by_time.get(f.timestamp_us)
            sp.extend([float(b.applied[wheel]) if b else math.nan] * sa.SAMPLES_PER_FRAME)
        last_bench = bench_by_time.get(frames[-1].timestamp_us)
        msg = LiveTrace(
            robot_id=robot, wheel=wheel, dt_us=1e6 / sa.SAMPLE_RATE_HZ,
            setpoint_ma=sp,
            measured_ma=np.concatenate([f.samples[wheel] for f in frames]).astype(float).tolist(),
            speed_rads=float(frames[-1].speed_rads[wheel]),
            vcmd_mv=float(frames[-1].vcmd_mv[wheel]),
            armed=bool(last_bench and last_bench.state & bench.STATE_ARMED),
            commutation_locked=bool(frames[-1].locked[wheel]))
        self.live_pub.publish(msg)

    def shutdown(self, executor):
        """
        Stop a running sweep and let it leave the bench off.

        The sweep's mode OFF and restore calls need the executor, so keep it
        spinning while the worker finishes. If ROS is already shut down, the
        bench still disarms by itself when the armed profile's cycle count or
        timeout ends.
        """
        if self.sweep is not None:
            self.sweep.stop()
        end = time.monotonic() + 5.0
        while self._running() and time.monotonic() < end:
            if rclpy.ok():
                executor.spin_once(timeout_sec=0.05)
            else:
                self.worker.join(timeout=0.05)
        # the guards read telemetry until the worker is done, so stop it last
        self.bench.shutdown()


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
