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

"""The bench over ROS: telemetry from the radio bridge, parameter writes and reads through it."""

from collections import deque
import threading
import time

from ateam_controls_analysis import step_analysis as sa
from ateam_msgs.srv import GetFirmwareParameter, SetFirmwareParameter
from ateam_radio_msgs.msg import BenchTelemetry, ExtendedTelemetry, LinkStatus
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

from . import bench

MOTOR_FIELDS = ('front_left_motor', 'back_left_motor', 'back_right_motor', 'front_right_motor')
LIVE_FRAMES = 200
TELEMETRY_DEPTH = 200
TELEMETRY_STALE_S = 0.5
SERVICE_TIMEOUT_S = 1.5


def wheel_frame(msg: ExtendedTelemetry) -> bench.WheelFrame:
    motors = [getattr(msg, f) for f in MOTOR_FIELDS]
    samples = np.zeros((4, sa.SAMPLES_PER_FRAME))
    for w, m in enumerate(motors):
        s = np.asarray(m.current_telemetry.current_samples_ma, dtype=float)
        samples[w, :len(s)] = s[:sa.SAMPLES_PER_FRAME]
    locked = np.zeros(4, dtype=bool)
    for w, cs in enumerate(msg.wheel_current_sense[:4]):
        locked[w] = bool(cs.cs_flags & bench.CS_FLAG_COMMUTATION_LOCK)
    return bench.WheelFrame(
        timestamp_us=(msg.timestamp_us_hi << 32) | msg.timestamp_us_lo,
        samples=samples,
        setpoint_ma=np.array([m.current_telemetry.current_setpoint_ma for m in motors], int),
        vcmd_mv=np.array([m.current_telemetry.motor_voltage_cmd_mv for m in motors], float),
        speed_rads=np.array([m.velocity_telemetry.wheel_vel_rads for m in motors], float),
        locked=locked,
    )


class BenchClient:
    """
    Telemetry for all 16 robots, and the firmware parameter services.

    Telemetry arrives at 2000 messages/s (extended + bench, 1 kHz each). The
    multithreaded executor's per-callback overhead tops out near 1500/s and
    silently dropped half the bench messages, which left holes in every
    capture; a single threaded executor on its own node and thread keeps up
    with all of it.
    """

    def __init__(self, node, ext_prefix: str, bench_prefix: str, link_prefix: str):
        self.lock = threading.Lock()
        self.frames = {i: deque(maxlen=LIVE_FRAMES) for i in range(16)}
        self.bench = {i: deque(maxlen=LIVE_FRAMES) for i in range(16)}
        self.last_frame_time = {}
        self.link_robot = -1
        self.capture = None            # (robot, list of WheelFrame, on_frame)

        # (no global arguments: a launch file's name= is a process wide
        # __node remap and would give both nodes the same name; the topics
        # come from parameters anyway)
        self.telemetry_node = rclpy.create_node(
            f'{node.get_name()}_telemetry', use_global_arguments=False)
        self.telemetry_executor = SingleThreadedExecutor()
        self.telemetry_executor.add_node(self.telemetry_node)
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

        group = ReentrantCallbackGroup()
        self.set_client = node.create_client(
            SetFirmwareParameter, '/set_firmware_param', callback_group=group)
        self.get_client = node.create_client(
            GetFirmwareParameter, '/get_firmware_param', callback_group=group)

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
        frame = wheel_frame(msg)
        on_frame = None
        with self.lock:
            self.frames[robot].append(frame)
            self.last_frame_time[robot] = time.monotonic()
            if self.capture is not None and self.capture[0] == robot:
                self.capture[1].append(frame)
                on_frame = self.capture[2]
        if on_frame is not None:
            on_frame(frame)

    def _on_bench(self, robot: int, msg: BenchTelemetry):
        frame = bench.BenchFrame((msg.timestamp_us_hi << 32) | msg.timestamp_us_lo, msg.mode,
                                 msg.state, tuple(msg.applied_setpoint))
        with self.lock:
            self.bench[robot].append(frame)

    def telemetry_ok(self, robot: int) -> bool:
        t = self.last_frame_time.get(robot)
        return t is not None and time.monotonic() - t < TELEMETRY_STALE_S

    def recent(self, robot: int):
        """Return the last LIVE_FRAMES wheel frames, and the bench frames by timestamp."""
        with self.lock:
            return list(self.frames[robot]), {b.timestamp_us: b for b in self.bench[robot]}

    def latest_bench(self, robot: int):
        with self.lock:
            return self.bench[robot][-1] if self.bench[robot] else None

    def start_capture(self, robot: int, on_frame):
        """Keep every wheel frame from robot, and pass each to on_frame as it arrives."""
        with self.lock:
            self.capture = (robot, [], on_frame)

    def stop_capture(self) -> list:
        with self.lock:
            frames = self.capture[1] if self.capture is not None else []
            self.capture = None
        return frames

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

    def set_param(self, robot: int, param: int, values) -> tuple:
        r = self._call(self.set_client, SetFirmwareParameter.Request(
            robot_id=robot, parameter_id=param, data=[float(v) for v in values]))
        if r is None:
            return False, 'no reply from /set_firmware_param'
        return r.success, r.reason

    def get_param(self, robot: int, param: int, selectors=()) -> tuple:
        r = self._call(self.get_client, GetFirmwareParameter.Request(
            robot_id=robot, parameter_id=param, data=[float(v) for v in selectors]))
        if r is None:
            return None, 'no reply from /get_firmware_param'
        return (list(r.data) if r.success else None), r.reason

    def mode_off(self, robot: int) -> bool:
        for _ in range(3):
            ok, _ = self.set_param(robot, bench.BENCH_WHEEL_TORQUE, bench.MODE_OFF_COMMAND)
            if ok:
                return True
        return False

    def mode_off_async(self, robot: int):
        """Mode OFF without waiting, from any thread (a telemetry callback included)."""
        if robot < 0:
            return
        self.set_client.call_async(SetFirmwareParameter.Request(
            robot_id=robot, parameter_id=bench.BENCH_WHEEL_TORQUE,
            data=[float(v) for v in bench.MODE_OFF_COMMAND]))

    def shutdown(self):
        self.telemetry_executor.shutdown(timeout_sec=1.0)
        self.telemetry_thread.join(timeout=1.0)
        self.telemetry_node.destroy_node()
