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

import logging

from ateam_calibration import bench, sweep
from ateam_calibration_msgs.msg import SweepConfig, SweepResult, SweepStatus, TuningPoint
from fake_bench import FakeBench


def config(**kw):
    cfg = SweepConfig(robot_id=1, wheel=0, commutation_lock_hall=1, setpoint_ma=1000.0,
                      step_base_ma=600.0, step_period_ms=20, step_cycles=5, hold_ms=200,
                      filter_lens=[16, 8], gain_mode=SweepConfig.GAIN_MODE_PHASE_MARGIN,
                      phase_margin_deg=[45.0, 65.0], restore_gains=True)
    for k, v in kw.items():
        setattr(cfg, k, v)
    return cfg


def run(cfg, fake):
    assert sweep.validate(cfg) == ''
    points = sweep.plan(cfg)
    runnable = sum(p.status == TuningPoint.STATUS_PENDING for p in points)
    status = SweepStatus(state=SweepStatus.STATE_RUNNING,
                         point_count=runnable * max(cfg.repeats, 1))
    result = SweepResult(sweep_id='test', config=cfg)
    published = []
    s = sweep.Sweep(fake, cfg, points, status, result, lambda r: published.append(len(r.points)),
                    lambda: result.started, logging.getLogger('test'))
    s.run()
    return status, result, published


def writes(fake, param):
    return [v for p, v in fake.calls if p == param]


def test_locked_sweep_measures_every_point_and_restores():
    fake = FakeBench()
    original = list(fake.gains[0])
    status, result, published = run(config(), fake)
    assert status.state == SweepStatus.STATE_DONE, status.message
    assert [p.status for p in result.points] == [TuningPoint.STATUS_OK] * 4
    for p in result.points:
        assert p.metrics.steps == 5
        assert p.metrics.fall_steps >= 4
        assert abs(p.metrics.resistance_ohm - 0.8) < 0.02
        assert p.trace_measured_ma
    assert published[-1] == 4 and len(published) == 5
    # the wheel's own constants go back, and the lock is released
    assert writes(fake, bench.MOTOR_CURRENT_PI)[-1] == [float(v) for v in original]
    assert writes(fake, bench.BENCH_COMMUTATION_LOCK)[-1] == [0.0, 0.0]
    assert fake.calls[-1][0] != bench.BENCH_WHEEL_TORQUE or fake.calls[-1][1][2] == 0


def test_step_train_is_one_period_longer_with_a_base():
    fake = FakeBench()
    run(config(filter_lens=[16], phase_margin_deg=[45.0]), fake)
    trains = [v for v in writes(fake, bench.BENCH_WHEEL_PROFILE)
              if int(v[0]) == bench.PROFILE_STEP_TRAIN]
    assert trains == [[1.0, 20.0, 6.0, 420.0, 600.0]]


def test_heating_stops_the_sweep():
    # 5 % per hold: the third point is 10.25 % over the first
    fake = FakeBench(resistance_rise_per_hold=0.05)
    status, result, _ = run(config(repeats=2), fake)
    assert status.state == SweepStatus.STATE_ABORTED
    assert 'winding resistance' in status.message
    assert [p.status for p in result.points] == [TuningPoint.STATUS_OK] * 2 + [
        TuningPoint.STATUS_ABORTED]
    assert writes(fake, bench.BENCH_COMMUTATION_LOCK)[-1] == [0.0, 0.0]


def test_no_heating_guard_at_or_below_800_ma():
    fake = FakeBench(resistance_rise_per_hold=0.05)
    status, result, _ = run(config(setpoint_ma=800.0, step_base_ma=400.0, repeats=2), fake)
    assert status.state == SweepStatus.STATE_DONE
    assert result.points[-1].metrics.resistance_rise_pct > 10


def test_overspeed_sends_mode_off_and_aborts():
    fake = FakeBench(speed_rads=50.0)
    status, result, _ = run(config(commutation_lock_hall=0, setpoint_ma=300.0, step_base_ma=100.0,
                                   abort_speed_rads=20.0), fake)
    assert status.state == SweepStatus.STATE_ABORTED
    assert 'speed' in status.message
    assert fake.async_offs == 1
    assert result.points[0].status == TuningPoint.STATUS_ABORTED


def test_bench_disarm_on_a_motor_error_aborts():
    fake = FakeBench(disarm_on_error=True)
    status, _, _ = run(config(commutation_lock_hall=0, setpoint_ma=300.0, step_base_ma=100.0),
                       fake)
    assert status.state == SweepStatus.STATE_ABORTED
    assert 'motor error' in status.message


def test_validate_holds_the_bench_limits():
    assert '400' in sweep.validate(config(commutation_lock_hall=0, setpoint_ma=500.0))
    assert '2400' in sweep.validate(config(setpoint_ma=2500.0))
    assert 'hold_ms' in sweep.validate(config(hold_ms=50))
    assert sweep.validate(config(setpoint_ma=800.0, step_base_ma=0.0, hold_ms=0)) == ''
    assert 'arm limit' in sweep.validate(config(step_period_ms=2000, step_cycles=5))


def test_plan_marks_out_of_bounds_points_skipped():
    points = sweep.plan(config(gain_mode=SweepConfig.GAIN_MODE_GRID, kp_v_per_a=[1.0, 50.0],
                               filter_lens=[16]))
    assert [p.status for p in points] == [TuningPoint.STATUS_PENDING, TuningPoint.STATUS_SKIPPED]


def test_heating_is_watched_on_failed_points_too():
    # an image without the base fails every point, but the holds still heat
    fake = FakeBench(has_base=False, resistance_rise_per_hold=0.05)
    status, result, _ = run(config(repeats=2), fake)
    assert status.state == SweepStatus.STATE_ABORTED
    assert 'winding resistance' in status.message
    assert [p.status for p in result.points] == [TuningPoint.STATUS_FAILED] * 2 + [
        TuningPoint.STATUS_ABORTED]


def test_a_stopped_point_is_recorded_as_failed():
    # free, so the first arm is the first point's step train, not the alignment
    cfg = config(commutation_lock_hall=0, setpoint_ma=300.0, step_base_ma=100.0)
    points = sweep.plan(cfg)
    status = SweepStatus(state=SweepStatus.STATE_RUNNING, point_count=len(points))
    result = SweepResult(sweep_id='test', config=cfg)
    s = sweep.Sweep(FakeBench(), cfg, points, status, result, lambda r: None,
                    lambda: result.started, logging.getLogger('test'))
    # STOP pressed while the first point's step train is armed
    s.bench.stop_on_arm = s.stop_requested
    s.run()
    assert status.state == SweepStatus.STATE_IDLE
    assert [(p.status, p.reason) for p in result.points] == [
        (TuningPoint.STATUS_FAILED, 'stopped by request')]


def test_validate_refuses_values_that_are_not_numbers():
    nan = float('nan')
    assert 'not a number' in sweep.validate(config(setpoint_ma=nan))
    assert 'not a number' in sweep.validate(config(anti_jitter_ma=nan))
    assert 'not a number' in sweep.validate(config(phase_margin_deg=[45.0, nan]))
    assert 'not a number' in sweep.validate(config(pi_zero_hz=[float('inf')]))


def test_validate_refuses_profiles_too_short_to_see_armed():
    assert 'at least 50 ms' in sweep.validate(config(step_period_ms=4, step_cycles=1))
    assert 'hold_ms' in sweep.validate(config(setpoint_ma=800.0, hold_ms=5))
    assert sweep.validate(config(setpoint_ma=800.0, hold_ms=0)) == ''
