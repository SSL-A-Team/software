import math

from ateam_calibration import current_loop as cl


def test_shipped_gains_match_firmware_script():
    r = cl.RawGains(1014, 435, 4095, 0, 32)
    p = cl.to_physical(r)
    assert abs(p.kp_v_per_a - 2.773) < 1e-3
    assert abs(p.ki_v_per_as - 5947) < 1
    m = cl.Model().evaluate(r)
    assert abs(m['crossover_hz'] - 1337) < 1
    assert abs(m['phase_margin_deg'] - (-115)) < 1
    assert abs(m['loop_delay_us'] - 425) < 1e-6


def test_round_trip_and_bounds():
    r = cl.RawGains(219, 94, 4095, 0, 16)
    assert cl.to_raw(cl.to_physical(r)) == r
    assert r.bounds_error() == ''
    assert 'kp' in cl.RawGains(3000, 94).bounds_error()
    assert 'power of two' in cl.RawGains(219, 94, 4095, 0, 12).bounds_error()
    assert 'filter_len' in cl.RawGains(219, 94, 4095, 0, 64).bounds_error()


def test_phase_margin_targets_match_table():
    model = cl.Model()
    for n, kp_expected in ((32, 223), (16, 421), (8, 758)):
        kp = model.kp_for_phase_margin(45, n)
        r = cl.gains_from(kp, 0.0, n, model)
        assert r.kp == kp_expected
        assert abs(model.evaluate(r)['phase_margin_deg'] - 45) < 0.5


def test_param_values():
    r = cl.RawGains(219, 94, 4095, 0, 16)
    vals = r.as_param_values(2)
    assert vals == [2.0, 219.0, 94.0, 4095.0, 0.0, 16.0]
    assert cl.RawGains.from_param_values(vals) == r
    assert math.isclose(cl.to_physical(r).pi_zero_hz, 341.6, abs_tol=0.5)
