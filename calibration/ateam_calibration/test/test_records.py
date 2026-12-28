import json

from ateam_calibration import records
from ateam_calibration_msgs.msg import StepMetrics, SweepResult, TuningPoint


def test_save_list_load(tmp_path):
    r = SweepResult(sweep_id='20261227-120000_r1_FL', label='grid')
    p = TuningPoint(index=0, status=TuningPoint.STATUS_OK)
    p.metrics = StepMetrics(steps=5, rise_ms=0.3)
    r.points.append(p)
    records.save(str(tmp_path), r)
    (tmp_path / '20261227_grid_summary.json').write_text('[{"point": 1}]')
    (tmp_path / 'broken.json').write_text('{')
    assert r.saved_path.endswith('20261227-120000_r1_FL.json')
    assert records.list_records(str(tmp_path)) == [('20261227-120000_r1_FL', 'grid', 1)]
    loaded, dropped = records.load(str(tmp_path), r.sweep_id)
    assert dropped == []
    assert loaded.points[0].metrics.rise_ms == 0.3


def test_load_drops_fields_the_messages_no_longer_have(tmp_path):
    r = SweepResult(sweep_id='old')
    r.points.append(TuningPoint(index=0))
    records.save(str(tmp_path), r)
    path = tmp_path / 'old.json'
    d = json.loads(path.read_text())
    d['points'][0]['metrics']['fall_tau_ms'] = 0.24
    d['spin_speed_rads'] = 30.0
    path.write_text(json.dumps(d))
    loaded, dropped = records.load(str(tmp_path), 'old')
    assert sorted(dropped) == ['points[].metrics.fall_tau_ms', 'spin_speed_rads']
    assert len(loaded.points) == 1
