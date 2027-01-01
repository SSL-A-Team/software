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

"""Sweep records on disk: one SweepResult as JSON per sweep."""

import json
from pathlib import Path

from ateam_calibration_msgs.msg import SweepResult
from rosidl_runtime_py import message_to_ordereddict, set_message_fields
from rosidl_runtime_py.utilities import get_message


def path_for(record_dir: str, sweep_id: str) -> Path:
    return Path(record_dir) / f'{Path(sweep_id).name}.json'


def save(record_dir: str, result: SweepResult):
    """Write result atomically, and set its saved_path."""
    path = path_for(record_dir, result.sweep_id)
    result.saved_path = str(path)
    tmp = path.with_suffix('.json.tmp')
    tmp.write_text(json.dumps(message_to_ordereddict(result)))
    tmp.replace(path)


def list_records(record_dir: str) -> list:
    """Return (sweep_id, label, point count) for each record, newest first."""
    out = []
    for path in sorted(Path(record_dir).glob('*.json'), reverse=True):
        try:
            d = json.loads(path.read_text())
        except (OSError, ValueError):
            continue
        if not isinstance(d, dict) or 'sweep_id' not in d:
            # other JSON kept with the records, e.g. a summary
            continue
        out.append((path.stem, d.get('label', ''), len(d.get('points', []))))
    return out


def _message_type(type_name: str):
    """Return the message class of a field type such as 'ateam_calibration_msgs/TuningPoint'."""
    pkg, slash, name = type_name.partition('/')
    return get_message(f'{pkg}/msg/{name}') if slash else None


def _known_fields(d: dict, msg_class, path: str, dropped: list) -> dict:
    """Return d without the fields msg_class does not have, recursively."""
    fields = msg_class.get_fields_and_field_types()
    out = {}
    for key, value in d.items():
        if key not in fields:
            if path + key not in dropped:
                dropped.append(path + key)
            continue
        element = fields[key].removeprefix('sequence<').removesuffix('>')
        sub = _message_type(element.split('[')[0])
        if sub is not None and isinstance(value, dict):
            value = _known_fields(value, sub, f'{path}{key}.', dropped)
        elif sub is not None and isinstance(value, list):
            value = [_known_fields(v, sub, f'{path}{key}[].', dropped) for v in value]
        out[key] = value
    return out


def load(record_dir: str, sweep_id: str):
    """
    Load a record as a SweepResult, and list the fields it had that the messages no longer have.

    Records outlive message changes (fall_tau_ms, say), so those fields are dropped, not refused.
    """
    d = json.loads(path_for(record_dir, sweep_id).read_text())
    dropped = []
    msg = SweepResult()
    set_message_fields(msg, _known_fields(d, SweepResult, '', dropped))
    return msg, dropped
