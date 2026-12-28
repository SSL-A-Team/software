# ateam_controls

ROS packaging for the [controls](https://github.com/SSL-A-Team/controls)
repository, which is the `controls/` submodule here. It installs:

| What | For | Used by |
|---|---|---|
| `ateam_controls_c` (Rust, C headers from `controls/ateam-controls-c/include`) | the motion control algorithms shared with the robot firmware | `ateam_kenobi`, `ateam_path_planning` |
| `ateam_controls_cpp` (`include/ateam_controls_cpp`) | C++ helpers on top: `predict.hpp`, `exceptions.hpp` | the same |
| `ateam_controls_analysis` (Python, from `controls/python`) | ROS-free analysis: the wheel current loop model and step response analysis | `ateam_calibration` |

## Build

    colcon build --packages-up-to ateam_controls

Needs Rust (`cargo` on `PATH`) for the controls crate.

## Use

C++: `find_package(ateam_controls REQUIRED)` and add `ateam_controls` to
`ament_target_dependencies`, as `ateam_kenobi` and `ateam_path_planning` do.

Python, from any ROS node or script once the workspace is sourced:

```python
from ateam_controls_analysis import current_loop as cl
from ateam_controls_analysis import step_analysis as sa

model = cl.Model()                                   # DF45 defaults, 0.33 mH, 0.88 ohm
kp = model.kp_for_phase_margin(65, filter_len=8)     # V/A
raw = cl.gains_from(kp, 0.0, 8, model)               # firmware fixed point, zero on R/L
print(raw, raw.bounds_error() or 'in bounds')
```

There are no launch files here. The tools that use the analysis package:

| Command | What it does |
|---|---|
| `ros2 launch ateam_calibration_gui wheel_tuning.launch.py` | Wheel current loop tuning on the bench, with the Lichtblick panel; see `calibration/ateam_calibration_gui` |
| `ros2 launch ateam_bringup bench_usb.launch.py` | The same without Lichtblick |

## Changing it

Code changes go in the controls repository, then bump the submodule here.
The analysis package has its own tests there (`cd controls && uv sync && uv run
pytest`). It must not import ROS, and must run on Jazzy's numpy 1.26.
