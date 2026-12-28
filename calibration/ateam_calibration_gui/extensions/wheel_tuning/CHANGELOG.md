# Changelog

## 0.5.0

- Moved from the controls repo to the software repo's ateam_calibration_gui
  package, which installs it and the wheel tuning layout and launches
  Lichtblick with both (`ros2 launch ateam_calibration_gui wheel_tuning.launch.py`).
- Defaults: filter N 16 and 8, phase margin targets 45, 55 and 65 deg.
- The results table marks the match image's tuning (N 8, kP 421 / kI 225).

## 0.3.0

- Step base field: above 0 the bench's step train steps between the base and
  the setpoint, and the falling step gets its own plot and metrics (fall
  10-90, in the table and the across-sweep plot).
- Locked setpoints up to 2400 mA; above 800 mA the panel notes the winding
  resistance guard, and the table shows each point's resistance rise.

## 0.2.1

- Step times are from the motor applying the step (the node now aligns on
  the motor's echoed setpoint).

## 0.2.0

- Across-sweep plot groups repeats: mean with a 1 sd error bar, count in the
  hover readout. Results table shows the repeat.
- Step response and spectrum plots show every measured point until rows are
  picked.

## 0.1.0

- Wheel current loop tuning panel: sweep setup with plan preview, run and
  stop, gain converter, results table, step response, spectrum and
  across-sweep plots, saved sweeps.
