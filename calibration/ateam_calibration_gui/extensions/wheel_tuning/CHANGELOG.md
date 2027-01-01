# Changelog

## 0.6.0

- Layout tidied: the sweep form shows the essentials and puts the rest under
  advanced; saved sweeps start closed, and the saved list loads by itself.
- The gain converter is gone; Check plan shows the same values.
- The results table shows the main metrics, with an "all columns" toggle.
- The results table is on the left under the sweep form, leaving the right
  side to plots; the other plots are in tabs under the step response.
- The header and STOP stay on screen while the panel scrolls.
- The live current plot clears when the telemetry stops.
- Shows why the USB bridge is ignoring the robot (packet version mismatch), says
  when the wheel_tuning node is not up, and words the unavailable service error
  plainly.
- Colours follow Lichtblick's light and dark themes; text boxes, drop downs and
  buttons share one height and fill their row.
- Advanced has a motor list that loads the model L and R (Nanotec DF45 50 W).
- Phase margins, Kp and PI zeros also take start:stop:step ranges.
- The form shows the model's phase margin formula, and what the entered phase
  margins are as Kp at each filter length (or Kp as phase margins). The sweep summary's Kp axis
  also reads as model crossover, in place of a separate choice.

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
