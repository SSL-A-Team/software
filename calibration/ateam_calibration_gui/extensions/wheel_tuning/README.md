# Wheel tuning panel (Lichtblick)

A Lichtblick panel for the wheel current loop tuning sweeps run by the
`wheel_tuning` node (`ateam_calibration`). It sets up a
sweep of current loop constants and filter lengths in physical units, shows
the fixed point values, the firmware bounds and the model's crossover and
phase margin before anything runs, runs and stops the sweep, and plots the
results: averaged step responses, hold spectra, a metrics table, and any
metric across the sweep per filter length against the model.

The panel only displays and calls services; the node does all conversion,
bounds checking and analysis.

**Full guide** (setup, safety, sweep fields, what each metric means, its
limits, putting constants into firmware, results so far): `README.md` in
the `calibration/ateam_calibration` package.

## Run

On the bench machine, with the robot on USB running `bench-wheel-torque`:

    ros2 launch ateam_calibration_gui wheel_tuning.launch.py

This starts everything `ateam_bringup bench_usb.launch.py` does (the USB
bridge, the `wheel_tuning` node and `foxglove_bridge` on
`ws://localhost:8765`, localhost only since clients can start sweeps) and
opens Lichtblick with this panel, connected. Its arguments pass through, e.g.
`usb_port:=/dev/ttyACM0`. Closing Lichtblick stops the launch.

That Lichtblick window runs from its own profile, rebuilt every launch, so
layout changes made there are not kept; change `layouts/wheel_tuning.json`
in the package instead.

## Using it

1. Pick the wheel and whether to lock commutation (locked: the rotor holds
   still, up to 2400 mA, and above 800 mA every point needs a hold so the
   node can watch the winding resistance for heating; free: up to 400 mA
   and the wheel will spin). A step base above 0 steps between the base and
   the setpoint instead of from off, and measures the falling step too.
2. Choose filter lengths and gains: either model phase margin targets (the
   node computes Kp per filter length) or a Kp grid. Both, and the PI zeros,
   take a list (`45, 55, 65`) or a Python-style range (`30:60:5` is 30 to 55;
   the stop is excluded). **advanced** holds the
   step and hold timing, repeats, PI zeros (default: the model's R/L pole),
   abort limits and model parameters. **Load motor constants** fills the
   model L and R for a known motor.
3. **Check plan** dry runs it on the node: the plan table lists every point
   with its fixed point values and model figures, and points outside the
   firmware bounds as skipped.
4. Tick the confirmation and **Run sweep**. **STOP** is always available and
   puts the bench in mode OFF.
5. Click result rows to overlay their step responses and spectra. **all
   columns** shows every metric; the tabs below compare a metric across the
   sweep and show the hold spectrum and falling step.

Sweeps save on the node (`~/ateam_calibration/wheel_tuning/*.json`) and can be
reloaded from **Saved sweeps**.

## Build

colcon builds and installs it with the package (it runs `npm ci` and a
production build). To work on it on its own:

    npm install
    npm run typecheck
    npm run package          # ateam-wheel-tuning-<version>.foxe, for another Lichtblick
