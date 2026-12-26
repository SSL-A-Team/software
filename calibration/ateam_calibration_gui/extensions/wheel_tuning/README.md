# Wheel tuning panel (Lichtblick)

A Lichtblick panel for the wheel current loop tuning sweeps run by the
`wheel_tuning` node (`ateam_calibration` in the software repo). It sets up a
sweep of current loop constants and filter lengths in physical units, shows
the fixed point values, the firmware bounds and the model's crossover and
phase margin before anything runs, runs and stops the sweep, and plots the
results: averaged step responses, hold spectra, a metrics table, and any
metric across the sweep per filter length against the model.

The panel only displays and calls services; the node does all conversion,
bounds checking and analysis.

**Full guide** (setup, safety, sweep fields, what each metric means, its
limits, putting constants into firmware, results so far): `README.md` in
the software repo's `calibration/ateam_calibration` package.

## Run

On the bench machine, with the robot on USB running `bench-wheel-torque`:

    ros2 launch ateam_bringup bench_usb.launch.py

This starts the radio bridge's USB link, the `wheel_tuning` node and
`foxglove_bridge` on `ws://localhost:8765` (localhost only, since clients can
start sweeps; `foxglove_address:=0.0.0.0` opens it).

In Lichtblick: open a connection to `ws://localhost:8765` (Foxglove WebSocket),
then add the **Wheel Tuning** panel.

## Using it

1. Pick the wheel and whether to lock commutation (locked: the rotor holds
   still, up to 2400 mA, and above 800 mA every point needs a hold so the
   node can watch the winding resistance for heating; free: up to 400 mA
   and the wheel will spin). A step base above 0 steps between the base and
   the setpoint instead of from off, and measures the falling step too.
2. Choose filter lengths and gains: either model phase margin targets (the
   node computes Kp per filter length) or a Kp grid; PI zeros default to the
   model's R/L pole.
3. **Check plan** dry runs it on the node: the plan table lists every point
   with its fixed point values and model figures, and points outside the
   firmware bounds as skipped.
4. Tick the confirmation and **Run sweep**. **STOP** is always available and
   puts the bench in mode OFF.
5. Click result rows to overlay their step responses and spectra; use the
   lower plot to compare a metric across the sweep.

Sweeps save on the node (`~/ateam_calibration/wheel_tuning/*.json`) and can be
reloaded from **Saved sweeps**.

## Build and install

    npm install
    npm run package          # ateam-wheel-tuning-<version>.foxe
    npm run local-install    # into ~/.lichtblick-suite/extensions

Or drag the `.foxe` onto the Lichtblick window.
