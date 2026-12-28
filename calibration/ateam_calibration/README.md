# Wheel current loop tuning

Bench tool for tuning the motor controllers' current loop: the PI constants
and the length of the moving-average filter the loop runs on. It runs a sweep
of constants on one wheel of a robot connected over USB, measures the step
response and the noise at each point, and shows the results in Lichtblick.

Use it when changing the wheel-torque motor image's current loop, after a
hardware change that could move the coil's inductance or resistance (motor,
gearbox, driver board), or to check a robot whose wheels sound or behave
differently.

## Contents

- [How it fits together](#how-it-fits-together)
- [One-time setup](#one-time-setup)
- [Starting a bench session](#starting-a-bench-session)
- [Running a sweep](#running-a-sweep)
- [Reading the results](#reading-the-results)
- [Putting constants into firmware](#putting-constants-into-firmware)
- [Results so far](#results-so-far)
- [Scripting without the panel](#scripting-without-the-panel)
- [Troubleshooting](#troubleshooting)

## How it fits together

| Piece | Where | Role |
|---|---|---|
| `bench-wheel-torque` control board image | firmware repo, `control-board/src/bin/bench-wheel-torque` | Streams telemetry over USB at 1 kHz, runs step and hold profiles on a wheel, takes parameter writes. Embeds and flashes the `wheel-torque` motor image. |
| USB bridge (`usb_bridge_node`) | `radio/ateam_radio_bridge` | Talks to the robot over `/dev/ateam_bench` and publishes the usual `/robot_feedback/...` topics, plus `/robot_feedback/bench/robotN`. Serves `/set_firmware_param` and `/get_firmware_param`. |
| `wheel_tuning` node | this package | Plans and runs sweeps, analyses each point, saves records. `sweep.py` plans and runs a sweep and owns its guards, with no rclpy (its tests run it against a fake bench); `bench_client.py` is the bench over ROS; `bench.py` the bench protocol; `records.py` the files; `wheel_tuning_node.py` the topics and services. |
| `foxglove_bridge` | ROS package | Lets Lichtblick subscribe to topics and call the node's services. |
| Wheel Tuning panel | controls repo, `analysis/lichtblick/wheel_tuning_extension` | Sets up and runs sweeps, plots results. |

`ateam_bringup/launch/bench_usb.launch.py` starts the bridge, the node and
`foxglove_bridge` together.

All fixed-point conversion, bounds checking and analysis happen in the node.
The panel only displays and calls services, so the same numbers come out of a
script or `ros2 service call`.

## One-time setup

1. **udev rules.** The firmware repo's `util/setup.bash` installs them (see
   `SETUP.md` there). You need `50-ateam-control-board.rules`: it gives you the
   control board's USB serial port, links it at `/dev/ateam_bench` and keeps
   ModemManager off it. Check with `ls -l /dev/ateam_bench` with a board
   plugged in.
2. **foxglove_bridge.** `sudo apt install ros-jazzy-foxglove-bridge`.
3. **Build the workspace** as usual (`colcon build`). The packages involved
   are `ateam_radio_bridge`, `ateam_radio_msgs`, `ateam_msgs`,
   `ateam_calibration`, `ateam_calibration_msgs` and `ateam_bringup`.
4. **Lichtblick 1.32 or later.** Older versions can't connect to
   foxglove_bridge 3.x.
5. **The panel.** In the controls repo:

   ```
   cd analysis/lichtblick/wheel_tuning_extension
   npm install
   npm run package        # writes ateam.ateam-wheel-tuning-<version>.foxe
   ```

   Drag the `.foxe` onto the Lichtblick window, or run `npm run local-install`.
   When updating, uninstall the old version under Extensions first if the
   panel doesn't change.

## Starting a bench session

1. Put the robot on the stand with the wheels clear. Connect the control
   board over USB and an ST-Link for flashing.
2. Flash the bench image from the firmware repo:

   ```
   make control-board--bench-wheel-torque--run
   ```

   This builds the motor images too. On boot the control board flashes the
   `wheel-torque` image into all four motors (about 5 s each), then streams
   telemetry. Leave it running; it prints the log over RTT.
3. Start the stack from the software workspace:

   ```
   ros2 launch ateam_bringup bench_usb.launch.py
   ```

   The bridge logs `USB link: robot N on /dev/ateam_bench` once the robot
   says hello. If it reports a hash mismatch, the bench image was built
   against a different packet definition from the workspace; rebuild
   whichever is older.
4. In Lichtblick choose **Open connection → Foxglove WebSocket**,
   `ws://localhost:8765`, then add the **wheel-tuning** panel.
   The panel's top bar should show the robot number and **telemetry ok**,
   and the live trace should be moving.

`foxglove_bridge` only listens on 127.0.0.1, because anyone connected can
start a sweep and drive the motors. To view from another machine, use an SSH
tunnel (`ssh -L 8765:localhost:8765 bench-host`) rather than
`foxglove_address:=0.0.0.0`.

Launch arguments: `usb_port` (default `/dev/ateam_bench`), `usb_robot_id`
(default -1: take the robot's id from its hello), `tuning`, `foxglove`
(both default true), `foxglove_port` (8765), `foxglove_address` (127.0.0.1).

## Running a sweep

### Safety

- **Lock the rotor for anything above 400 mA.** With the rotor free, a
  current step spins the wheel up; the node refuses free setpoints above
  400 mA. With **rotor: locked, hall N**, the motor holds commutation on one
  step, the rotor aligns and stays still, and steps up to 2400 mA (the DF45's
  continuous rating) are allowed.
  On this stand the load is very low, so keep free-running sweeps at or below
  about 400 mA. Ask someone to hold or stall a wheel before going higher.
- **Heating, locked above 800 mA.** A locked step heats two phases
  continuously (1.5x the per-phase heating of normal running), so above
  800 mA every point must have a hold of at least 100 ms. The hold measures
  the loop resistance (commanded voltage over current); the node compares
  each point's with the sweep's first and stops the sweep if it has risen
  more than 10 %. Copper gains about 0.39 % per °C, so that is roughly 25 °C
  of winding heating. The first point is the reference, so start a high
  current sweep with the motor cool. Use **rest ms** to cool between points.
- The board disarms on any motor error on the wheel under test, and the
  node then aborts the sweep. The node aborts on what the board doesn't
  check: the speed limit (default 10 rad/s locked, 150 rad/s free), a lost
  commutation lock, or more than 1.5 × the setpoint for 3 frames. An abort
  turns the bench off at once.
- **STOP** in the panel's top bar is always live. It turns the bench off and
  then restores the wheel's constants.
- The board itself caps a locked arm at 10 s, and the node keeps each arm
  shorter than that (9 s locked, 30 s free).
- Each limit has one owner. The board owns the setpoint ceilings, the armed
  time, and disarming on a motor error or a lost host. The node owns speed,
  sustained current, the lock, and heating. The node checks a config against
  the board's limits only to say why it won't run.
- At the end of a sweep, or after a stop or abort, the node turns the bench
  off, writes back the constants the wheel had before the sweep (unless
  **restore** is unticked) and releases the lock.

### Setting it up

| Field | Meaning |
|---|---|
| robot | Blank uses the robot on the USB link. |
| wheel | FL, BL, BR, FR. |
| rotor | free, or locked on hall code 1..6. Locked sweeps first align the rotor for 1 s at 300 mA with gentle constants. |
| setpoint mA | Step top. Max 400 free, 2400 locked. |
| step base mA | Step bottom, run by the bench's step train. 0 (the default) steps from off. Above 0 the falling step is the loop pulling the current down to the base rather than the output turning off, and the falls are measured too. The train runs one extra period with a base, since its first rise starts from 0. |
| step period ms | Each step is on for the first half of the period and off (or at the base) for the second. Keep the on time comfortably longer than the slowest settling you expect; 20 ms (10 ms on) suits everything so far. Must be even. |
| steps | Steps per point. They are averaged sample for sample, so 20 gives a clean trace. |
| hold ms | A hold at the setpoint after the steps, for noise, the spectrum and the loop resistance. 0 skips it, except locked above 800 mA, where at least 100 ms is required for the heating guard. The first 50 ms are dropped as settling. |
| rest ms | Off time between points, to let the motor cool. |
| repeats | Runs the whole plan this many times. The across-sweep plot shows the mean ± 1 sd over repeats. |
| filter N | Moving-average lengths to try (2, 4, 8, 16, 32). |
| gains | **Model phase margins**: for each N, the node picks the Kp that gives each phase margin under the model below. **Kp grid**: every Kp (V/A) with every PI zero. |
| PI zeros Hz | Where to put the PI zero (Ki = Kp × 2π × zero). Blank puts it on the coil's R/L pole, which cancels it (about 425 Hz). |
| limits, model, integrator | Abort current and speed (0 = defaults), model L and R (0 = 0.33 mH, 0.88 Ω), integrator limit in V (0 = full scale), anti-jitter band in mA. |
| restore | Put the wheel's original constants back at the end. |
| label | Free text saved with the record. |

**Check plan** asks the node for a dry run. The plan table lists every point
with its fixed-point kP/kI, the model's crossover frequency and phase margin,
and greys out points whose constants fall outside the firmware's bounds (kP
and kI 0..2048) with the reason. It also estimates the run time.
**Run sweep** stays disabled until the plan matches the current settings and
the "wheel is clear" box is ticked.

The **gain converter** turns a Kp in V/A and a zero in Hz into the exact
`MOTOR_CURRENT_PI` values, with the rounding error and the model's crossover
and phase margin, without running anything.

### The model

The node models the current loop as the coil (L, R) driven through the
loop's delay: half the filter's length plus 1.5 samples at 40 kHz. Raw
constants convert as Kp (V/A) = kP / 1024 × 2.8 and
Ki (V/(A·s)) = kI / 8192 × 40000 × 2.8. Code: `current_loop.py` in `ateam_controls_analysis` (controls repo, `python/`).

## Reading the results

### Metrics

Each point's step metrics come from its steps averaged sample for sample;
the hold metrics come from the hold.

| Column | Meaning |
|---|---|
| delay ms | From the start of the 1 ms sample block in which the motor applied the step to 10 % of the step. Includes where in that block the step landed (up to 1 ms, fixed for a boot), so compare delays only within one session. |
| rise ms | 10 % to 90 %. |
| BW Hz | 0.35 / rise: a first-order reading of the closed-loop bandwidth. |
| OS % | Overshoot. |
| PM (OS) | The phase margin a second-order loop with this overshoot would have. Compare with the model's phase margin; blank with no overshoot. |
| settle ms | From the 10 % crossing until it stays within 5 % of the step. Blank if it never settles inside the step. |
| sd 1ms | Standard deviation of 1 ms means during the hold: roughly the noise the velocity loop sees. |
| sd | Per 20 kHz sample. |
| ripple | The largest spectral peak above 20 Hz in the hold, amplitude @ frequency. |
| err mA | Hold mean minus setpoint. |
| R ohm | Commanded voltage / mean current in the hold. Only meaningful with the rotor locked: the loop resistance. |
| R +% | R against the sweep's first measured point; the heating guard stops the sweep above 10 % when locked above 800 mA. |
| fall ms | With a step base: 10 % to 90 % of the falling step. The controller only drives positive voltage, so a fall it cannot follow at 0 V is slew limited, set by the winding's L/R rather than the tuning; large locked falls at N = 8 reach that floor. Below about 7 duty counts (a low locked base) the loop's own reading is uncertain by tens of mA, so falls to such a base are indicative only. |

Rise and overshoot also carry the spread of single steps around the average
(± in the table).

### Plots

- **Live:** the selected robot's wheel current and setpoint, last 200 ms.
- **Step response:** the averaged step of every measured point, coloured by
  N. Click rows in the table to show only those (up to 8).
- **Falling step:** with a step base, the averaged fall, same selection.
- **Hold spectrum:** amplitude spectra of the holds, log axes, same
  selection.
- **Across the sweep:** any metric against Kp, the model's phase margin or
  its crossover frequency, one line per N. Two pairs have a dashed y = x line
  showing where the model expects the data: PM (OS) against model phase
  margin, and BW against model crossover.

### What the telemetry can't show

- **The samples are the filtered current the loop sees,** not the phase
  current. A moving average of N samples cancels completely at 40 kHz / N
  and its multiples, and attenuates strongly just below that. Oscillations
  near there are understated, possibly by 4–10×. The small-step limit cycles
  found so far sit at about 40 kHz / (N + 2), right in that region.
- **Small steps don't follow the model.** At 20 and 160 mA the loop is slower
  and rings differently than at 800 mA, at every N. Something in the plant
  is nonlinear at small currents. Tune for the step sizes that matter and
  check small ones before deciding.
- Step timing uses the motor's echo of the setpoint it applied. The motor
  reports the last completed 1 ms block of samples, so the step appears one
  frame after its echo; the analysis accounts for this.

### Records

Every sweep is saved after each point to
`~/ateam_calibration/wheel_tuning/<YYYYmmdd-HHMMSS>_r<robot>_<wheel>.json`:
the full config, the wheel's original constants, and every point with its
constants, model figures, metrics, averaged step trace and spectrum. Missing
values are written as `NaN`. **Saved sweeps → Refresh → Load** in the panel
shows any of them again. Loading skips fields the messages no longer have
(the node logs which), so older records still load; other JSON files kept in
the folder are left out of the list.

## Putting constants into firmware

- **To try constants on a running robot** without reflashing, write
  `MOTOR_CURRENT_PI` with `[wheel, kP, kI, ilim, anti_jitter, filter_len]`
  through `/set_firmware_param`. The bench must be off (mode OFF) first, or
  the write is refused as not allowed. The values last until the motor
  resets.
- **To change the defaults,** edit the `motor_current_pi_constants` block
  and `WHEEL_TORQUE_CURRENT_FILTER_LEN` in
  `motor-controller/bin/wheel-torque/main.c` in the firmware repo. Use the
  plan table or the gain converter for the exact values. This changes match
  behaviour, so it needs its own PR. The shared
  `CCM_CURRENT_FILTER_LEN_DEFAULT` (32) also applies to the wheel and
  dribbler images; leave it alone unless you mean to change those too.
- After flashing, confirm all four wheels by reading `MOTOR_CURRENT_PI` with
  `data: [wheel]`, then run a short locked check at the setpoints you care
  about.

## Results so far

All on robot 1, FL, rotor locked on hall 1, 20 ms period, 20 steps.

| Sweep | Steps | What it covered |
|---|---|---|
| `20261220-222428_r1_FL` | 800 mA | N = 32/16/8/4/2 × model PM 30/45/60, 10 repeats |
| `20261220-222939_r1_FL` | 160 mA | same plan, 1 repeat |
| `20261220-223104_r1_FL` | 20 mA | same plan, 1 repeat |
| `20261220-224433_r1_FL` | 800 mA | N=16 421/225 check after flashing the new default, 3 repeats |
| `20261220-224440_r1_FL` | 160 mA | same check |

Findings:

- At 800 mA the model holds: for N = 32, 16 and 8 the phase margin from
  overshoot was within about 3° of target at 45° and 60°. Repeats were
  tight (overshoot sd under 1 %).
- N = 4 and N = 2 ring at 6–10 kHz on 160 mA steps, and overshoot 56–79 %
  on 20 mA steps. Not usable.
- N = 8 was the fastest clean option at 800 mA, but at 45° it rang at 4 kHz
  on 160 mA steps.
- N = 16 was the most consistent across 20, 160 and 800 mA.

Decision: the `wheel-torque` image now boots with **N = 16, kP 421 / kI 225**
(1.15 V/A, zero at 425 Hz, model phase margin 45°). Measured after flashing:
800 mA steps rise in 0.35 ms with 24 % overshoot and settle in 1.05 ms;
160 mA steps rise in 1.2 ms with 2–3 % overshoot and settle in 1.5 ms. The
previous default, kP 1014 / kI 435 at N = 32, is far past unstable under
the model.

Open questions:

- The real amplitude of the 2.2 kHz ripple at small currents with N = 16
  (estimated around 40 mA peak at 160 mA; measured through the filter as
  6 mA).
- Why small steps behave differently from the model.
- Only FL on one robot has been swept.

## Scripting without the panel

The node runs as `/wheel_tuning`.

| Name | Type | Use |
|---|---|---|
| `~/start_sweep` | `ateam_calibration_msgs/srv/StartSweep` | `{config: SweepConfig, dry_run: bool}`. Returns the plan, point count, skipped count and estimated duration. |
| `~/stop` | `std_srvs/srv/Trigger` | Stops a running sweep and leaves the bench off. |
| `~/preview_gains` | `ateam_calibration_msgs/srv/PreviewGains` | The gain converter. |
| `~/list_sweeps`, `~/load_sweep` | `ateam_calibration_msgs/srv/ListSweeps`, `LoadSweep` | Saved records; loading republishes on `~/sweep`. |
| `~/status` | `SweepStatus`, 10 Hz | State, phase, progress, whether telemetry is arriving. |
| `~/sweep` | `SweepResult`, latched | The current or last loaded sweep, republished after each point. |
| `~/live` | `LiveTrace`, 10 Hz | Last 200 ms of the active wheel. |

Example: a dry run of the locked N=16 check.

```
ros2 service call /wheel_tuning/start_sweep ateam_calibration_msgs/srv/StartSweep \
  "{dry_run: true, config: {robot_id: 1, wheel: 0, commutation_lock_hall: 1,
    setpoint_ma: 800.0, step_period_ms: 20, step_cycles: 20, hold_ms: 300,
    rest_ms: 500, repeats: 3, filter_lens: [16], gain_mode: 0,
    phase_margin_deg: [45.0], restore_gains: true, label: 'N16 check'}}"
```

Fields left out default to 0 or empty, which means "use the default" for the
model, limits and abort thresholds.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| Panel says the data source can't call services | Connected to a bag or another source, not foxglove_bridge, or Lichtblick older than 1.32. |
| Lichtblick won't connect | The launch isn't running, or Lichtblick isn't on the same machine (the bridge only listens on localhost). Check `ss -ltn \| grep 8765`. |
| Telemetry shows "none" | Bench image not running, wrong `/dev/ateam_bench`, or a hash mismatch in the bridge log. |
| Start refused: "no telemetry from robot N" | As above, or the robot number doesn't match the robot on USB. |
| A point fails with "no complete steps" | Its reason gives frames captured against expected. Few frames: telemetry is being lost (check the bridge's link status for gaps). Enough frames: the step period may be too short for the response. |
| A point says "the motor limited the step to … mA" | The motor clamped the request (2400 mA lock limit or current limits); metrics are for the level it actually ran. |
| Parameter writes refused as not allowed | The bench is armed or in current mode. Writes need it off; the node does this itself, but manual writes don't. |
| Sweep aborted on speed with the rotor locked | The rotor slipped out of the lock: the step was too large for the hall position, or the alignment didn't seat. Try another hall code. |
