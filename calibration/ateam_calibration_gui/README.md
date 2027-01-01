# ateam_calibration_gui

Lichtblick panels and layouts for calibration, and launch files that start
them with everything they need. First: wheel current loop tuning.

## Launch

One command starts the whole bench session:

    ros2 launch ateam_calibration_gui wheel_tuning.launch.py

| Started | From | Role |
|---|---|---|
| USB bridge | `ateam_bringup bench_usb.launch.py` | talks to the robot on `/dev/ateam_bench`, publishes its telemetry, serves the firmware parameter services |
| `wheel_tuning` node | the same | plans and runs sweeps, analyses them, saves records |
| `foxglove_bridge` | the same | `ws://localhost:8765`, localhost only, since clients can start sweeps |
| Lichtblick | this package | opens on the `wheel_tuning` layout with the panel installed, already connected |

Closing Lichtblick stops everything.

Before it, flash the robot on USB with the bench image, from the firmware
repo:

    make control-board--bench-wheel-torque--run

Other commands:

| Command | When |
|---|---|
| `ros2 launch ateam_bringup bench_usb.launch.py` | The same without Lichtblick: scripting, or Lichtblick on another machine (with `foxglove_address:=0.0.0.0`) |
| `ros2 launch ateam_bringup bench_usb.launch.py tuning:=false foxglove:=false` | The USB bridge alone |

Arguments of `wheel_tuning.launch.py`. The `bench_usb` ones pass through.

| Argument | Default | |
|---|---|---|
| `usb_port` | `/dev/ateam_bench` | the robot's USB serial port |
| `usb_robot_id` | `-1` | take the robot's id from its hello |
| `foxglove_port` | `8765` | also the port Lichtblick connects to |
| `foxglove_address` | `127.0.0.1` | |
| `lichtblick_bin` | `lichtblick` | the Lichtblick executable (1.32 or newer) |

Lichtblick runs from its own profile in `~/.local/state/ateam/lichtblick_wheel_tuning`
(`$XDG_STATE_HOME/ateam`), rebuilt from this package every launch. Your
own Lichtblick settings are left alone, and layout changes made in that
window are not kept: change `layouts/` here instead. Lichtblick opens its
left sidebar the first time; close it (press `[`) and it stays closed, since
the profile's local storage is the one thing kept.

How to run a sweep and read the results: `calibration/ateam_calibration/README.md`.

## Contents

| Path | |
|---|---|
| `extensions/wheel_tuning` | the Wheel Tuning panel (TypeScript); its README covers the panel itself |
| `layouts/wheel_tuning.json` | the panel alone, full window |
| `launch/wheel_tuning.launch.py` | the one-command launch |

## Build

    colcon build --packages-up-to ateam_calibration_gui

`./install_dependencies.bash` at the repo root installs what this needs,
including Lichtblick. Opening the robot's USB port also needs the udev rule from
the firmware repo (`util/udev_setup.bash`).

The build runs `npm ci` (which needs network access) and the extension's
production build, and installs the result. For the panel alone, `npm run
typecheck` in `extensions/wheel_tuning`.

To add an extension, put it under `extensions/`, repeat the extension block in
`CMakeLists.txt` for it (each block builds the one named by `EXT_NAME`), and
add it to `EXTENSIONS` in the launch file. A layout under `layouts/` is
available in Lichtblick by its file name. A layout refers to a panel as
`<displayName>.<panel name>!<id>`.
