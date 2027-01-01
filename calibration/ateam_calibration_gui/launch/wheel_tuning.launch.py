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

"""
Wheel current loop tuning on the bench, with Lichtblick, in one command.

  ros2 launch ateam_calibration_gui wheel_tuning.launch.py

Runs bench_usb.launch.py (its arguments pass through, e.g.
usb_port:=/dev/ttyACM0) and opens Lichtblick on foxglove_bridge with the
panel and layout. Closing Lichtblick stops the launch.

Lichtblick uses its own profile under $XDG_STATE_HOME/ateam, rebuilt every
launch, so your own settings are untouched and layout changes are not kept.
Window choices such as a closed sidebar are.
"""

import json
import os
from pathlib import Path
import shutil

from ament_index_python.packages import get_package_share_directory

import launch
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

LAYOUT = 'wheel_tuning'
EXTENSIONS = ('wheel_tuning',)


def profile_dir() -> Path:
    state = os.environ.get('XDG_STATE_HOME') or Path.home() / '.local' / 'state'
    return Path(state) / 'ateam' / 'lichtblick_wheel_tuning'


def build_profile(share: Path, profile: Path) -> None:
    """
    Make a fresh Lichtblick home with this package's extensions and layouts.

    Only Lichtblick's local storage is kept between launches: it holds window
    choices such as whether the sidebar is closed.
    """
    # the app's data, under the XDG_CONFIG_HOME set below
    app = profile / 'config' / 'Lichtblick'
    shutil.rmtree(profile / 'home', ignore_errors=True)
    if app.is_dir():
        for entry in app.iterdir():
            if entry.name == 'Local Storage':
                continue
            if entry.is_dir() and not entry.is_symlink():
                shutil.rmtree(entry, ignore_errors=True)
            else:
                entry.unlink()
    suite = profile / 'home' / '.lichtblick-suite'
    for name in EXTENSIONS:
        src = share / 'extensions' / name
        pkg = json.loads((src / 'package.json').read_text())
        # the directory name `lichtblick-extension install` uses
        installed = f"{pkg['publisher']}.{pkg['name']}-{pkg['version']}"
        shutil.copytree(src, suite / 'extensions' / installed)
    shutil.copytree(share / 'layouts', suite / 'layouts')


def lichtblick(context):
    share = Path(get_package_share_directory('ateam_calibration_gui'))
    profile = profile_dir()
    build_profile(share, profile)

    port = LaunchConfiguration('foxglove_port').perform(context)
    env = dict(os.environ)
    # its own layout store and settings too
    env['XDG_CONFIG_HOME'] = str(profile / 'config')
    proc = ExecuteProcess(
        cmd=[
            LaunchConfiguration('lichtblick_bin').perform(context),
            f"--home-dir={profile / 'home'}",
            f'--defaultLayout={LAYOUT}',
            f'lichtblick://open?ds=foxglove-websocket&ds.url=ws://localhost:{port}',
        ],
        env=env,
        name='lichtblick',
        output='log',
    )
    return [
        proc,
        RegisterEventHandler(OnProcessExit(
            target_action=proc,
            on_exit=[EmitEvent(event=Shutdown(reason='Lichtblick closed'))],
        )),
    ]


def generate_launch_description():
    bench = Path(get_package_share_directory('ateam_bringup')) / 'launch' / 'bench_usb.launch.py'
    return launch.LaunchDescription([
        DeclareLaunchArgument('lichtblick_bin', default_value='lichtblick'),
        DeclareLaunchArgument('foxglove_port', default_value='8765'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bench))),
        OpaqueFunction(function=lichtblick),
    ])
