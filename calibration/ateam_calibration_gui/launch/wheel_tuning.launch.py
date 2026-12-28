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

"""Wheel current loop tuning on the bench, with Lichtblick, in one command.

  ros2 launch ateam_calibration_gui wheel_tuning.launch.py

Starts everything bench_usb.launch.py does (radio bridge USB link, the
wheel_tuning node, foxglove_bridge; its arguments pass through, e.g.
usb_port:=/dev/ttyACM0), then opens Lichtblick with the wheel tuning panel
installed, the wheel_tuning layout selected and a connection to
foxglove_bridge. Closing Lichtblick stops the launch.

Lichtblick runs from its own profile under $XDG_STATE_HOME/ateam (default
~/.local/state/ateam), which is rebuilt from this package on every launch, so
it always has this package's panel and layout and leaves your own Lichtblick
settings alone. Changes made to the layout in that window are not kept.
"""

import json
import os
import shutil
from pathlib import Path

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
    state = os.environ.get('XDG_STATE_HOME') or os.path.join(Path.home(), '.local', 'state')
    return Path(state) / 'ateam' / 'lichtblick_wheel_tuning'


def build_profile(share: Path, profile: Path) -> None:
    """A fresh Lichtblick home with this package's extensions and layouts."""
    shutil.rmtree(profile, ignore_errors=True)
    suite = profile / 'home' / '.lichtblick-suite'
    for name in EXTENSIONS:
        src = share / 'extensions' / name
        pkg = json.loads((src / 'package.json').read_text())
        # the directory name `lichtblick-extension install` uses
        shutil.copytree(src, suite / 'extensions' / f"{pkg['publisher']}.{pkg['name']}-{pkg['version']}")
    shutil.copytree(share / 'layouts', suite / 'layouts')


def lichtblick(context):
    share = Path(get_package_share_directory('ateam_calibration_gui'))
    profile = profile_dir()
    build_profile(share, profile)

    port = LaunchConfiguration('foxglove_port').perform(context)
    env = dict(os.environ)
    # Lichtblick keeps its layout store and settings under the config dir;
    # its own one, so the layout is imported fresh every launch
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
    bench = os.path.join(get_package_share_directory('ateam_bringup'), 'launch',
                         'bench_usb.launch.py')
    return launch.LaunchDescription([
        DeclareLaunchArgument('lichtblick_bin', default_value='lichtblick'),
        DeclareLaunchArgument('foxglove_port', default_value='8765'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(bench)),
        OpaqueFunction(function=lichtblick),
    ])
