#! /usr/bin/env bash

set -e

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" &> /dev/null && pwd)

source /opt/ros/jazzy/setup.bash
pushd $SCRIPT_DIR/..
rosdep update --rosdistro=jazzy
rosdep install --from-paths . --ignore-src -y --skip-keys=ament_cargo
popd
