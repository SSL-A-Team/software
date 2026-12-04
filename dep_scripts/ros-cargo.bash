#! /usr/bin/env bash

# These dependencies are needed to support
# pure-rust packages built with cargo driven by colcon

set -e

echo "Installing ROS2 cargo package dependencies..."

sudo apt install -y python3-colcon-cargo python3-pip

python3 -m pip install --user --break-system-packages colcon-ros-cargo

cargo install cargo-ament-build

echo "ROS2 cargo package dependencies installed."
