#! /usr/bin/env bash

set -e

echo "Installing pip dependencies..."

python3 -m pip install --user --break-system-packages colcon-ros-cargo

echo "pip dependencies installed."
