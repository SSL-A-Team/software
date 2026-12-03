#! /usr/bin/env bash

# Prefer using rosdep for dependencies available via that tool

set -e

echo "Installing APT dependencies..."

sudo apt update
sudo apt upgrade -y

sudo apt install -y python3-colcon-cargo python3-clang python3-pip net-tools

echo "APT dependencies installed."
