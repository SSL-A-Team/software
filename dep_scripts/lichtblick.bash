#! /usr/bin/env bash

# Lichtblick shows the ateam_calibration_gui panels. It is not in apt or rosdep,
# so this installs its release .deb. Keep the version in step with the panels'
# @lichtblick/suite.

set -e

VERSION="1.32.1"

# CI only builds the panels, which needs no app
if [ -n "${CI:-}" ]; then
    echo "CI: skipping Lichtblick."
    exit 0
fi

installed=$(dpkg-query -W -f='${Version}' lichtblick 2>/dev/null || true)
if [ -n "$installed" ] && dpkg --compare-versions "$installed" ge "$VERSION"; then
    echo "Lichtblick $installed already installed."
    exit 0
fi

echo "Installing Lichtblick $VERSION..."

sudo apt install -y curl

arch=$(dpkg --print-architecture)
deb="lichtblick-${VERSION}-linux-${arch}.deb"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
curl -fL -o "$tmp/$deb" "https://github.com/lichtblick-suite/lichtblick/releases/download/v${VERSION}/$deb"
# apt reads local files as its own user
chmod 755 "$tmp"
sudo apt install -y "$tmp/$deb"

echo "Lichtblick installed."
