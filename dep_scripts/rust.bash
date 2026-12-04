#! /usr/bin/env bash

set -e

if command -v rustc &> /dev/null; then
    echo "Rust already installed."
else
    echo "Installing Rust..."

    curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y
    source $HOME/.cargo/env

    echo "Rust installed."
fi

echo "Installing Rust components..."

rustup component add rustfmt

echo "Rust components installed."
