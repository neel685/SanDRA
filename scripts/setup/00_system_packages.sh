#!/usr/bin/env bash
# Step 0: system packages (Ubuntu 22.04 / WSL2 Ubuntu 22.04). Needs sudo.
#
# These are the packages the C++ dependencies (Spot LTL library,
# commonroad-reach-semantic, SPOT/sonia) compile against. g++-10 is required:
# the CommonRoad C++ code does not build with newer default compilers.
set -euo pipefail

if ! command -v apt-get >/dev/null; then
    echo "This script expects apt (Ubuntu/Debian). Install the equivalents of:" >&2
    echo "  g++-10 gcc-10 cmake boost eigen3 gmp omp yaml-cpp python3.10-venv python3.10-dev git wget" >&2
    exit 1
fi

sudo apt-get update
sudo apt-get install -y \
    build-essential g++-10 gcc-10 cmake git wget curl pkg-config \
    python3.10 python3.10-venv python3.10-dev \
    libboost-all-dev libeigen3-dev libgmp-dev libomp-dev libyaml-cpp-dev \
    ffmpeg

echo "System packages installed. Next: scripts/setup/01_python_env.sh"
