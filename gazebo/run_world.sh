#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python3 generate_world.py
cmake -S . -B build
cmake --build build -j2
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
# Partition prevents another Gazebo session's command topics from mixing.
export GZ_PARTITION=cat_rover_checkpoint
gz sdf -k course.sdf
gz sim -r course.sdf "$@"
