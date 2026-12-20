#!/usr/bin/env bash
# Run from xin_tunnel after sourcing the base EasyNav environment.
set -e
stage=$(realpath -m "${1:-build/chassis}")
python3 tools/chassis/prepare.py "$stage"
colcon --log-base "$stage/log" build --base-paths "$stage/navATRM/src" src \
    --build-base "$stage/build" --install-base "$stage/install" \
    --packages-select autopilot_server pb2025_nav_bringup easynav_tunnel tunnel_nav_ros \
    --cmake-args -DBUILD_TESTING=OFF
