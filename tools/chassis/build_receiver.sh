#!/usr/bin/env bash
set -eu
src=$1/src
ctrl=$src/core/utils/system_ctrl
includes=()
if [[ -n ${3:-} ]]; then
    includes+=(-DXIN_OFFLINE_TEST "-I$(dirname "$0")/offline" "-I$3/src")
fi
for dir in /opt/ros/jazzy/include/*/ "$src"/{interface/rmcs_msgs,tasks/system_ctrl/rmcs_executor,core/description}/include "$ctrl"/{fast_tf,rmcs_utility,autopilot_client}/include; do
    includes+=("-I$dir")
done
g++ -std=c++20 -pthread -I/usr/include/eigen3 "${includes[@]}" -I"$ctrl" -I"$ctrl/rmcs_core/src" \
    "$(dirname "$0")/receiver.cpp" -o "$2" -L/opt/ros/jazzy/lib -lrclcpp -lrcutils -lclass_loader -lrcl -lconsole_bridge
