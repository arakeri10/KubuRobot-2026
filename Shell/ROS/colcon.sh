#!/bin/bash
clear
WS_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
cd "$WS_ROOT"
if [ "$2" = "humble" ]; then
    echo "[INFO] Launching ROS2 Humble"
    source /opt/ros/humble/setup.bash
else
    source /opt/ros/jazzy/setup.bash
fi

if [ -z "$1" ]; then
  # If no arguments provided, execute colcon build --symlink-install
  echo "[INFO] No arguments provided. Building all packages"
  colcon build --symlink-install
else
  # If arguments provided, execute build with the provided argument
  echo "[INFO] Building package(s) specified: $1"
  colcon build --symlink-install --packages-select "$1"
fi
