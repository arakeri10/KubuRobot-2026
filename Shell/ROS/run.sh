#!/bin/bash
clear
WS_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
cd "$WS_ROOT"
source /opt/ros/jazzy/setup.bash

if [ $# -lt 2 ]; then
  echo "No or not enough arguments provided. "
else
   echo "Running the package: $1 with the executable: $2"
   ros2 run "$1" "$2"
fi