#!/bin/bash
clear
cd /home/eceborg/cdr2026_ws/
source /opt/ros/jazzy/setup.bash

if [ $# -lt 2 ]; then
  echo "No or not enough arguments provided. "
else
   echo "Running the package: $1 with the executable: $2"
   ros2 run "$1" "$2"
fi