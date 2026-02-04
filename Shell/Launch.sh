#!/bin/bash

pkill -f "/usr/bin/python3 /home/eceborg/cdr2025_ws/install/ihm/lib/ihm/ihm"
pkill -f "/usr/bin/python3 /home/eceborg/cdr2025_ws/install/communication/lib/communication/communication"
pkill -f "/usr/bin/python3 /home/eceborg/cdr2025_ws/install/timer/lib/timer/timer"
pkill -f "/usr/bin/python3 /home/eceborg/cdr2025_ws/install/cmd_txt/lib/cmd_txt/cmd_txt"
pkill -f "/usr/bin/python3 /home/eceborg/cdr2025_ws/install/dynamixel/lib/dynamixel/dynamixel"
pkill -f "/home/eceborg/cdr2025_ws/install/dynamixel_sdk_examples/lib/dynamixel_sdk_examples/read_write_node"
pkill -f "/home/eceborg/cdr2025_ws/install/lidar/lib/lidar/lidar"

PID=$(pgrep -f "/home/eceborg/cdr2025_ws/install/sllidar_ros2/lib/sllidar_ros2/sllidar_node")
if [ -n "$PID" ]; then
    kill -2 $PID
fi

clear
echo "[INFO] Launching CDR 2025 Workspace..."
cd /home/eceborg/cdr2025_ws

if [ -z "$2" ]; then
    source /opt/ros/jazzy/setup.bash
else
    if [ "$2" = "humble" ]; then
        echo "[INFO] Launching ROS2 Humble"
        source /opt/ros/humble/setup.bash
    fi
fi
source install/setup.bash

if [ -z "$1" ]; then
    echo "[INFO] No argument provided, launching default configuration."
    ros2 launch launch/Launch.py 2>&1 | tee launch/launch.log
else
    echo "[INFO] Starting: $1"
    ros2 launch launch/Launch.py Starting:="$1" 2>&1 | tee launch/launch.log
fi

sh /home/eceborg/cdr2025_ws/Shell/save_log.sh
