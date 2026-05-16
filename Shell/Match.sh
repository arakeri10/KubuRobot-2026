#!/bin/bash
cp  "/home/eceborg/cdr2026_ws/launch/launch.log" "/home/eceborg/cdr2026_ws/launch/previous/log_$(date +%Y-%m-%d_%H-%M-%S).log"

pkill -f "/usr/bin/python3 /home/eceborg/cdr2026_ws/install/ihm/lib/ihm/ihm"
pkill -f "/usr/bin/python3 /home/eceborg/cdr2026_ws/install/communication/lib/communication/communication"
pkill -f "/usr/bin/python3 /home/eceborg/cdr2026_ws/install/timer/lib/timer/timer"
pkill -f "/usr/bin/python3 /home/eceborg/cdr2026_ws/install/cmd_txt/lib/cmd_txt/cmd_txt"
pkill -f "/usr/bin/python3 /home/eceborg/cdr2026_ws/install/dynamixel/lib/dynamixel/dynamixel"
pkill -f "/home/eceborg/cdr2026_ws/install/dynamixel_sdk_examples/lib/dynamixel_sdk_examples/read_write_node"
pkill -f "/home/eceborg/cdr2026_ws/install/lidar/lib/lidar/lidar"

PID=$(pgrep -f "/home/eceborg/cdr2026_ws/install/sllidar_ros2/lib/sllidar_ros2/sllidar_node")
if [ -n "$PID" ]; then
    kill -2 $PID
fi

clear
# export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# export ROS_DISCOVERY_SERVER="192.168.23.131:11811"
echo "[INFO] Launching CDR 2026 Workspace..."
cd /home/eceborg/cdr2026_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch launch/Match.py 2>&1 | tee launch/launch.log

echo "[INFO] Match finished."
echo "[INFO] Saving log file..."
sh /home/eceborg/cdr2026_ws/Shell/save_log.sh
