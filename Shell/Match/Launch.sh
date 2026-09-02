#!/bin/bash

WS_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"

pkill -f "/usr/bin/python3 $WS_ROOT/install/ihm/lib/ihm/ihm"
pkill -f "/usr/bin/python3 $WS_ROOT/install/communication/lib/communication/communication"
pkill -f "/usr/bin/python3 $WS_ROOT/install/timer/lib/timer/timer"
pkill -f "/usr/bin/python3 $WS_ROOT/install/cmd_txt/lib/cmd_txt/cmd_txt"
pkill -f "/usr/bin/python3 $WS_ROOT/install/dynamixel/lib/dynamixel/dynamixel"
pkill -f "$WS_ROOT/install/dynamixel_sdk_examples/lib/dynamixel_sdk_examples/read_write_node"
pkill -f "$WS_ROOT/install/lidar/lib/lidar/lidar"

PID=$(pgrep -f "$WS_ROOT/install/sllidar_ros2/lib/sllidar_ros2/sllidar_node")
if [ -n "$PID" ]; then
    kill -2 $PID
fi

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DISCOVERY_SERVER="192.168.23.131:11811"
clear
echo "[INFO] Launching CDR 2026 Workspace..."
cd $WS_ROOT

if [ -z "$2" ]; then
    source /opt/ros/jazzy/setup.bash
else
    if [ "$2" = "humble" ]; then
        echo "[INFO] Launching ROS2 Humble"
        source /opt/ros/humble/setup.bash
    fi
fi
source install/setup.bash
export PYTHONPATH="$WS_ROOT/config${PYTHONPATH:+:$PYTHONPATH}"   # config centrale (cdr_config) importable par les nœuds

STRATEGY="${3:-txt}"   # 3e argument : stratégie (txt | auto) ; 1=zone, 2=distro
if [ -z "$1" ]; then
    echo "[INFO] No argument provided, launching default configuration. (strategy=$STRATEGY)"
    ros2 launch launch/Launch.py strategy:="$STRATEGY" 2>&1 | tee launch/launch.log
else
    echo "[INFO] Starting: $1 (strategy=$STRATEGY)"
    ros2 launch launch/Launch.py Starting:="$1" strategy:="$STRATEGY" 2>&1 | tee launch/launch.log
fi

sh $WS_ROOT/Shell/ROS/save_log.sh
