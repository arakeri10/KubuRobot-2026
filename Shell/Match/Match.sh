#!/bin/bash
WS_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
cp  "$WS_ROOT/launch/launch.log" "$WS_ROOT/launch/previous/log_$(date +%Y-%m-%d_%H-%M-%S).log"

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

clear
# export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# export ROS_DISCOVERY_SERVER="192.168.23.131:11811"
echo "[INFO] Launching CDR 2026 Workspace..."
cd $WS_ROOT
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$WS_ROOT/config${PYTHONPATH:+:$PYTHONPATH}"   # config centrale (cdr_config) importable par les nœuds

STRATEGY="${1:-txt}"   # 1er argument : stratégie (txt | auto)
echo "[INFO] Stratégie : $STRATEGY"
ros2 launch launch/Match.py strategy:="$STRATEGY" 2>&1 | tee launch/launch.log

echo "[INFO] Match finished."
echo "[INFO] Saving log file..."
sh $WS_ROOT/Shell/ROS/save_log.sh
