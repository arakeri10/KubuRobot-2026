WS_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)"
cd "$WS_ROOT"
clear

if [ "$5" = "humble" ]; then
    echo "[INFO] Launching ROS2 Humble"
    source /opt/ros/humble/setup.bash
else
    source /opt/ros/jazzy/setup.bash
fi

if [ -z "$1" ] || [ -z "$2" ]; then
    echo "Usage: $0 <topic_name> <msg_type>"
    echo "Example: $0 tirette Int8"
    exit 1
fi

ros2 topic echo /$1 geometry_msgs/msg/$2