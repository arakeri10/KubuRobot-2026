WS_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)"
cd "$WS_ROOT"
clear

if [ "$5" = "humble" ]; then
    echo "[INFO] Launching ROS2 Humble"
    source /opt/ros/humble/setup.bash
else
    source /opt/ros/jazzy/setup.bash
fi

if [ -z "$1" ] || [ -z "$2" ] || [ -z "$3" ] || [ -z "$4" ]; then
    echo "Usage: $0 <topic_name> <msg_type> <times> <data> "
    echo "Example: $0 my_topic Point 1 \"'{x: 1.0, y: 2.0, z: 0.0}'\""
    exit 1
fi
ros2 topic pub /$1 geometry_msgs/msg/$2 "$4" -t $3
