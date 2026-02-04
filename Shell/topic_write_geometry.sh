cd /home/eceborg/cdr2025_ws
clear

if [ "$5" = "humble" ]; then
    echo "[INFO] Launching ROS2 Humble"
    source /opt/ros/humble/setup.bash
else
    source /opt/ros/jazzy/setup.bash
fi

if [ -z "$1" ] || [ -z "$2" ] || [ -z "$3" ] || [ -z "$4" ]; then
    echo "Usage: $0 <topic_name> <msg_type> <times> <data> "
    echo "Example: $0 tirette Int8 1 1"
    exit 1
fi
ros2 topic pub /$1 geometry_msgs/msg/$2 "{data: $4}" -t $3
