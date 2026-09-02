sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo apt install software-properties-common
sudo add-apt-repository universe

sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb" # If using Ubuntu derivates use $UBUNTU_CODENAME
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update && sudo apt install ros-dev-tools

sudo apt update && sudo apt upgrade -y

sudo bash vscode-server.sh

if [ "$2" = "jazzy"  ]; then
    export ROS_DISTRO=jazzy
    echo "[INFO] ROS2 distribution set to jazzy"
elif [ "$2" = "humble"  ]; then
    export ROS_DISTRO=humble
    echo "[INFO] ROS2 distribution set to humble"
else 
    echo "[INFO] No ROS2 distribution provided, setting to jazzy by default"
    export ROS_DISTRO=jazzy
fi


sudo apt install ros-$ROS_DISTRO-desktop


if [ -z "$1" ]; then
    echo "[INFO] No argument provided, need your workspace path."
    echo you can run now source /opt/ros/$ROS_DISTRO/setup.bash in your workspace folder
    exit 1
else
    echo "[INFO] Creating a workspace in $1"
    cd $1
    mkdir -p src
    source /opt/ros/$ROS_DISTRO/setup.bash
    exit 0
fi