#!/bin/bash
set -e

# ============================================================
# Spartan Rover Workspace Setup (runs during the image build)
# ============================================================

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_WS="/root/ros2_ws"

echo "=========================================="
echo " Setting up ROS 2 $ROS_DISTRO workspace"
echo "=========================================="

source /opt/ros/$ROS_DISTRO/setup.bash
cd "$ROS_WS"

# Gazebo is too heavy for the UNO Q: drop the sim package unless WITH_SIM=1
SKIP_KEYS=""
if [ "${WITH_SIM:-0}" != "1" ]; then
    rm -rf src/spartan/spartan_gazebo
    SKIP_KEYS="spartan_gazebo ros_gz_sim ros_gz_bridge ros_gz_image gz_ros2_control gazebo_ros2_control ros_gz"
    echo "WITH_SIM=0 -> spartan_gazebo removed, skipping gz rosdep keys"
fi

apt-get update
rosdep update

rosdep install \
    -i \
    --from-path src \
    --rosdistro "$ROS_DISTRO" \
    --skip-keys "$SKIP_KEYS" \
    -y

echo "All required rosdeps installed successfully."

echo "=========================================="
echo " Building ROS 2 workspace"
echo "=========================================="

colcon build --symlink-install
source "$ROS_WS/install/setup.bash"

rm -rf /var/lib/apt/lists/*

echo "=========================================="
echo " Workspace setup completed successfully"
echo "=========================================="
