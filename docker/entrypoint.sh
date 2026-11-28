#!/bin/bash

ROS_DISTRO="jazzy"

export XDG_RUNTIME_DIR=/tmp/runtime-root
mkdir -p $XDG_RUNTIME_DIR
chmod 700 $XDG_RUNTIME_DIR

ROS_WS="/root/ros2_ws"
SHARED_ROS2="/root/shared/ros2"

# ROS_DOMAIN_ID lives in the shared folder so it survives container recreation
mkdir -p "$SHARED_ROS2"
ROS_DOMAIN_ID_FILE="$SHARED_ROS2/ros_domain_id.txt"

if [ ! -f "$ROS_DOMAIN_ID_FILE" ]; then
    echo "0" > "$ROS_DOMAIN_ID_FILE"
    echo "Created $ROS_DOMAIN_ID_FILE with default value 0"
fi

if ! grep -q "export ROS_DOMAIN_ID" /root/.bashrc; then
  ros_domain_id=$(cat "$ROS_DOMAIN_ID_FILE")
  echo "export ROS_DOMAIN_ID=$ros_domain_id" >> /root/.bashrc
fi

export ROS_DOMAIN_ID=$(cat "$ROS_DOMAIN_ID_FILE")

source /opt/ros/$ROS_DISTRO/setup.bash
[ -f "$ROS_WS/install/setup.bash" ] && source $ROS_WS/install/setup.bash

source /root/.bashrc
cd
source /root/.bashrc

exec "$@"
