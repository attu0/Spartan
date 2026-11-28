# Spartan ROS 2 image for the Arduino UNO Q (arm64).
# Build context = repo root (~/UbuntuData/ws2/src/Spartan); see build.sh.
ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base

LABEL maintainer="Atharv<atharvmudse@gmail.com>"

ARG ROS_DISTRO=jazzy
# Set to 1 only if you really want spartan_gazebo + sim deps inside the image
ARG WITH_SIM=0
ENV ROS_DISTRO=${ROS_DISTRO}
ENV WITH_SIM=${WITH_SIM}
ENV PIP_BREAK_SYSTEM_PACKAGES=1
ENV DEBIAN_FRONTEND=noninteractive

SHELL ["/bin/bash", "-c"]

# Base tools (no apt upgrade: keeps the image small and the build fast on the UNO Q)
RUN apt-get update -q && \
    apt-get install -yq --no-install-recommends \
    apt-utils wget curl git build-essential vim sudo locales bash-completion \
    tzdata htop nano libserial-dev gnupg2 iputils-ping usbutils v4l-utils \
    python3-argcomplete python3-colcon-common-extensions python3-networkx \
    python3-pip python3-rosdep python3-vcstool \
    && rm -rf /var/lib/apt/lists/*

RUN rosdep update && \
    (grep -F "source /opt/ros/${ROS_DISTRO}/setup.bash" /root/.bashrc || echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc) && \
    (grep -F "colcon-argcomplete.bash" /root/.bashrc || echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> /root/.bashrc)

# Packages used by spartan_depth_cam / spartan_description / spartan_bringup
# (headless: no RViz/Gazebo/Nav2 here, run RViz on your PC with the same ROS_DOMAIN_ID)
RUN apt-get update -q && \
    apt-get install -yq --no-install-recommends \
    ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-joint-state-publisher \
    ros-${ROS_DISTRO}-cv-bridge \
    ros-${ROS_DISTRO}-image-transport \
    ros-${ROS_DISTRO}-image-transport-plugins \
    ros-${ROS_DISTRO}-camera-info-manager \
    ros-${ROS_DISTRO}-demo-nodes-py \
    python3-serial python3-numpy python3-scipy python3-opencv \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -p /etc/udev/rules.d /root/ros2_ws/src/spartan

# Only the ROS packages go into the workspace (not main.py / app.yaml of the App Lab app).
# Repo layout: python/src/spartan/{spartan_bringup,spartan_depth_cam,spartan_description,spartan_gazebo}
COPY python/src/spartan /root/ros2_ws/src/spartan

COPY docker/workspace.sh /root/
COPY docker/entrypoint.sh /root/
COPY docker/bash_aliases.txt /root/.bashrc_aliases
RUN chmod +x /root/workspace.sh /root/entrypoint.sh

# trailing echo "" keeps later .bashrc appends from gluing onto the last alias line
RUN cat /root/.bashrc_aliases >> /root/.bashrc && echo "" >> /root/.bashrc

WORKDIR /root
RUN ./workspace.sh
RUN echo "source /root/ros2_ws/install/setup.bash" >> /root/.bashrc

ENTRYPOINT ["/root/entrypoint.sh"]
CMD ["/bin/bash", "-c", "tail -f /dev/null"]
