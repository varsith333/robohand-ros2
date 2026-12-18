#!/bin/bash
# RoboHand ROS 2 Lyrical install — Ubuntu 26.04 (resolute)
# run as root (wsl -u root); no sudo needed
set -e

echo ">>> [1/5] locale + build tools"
export DEBIAN_FRONTEND=noninteractive
apt-get install -y -qq --no-install-recommends \
    locales build-essential curl gnupg lsb-release ca-certificates
locale-gen en_US en_US.UTF-8 >/dev/null

echo ">>> [2/5] ROS 2 apt repository"
if [ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]; then
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        | gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg
fi
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu resolute main" \
    > /etc/apt/sources.list.d/ros2.list
apt-get update -qq

echo ">>> [3/5] downloading ROS 2 Lyrical + Nav2 + Gazebo + ros2_control (~1.1 GB)"
apt-get install -y --no-install-recommends \
    ros-lyrical-desktop \
    ros-lyrical-ros-gz \
    ros-lyrical-nav2-bringup \
    ros-lyrical-slam-toolbox \
    ros-lyrical-ros2-control \
    ros-lyrical-ros2-controllers \
    ros-lyrical-gz-ros2-control \
    ros-lyrical-joint-state-publisher-gui \
    ros-lyrical-xacro \
    ros-lyrical-robot-localization \
    ros-lyrical-teleop-twist-keyboard \
    ros-lyrical-tf2-tools \
    python3-colcon-common-extensions

echo ">>> [4/5] rosdep"
rosdep init 2>/dev/null || true
rosdep update --rosdistro lyrical || true

echo ">>> [5/5] INSTALL COMPLETE"
du -sh /opt/ros/lyrical
