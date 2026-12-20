#!/usr/bin/env bash
set -e

echo "============================================================"
echo "  Autonomous Mobile Manipulator — ROS 2 Jazzy Setup Script  "
echo "============================================================"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "[ERROR] ROS 2 Jazzy not found at /opt/ros/jazzy/setup.bash."
  echo "Install ros-jazzy-desktop first, then re-run this script."
  exit 1
fi

sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-moveit \
  ros-jazzy-cv-bridge \
  ros-jazzy-vision-opencv \
  ros-jazzy-teleop-twist-keyboard \
  python3-opencv \
  python3-yaml \
  python3-colcon-common-extensions

source /opt/ros/jazzy/setup.bash

echo "[BUILD] Building workspace with colcon..."
colcon build --symlink-install

echo ""
echo "[DONE] Workspace built cleanly."
echo "Next steps:"
echo "  source /opt/ros/jazzy/setup.bash && source install/setup.bash"
echo "  ros2 launch mobile_manipulator full_system.launch.py"
