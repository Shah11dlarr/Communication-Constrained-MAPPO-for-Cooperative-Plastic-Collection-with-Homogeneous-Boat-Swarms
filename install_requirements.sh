#!/usr/bin/env bash
set -e
echo "=== IUB ROBOTICS: Installing System & Python Requirements ==="
sudo apt-get update
sudo apt-get install -y python3-pip python3-colcon-common-extensions \
  ros-humble-cv-bridge ros-humble-vision-msgs \
  ros-humble-tf2-ros ros-humble-tf2-msgs psmisc git
python3 -m pip install --upgrade pip
python3 -m pip install -r requirements.txt
echo "=== All Requirements Installed Successfully! ==="
