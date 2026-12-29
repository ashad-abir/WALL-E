#!/bin/bash
# Run once on the Raspberry Pi 5, as the normal user (it asks for the sudo password): ./camera_setup.sh
# Builds the ROS camera node with Raspberry Pi's own libcamera in ~/camera_ws. Restart the Pi afterwards.
# The ready-made ros-jazzy-camera-ros package can't find cameras here: its libcamera expects the camera
# driver's names of newer kernels ("fe-image0"), but Ubuntu 24.04's Pi kernel uses "fe_image0".
set -eo pipefail
[ "$(id -u)" != 0 ] || { echo "Run it without sudo: $0"; exit 1; }
LIBCAMERA=v0.8.0+rpt20261104
CAMERA_ROS=0.8.1

sudo apt-get update
sudo apt-get install -y git g++ cmake meson ninja-build pkg-config openssl libssl-dev libyaml-dev libudev-dev \
  python3-yaml python3-ply python3-jinja2 python3-colcon-common-extensions python3-colcon-meson \
  ros-jazzy-camera-info-manager ros-jazzy-cv-bridge ros-jazzy-diagnostic-msgs ros-jazzy-rclcpp-components
sudo usermod -aG video "$USER"
# Ubuntu lets only root use this memory, which the camera node needs. Same rule as Raspberry Pi OS.
echo 'SUBSYSTEM=="dma_heap", GROUP="video", MODE="0660"' | sudo tee /etc/udev/rules.d/60-wall-e-camera.rules

mkdir -p ~/camera_ws/src
cd ~/camera_ws/src
[ -d libcamera ] || git clone --depth 1 -b "$LIBCAMERA" https://github.com/raspberrypi/libcamera.git
[ -d camera_ros ] || git clone --depth 1 -b "$CAMERA_ROS" https://github.com/christianrauch/camera_ros.git
cd ..
source /opt/ros/jazzy/setup.bash
colcon build --event-handlers console_cohesion+ --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  --meson-args --buildtype=release -Dpipelines=rpi/pisp -Dipas=rpi/pisp -Dv4l2=disabled -Dgstreamer=disabled \
  -Dtest=false -Dlc-compliance=disabled -Dcam=disabled -Dqcam=disabled -Ddocumentation=disabled -Dpycamera=disabled
echo "Done. Now restart the Pi: sudo reboot"
