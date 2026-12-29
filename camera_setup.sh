#!/bin/bash
# Run once on the Pi, with the Pi camera connected: sudo ./camera_setup.sh
# Installs the ROS camera driver and lets the normal user open the camera. Restart the Pi afterwards.
set -euo pipefail
[ "$(id -u)" = 0 ] && [ -n "${SUDO_USER:-}" ] || { echo "Run it as: sudo $0"; exit 1; }
apt-get update
apt-get install -y ros-jazzy-camera-ros
usermod -aG video "$SUDO_USER"
# Ubuntu lets only root use this memory, which the camera driver needs. Same rule as Raspberry Pi OS.
echo 'SUBSYSTEM=="dma_heap", GROUP="video", MODE="0660"' > /etc/udev/rules.d/60-wall-e-camera.rules
echo "Done. Now restart the Pi: sudo reboot"
