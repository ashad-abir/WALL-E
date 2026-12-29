#!/bin/bash
# Sets up a camera on the Raspberry Pi 5's ribbon-cable sockets. Run it on the Pi as the normal user:
#   ./camera_setup.sh          for WALL-E's camera, which has an IMX219 sensor (like Camera Module 2)
#   ./camera_setup.sh ov5647   for an OV5647 sensor (Camera Module 1), or imx708 for Camera Module 3
#   ./camera_setup.sh check    after the restart: is the camera found?
#   ./camera_setup.sh undo     turns the camera driver off again
# It asks for the sudo password. The first run builds the camera software in ~/camera_ws, which takes a while.
set -eo pipefail
[ "$(id -u)" != 0 ] || { echo "Run it without sudo: $0"; exit 1; }
CONFIG=${CONFIG:-/boot/firmware/config.txt}
DRIVERS=${DRIVERS:-/sys/bus/i2c/drivers}
LIBCAMERA=v0.8.0+rpt20261104
CAMERA_ROS=0.8.1

undo() {
  sudo sed -i -e '/^# BEGIN wall-e camera/,/^# END wall-e camera/d' -e 's/^#wall-e //' "$CONFIG"
}

check() {
  for sensor in imx219 ov5647 imx708; do
    # The driver only keeps a device here when the sensor has answered.
    if compgen -G "$DRIVERS/$sensor/*-00*" > /dev/null; then
      echo "Camera found: $sensor"
      return
    fi
  done
  echo "No camera found. Driver messages:"
  local messages
  messages=$(sudo dmesg) || return 1  # sudo has said why
  grep -iE 'imx219|ov5647|imx708|rp1-cfe' <<< "$messages" | tail -20 || echo "(none: is the driver on in $CONFIG?)"
  echo "If the driver is on, switch the Pi off and check the ribbon cable at both ends."
  return 1
}

case "${1:-imx219}" in
  check) check; exit;;
  undo) undo; echo "Camera driver off. Now restart the Pi: sudo reboot"; exit;;
  imx219|ov5647|imx708) SENSOR=${1:-imx219};;
  *) echo "Unknown camera: $1"; sed -n '2,7p' "$0"; exit 1;;
esac

# The driver. Cameras of other makers are often not found automatically, so name the sensor, on both
# sockets (without a name it is CAM1): the empty one is ignored.
[ -f "$(dirname "$CONFIG")/overlays/$SENSOR.dtbo" ] || { echo "This system has no driver for $SENSOR"; exit 1; }
[ -f "$CONFIG.before-wall-e" ] || sudo cp "$CONFIG" "$CONFIG.before-wall-e"
undo
sudo sed -i 's/^camera_auto_detect=/#wall-e &/' "$CONFIG"
sudo tee -a "$CONFIG" > /dev/null <<EOF
# BEGIN wall-e camera (camera_setup.sh undo removes this)
[all]
camera_auto_detect=0
dtoverlay=$SENSOR
dtoverlay=$SENSOR,cam0
# END wall-e camera
EOF
echo "Driver for $SENSOR turned on in $CONFIG"
[ -z "$ONLY_DRIVER" ] || exit 0

# The software. The ready-made ros-jazzy-camera-ros package can't find cameras here: its libcamera expects
# the driver's names of newer kernels ("fe-image0"), but Ubuntu 24.04's Pi kernel uses "fe_image0".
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
echo "Done. Now restart the Pi with: sudo reboot"
echo "Then run: $0 check"
