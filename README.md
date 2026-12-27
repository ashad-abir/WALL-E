# WALL-E

A small tracked robot that builds a live map with a lidar and is driven from a web page. A Raspberry Pi 5 runs the lidar, the mapping (SLAM) and the web page. An ESP32-C6 drives the two track motors and takes its commands from the Pi over USB.

## Status

**WALL-E has been driven on the real robot from the web page, with the lidar and live map running.**

| Part | Tested on the real robot |
| --- | --- |
| Lidar and live map | Yes |
| Manual driving from the web page | Yes |
| Autonomous mode (explores and avoids obstacles by itself) | Yes, first runs on 26 December 2026 |

## Hardware

- Raspberry Pi 5 with Ubuntu 24.04 and ROS 2 Jazzy
- ESP32-C6 board, connected to the Pi by USB
- RPLIDAR A1, connected to the Pi by USB
- TB6612FNG motor driver and two 12 V DC gear motors
- 3S LiPo battery (11.1 V, 12.6 V when full)
- Buck converter set to 10 V, 3 A, between the battery and the motor driver's VM pin

### Wiring from the ESP32 to the TB6612FNG

| ESP32 | TB6612FNG | Use |
| --- | --- | --- |
| GPIO20 | PWMA | Left track speed |
| GPIO18 | AIN1 | Left track direction |
| GPIO19 | AIN2 | Left track direction |
| GPIO8 | PWMB | Right track speed |
| GPIO14 | BIN1 | Right track direction |
| GPIO9 | BIN2 | Right track direction |
| GPIO15 | STBY | Turns the driver on and off |

All grounds must be connected together: battery, buck converter, motor driver and ESP32.

An earlier motor driver failed with VM shorted to GND. Before connecting a battery, check with a multimeter that VM and GND are not shorted. A fuse in the battery's positive wire and a 470 µF capacitor (25 V or more) across VM and GND are recommended.

## Folders

| Path | Contents |
| --- | --- |
| `autonomy/` | Driving program, web page, ROS 2 launch file and simulator tests. `motor_test.py` is a motor-only page that needs no lidar or ROS |
| `slam_test/` | Lidar mask (hides the robot's own parts from the lidar) and SLAM settings, both used by the launch file. `slam_test.launch.py` and `live_view.py` are an older map-only viewer that needs no ESP32 |
| `wall_e_crawler_usb/` | ESP32 sketch for driving from the Pi. This is the one to use for the map and autonomous mode |
| `wall_e_crawler_wifi/` | ESP32 sketch with its own Wi-Fi control page, which works without the Pi. It has no speed cap or ramp |
| `arm_test/` | ESP32 sketch that moves one arm servo at a time through a PCA9685 board, to find each joint's limits. Not yet tested on the real arm |
| `led_test/` | Page and sketch that switch the ESP32's built-in LED, to test the USB link |
| `firmware_test/` | Test for the USB sketch that runs on a computer |
| `flash_via_pi.sh` | Compiles a sketch on a laptop and uploads it to the ESP32 through the Pi |

## Setup

On the Pi, install ROS 2 Jazzy, then:

```bash
sudo apt install ros-jazzy-rplidar-ros ros-jazzy-slam-toolbox python3-serial
```

From this folder on your computer, copy the programs to the Pi. The launch file expects these two folder names:

```bash
scp -r autonomy <user>@<pi-address>:wall_e
scp -r slam_test <user>@<pi-address>:slam_test
```

The user on the Pi must be in the `dialout` group to use the USB ports.

### Upload the ESP32 sketch

Use the Arduino IDE with the `esp32` boards package (version 3.x) and the board **ESP32C6 Dev Module**, and upload `wall_e_crawler_usb`.

`flash_via_pi.sh` does the same while the ESP32 stays plugged into the Pi. It is written for one particular laptop, so first check the user name, paths and SSH options at the top. Nothing else may be using the ESP32 during the upload.

```bash
PI=<pi-address> ./flash_via_pi.sh wall_e_crawler_usb
```

For the Wi-Fi sketch, first copy `wall_e_crawler_wifi/secrets.example.h` to `secrets.h` in the same folder and set your own password there. Git ignores `secrets.h`.

### Test the arm servos

The wiring and commands are at the top of `arm_test/arm_test.ino`. This sketch replaces the driving sketch, so upload `wall_e_crawler_usb` again afterwards. With the map and driving page stopped, send commands from the Pi:

```bash
python3 -m serial.tools.miniterm --eol LF --echo /dev/ttyACM0 115200
```

Press Ctrl+] to leave. The servos keep holding their position, so send `x` first, with the arm supported.

## Start the map and driving page

1. Connect the ESP32 and the lidar to the Pi and switch the robot on.
2. On the Pi, run:

   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 launch ~/wall_e/wall_e.launch.py
   ```

3. Open `http://<pi-address>:8080` on a device on the same network. Enter the PIN that the program prints when it starts.
4. The first time, press **Set front** and tap the map at a point straight ahead of the robot. Autonomous mode needs this.

Keep the terminal open while driving. To finish, press Ctrl+C, run `sudo poweroff`, and wait for the Pi to shut down before switching the robot off.

If the lidar's surroundings on the robot change, for example after moving cables, put the robot in open space and measure the mask again while the launch file is running. Then restart it:

```bash
python3 ~/slam_test/scan_mask.py --calibrate
```

## Safety

- Lift the tracks off the table for the first test after any change to the wiring or code.
- The motors stop if the ESP32 gets no command for half a second, or when a drive button is released. **STOP** works without the PIN.
- The USB sketch caps the speed at 100 out of 255, speeds up gradually, and pauses for 0.3 seconds before a track reverses. This protects the motor driver. If you change `MAX_SPEED` in the sketch, also change `MAX_PWM` in `autonomy/wall_e.py` and the slider in `autonomy/page.html`.
- Autonomous mode stops if the lidar, the ESP32 or the web page that started it stops responding.
- The lidar cannot see low objects, stairs, or what is behind the robot. Use autonomous mode only in a flat, enclosed area, and stand beside the robot.

## Tests

None of these need the robot. Run them from this folder:

```bash
(cd autonomy && python3 test_wall_e.py)            # driving logic in a simulated room
(cd autonomy && python3 test_wall_e.py --serve)    # try the page with a simulated robot: http://localhost:8099, PIN 1234
(cd firmware_test && g++ -std=c++17 -Istubs test.cpp -o /tmp/t && /tmp/t)
(cd firmware_test && g++ -std=c++17 -Istubs test_arm.cpp -o /tmp/ta && /tmp/ta)
(cd led_test && python3 test_led.py)               # needs python3-serial
```
