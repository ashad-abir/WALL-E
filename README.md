# WALL-E

A small tracked robot that builds a live map with a lidar and is driven from a web page. A Raspberry Pi 5 runs the lidar, the mapping (SLAM) and the web page. An ESP32-C6 drives the two track motors and takes its commands from the Pi over USB.

## Status

**WALL-E has been driven on the real robot from the web page, with the lidar and live map running.**

| Part | Tested on the real robot |
| --- | --- |
| Lidar and live map | Yes |
| Manual driving from the web page | Yes |
| Autonomous mode (explores and avoids obstacles by itself) | Yes, first runs on 26 December 2026 |
| Turning measured by the MPU6050 for the map | Works while parked and moved by hand, not yet while driving |
| Live camera on the web page | Sends 15 pictures a second, not yet checked in a browser |
| Finding an object with the camera | Not yet, only with photos and a simulated camera |

## Hardware

- Raspberry Pi 5 with Ubuntu 24.04 and ROS 2 Jazzy
- ESP32-C6 board, connected to the Pi by USB
- RPLIDAR A1, connected to the Pi by USB
- MPU6050 motion sensor, connected to the ESP32 (optional)
- Camera with an IMX219 sensor, connected to the Pi (optional)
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

### Sensor and servo boards (I2C)

`sensor_test` checks these boards. The driving sketch uses only the MPU6050, and also works without it.

| Board | Address | Wiring |
| --- | --- | --- |
| All three | | SDA to GPIO6, SCL to GPIO7, VCC to 3V3 (never 5V), GND to GND |
| INA226 | 0x40 | IN+ from the 5 V buck converter, IN- to the ESP32 5V pin, VBS to battery + |
| PCA9685 | 0x41 | A0 bridged, because the INA226 already uses 0x40 |
| MPU6050 | 0x68 | AD0 to GND or empty. Fix it firmly to the robot, at any angle |

Wired like this, the INA226 measures the battery's voltage and the ESP32's current, not the current of the motors or servos.

## Folders

| Path | Contents |
| --- | --- |
| `autonomy/` | Driving program, web page, ROS 2 launch file and simulator tests. `detect.py` finds an object in the camera picture. `motor_test.py` is a motor-only page that needs no lidar or ROS |
| `autonomy/models/` | What `detect.py` uses to recognise objects. `yolo26n` is YOLO26 nano by [Ultralytics](https://github.com/ultralytics/ultralytics), under the AGPL-3.0 license |
| `slam_test/` | Lidar mask (hides the robot's own parts from the lidar) and SLAM settings, both used by the launch file. `slam_test.launch.py` and `live_view.py` are an older map-only viewer that needs no ESP32 |
| `wall_e_crawler_usb/` | ESP32 sketch for driving from the Pi. This is the one to use for the map and autonomous mode |
| `wall_e_crawler_wifi/` | ESP32 sketch with its own Wi-Fi control page, which works without the Pi. It has no speed cap or ramp |
| `sensor_test/` | ESP32 sketch that checks the INA226, PCA9685 and MPU6050 boards and prints live readings. On the real boards, the PCA9685 and MPU6050 answered and the INA226 did not |
| `led_test/` | Page and sketch that switch the ESP32's built-in LED, to test the USB link |
| `firmware_test/` | Tests for the USB and sensor sketches that run on a computer |
| `camera_setup.sh` | Turns on the camera driver and builds the camera software on the Pi |
| `start_wall_e.sh` | Starts the map, camera and driving page in the background on the Pi |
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

### Camera

Connect the camera while the Pi is switched off. Copy `camera_setup.sh` to the Pi and run it. It turns on the camera driver and builds the camera software, which takes a while:

```bash
./camera_setup.sh          # WALL-E's camera has an IMX219 sensor. For others: ./camera_setup.sh ov5647 or imx708
sudo reboot
```

The camera can be in either of the two sockets. After the restart, `./camera_setup.sh check` says whether the camera is found. `./camera_setup.sh undo` turns the driver off again. The original `config.txt` is kept as `config.txt.before-wall-e`.

If the picture is upside down, add `"camera": {"orientation": 180}` to `~/wall_e/config.json` on the Pi and restart the launch file.

### Finding an object

This needs the camera and one more package on the Pi:

```bash
pip3 install --user --break-system-packages ncnn
```

After a restart of the launch file, the page has the button **Look for: bottle**. While it is on, WALL-E looks for a bottle, draws a box around it and says in which direction it is. A dashed box is a "maybe": something small or unclear that is worth a closer look. WALL-E does not drive to the object yet.

Far objects are only a few pixels wide, so `detect.py` looks at the whole picture and also at full-size pieces across its middle. Once it sees one, it mostly looks at that place only, which is quicker. It uses about one of the Pi's four processor cores while the button is on. Use a power supply that can feed the Pi under full load. The real range has not been measured. This is what it noticed in one look at photos, with the distance calculated for a bottle of 25 cm:

| Bottle's height in the picture | Distance | At least "maybe" | "Found" score |
| --- | --- | --- | --- |
| 27 to 40 pixels | 8.5 to 13 m | 26% | 6% |
| 40 to 60 pixels | 6 to 8.5 m | 57% | 22% |
| 60 to 100 pixels | 3.5 to 6 m | 72% | 42% |
| Over 100 pixels | Under 3.5 m | 82% | 63% |

A ball is easier: of the balls 18 to 40 pixels wide (20 cm at 7 to 15 m), it noticed 75 to 80%. Expect less in weak light or while moving. A model trained on photos of your own object should see it from further away.

Change the settings in `~/wall_e/config.json`, such as `"detect": {"object": "sports ball"}`. The top of `detect.py` lists all of them, and `models/yolo26n/metadata.yaml` the 80 objects it knows. To try it on a photo and measure its speed:

```bash
python3 ~/wall_e/detect.py photo.jpg
```

`export_model.py` prepares a model that you trained yourself.

### Upload the ESP32 sketch

Use the Arduino IDE with the `esp32` boards package (version 3.x) and the board **ESP32C6 Dev Module**, and upload `wall_e_crawler_usb`.

`flash_via_pi.sh` does the same while the ESP32 stays plugged into the Pi. It is written for one particular laptop, so first check the user name, paths and SSH options at the top. Nothing else may be using the ESP32 during the upload.

```bash
PI=<pi-address> ./flash_via_pi.sh wall_e_crawler_usb
```

For the Wi-Fi sketch, first copy `wall_e_crawler_wifi/secrets.example.h` to `secrets.h` in the same folder and set your own password there. Git ignores `secrets.h`.

### Test the sensor boards

Upload `sensor_test` the same way. It replaces the driving sketch, so upload `wall_e_crawler_usb` again afterwards. With the map and driving page stopped, read the report on the Pi:

```bash
python3 -m serial.tools.miniterm /dev/ttyACM0 115200
```

Press Ctrl+] to leave.

## Start the map and driving page

1. Connect the ESP32 and the lidar to the Pi and switch the robot on.
2. On the Pi, run:

   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 launch ~/wall_e/wall_e.launch.py
   ```

3. Open `http://<pi-address>:8080` on a device on the same network. Enter the PIN that the program prints when it starts.
4. The first time, press **Set front** and tap the map at a point straight ahead of the robot. Autonomous mode needs this.

Keep the robot still for the first few seconds, while the MPU6050 measures its own offset. The page then shows how far the robot has turned. The MPU6050 tells the map only about turning, and corrects the lidar scans that are smeared by a fast turn. How far the robot has moved is still found by matching the lidar to the map. The map grows while the robot moves and is redrawn about once a second. The red lidar points are always live.

The camera picture is in the corner of the map. Tap it to enlarge it. The camera only sends pictures while a page shows them.

The page works best with a fast connection between your device and the Pi. **Delay** at the bottom shows how long the Pi takes to answer. When it goes over 250 ms, the camera sends fewer pictures so that driving comes first. The Pi ignores drive commands that arrive more than half a second late. For bigger pictures on good Wi-Fi (only without `ncnn`, because looking for objects needs its own picture size), add `"camera": {"width": 640, "height": 480, "jpeg_quality": 80}` to `~/wall_e/config.json`.

To start everything in the background instead, so that it keeps running after you log out, copy `start_wall_e.sh` to the Pi's home folder and run `./start_wall_e.sh`. The PIN is in the log file it names. Stop it with `pkill -INT -f '[w]all_e.launch.py'`. A plain `kill` leaves parts of it running.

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
(cd autonomy && python3 test_detect.py)            # finding objects; needs ncnn and OpenCV for all tests
(cd firmware_test && g++ -std=c++17 -Isensor_stubs -Istubs test.cpp -o /tmp/t && /tmp/t)
(cd firmware_test && g++ -std=c++17 -Isensor_stubs -Istubs test_sensors.cpp -o /tmp/ts && /tmp/ts)
(cd led_test && python3 test_led.py)               # needs python3-serial
```
