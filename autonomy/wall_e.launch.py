# Lidar + scan mask + SLAM + camera + object detection + driver and web page. Uses scan_mask.py and params.yaml from ~/slam_test.
# The camera needs camera_setup.sh once; everything else also works without a camera.
# Ports can be forced with WALLE_LIDAR_PORT and WALLE_ESP_PORT.
import glob
import json
import os
import sys
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from serial.tools.list_ports import comports

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import detect  # noqa: E402

SLAM_TEST = os.path.expanduser('~/slam_test')


def find_ports():
    """The A1's adapter is a CP2102; ESP32-C6 boards show Espressif, WCH or CP2102N."""
    esp, lidar = [], []
    for p in comports():
        if p.vid in (0x303A, 0x1A86) or 'CP2102N' in (p.product or ''):
            esp.append(p.device)
        elif p.vid == 0x10C4:
            lidar.append(p.device)
    found = {'WALLE_ESP_PORT': esp, 'WALLE_LIDAR_PORT': lidar}
    ports = {}
    for name, devices in found.items():
        if name not in os.environ and len(devices) != 1:
            raise RuntimeError(f'{name}: expected one device, found {devices}. '
                               f'All ports: {[(p.device, p.description) for p in comports()]}')
        ports[name] = os.environ.get(name) or devices[0]
    return ports['WALLE_LIDAR_PORT'], ports['WALLE_ESP_PORT']


def slam_params():
    with open(f'{SLAM_TEST}/params.yaml') as f:
        params = yaml.safe_load(f)
    # Match 5 scans a second: with no wheel odometry the lidar has to find every movement, and without
    # the MPU6050 the robot may turn at most 20 deg between matches.
    params['slam_toolbox']['ros__parameters'].update(
        scan_topic='/scan_slam', minimum_time_interval=0.2, map_update_interval=1.0)
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
        yaml.safe_dump(params, f)
    return f.name


# Full view of each sensor: the sensor's own picture size, and the height of a picture 480 wide.
CAMERAS = {'imx219': ('1640:1232', 360), 'ov5647': ('1296:972', 360), 'imx708': ('2304:1296', 270)}


def camera(drivers='/sys/bus/i2c/drivers'):
    """The camera node, as built by camera_setup.sh, and the object to look for (None: don't).
    If the camera stops, everything else goes on."""
    install = os.path.expanduser('~/camera_ws/install')
    if not os.path.exists(f'{install}/camera_ros/lib/camera_ros/camera_node'):
        print('No camera node in ~/camera_ws. For the camera, run camera_setup.sh once')
        return [], None
    # A driver only keeps a device here when the sensor has answered.
    found = [name for name in CAMERAS if glob.glob(f'{drivers}/{name}/*-00*')]
    if not found:
        print('The Pi found no camera. Try: camera_setup.sh check')
        return [], None
    mode, height = CAMERAS[found[0]]
    try:
        find = detect.settings()['object']
    except ValueError as e:
        print(f'Not looking for objects: {e}')
        find = None
    # About 15 KB a picture. Bigger ones hold up the driving commands on slow Wi-Fi.
    settings = {'width': 480, 'height': height, 'sensor_mode': mode, 'jpeg_quality': 50,
                'FrameDurationLimits': [66666, 66666]}  # 15 pictures a second
    if find:  # the full picture, to see far. detect.py makes the small ones for the page
        width, height = map(int, mode.split(':'))
        settings.update(width=width, height=height, jpeg_quality=85,
                        FrameDurationLimits=[100000, 100000])  # 10 a second: big ones are a lot of work
    if found[0] == 'imx708':
        settings['AfMode'] = 2  # continuous autofocus; the others have a fixed lens
    print(f'Camera: {found[0]}')
    try:
        with open(f'{HERE}/config.json') as f:
            settings.update(json.load(f).get('camera') or {})
    except FileNotFoundError:
        pass
    except (ValueError, TypeError, AttributeError) as e:
        print(f'Ignored the camera settings in config.json, which has a mistake: {e}')
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
        yaml.safe_dump({'camera': {'ros__parameters': settings}}, f)
    nodes = [ExecuteProcess(output='screen', cmd=['bash', '-c', (
        f'source {install}/setup.bash && exec {install}/camera_ros/lib/camera_ros/camera_node '
        f'--ros-args -r __node:=camera --params-file {f.name}')])]
    if find:
        nodes.append(ExecuteProcess(cmd=['python3', f'{HERE}/detect.py'], output='screen',
                                    respawn=True, respawn_delay=3.0))
    return nodes, find


def generate_launch_description():
    lidar, esp = find_ports()
    camera_nodes, find = camera()
    driver = ExecuteProcess(cmd=['python3', f'{HERE}/wall_e.py'], output='screen',
                            additional_env={'WALLE_ESP_PORT': esp, 'WALLE_FIND': find or ''})
    return LaunchDescription([
        Node(package='rplidar_ros', executable='rplidar_composition', output='screen',
             parameters=[{'serial_port': lidar, 'serial_baudrate': 115200,
                          'frame_id': 'laser', 'angle_compensate': True}]),
        ExecuteProcess(cmd=['python3', f'{SLAM_TEST}/scan_mask.py'], output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'base_footprint', '--child-frame-id', 'laser']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share('slam_toolbox') + '/launch/online_async_launch.py'),
            launch_arguments={'use_sim_time': 'false', 'slam_params_file': slam_params()}.items()),
        *camera_nodes,
        driver,  # also sends odom -> base_footprint, from the MPU6050
        RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=[EmitEvent(event=Shutdown())])),
    ])
