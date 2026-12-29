# Lidar + scan mask + SLAM + camera + driver and web page. Uses scan_mask.py and params.yaml from ~/slam_test.
# The camera needs camera_setup.sh once; everything else also works without a camera.
# Ports can be forced with WALLE_LIDAR_PORT and WALLE_ESP_PORT.
import json
import os
import tempfile

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from serial.tools.list_ports import comports

HERE = os.path.dirname(os.path.abspath(__file__))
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


def camera():
    try:
        share('camera_ros')
    except PackageNotFoundError:
        print('camera_ros is not installed: no camera. Run camera_setup.sh')
        return []
    settings = {'width': 640, 'height': 480, 'jpeg_quality': 80, 'FrameDurationLimits': [66666, 66666]}  # 15 a second
    try:
        with open(f'{HERE}/config.json') as f:
            settings.update(json.load(f).get('camera') or {})
    except FileNotFoundError:
        pass
    return [Node(package='camera_ros', executable='camera_node', name='camera', output='screen',
                 parameters=[settings])]


def generate_launch_description():
    lidar, esp = find_ports()
    driver = ExecuteProcess(cmd=['python3', f'{HERE}/wall_e.py'], output='screen',
                            additional_env={'WALLE_ESP_PORT': esp})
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
        *camera(),
        driver,  # also sends odom -> base_footprint, from the MPU6050
        RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=[EmitEvent(event=Shutdown())])),
    ])
