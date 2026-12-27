# RPLIDAR A1 + slam_toolbox test. No wheel odometry yet, so odom->base_footprint is fixed:
# move the lidar slowly by hand; scan matching does the tracking.
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory as share


def generate_launch_description():
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share('slam_toolbox') + '/launch/online_async_launch.py'),
        launch_arguments={'use_sim_time': 'false', 'slam_params_file': '/home/wall-e/slam_test/params.yaml'}.items())
    return LaunchDescription([
        Node(package='rplidar_ros', executable='rplidar_composition', output='screen',
             parameters=[{'serial_port': '/dev/ttyUSB0', 'serial_baudrate': 115200,
                          'frame_id': 'laser', 'angle_compensate': True}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'base_footprint', '--child-frame-id', 'laser']),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'odom', '--child-frame-id', 'base_footprint']),
        ExecuteProcess(cmd=['python3', '/home/wall-e/slam_test/scan_mask.py'], output='screen'),
        slam,
    ])
