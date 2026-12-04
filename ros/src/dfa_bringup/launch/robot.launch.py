import os

from launch import LaunchDescription
from launch.actions import GroupAction
from launch_ros.actions import Node, PushRosNamespace, SetRemap

from dfa import robot  # on PYTHONPATH through scripts/env.sh


def generate_launch_description() -> LaunchDescription:
    namespace = os.environ.get('ROBOT_NAMESPACE', '/robot_4')

    # params from rplidar_ros's launch file:
    # https://github.com/ros2-gbp/rplidar_ros-release/blob/release/jazzy/rplidar_ros/2.1.0-4/launch/rplidar.launch.py
    lidar = Node(
        package='rplidar_ros',
        executable='rplidar_composition',
        name='rplidar',
        output='screen',
        parameters=[
            {
                'serial_port': '/dev/ttyUSB0',
                'serial_baudrate': 115200,
                'frame_id': 'laser_frame',
                'inverted': False,
                'angle_compensate': True,
            }
        ],
    )

    # lidar faces forward on this robot, so no 180 deg yaw
    mount_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_mount_tf',
        arguments=[
            '--frame-id', 'base_footprint',
            '--child-frame-id', 'laser_frame',
            '--x', str(robot.LIDAR_X),
            '--y', str(robot.LIDAR_Y),
            '--z', str(robot.LIDAR_Z),
        ],
    )  # fmt: skip

    stack = GroupAction(
        [
            PushRosNamespace(namespace),
            # the create3 publishes tf inside its namespace
            SetRemap('/tf', 'tf'),
            SetRemap('/tf_static', 'tf_static'),
            lidar,
            mount_tf,
        ]
    )
    return LaunchDescription([stack])
