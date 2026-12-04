"""Start the LiDAR and its mount transform on the robot, inside the robot namespace.

On the robot's Pi, after `source scripts/env.sh`:
    ros2 launch dfa_bringup robot.launch.py
"""

import os

from launch import LaunchDescription
from launch.actions import GroupAction
from launch_ros.actions import Node, PushRosNamespace, SetRemap

from dfa import robot  # found through PYTHONPATH, set by scripts/env.sh


def generate_launch_description() -> LaunchDescription:
    # scripts/env.sh sets ROBOT_NAMESPACE
    namespace = os.environ.get('ROBOT_NAMESPACE', '/robot_4')

    # RPLIDAR A1M8. Settings from rplidar.launch.py of rplidar_ros 2.1.0 (ROS 2 Jazzy),
    # frame name as in our bags:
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

    # the lidar faces forward on this robot, so no rotation. The position comes from
    # dfa/robot.py, so the offline code and the robot use the same numbers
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
            # the Create 3 publishes its tf inside the namespace, so ours goes there too:
            # https://iroboteducation.github.io/create3_docs/setup/multi-robot/
            SetRemap('/tf', 'tf'),
            SetRemap('/tf_static', 'tf_static'),
            lidar,
            mount_tf,
        ]
    )
    return LaunchDescription([stack])
