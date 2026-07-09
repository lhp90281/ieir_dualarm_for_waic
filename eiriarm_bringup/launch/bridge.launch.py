#!/usr/bin/env python3
"""
W3 CAN bridge bring-up for EiriArm.

Starts the CAN-side W3 bridge node ONLY:

  - w3_robot_bridge_node
      /w3_robot_bridge_node/commands
      /w3_robot_bridge_node/state

Run this in its OWN terminal so its serial-IO chatter doesn't drown out the
controller logs. Then start the control side in a second terminal:

  # terminal 1
  ros2 launch eiriarm_bringup bridge.launch.py

  # terminal 2
  ros2 launch eiriarm_bringup real_robot.launch.py

Before launching, bring up the CAN devices:

  can0: left arm Damiao, CAN FD 1M/5M
  can1: right arm Damiao, CAN FD 1M/5M
  can2: waist Tigertoe, standard CAN 1M
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('w3_robot_bridge'),
                'launch',
                'w3_robot_bridge.launch.py',
            ]),
        ),
    )

    return LaunchDescription([bridge_launch])
