#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    localisation_node = Node(
        package='hb_hardware',
        executable='holonomic_perception.py',
        name='localisation_node',
        output='screen'
    )
    hb_perception_node = Node(
        package='hb_hardware',
        executable='camera_testing.py',
        name='hb_perception',
        output='screen'
    )


    communication_bridge_node = Node(
        package='hb_hardware',
        executable='hb_communication.py',
        name='communication_node',
        output='screen'
    )

    return LaunchDescription([
        hb_perception_node,
        localisation_node,
        communication_bridge_node
    ])