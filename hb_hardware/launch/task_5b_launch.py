#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    pkg_share = get_package_share_directory('hb_hardware')
    config_dir = os.path.join(pkg_share, 'config')

    control_node_crystal = Node(
        package='hb_hardware',
        executable='holonomic_controller.py',
        name='controller_node',
        namespace='crystal',
        output='screen',
        parameters=[os.path.join(config_dir, '5b', 'crystal.yaml')]
    )

    control_node_frostbite = Node(
        package='hb_hardware',
        executable='holonomic_controller.py',
        name='controller_node',
        namespace='frostbite',
        output='screen',
        parameters=[os.path.join(config_dir, '5b', 'frostbite.yaml')]
    )

    control_node_glacio = Node(
        package='hb_hardware',
        executable='holonomic_controller.py',
        name='controller_node',
        namespace='glacio',
        output='screen',
        parameters=[os.path.join(config_dir, '5b', 'glacio.yaml')]
    )

    return LaunchDescription([
        control_node_crystal,
        control_node_frostbite,
        control_node_glacio
    ])
