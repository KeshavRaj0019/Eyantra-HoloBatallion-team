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
        executable='holonomic_driver.py',
        name='controller_node',
        namespace='crystal',
        output='screen',
        parameters=[os.path.join(config_dir, '4b', 'crystal.yaml')]
    )

    control_node_frostbite = Node(
        package='hb_hardware',
        executable='holonomic_driver.py',
        name='controller_node',
        namespace='frostbite',
        output='screen',
        parameters=[os.path.join(config_dir, '4b', 'frostbite.yaml')]
    )

    control_node_glacio = Node(
        package='hb_hardware',
        executable='holonomic_driver.py',
        name='controller_node',
        namespace='glacio',
        output='screen',
        parameters=[os.path.join(config_dir, '4b', 'glacio.yaml')]
    )

    allocator_node = Node(
        package='hb_hardware',
        executable='holonomic_allocator.py',
        name='allocator_node',
        output='screen'
    )

    watcher_node = Node(
        package='hb_hardware',
        executable='holonomic_watcher.py',
        name='watcher_node',
        output='screen'
    )

    # hb_perception_node = Node(
    #     package='hb_hardware',
    #     executable='camera_testing.py',
    #     name='hb_perception',
    #     output='screen'
    # )


    # communication_bridge_node = Node(
    #     package='hb_hardware',
    #     executable='hb_communication.py',
    #     name='communication_node',
    #     output='screen'
    # )


    return LaunchDescription([
        control_node_frostbite,
        control_node_crystal,
        control_node_glacio,
        allocator_node,
        watcher_node,
        # hb_perception_node,
        # communication_bridge_node
    ])
