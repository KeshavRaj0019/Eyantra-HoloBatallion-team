#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    hb_perception_node = Node(
        package='hb_hardware',
        executable='camera_testing.py',
        name='hb_perception',
        output='screen'
    )

    localisation_node = Node(
        package='hb_hardware',
        executable='holonomic_perception.py',
        name='localisation_node',
        output='screen'
    )

    comm_node_crystal = Node(
        package='hb_hardware',
        executable='hb_communication.py',
        name='communication_node',
        namespace="crystal",
        output='screen',
        parameters=[{'bot_name': 'crystal'}]
    )

    comm_node_frostbite = Node(
        package='hb_hardware',
        executable='hb_communication.py',
        name='communication_node',
        namespace= "frostbite",
        output='screen',
        parameters=[{'bot_name': 'frostbite'}]
    )

    comm_node_glacio = Node(
        package='hb_hardware',
        executable='hb_communication.py',
        name='communication_node',
        namespace="glacio",
        output='screen',
        parameters=[{'bot_name': 'glacio'}]
    )

    return LaunchDescription([
        hb_perception_node,
        localisation_node,
        comm_node_crystal,
        comm_node_frostbite,
        comm_node_glacio
    ])