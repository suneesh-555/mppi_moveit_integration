#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
import xacro

def generate_launch_description():
    # Get the package path
    pkg_path = '/home/suneesh/ros2_ws/src/mppi_moveit_integration/mppi_moveit_bringup'
    urdf_path = os.path.join(pkg_path, 'urdf', 'mobile_manipulator.urdf.xacro')
    
    # Process xacro file
    robot_description_raw = xacro.process_file(urdf_path).toxml()
    
    return LaunchDescription([
        # Robot state publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description_raw,
                        'use_sim_time': True}]
        ),
        
        # Joint state publisher GUI
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            condition=IfCondition(LaunchConfiguration('gui', default='true'))
        ),
        
        # RViz2
        ExecuteProcess(
            cmd=['rviz2', '-d', os.path.join(pkg_path, 'rviz', 'display.rviz')],
            output='screen'
        ),
    ])
