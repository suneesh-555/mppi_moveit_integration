#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    # Path to URDF file - use absolute path for simplicity
    urdf_path = '/home/suneesh/ros2_ws/src/mppi_moveit_integration/urdf/mobile_manipulator.urdf.xacro'
    
    # Process xacro file using command line (more reliable)
    from subprocess import check_output
    robot_description = check_output(['xacro', urdf_path]).decode('utf-8')
    
    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description,
                        'use_sim_time': True}]
        ),
        
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen'
        ),
        
        ExecuteProcess(
            cmd=['rviz2'],
            output='screen'
        ),
    ])
