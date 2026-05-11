#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # Package paths
    pkg_moveit_config = '/home/suneesh/ros2_ws/src/mppi_moveit_integration/mppi_moveit_config'
    pkg_bringup = '/home/suneesh/ros2_ws/src/mppi_moveit_integration/mppi_moveit_bringup'
    
    # Robot description from xacro
    urdf_xacro = os.path.join(pkg_bringup, 'urdf', 'mobile_manipulator.urdf.xacro')
    
    # Process xacro
    from subprocess import check_output
    robot_description = check_output(['xacro', urdf_xacro]).decode('utf-8')
    
    # SRDF file
    srdf_file = os.path.join(pkg_moveit_config, 'srdf', 'mobile_manipulator.srdf')
    
    # MoveIt2 configuration
    moveit_config = {
        'robot_description': robot_description,
        'robot_description_semantic': open(srdf_file, 'r').read(),
        'robot_description_kinematics': os.path.join(pkg_moveit_config, 'config', 'kinematics.yaml'),
        'use_sim_time': True
    }
    
    # Planning scene monitor
    planning_scene_monitor = Node(
        package='moveit_ros_planning',
        executable='planning_scene_monitor',
        name='planning_scene_monitor',
        output='screen',
        parameters=[moveit_config]
    )
    
    # MoveGroup server
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        name='move_group',
        output='screen',
        parameters=[moveit_config],
        arguments=['--ros-args', '--log-level', 'INFO']
    )
    
    # Robot state publisher (for visualization)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )
    
    # Joint state publisher (for GUI simulation)
    joint_state_publisher = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen'
    )
    
    # RViz with MoveIt configuration
    rviz_config = os.path.join(pkg_moveit_config, 'config', 'moveit.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}]
    )
    
    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher,
        planning_scene_monitor,
        move_group,
        rviz
    ])
