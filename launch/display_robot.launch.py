from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            arguments=['--ros-args', '--log-level', 'WARN'],
            output='screen',
            parameters=[{
                'robot_description': open('/home/suneesh/ros2_ws/src/mppi_moveit_integration/urdf/mobile_manipulator.urdf.xacro', 'r').read()
            }]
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
