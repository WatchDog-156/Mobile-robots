import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'collision_monitor'
    
    config_file = os.path.join(
        get_package_share_directory(pkg_name),
        'config',
        'strefy.yaml'
    )

    collision_monitor_node = Node(
        package=pkg_name,
        executable='monitor', 
        name='collision_monitor',
        output='screen',
        parameters=[config_file] 
    )

    rviz_file = os.path.join(
        get_package_share_directory(pkg_name),
        'rviz',
        'collision_monitor.rviz'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_file]
    )

    teleop_node = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop',
        prefix='gnome-terminal --', 
        remappings=[('/cmd_vel', '/cmd_vel_teleop')],
        output='screen'
    )

    return LaunchDescription([
        rviz_node,
        collision_monitor_node,
        teleop_node,
    ])