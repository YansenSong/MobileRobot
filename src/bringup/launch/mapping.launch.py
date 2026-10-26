"""MID-360 Gazebo mapping: FAST-LIO owns odom->base_link; EKF TF is off."""
import os
from datetime import datetime
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_share = get_package_share_directory('simulation')
    lio_share = get_package_share_directory('better_fastlio2')
    bringup_share = get_package_share_directory('robot_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value=os.path.join(sim_share, 'gazebo', 'worlds', 'mini', 'mini.world')),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        # Included launch arguments share this context. Capture the outer
        # setting before Gazebo disables its own separate robot-view RViz.
        SetLaunchConfiguration('mapping_use_rviz', LaunchConfiguration('use_rviz')),
        DeclareLaunchArgument('software_stop_state_file', default_value=os.path.expanduser('~/.ros/software_stop.json')),
        DeclareLaunchArgument('mapping_config', default_value=os.path.join(lio_share, 'config', 'mid360_sim.yaml')),
        DeclareLaunchArgument('loop_closure', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('map_directory', default_value=os.path.join(
            os.getcwd(), 'maps', datetime.now().strftime('%Y%m%d_%H%M%S'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'gazebo.launch.py')), launch_arguments={
                'publish_ekf_tf': 'false', 'use_rviz': 'false',
                'world': LaunchConfiguration('world'), 'gui': LaunchConfiguration('gui'), 'xfer_format': '1', 'publish_freq': '10.0',
            }.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(lio_share, 'launch', 'mapping_mid360.launch.py')), launch_arguments={
                'config': LaunchConfiguration('mapping_config'),
                'use_sim_time': 'true', 'output_dir': LaunchConfiguration('map_directory'),
                'loop_closure': LaunchConfiguration('loop_closure'),
            }.items()),
        Node(package='vehicle_control', executable='cmd_vel_mux.py', name='cmd_vel_mux',
             parameters=[{'use_sim_time': True, 'software_stop_state_file': LaunchConfiguration('software_stop_state_file')}], output='screen'),
        # Mapping's optimized world and odom share an origin. Loop correction
        # may jump odom; use this workflow for mapping, not navigation control.
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('mapping_use_rviz')),
             arguments=['-d', os.path.join(bringup_share, 'rviz', 'mapping_mid360.rviz')],
             parameters=[{'use_sim_time': True}], output='screen'),
    ])
