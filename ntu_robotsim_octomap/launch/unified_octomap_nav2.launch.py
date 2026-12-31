#!/usr/bin/env python

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    ntu_share = get_package_share_directory('ntu_robotsim_octomap')
    octomap_share = get_package_share_directory('octomap_server2')
    odom_tf_share = get_package_share_directory('odom_to_tf_ros2')
    nav2_share = get_package_share_directory('nav2_bringup')

    default_nav2_params = os.path.join(ntu_share, 'config', 'nav2_params_octomap.yaml')
    nav2_params_arg = DeclareLaunchArgument(
        'nav2_params', default_value=default_nav2_params,
        description='Path to Nav2 params YAML (inflation variants in config/)'
    )
    resolution_arg = DeclareLaunchArgument(
        'resolution', default_value='0.10',
        description='OctoMap voxel resolution in metres (0.02 fine / 0.05 medium / 0.10 coarse)'
    )

    max_range_arg = DeclareLaunchArgument(
        'max_range', default_value='5.0',
        description='OctoMap sensor_model/max_range in metres (3.0 short / 6.0 medium / 10.0 long)'
    )

    return LaunchDescription([
        resolution_arg,
        max_range_arg,
        nav2_params_arg,
        # 1. Gazebo maze world
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ntu_share, 'launch', 'maze.launch.py')
            )
        ),

        # 2. Spawn the Jetbot
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ntu_share, 'launch', 'single_robot_sim.launch.py')
            )
        ),

        # 3. Odometry -> TF (odom -> base_link) + static base_link -> realsense
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(odom_tf_share, 'launch', 'odom_to_tf.launch.py')
            )
        ),

        # 4. Static map -> odom transform (identity, since ground-truth odom)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_static_tf',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
            output='screen',
        ),

        # 5. OctoMap server with ground filtering
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ntu_share, 'launch', 'octomap_filtered.launch.py')
            ),
            launch_arguments={
                'resolution': LaunchConfiguration('resolution'),
                'sensor_model/max_range': LaunchConfiguration('max_range'),
            }.items(),
        ),

        # 6. Nav2 navigation stack with our OctoMap params
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'params_file': LaunchConfiguration('nav2_params'),
            }.items(),
        ),
    ])
