import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('ominav_bringup')
    loc_share = get_package_share_directory('ominav_localization')
    map_share = get_package_share_directory('ominav_mapping')
    nav_share = get_package_share_directory('ominav_navigation')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='warehouse_world.sdf'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup_share, 'launch', 'sim.launch.py')),
            launch_arguments={
                'world': world,
                'headless': headless,
                'use_rviz': use_rviz,
                'publish_gz_tf': 'false',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(loc_share, 'launch', 'ekf.launch.py')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(map_share, 'launch', 'slam.launch.py')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'navigation.launch.py')),
        ),
        Node(
            package='ominav_sensors',
            executable='sensor_monitor_node',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='ominav_obstacle_detection',
            executable='obstacle_detector_node',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='ominav_monitoring',
            executable='performance_monitor_node',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
