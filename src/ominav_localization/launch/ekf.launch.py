import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('ominav_localization')
    ekf_cfg = os.path.join(pkg_share, 'config', 'ekf.yaml')

    return LaunchDescription([
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_cfg, {'use_sim_time': True}],
        ),
        Node(
            package='ominav_localization',
            executable='localization_evaluator_node',
            name='localization_evaluator_node',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
    ])
