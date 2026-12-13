import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    bringup_share = get_package_share_directory('ominav_bringup')
    desc_share = get_package_share_directory('ominav_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_name = LaunchConfiguration('world').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    publish_gz_tf = LaunchConfiguration('publish_gz_tf')
    use_rviz = LaunchConfiguration('use_rviz')
    spawn_x = LaunchConfiguration('x')
    spawn_y = LaunchConfiguration('y')

    world_path = os.path.join(bringup_share, 'worlds', world_name)
    xacro_file = os.path.join(desc_share, 'urdf', 'ominav_robot.urdf.xacro')
    bridge_cfg = os.path.join(bringup_share, 'config', 'bridge_params.yaml')
    bridge_tf_cfg = os.path.join(bringup_share, 'config', 'bridge_tf.yaml')
    rviz_cfg = os.path.join(desc_share, 'rviz', 'ominav.rviz')

    models_path = os.path.join(bringup_share, 'models')
    set_gz_res = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models_path)
    gz_args = f'-r -s {world_path}' if headless else f'-r {world_path}'

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'ominav_bot',
            '-topic', 'robot_description',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', '0.02',
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen',
    )

    bridge_tf = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_tf_cfg, 'use_sim_time': True}],
        condition=IfCondition(publish_gz_tf),
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    return [set_gz_res, gz_sim, rsp, bridge, bridge_tf, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='simple_world.sdf'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('publish_gz_tf', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        OpaqueFunction(function=launch_setup),
    ])
