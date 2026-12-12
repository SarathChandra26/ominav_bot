import subprocess
from pathlib import Path
import yaml


WS = Path.home() / 'ominav_project'


def test_required_packages_installed():
    out = subprocess.check_output(['ros2', 'pkg', 'list'], text=True)
    pkgs = set(out.splitlines())
    expected = [
        'ominav_description', 'ominav_bringup', 'ominav_sensors',
        'ominav_localization', 'ominav_mapping', 'ominav_navigation',
        'ominav_control', 'ominav_obstacle_detection', 'ominav_monitoring',
    ]
    for pkg in expected:
        assert pkg in pkgs, f"Missing ROS 2 package: {pkg}"


def test_xacro_expands_cleanly():
    xacro_path = WS / 'src/ominav_description/urdf/ominav_robot.urdf.xacro'
    urdf = subprocess.check_output(['xacro', str(xacro_path)], text=True)
    for frame in ['base_footprint', 'base_link', 'laser_frame', 'imu_link', 'camera_link']:
        assert frame in urdf, f"Missing frame {frame} in URDF"


def test_yaml_configs_valid():
    for rel in ['config/robot_params.yaml', 'config/ekf.yaml', 'config/slam.yaml', 'config/nav2_params.yaml']:
        data = yaml.safe_load((WS / rel).read_text())
        assert isinstance(data, dict) and len(data) > 0


def test_saved_map_exists():
    assert (WS / 'maps/simple_map.pgm').exists()
    assert (WS / 'maps/simple_map.yaml').exists()
