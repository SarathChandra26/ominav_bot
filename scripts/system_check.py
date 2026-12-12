#!/usr/bin/env python3
import subprocess
import sys

REQUIRED_PKGS = [
    'ominav_description', 'ominav_bringup', 'ominav_sensors',
    'ominav_localization', 'ominav_mapping', 'ominav_navigation',
    'ominav_control', 'ominav_obstacle_detection', 'ominav_monitoring',
]

def main():
    out = subprocess.check_output(['ros2', 'pkg', 'list'], text=True)
    installed = set(out.splitlines())
    missing = [p for p in REQUIRED_PKGS if p not in installed]
    if missing:
        print(f"MISSING PACKAGES: {missing}")
        sys.exit(1)
    print(f"All {len(REQUIRED_PKGS)} OmniNav packages found.")

    xacro_cmd = [
        'xacro',
        subprocess.check_output(
            ['ros2', 'pkg', 'prefix', 'ominav_description'], text=True
        ).strip() + '/share/ominav_description/urdf/ominav_robot.urdf.xacro'
    ]
    urdf = subprocess.check_output(xacro_cmd, text=True)
    assert '<robot name="ominav_bot">' in urdf
    print("URDF Xacro expansion OK.")

if __name__ == '__main__':
    main()
