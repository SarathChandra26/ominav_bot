# Installation & Environment Setup

## Verified Target Environment
- **OS**: Ubuntu 24.04.2 LTS (Noble Numbat) on WSL2
- **ROS 2**: Jazzy Jalisco (`/opt/ros/jazzy`)
- **Simulator**: Gazebo Harmonic (`gz sim` 8.15.0)
- **Compiler**: GCC/G++ 13.3.0 (C++17), CMake 3.28.3, Python 3.12.3

## Installing Dependencies
1. Configure the official ROS 2 Jazzy `apt` repository (`ros2-apt-source`).
2. Install ROS 2 Jazzy, Gazebo Harmonic, Nav2, SLAM Toolbox, `robot_localization`, and `ros2_control`:
   ```bash
   sudo apt update && sudo apt install -y \
     ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-ros-gz-sim \
     ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
     ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
     ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher \
     ros-jazzy-tf2-tools ros-jazzy-teleop-twist-keyboard \
     ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control \
     ros-jazzy-rviz2 ros-dev-tools \
     python3-colcon-common-extensions python3-rosdep python3-vcstool \
     python3-numpy python3-opencv python3-pytest
   ```
3. Build the workspace:
   ```bash
   cd ~/ominav_project
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   ```
