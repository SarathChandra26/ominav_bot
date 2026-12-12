# OmniNav — Autonomous Mobile Robot with Sensor Fusion & Intelligent Navigation

**OmniNav** is a modular, ROS 2 Jazzy autonomous mobile robot (AMR) software stack simulated in **Gazebo Harmonic**, featuring C++17 sensor validation, differential-drive kinematics/control, LiDAR obstacle safety classification, Extended Kalman Filter (EKF) sensor fusion, SLAM Toolbox mapping, Nav2 autonomous navigation, and Python-based performance benchmarking.

## 1. Problem Statement
Autonomous mobile robots operating in indoor warehouses must reliably localize despite wheel slip and sensor noise, construct maps of unknown environments, plan collision-free paths through narrow aisles, and react safely to static and moving obstacles.

## 2. Objectives
- Build a physics-accurate differential-drive robot (`ominav_bot`) in URDF/Xacro with 2D LiDAR, IMU, wheel encoders, and RGB camera.
- Implement C++17 nodes for sensor health diagnostics, differential-drive kinematics/control, and LiDAR corridor safety monitoring.
- Fuse wheel odometry and IMU data using `robot_localization` (EKF).
- Map unknown environments with `slam_toolbox` and navigate autonomously using ROS 2 Nav2.
- Quantify navigation performance across static and dynamic-obstacle warehouse scenarios using automated benchmarks.

## 3. Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\n(ominav_bot)"] -->|/scan, /imu/data, /odom, /camera/image_raw| BR["ros_gz_bridge"]
    BR --> SM["ominav_sensors\n(C++17)"]
    BR --> OD["ominav_obstacle_detection\n(C++17)"]
    BR --> EKF["ominav_localization\n(EKF 20 Hz)"]
    EKF -->|/odometry/filtered| SLAM["ominav_mapping\n(slam_toolbox)"]
    SLAM -->|/map| NAV["ominav_navigation\n(Nav2)"]
    NAV -->|/cmd_vel| BR
    EKF --> MON["ominav_monitoring\n(Python 3)"]
```

See [docs/architecture.md](docs/architecture.md) and [diagrams/system_architecture/README.md](diagrams/system_architecture/README.md) for TF tree and pipeline diagrams.

## 4. Technology Stack
- **Middleware**: ROS 2 Jazzy Jalisco (Ubuntu 24.04 LTS / WSL2)
- **Simulation**: Gazebo Harmonic (8.15.0) + `ros_gz_sim` + `ros_gz_bridge`
- **Languages**: C++17 (`rclcpp`, GoogleTest) & Python 3 (`rclpy`, `pytest`)
- **Localization & Mapping**: `robot_localization` (EKF), `slam_toolbox`
- **Navigation**: Nav2 (`NavfnPlanner`, `DWBLocalPlanner`, `bt_navigator`, `collision_monitor`)

## 5. Installation Instructions
See [docs/installation.md](docs/installation.md) for full dependency setup and `colcon build --symlink-install` instructions.

## 6. Folder Structure
- `src/ominav_description`: URDF/Xacro robot model (`ominav_bot`), inertias, RViz config
- `src/ominav_bringup`: Gazebo worlds (`simple_world.sdf`, `warehouse_world.sdf`, `warehouse_dynamic_world.sdf`), bridge config, `sim.launch.py`
- `src/ominav_sensors`: C++17 `sensor_monitor_node` + GoogleTest suite
- `src/ominav_control`: C++17 `diff_drive_controller_node` + kinematics GoogleTest suite
- `src/ominav_localization`: EKF config (`ekf.yaml`) + C++17 `localization_evaluator_node`
- `src/ominav_mapping`: SLAM Toolbox config (`slam.yaml`) + `slam.launch.py`
- `src/ominav_navigation`: Nav2 parameters (`nav2_params.yaml`) + `navigation.launch.py`
- `src/ominav_obstacle_detection`: C++17 `obstacle_detector_node` + GoogleTest suite
- `src/ominav_monitoring`: Python `performance_monitor_node` CSV logger
- `launch/ominav_full.launch.py`: Full-stack simulation + navigation launcher
- `scripts/`: `system_check.py`, `performance_analysis.py`
- `tests/`: `test_system_integration.py` (`pytest`)
- `docs/`, `diagrams/`, `config/`, `worlds/`, `maps/`, `results/`

## 7. How the Robot Works
`ominav_bot` uses a differential-drive base ($R = 0.08\text{ m}$, $L = 0.36\text{ m}$) with a low-friction rear caster. `ekf_filter_node` fuses `/odom` and `/imu/data` to publish `/odometry/filtered` and `odom -> base_footprint`. `slam_toolbox` builds `/map` and publishes `map -> odom`. Nav2 computes global A* paths and DWB local trajectories, guarded by `collision_monitor` and `obstacle_detector_node`.

## 8. Simulation Instructions
```bash
cd ~/ominav_project
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Full stack in warehouse environment (with RViz2)
ros2 launch launch/ominav_full.launch.py world:=warehouse_world.sdf headless:=false use_rviz:=true

# Run automated pre-flight & integration tests
python3 scripts/system_check.py
pytest -v tests/test_system_integration.py
colcon test && colcon test-result --verbose
```

## 9. Performance Metrics
Across 7 autonomous goals in 3 Gazebo Harmonic worlds (`simple_world`, `warehouse_static`, `warehouse_dynamic`), OmniNav achieved **7/7 (100%) goal completion** with **0 collisions** (minimum LiDAR clearance $\ge 0.524\text{ m}$). Full CSV logs are in `results/metrics/benchmark_results.csv` and summarized in [docs/testing_report.md](docs/testing_report.md).

![OmniNav Benchmark Summary](results/screenshots/benchmark_summary.svg)

## 10. Future Improvements
- Add visual odometry / AprilTag docking from `/camera/image_raw` using OpenCV.
- Integrate `gz_ros2_control` hardware interfaces for seamless sim-to-real transfer.
- Add AMCL localization mode launch for pre-mapped warehouse operation.
