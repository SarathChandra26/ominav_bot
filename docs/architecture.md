# OmniNav Architecture

## Workspace Layout & ROS 2 Conventions
OmniNav is organized as a standard `colcon` workspace at `~/ominav_project/` with 9 modular ROS 2 Jazzy packages under `src/`, alongside top-level `config/`, `worlds/`, `maps/`, `launch/`, `scripts/`, `tests/`, `docs/`, `diagrams/`, and `results/` directories. Canonical package resources (URDF, launch files, YAML configs, SDF worlds) are stored inside their respective ROS 2 packages so `ament_index_python` resolves paths portably without hardcoded absolute paths, and synchronized copies are provided at the workspace root for quick inspection.

## Sensor Data & Localization Pipeline

```mermaid
flowchart TD
    L["2D LiDAR (/scan, 10 Hz)"] --> SM["sensor_monitor_node"]
    I["IMU (/imu/data, 50 Hz)"] --> EKF["robot_localization EKF (20 Hz)"]
    O["Wheel Odom (/odom, 50 Hz)"] --> EKF
    EKF -->|/odometry/filtered| NAV["Nav2 (DWB + Navfn)"]
    SM -->|/scan_filtered, /diagnostics| MON["Monitoring"]
    L --> SLAM["slam_toolbox"]
    SLAM -->|/map| NAV
```

## Navigation & Control Pipeline

```mermaid
flowchart LR
    Goal["NavigateToPose Goal"] --> BT["bt_navigator"]
    BT --> Planner["NavfnPlanner (A*)"]
    Planner --> Controller["DWBLocalPlanner"]
    Controller --> Smoother["velocity_smoother"]
    Smoother --> ColMon["collision_monitor"]
    ColMon -->|/cmd_vel| Gazebo["Gazebo DiffDrive"]
```
