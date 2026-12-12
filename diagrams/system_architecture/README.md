# OmniNav System Architecture Diagrams

## 1. ROS 2 Node & Data Flow Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\n(ominav_bot + Worlds)"] -->|/scan, /imu/data, /odom, /joint_states, /camera/image_raw, /clock| BR["ros_gz_bridge"]
    BR --> SM["sensor_monitor_node\n(C++17)"]
    BR --> OD["obstacle_detector_node\n(C++17)"]
    BR --> EKF["ekf_filter_node\n(robot_localization)"]
    EKF -->|/odometry/filtered + TF odom->base_footprint| SLAM["slam_toolbox\n(online_async)"]
    SLAM -->|/map + TF map->odom| NAV["Nav2 Stack\n(Planner, DWB, BT, Collision Monitor)"]
    OD -->|/ominav/safety_state| NAV
    EKF --> PM["performance_monitor_node\n(Python 3)"]
    NAV -->|/cmd_vel| BR
```

## 2. TF Coordinate Frame Tree

```mermaid
graph TD
    map["map"] -->|slam_toolbox| odom["odom"]
    odom -->|ekf_filter_node| base_footprint["base_footprint"]
    base_footprint -->|robot_state_publisher| base_link["base_link"]
    base_link -->|fixed| laser_frame["laser_frame"]
    base_link -->|fixed| imu_link["imu_link"]
    base_link -->|fixed| camera_link["camera_link"]
    base_link -->|continuous| left_wheel_link["left_wheel_link"]
    base_link -->|continuous| right_wheel_link["right_wheel_link"]
    base_link -->|fixed| caster_wheel_link["caster_wheel_link"]
```
