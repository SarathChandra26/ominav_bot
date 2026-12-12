# ROS 2 Topics & Frames Reference

| Topic | Type | Publisher | Purpose |
| :--- | :--- | :--- | :--- |
| `/scan` | `sensor_msgs/msg/LaserScan` | `ros_gz_bridge` | 360-beam 2D LiDAR (10 Hz, `laser_frame`) |
| `/scan_filtered` | `sensor_msgs/msg/LaserScan` | `sensor_monitor_node` | Sanitized LiDAR scan |
| `/imu/data` | `sensor_msgs/msg/Imu` | `ros_gz_bridge` | 6-axis IMU (50 Hz, `imu_link`) |
| `/odom` | `nav_msgs/msg/Odometry` | `ros_gz_bridge` | Raw wheel odometry (50 Hz) |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | `ekf_filter_node` | EKF fused odometry (20 Hz) |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `ros_gz_bridge` | 320x240 RGB camera (15 Hz, `camera_link`) |
| `/joint_states` | `sensor_msgs/msg/JointState` | `ros_gz_bridge` | Wheel joint states |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `collision_monitor` / `diff_drive_controller_node` | Velocity command to Gazebo |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `slam_toolbox` | Live 2D occupancy grid |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | `sensor_monitor_node` | Sensor health, Hz, noise stats |
| `/ominav/safety_state` | `std_msgs/msg/String` | `obstacle_detector_node` | `CLEAR` / `SLOWDOWN` / `STOP` |
