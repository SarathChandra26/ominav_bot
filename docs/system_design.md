# System Design & Mathematical Foundations

## 1. Differential-Drive Kinematics (`ominav_control`)
With wheel radius $R = 0.08\text{ m}$ and wheel separation $L = 0.36\text{ m}$:
- **Inverse Kinematics**:
  $$\omega_L = \frac{v - \frac{L}{2}\omega}{R}, \quad \omega_R = \frac{v + \frac{L}{2}\omega}{R}$$
- **Forward Kinematics**:
  $$v = \frac{R}{2}(\omega_R + \omega_L), \quad \omega = \frac{R}{L}(\omega_R - \omega_L)$$
- **Rate Limiting & Feedback**: `DiffDriveControllerNode` enforces $|v| \le 0.60\text{ m/s}$, $|\omega| \le 1.50\text{ rad/s}$, acceleration bounds ($1.20\text{ m/s}^2$, $2.50\text{ rad/s}^2$), and proportional velocity feedback against `/odom`.

## 2. EKF Sensor Fusion (`ominav_localization`)
`ekf_filter_node` (`robot_localization`) runs in `two_d_mode: true` at `20.0 Hz`, fusing:
- `/odom`: linear velocities $(v_x, v_y)$ and yaw rate $\dot{\psi}$.
- `/imu/data`: yaw orientation $\psi$, yaw rate $\dot{\psi}$, and longitudinal acceleration $a_x$ (with gravitational acceleration removed).

## 3. LiDAR Safety & Obstacle Detection (`ominav_obstacle_detection`)
`ObstacleDetectorNode` evaluates forward-corridor beams ($|\theta| \le 0.65\text{ rad}$), clusters nearby returns ($< 0.25\text{ m}$ adjacency), and classifies `/ominav/safety_state`:
- `STOP` ($d_{\min} \le 0.50\text{ m}$)
- `SLOWDOWN` ($0.50\text{ m} < d_{\min} \le 1.20\text{ m}$)
- `CLEAR` ($d_{\min} > 1.20\text{ m}$)
