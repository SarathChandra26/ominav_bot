import csv
import math
import os
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class PerformanceMonitorNode(Node):
    def __init__(self):
        super().__init__('performance_monitor_node')
        default_csv = str(Path.home() / 'ominav_project/results/metrics/live_metrics.csv')
        self.declare_parameter('csv_path', default_csv)
        self.csv_path = self.get_parameter('csv_path').get_parameter_value().string_value
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)

        self.prev_x = None
        self.prev_y = None
        self.path_length = 0.0
        self.speed_samples = []
        self.min_clearance = float('inf')
        self.last_raw_odom = None
        self.ekf_raw_diffs = []

        self.create_subscription(Odometry, '/odometry/filtered', self.on_ekf_odom, 20)
        self.create_subscription(Odometry, '/odom', self.on_raw_odom, 20)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

        self.csv_file = open(self.csv_path, 'w', newline='')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow([
            'time_sec', 'ekf_x', 'ekf_y', 'speed_m_s',
            'path_length_m', 'min_clearance_m', 'ekf_vs_raw_m'
        ])
        self.timer = self.create_timer(1.0, self.log_metrics)
        self.last_ekf = None
        self.get_logger().info(f'PerformanceMonitorNode logging to {self.csv_path}')

    def on_raw_odom(self, msg: Odometry):
        self.last_raw_odom = msg

    def on_ekf_odom(self, msg: Odometry):
        self.last_ekf = msg
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.prev_x is not None:
            self.path_length += math.hypot(x - self.prev_x, y - self.prev_y)
        self.prev_x, self.prev_y = x, y

        v = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.speed_samples.append(v)

        if self.last_raw_odom is not None:
            rx = self.last_raw_odom.pose.pose.position.x
            ry = self.last_raw_odom.pose.pose.position.y
            self.ekf_raw_diffs.append(math.hypot(x - rx, y - ry))

    def on_scan(self, msg: LaserScan):
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        if valid:
            m = min(valid)
            if m < self.min_clearance:
                self.min_clearance = m

    def log_metrics(self):
        if self.last_ekf is None:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        x = self.last_ekf.pose.pose.position.x
        y = self.last_ekf.pose.pose.position.y
        v = self.speed_samples[-1] if self.speed_samples else 0.0
        diff = self.ekf_raw_diffs[-1] if self.ekf_raw_diffs else 0.0
        clr = self.min_clearance if math.isfinite(self.min_clearance) else -1.0
        self.writer.writerow([f'{t:.2f}', f'{x:.4f}', f'{y:.4f}', f'{v:.4f}',
                              f'{self.path_length:.4f}', f'{clr:.4f}', f'{diff:.4f}'])
        self.csv_file.flush()

    def destroy_node(self):
        if hasattr(self, 'csv_file') and not self.csv_file.closed:
            self.csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PerformanceMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
