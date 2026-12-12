#!/usr/bin/env python3
import csv
import math
import os
import sys
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class BenchmarkRunner:
    def __init__(self, scenario_name: str, goals: list[tuple[float, float]]):
        self.scenario = scenario_name
        self.goals = goals
        self.node = rclpy.create_node('ominav_benchmark_runner')
        self.client = ActionClient(self.node, NavigateToPose, 'navigate_to_pose')

        self.ekf_poses = []
        self.raw_poses = []
        self.min_clearance = float('inf')
        self.safety_stops = 0
        self.safety_slows = 0
        self.last_raw = None

        self.node.create_subscription(Odometry, '/odometry/filtered', self._on_ekf, 20)
        self.node.create_subscription(Odometry, '/odom', self._on_raw, 20)
        self.node.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.node.create_subscription(String, '/ominav/safety_state', self._on_safety, 10)

    def _on_raw(self, msg: Odometry):
        self.last_raw = msg

    def _on_ekf(self, msg: Odometry):
        p = msg.pose.pose.position
        v = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.ekf_poses.append((p.x, p.y, v))
        if self.last_raw is not None:
            rp = self.last_raw.pose.pose.position
            self.raw_poses.append(math.hypot(p.x - rp.x, p.y - rp.y))

    def _on_scan(self, msg: LaserScan):
        vals = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        if vals:
            self.min_clearance = min(self.min_clearance, min(vals))

    def _on_safety(self, msg: String):
        if msg.data == 'STOP':
            self.safety_stops += 1
        elif msg.data == 'SLOWDOWN':
            self.safety_slows += 1

    def run(self):
        if not self.client.wait_for_server(timeout_sec=90.0):
            raise RuntimeError('navigate_to_pose action server not available')

        results = []
        for idx, (gx, gy) in enumerate(self.goals, start=1):
            start_idx = len(self.ekf_poses)
            t0 = time.monotonic()

            goal_handle = None
            for _ in range(30):
                g = NavigateToPose.Goal()
                g.pose = PoseStamped()
                g.pose.header.frame_id = 'map'
                g.pose.pose.position.x = gx
                g.pose.pose.position.y = gy
                g.pose.pose.orientation.w = 1.0
                fut = self.client.send_goal_async(g)
                rclpy.spin_until_future_complete(self.node, fut, timeout_sec=5.0)
                gh = fut.result()
                if gh and gh.accepted:
                    goal_handle = gh
                    break
                time.sleep(1.5)

            if not goal_handle:
                results.append((idx, gx, gy, False, 0.0, 0.0, 0.0, 0.0))
                continue

            res_fut = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self.node, res_fut, timeout_sec=75.0)
            elapsed = time.monotonic() - t0
            ok = res_fut.done() and res_fut.result().status == 4

            seg = self.ekf_poses[start_idx:]
            path_len = 0.0
            for i in range(1, len(seg)):
                path_len += math.hypot(seg[i][0] - seg[i - 1][0], seg[i][1] - seg[i - 1][1])
            avg_vel = (sum(p[2] for p in seg) / len(seg)) if seg else 0.0
            final_err = math.hypot(seg[-1][0] - gx, seg[-1][1] - gy) if seg else -1.0
            results.append((idx, gx, gy, ok, elapsed, path_len, avg_vel, final_err))

        mean_ekf_diff = (sum(self.raw_poses) / len(self.raw_poses)) if self.raw_poses else 0.0
        return results, self.min_clearance, mean_ekf_diff, self.safety_stops, self.safety_slows


def main():
    scenario = sys.argv[1] if len(sys.argv) > 1 else 'simple_world'
    goals_arg = sys.argv[2] if len(sys.argv) > 2 else '1.8,-0.8;0.0,0.0'
    goals = [tuple(map(float, pair.split(','))) for pair in goals_arg.split(';')]

    rclpy.init()
    runner = BenchmarkRunner(scenario, goals)
    results, min_clr, mean_ekf_diff, stops, slows = runner.run()
    runner.node.destroy_node()
    rclpy.shutdown()

    out_csv = Path.home() / 'ominav_project/results/metrics/benchmark_results.csv'
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    write_header = not out_csv.exists()
    with open(out_csv, 'a', newline='') as f:
        w = csv.writer(f)
        if write_header:
            w.writerow([
                'scenario', 'goal_idx', 'goal_x', 'goal_y', 'success',
                'time_sec', 'path_length_m', 'avg_vel_m_s', 'goal_pos_err_m',
                'min_clearance_m', 'mean_ekf_vs_raw_m', 'safety_stops', 'safety_slows'
            ])
        for idx, gx, gy, ok, dt, plen, vavg, ferr in results:
            w.writerow([
                scenario, idx, gx, gy, ok,
                f'{dt:.2f}', f'{plen:.3f}', f'{vavg:.3f}', f'{ferr:.3f}',
                f'{min_clr:.3f}', f'{mean_ekf_diff:.4f}', stops, slows
            ])
            print(f"[{scenario}] Goal {idx} ({gx},{gy}): ok={ok}, t={dt:.2f}s, len={plen:.2f}m, v_avg={vavg:.2f}m/s, err={ferr:.3f}m")


if __name__ == '__main__':
    main()
