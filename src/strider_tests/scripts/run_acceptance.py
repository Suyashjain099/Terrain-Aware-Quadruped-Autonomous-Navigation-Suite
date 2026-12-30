#!/usr/bin/env python3
# Copyright 2026 strider_ws authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Run all 5 headless acceptance scenarios against Gazebo Harmonic and score metrics."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from generate_report import compute_ate_rmse, compute_percentile, compute_rpe_rmse
from generate_report import render_markdown_report
from nav_msgs.msg import Odometry
import rclpy
from std_msgs.msg import Float32
from strider_msgs.msg import EstimatorHealth, MissionGoal, MissionStatus, TraversabilityStats
from strider_msgs.srv import ClearFaults, InjectFault

SCENARIOS = [
    {
        'name': 'flat_corridor',
        'goal': (3.5, 0.0),
        'timeout_sec': 25.0,
        'fault': None,
        'max_ate_m': 0.80,
        'tol_m': 0.65,
    },
    {
        'name': 'cluttered_debris',
        'goal': (6.2, 0.8),
        'timeout_sec': 35.0,
        'fault': None,
        'max_ate_m': 1.20,
        'tol_m': 1.00,
    },
    {
        'name': 'ramp_approach',
        'goal': (8.0, 2.5),
        'timeout_sec': 45.0,
        'fault': None,
        'max_ate_m': 1.50,
        'tol_m': 1.25,
    },
    {
        'name': 'slip_fault',
        'goal': (3.5, 0.0),
        'timeout_sec': 25.0,
        'fault': {'type': 1, 'mag': 0.8, 'dur': 5.0, 'seed': 42, 'delay_sec': 3.0},
        'max_ate_m': 1.50,
        'tol_m': 1.00,
    },
    {
        'name': 'moving_obstacle',
        'goal': (8.0, 0.0),
        'timeout_sec': 45.0,
        'fault': None,
        'max_ate_m': 1.50,
        'tol_m': 1.50,
    },
]


def _run_scenario(cfg):
    """Launch headless autonomy stack, execute one scenario, and return metrics."""
    proc = subprocess.Popen(
        [
            'ros2', 'launch', 'strider_mission', 'sim_with_autonomy.launch.py',
            'headless:=true', 'rviz:=false',
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )

    try:
        rclpy.init()
        node = rclpy.create_node(f"accept_{cfg['name']}")
        est_xy, gt_xy, latencies, roughs = [], [], [], []
        latest = {'x': 0.0, 'y': 0.0, 'gx': 0.0, 'gy': 0.0, 'has_odom': False,
                  'status': -1, 'detail': '', 'rejects': 0}

        def on_est(msg):
            latest['x'] = msg.pose.pose.position.x
            latest['y'] = msg.pose.pose.position.y
            latest['has_odom'] = True

        def on_gt(msg):
            latest['gx'] = msg.pose.pose.position.x + 8.0
            latest['gy'] = msg.pose.pose.position.y

        def on_health(msg):
            latest['rejects'] = max(latest['rejects'], int(msg.total_rejections))

        def on_status(msg):
            latest['status'] = int(msg.state)
            latest['detail'] = msg.detail

        node.create_subscription(Odometry, '/state_estimator/odom', on_est, 10)
        node.create_subscription(Odometry, '/ground_truth/odom', on_gt, 10)
        node.create_subscription(EstimatorHealth, '/estimator/health', on_health, 10)
        node.create_subscription(MissionStatus, '/mission/status', on_status, 10)
        node.create_subscription(
            Float32, '/planner/latency_ms', lambda m: latencies.append(float(m.data)), 10)
        node.create_subscription(
            TraversabilityStats, '/traversability/stats',
            lambda m: roughs.append(float(m.mean_roughness_m)), 10)

        goal_pub = node.create_publisher(MissionGoal, '/mission/goal', 10)
        inject_cli = node.create_client(InjectFault, '/fault_injector/inject')
        clear_cli = node.create_client(ClearFaults, '/fault_injector/clear')

        # Wait for both ESKF odom and live traversability map readiness
        t_wait = time.monotonic()
        while (not latest['has_odom'] or not roughs) and (time.monotonic() - t_wait) < 22.0:
            rclpy.spin_once(node, timeout_sec=0.1)

        if clear_cli.wait_for_service(timeout_sec=2.0):
            clear_cli.call_async(ClearFaults.Request())

        goal = MissionGoal()
        goal.goal_id = cfg['name']
        goal.target_pose.header.frame_id = 'odom'
        goal.target_pose.pose.position.x = float(cfg['goal'][0])
        goal.target_pose.pose.position.y = float(cfg['goal'][1])
        goal.target_pose.pose.orientation.w = 1.0
        goal.max_speed_mps = 0.55
        goal.prefer_safe_terrain = True
        goal_pub.publish(goal)

        fault_sent = False
        t0 = time.monotonic()
        last_sample = 0.0
        reached = False
        while (time.monotonic() - t0) < cfg['timeout_sec']:
            rclpy.spin_once(node, timeout_sec=0.05)
            el = time.monotonic() - t0
            if (el - last_sample) >= 0.25 and latest['has_odom']:
                last_sample = el
                est_xy.append((latest['x'], latest['y']))
                gt_xy.append((latest['gx'], latest['gy']))

            if cfg['fault'] and not fault_sent and el >= cfg['fault']['delay_sec']:
                fault_sent = True
                if inject_cli.wait_for_service(timeout_sec=1.0):
                    req = InjectFault.Request()
                    req.fault_type = cfg['fault']['type']
                    req.enable = True
                    req.magnitude = cfg['fault']['mag']
                    req.duration_sec = cfg['fault']['dur']
                    req.seed = cfg['fault']['seed']
                    inject_cli.call_async(req)

            dist_gt = math.hypot(latest['gx'] - cfg['goal'][0], latest['gy'] - cfg['goal'][1])
            if el > 3.0 and dist_gt <= cfg['tol_m']:
                reached = True
                break

        final_dist = math.hypot(latest['gx'] - cfg['goal'][0], latest['gy'] - cfg['goal'][1])
        ate = compute_ate_rmse(est_xy, gt_xy)
        rpe = compute_rpe_rmse(est_xy, gt_xy, step=1)
        p99 = compute_percentile(latencies, 99.0)
        mean_rough = (sum(roughs) / len(roughs)) if roughs else 0.0

        passed = (
            reached
            and math.isfinite(ate)
            and ate <= cfg['max_ate_m']
            and p99 < 50.0
        )
        if cfg['fault']:
            passed = (latest['rejects'] > 0) and math.isfinite(ate) and (ate <= cfg['max_ate_m'])

        note = 'Reached goal' if reached else f"final gt=({latest['gx']:.1f},{latest['gy']:.1f})"
        if cfg['fault']:
            note += f", slip_rejects={latest['rejects']}"

        node.destroy_node()
        rclpy.shutdown()
        return {
            'name': cfg['name'],
            'passed': bool(passed),
            'final_dist_m': final_dist,
            'ate_rmse_m': ate if math.isfinite(ate) else 999.0,
            'rpe_rmse_m': rpe if math.isfinite(rpe) else 999.0,
            'p99_latency_ms': p99,
            'mean_roughness_m': mean_rough,
            'slip_rejections': latest['rejects'],
            'note': note,
        }
    finally:
        # Kill the entire launch process group (Gazebo + all child ROS 2 nodes)
        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, signal.SIGTERM)
            proc.wait(timeout=8)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
        time.sleep(2.5)


def main():
    """Execute acceptance scenarios and write JSON + Markdown report."""
    parser = argparse.ArgumentParser(description='Run strider_ws headless acceptance suite.')
    parser.add_argument('--only', help='Run a single named scenario.')
    parser.add_argument('--json-out', default='/strider_ws/docs/acceptance_results.json')
    parser.add_argument('--md-out', default='/strider_ws/docs/acceptance_report.md')
    args = parser.parse_args()

    selected = [s for s in SCENARIOS if not args.only or s['name'] == args.only]
    results = []
    for cfg in selected:
        print(f"=== Running scenario: {cfg['name']} ===", flush=True)
        res = _run_scenario(cfg)
        print(f" -> {'PASS' if res['passed'] else 'FAIL'} | "
              f"dist={res['final_dist_m']:.2f}m ATE={res['ate_rmse_m']:.3f}m "
              f"p99={res['p99_latency_ms']:.2f}ms rejects={res['slip_rejections']}", flush=True)
        results.append(res)

    json_path = Path(args.json_out)
    json_path.parent.mkdir(parents=True, exist_ok=True)
    json_path.write_text(json.dumps({'scenarios': results}, indent=2), encoding='utf-8')

    md_path = Path(args.md_out)
    md_path.write_text(render_markdown_report(results), encoding='utf-8')
    print(f'Saved report to {md_path}', flush=True)


if __name__ == '__main__':
    main()
