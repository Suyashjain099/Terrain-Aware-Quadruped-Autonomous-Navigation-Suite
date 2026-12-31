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
from rclpy.qos import QoSProfile, ReliabilityPolicy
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
        'timeout_sec': 50.0,
        'fault': None,
        'max_ate_m': 1.50,
        'tol_m': 1.50,
    },
    {
        'name': 'platform_cliff_exit',
        'waypoints': [(7.4, 2.75), (11.4, 2.75), (12.6, 0.0), (0.0, 0.0)],
        'goal': (0.0, 0.0),
        'timeout_sec': 140.0,
        'fault': None,
        'max_ate_m': 1.50,
        'tol_m': 0.85,
        'require_ramp_descent': True,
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
        latest = {
            'x': 0.0, 'y': 0.0, 'gx': 0.0, 'gy': 0.0, 'gz': 0.0,
            'has_odom': False, 'has_status': False,
            'status': -1, 'detail': '', 'active_goal_id': '', 'rejects': 0,
            'on_platform': False, 'used_ramp_down': False, 'cliff_fall': False,
        }

        def on_est(msg):
            latest['x'] = msg.pose.pose.position.x
            latest['y'] = msg.pose.pose.position.y
            latest['has_odom'] = True

        def on_gt(msg):
            px = msg.pose.pose.position.x
            py = msg.pose.pose.position.y
            pz = msg.pose.pose.position.z
            latest['gx'] = px + 8.0
            latest['gy'] = py
            latest['gz'] = pz
            if pz > 0.65 and 4.1 < px < 7.9 and -3.9 < py < 3.9:
                latest['on_platform'] = True
            if latest['on_platform']:
                if 0.2 < px < 4.0 and 1.4 < py < 4.1 and 0.15 < pz < 0.62:
                    latest['used_ramp_down'] = True
                if (
                    pz < 0.55 and 0.2 < px < 9.0 and -5.0 < py < 5.0
                    and (py < 1.3 or px > 7.9 or py > 4.1)
                ):
                    latest['cliff_fall'] = True

        def on_health(msg):
            latest['rejects'] = max(latest['rejects'], int(msg.total_rejections))

        def on_status(msg):
            latest['has_status'] = True
            latest['status'] = int(msg.state)
            latest['detail'] = msg.detail
            latest['active_goal_id'] = msg.active_goal_id

        qos_rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        qos_best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Odometry, '/state_estimator/odom', on_est, qos_rel)
        node.create_subscription(Odometry, '/ground_truth/odom', on_gt, qos_best)
        node.create_subscription(EstimatorHealth, '/estimator/health', on_health, qos_rel)
        node.create_subscription(MissionStatus, '/mission/status', on_status, qos_rel)
        node.create_subscription(
            Float32, '/planner/latency_ms', lambda m: latencies.append(float(m.data)), qos_rel)
        node.create_subscription(
            TraversabilityStats, '/traversability/stats',
            lambda m: roughs.append(float(m.mean_roughness_m)), qos_rel)

        goal_pub = node.create_publisher(MissionGoal, '/mission/goal', qos_rel)
        inject_cli = node.create_client(InjectFault, '/fault_injector/inject')
        clear_cli = node.create_client(ClearFaults, '/fault_injector/clear')

        # Wait for ESKF odom, live traversability map, and active lifecycle mission manager
        t_wait = time.monotonic()
        while (
            (not latest['has_odom'] or not latest['has_status'] or not roughs)
            and (time.monotonic() - t_wait) < 30.0
        ):
            rclpy.spin_once(node, timeout_sec=0.1)

        if clear_cli.wait_for_service(timeout_sec=2.0):
            clear_cli.call_async(ClearFaults.Request())

        waypoints = cfg.get('waypoints') or [cfg['goal']]
        wp_idx = 0

        def make_goal(gid, xy):
            msg = MissionGoal()
            msg.goal_id = gid
            msg.target_pose.header.frame_id = 'odom'
            msg.target_pose.pose.position.x = float(xy[0])
            msg.target_pose.pose.position.y = float(xy[1])
            msg.target_pose.pose.orientation.w = 1.0
            msg.max_speed_mps = 0.55
            msg.prefer_safe_terrain = True
            return msg

        def wp_id(idx):
            return cfg['name'] if len(waypoints) == 1 else f"{cfg['name']}_{idx}"

        active_gid = wp_id(wp_idx)
        goal_pub.publish(make_goal(active_gid, waypoints[wp_idx]))
        last_pub = 0.0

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

            # Re-send active waypoint until strider_mission acknowledges its goal_id
            if latest['active_goal_id'] != active_gid and (el - last_pub) >= 0.5:
                last_pub = el
                goal_pub.publish(make_goal(active_gid, waypoints[wp_idx]))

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

            # Advance multi-waypoint scenarios when mission manager reports Goal reached
            if (
                wp_idx < len(waypoints) - 1
                and latest['active_goal_id'] == active_gid
                and latest['status'] == 0
                and latest['detail'] == 'Goal reached'
            ):
                wp_idx += 1
                active_gid = wp_id(wp_idx)
                last_pub = el
                goal_pub.publish(make_goal(active_gid, waypoints[wp_idx]))
                continue

            if wp_idx == len(waypoints) - 1:
                dist_gt = math.hypot(
                    latest['gx'] - cfg['goal'][0], latest['gy'] - cfg['goal'][1])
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
        if cfg.get('require_ramp_descent'):
            passed = passed and latest['used_ramp_down'] and not latest['cliff_fall']
        if cfg['fault']:
            passed = (latest['rejects'] > 0) and math.isfinite(ate) and (ate <= cfg['max_ate_m'])

        note = 'Reached goal' if reached else f"final gt=({latest['gx']:.1f},{latest['gy']:.1f})"
        if cfg.get('require_ramp_descent'):
            note += (
                f", ramp_down={latest['used_ramp_down']}, cliff_fall={latest['cliff_fall']}"
            )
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
