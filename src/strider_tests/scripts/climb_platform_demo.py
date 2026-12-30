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

"""Autonomous multi-waypoint mission: navigate up the green ramp to platform center."""

import math
import time

from nav_msgs.msg import Odometry
import rclpy
from strider_msgs.msg import MissionGoal, MissionStatus


WAYPOINTS = [
    ('aisle_clear', 3.5, 1.2, 0.65),        # Gazebo (-4.5, 1.20): clear start corridor
    ('ramp_entry', 7.6, 2.75, 0.50),        # Gazebo (-0.4, 2.75): centered at green ramp foot
    ('ramp_mid', 10.2, 2.75, 0.60),         # Gazebo ( 2.2, 2.75): climbing the 9.9 deg green ramp
    ('ramp_top', 13.0, 2.65, 0.75),         # Gazebo (~5.8, 2.65): fully on flat platform top
    ('platform_center', 13.0, 0.0, 0.55),   # Gazebo (~5.8, 0.00): dead-center of loading platform
]


def _make_goal(goal_id, x, y, max_speed=0.55):
    goal = MissionGoal()
    goal.goal_id = goal_id
    goal.target_pose.header.frame_id = 'odom'
    goal.target_pose.pose.position.x = float(x)
    goal.target_pose.pose.position.y = float(y)
    goal.target_pose.pose.orientation.w = 1.0
    goal.max_speed_mps = float(max_speed)
    goal.prefer_safe_terrain = True
    return goal


def main():
    """Send sequential waypoints to climb the ramp and stop at platform center."""
    rclpy.init()
    node = rclpy.create_node('climb_platform_demo')
    st = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'has_odom': False, 'status': -1, 'detail': ''}

    def on_odom(msg):
        st['x'] = msg.pose.pose.position.x
        st['y'] = msg.pose.pose.position.y
        st['z'] = msg.pose.pose.position.z
        st['has_odom'] = True

    def on_status(msg):
        st['status'] = int(msg.state)
        st['detail'] = msg.detail

    node.create_subscription(Odometry, '/state_estimator/odom', on_odom, 10)
    node.create_subscription(MissionStatus, '/mission/status', on_status, 10)
    pub = node.create_publisher(MissionGoal, '/mission/goal', 10)

    print('Waiting for /state_estimator/odom...', flush=True)
    while not st['has_odom']:
        rclpy.spin_once(node, timeout_sec=0.1)

    for name, gx, gy, tol in WAYPOINTS:
        print(f'Sending waypoint {name}: odom=({gx:.2f}, {gy:.2f})', flush=True)
        pub.publish(_make_goal(name, gx, gy))
        t0 = time.monotonic()
        last_log = -2.0
        retries = 0
        while (time.monotonic() - t0) < 40.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            dist = math.hypot(gx - st['x'], gy - st['y'])
            el = time.monotonic() - t0
            if (el - last_log) >= 2.0:
                last_log = el
                print(
                    f"  t={el:4.1f}s est=({st['x']:5.2f}, {st['y']:5.2f}, {st['z']:4.2f}) "
                    f"dist={dist:4.2f}m state={st['status']} ({st['detail']})",
                    flush=True,
                )
            if st['status'] == 5 and el > 2.0 and retries < 2:
                retries += 1
                print(f'  -> Transient SAFE_STOP on {name}, retry {retries}/2', flush=True)
                pub.publish(_make_goal(f'{name}_r{retries}', gx, gy))
                time.sleep(0.3)
            if dist <= tol or (st['status'] == 0 and el > 2.0 and dist <= tol + 0.35):
                print(f'  -> Reached {name}!', flush=True)
                break

    print(
        f"Mission finished at est=({st['x']:.2f}, {st['y']:.2f}, {st['z']:.2f})",
        flush=True,
    )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
