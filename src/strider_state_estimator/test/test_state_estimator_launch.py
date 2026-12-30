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

"""Headless launch_testing integration suite for strider_state_estimator."""

import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from strider_msgs.msg import EstimatorHealth


@pytest.mark.launch_test
def generate_test_description():
    """Start state_estimator_node standalone for headless testing."""
    node = launch_ros.actions.Node(
        package='strider_state_estimator',
        executable='state_estimator_node',
        name='strider_state_estimator',
        parameters=[{
            'use_sim_time': False,
            'vel_mahalanobis_threshold': 3.5,
            'max_consecutive_rejections': 3,
            'publish_tf': False,
        }],
        output='screen',
    )
    return (
        launch.LaunchDescription([
            node,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'estimator_node': node},
    )


class TestStateEstimatorIntegration(unittest.TestCase):
    """Verify ESKF tracks clean motion and rejects foot-slip spikes."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_state_estimator_client')
        self.odom_msgs = []
        self.health_msgs = []

        self.imu_pub = self.node.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
        self.leg_pub = self.node.create_publisher(Odometry, '/leg_odom', 10)

        self.node.create_subscription(
            Odometry, '/state_estimator/odom', self.odom_msgs.append, 10)
        self.node.create_subscription(
            EstimatorHealth, '/estimator/health', self.health_msgs.append, 10)

    def tearDown(self):
        self.node.destroy_node()

    def _step(self, vel_x, count, dt=0.02):
        for _ in range(count):
            stamp = self.node.get_clock().now().to_msg()
            imu = Imu()
            imu.header.stamp = stamp
            imu.linear_acceleration.z = 9.80665
            self.imu_pub.publish(imu)

            odom = Odometry()
            odom.header.stamp = stamp
            odom.pose.pose.orientation.w = 1.0
            odom.twist.twist.linear.x = vel_x
            self.leg_pub.publish(odom)

            rclpy.spin_once(self.node, timeout_sec=0.05)
            time.sleep(dt)

    def _drain(self, duration_sec=0.2):
        deadline = time.monotonic() + duration_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def test_clean_tracking_and_slip_rejection(self):
        # 1. Warm up cleanly at rest
        self._step(0.0, 25)
        self._drain()
        self.assertGreater(len(self.health_msgs), 0)
        self.assertFalse(self.health_msgs[-1].slip_detected)

        # 2. Inject sudden foot-slip velocity spike (+2.5 m/s)
        self.health_msgs.clear()
        self._step(2.5, 10)
        self._drain()
        self.assertGreater(len(self.health_msgs), 0)
        self.assertTrue(self.health_msgs[-1].slip_detected)
        self.assertTrue(self.health_msgs[-1].degraded)
        self.assertGreater(self.health_msgs[-1].total_rejections, 0)
        # Estimated velocity should stay near 0 despite the 2.5 m/s slip spike
        self.assertLess(abs(self.odom_msgs[-1].twist.twist.linear.x), 0.2)
