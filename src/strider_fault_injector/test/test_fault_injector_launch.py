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

"""Headless launch_testing integration suite for strider_fault_injector."""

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
from sensor_msgs.msg import Imu, PointCloud2
from strider_msgs.msg import FaultEvent
from strider_msgs.srv import ClearFaults, InjectFault


@pytest.mark.launch_test
def generate_test_description():
    """Start fault_injector_node standalone for headless integration tests."""
    node = launch_ros.actions.Node(
        package='strider_fault_injector',
        executable='fault_injector_node',
        name='strider_fault_injector',
        parameters=[{'use_sim_time': False, 'baseline_vel_stddev_mps': 0.0}],
        output='screen',
    )
    return (
        launch.LaunchDescription([
            node,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'fault_node': node},
    )


class TestFaultInjectorIntegration(unittest.TestCase):
    """Verify service-controlled faults visibly modify sensor topics."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_fault_injector_client')
        self.imu_msgs = []
        self.lidar_msgs = []
        self.odom_msgs = []

        self.imu_pub = self.node.create_publisher(
            Imu, '/imu/data_raw', qos_profile_sensor_data)
        self.lidar_pub = self.node.create_publisher(
            PointCloud2, '/lidar/points', qos_profile_sensor_data)
        self.odom_pub = self.node.create_publisher(
            Odometry, '/ground_truth/odom', 10)

        self.node.create_subscription(
            Imu, '/imu/data', self.imu_msgs.append, qos_profile_sensor_data)
        self.node.create_subscription(
            PointCloud2, '/lidar/points_faulted',
            self.lidar_msgs.append, qos_profile_sensor_data)
        self.node.create_subscription(
            Odometry, '/leg_odom', self.odom_msgs.append, 10)

        self.inject_cli = self.node.create_client(InjectFault, '/fault_injector/inject')
        self.clear_cli = self.node.create_client(ClearFaults, '/fault_injector/clear')
        self.assertTrue(self.inject_cli.wait_for_service(timeout_sec=5.0))
        self.assertTrue(self.clear_cli.wait_for_service(timeout_sec=5.0))

    def tearDown(self):
        self.node.destroy_node()

    def _call_inject(self, fault_type, enable=True, magnitude=1.0, seed=7):
        req = InjectFault.Request()
        req.fault_type = fault_type
        req.enable = enable
        req.magnitude = magnitude
        req.duration_sec = 0.0
        req.seed = seed
        future = self.inject_cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        self.assertTrue(future.done())
        self.assertTrue(future.result().success)

    def _call_clear(self):
        future = self.clear_cli.call_async(ClearFaults.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        self.assertTrue(future.done())
        self.assertTrue(future.result().success)

    def _pump(self, count=10, dt=0.02):
        for _ in range(count):
            stamp = self.node.get_clock().now().to_msg()
            imu = Imu()
            imu.header.stamp = stamp
            self.imu_pub.publish(imu)

            cloud = PointCloud2()
            cloud.header.stamp = stamp
            self.lidar_pub.publish(cloud)

            odom = Odometry()
            odom.header.stamp = stamp
            odom.pose.pose.orientation.w = 1.0
            odom.twist.twist.linear.x = 0.5
            self.odom_pub.publish(odom)

            rclpy.spin_once(self.node, timeout_sec=0.05)
            time.sleep(dt)

    def _drain(self, duration_sec=0.15):
        deadline = time.monotonic() + duration_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def test_faults_modify_and_recover_streams(self):
        # Baseline: streams flow normally
        self._pump(10)
        self.assertGreater(len(self.lidar_msgs), 0)
        self.assertGreater(len(self.imu_msgs), 0)
        self.assertGreater(len(self.odom_msgs), 0)

        # 1. LiDAR total blackout (drain in-flight baseline msgs first)
        self._call_inject(FaultEvent.FAULT_LIDAR_DROPOUT, True, 1.0)
        self._drain()
        self.lidar_msgs.clear()
        self._pump(10)
        self._drain()
        self.assertEqual(len(self.lidar_msgs), 0)

        # 2. IMU gyro drift
        self._call_inject(FaultEvent.FAULT_IMU_GYRO_DRIFT, True, 0.5)
        self._drain()
        self.imu_msgs.clear()
        self._pump(15)
        self._drain()
        self.assertGreater(len(self.imu_msgs), 0)
        self.assertGreater(abs(self.imu_msgs[-1].angular_velocity.z), 0.05)

        # 3. Foot slip deviates leg odom from ground truth (x=0.0)
        self._call_inject(FaultEvent.FAULT_FOOT_SLIP, True, 1.0)
        self._drain()
        self.odom_msgs.clear()
        self._pump(15)
        self._drain()
        self.assertGreater(len(self.odom_msgs), 0)
        self.assertGreater(abs(self.odom_msgs[-1].pose.pose.position.x), 0.05)

        # 4. Clear restores LiDAR & resets drift
        self._call_clear()
        self._drain()
        self.lidar_msgs.clear()
        self.imu_msgs.clear()
        self._pump(10)
        self._drain()
        self.assertGreater(len(self.lidar_msgs), 0)
        self.assertAlmostEqual(self.imu_msgs[-1].angular_velocity.z, 0.0, places=5)
