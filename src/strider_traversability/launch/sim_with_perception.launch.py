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

"""Launch simulation, fault injector, ESKF, elevation map, and traversability."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Return the launch description for the full M4 perception stack."""
    pkg_est = get_package_share_directory('strider_state_estimator')
    pkg_elev = get_package_share_directory('strider_elevation_map')
    pkg_trav = get_package_share_directory('strider_traversability')

    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    sim_est_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_est, 'launch', 'sim_with_estimator.launch.py')
        ),
        launch_arguments={
            'headless': headless,
            'rviz': rviz,
            'rviz_config': rviz_config,
        }.items(),
    )

    elevation_node = Node(
        package='strider_elevation_map',
        executable='elevation_map_node',
        name='strider_elevation_map',
        output='screen',
        parameters=[os.path.join(pkg_elev, 'config', 'elevation_map.yaml')],
    )

    traversability_node = Node(
        package='strider_traversability',
        executable='traversability_node',
        name='strider_traversability',
        output='screen',
        parameters=[os.path.join(pkg_trav, 'config', 'traversability.yaml')],
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=''),
        sim_est_launch,
        elevation_node,
        traversability_node,
    ])
