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

"""Launch the full strider_ws autonomy stack (sim, faults, ESKF, perception, planner, mission)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    """Return launch description for the complete M5 autonomous navigation stack."""
    pkg_sim = get_package_share_directory('strider_sim')
    pkg_trav = get_package_share_directory('strider_traversability')
    pkg_plan = get_package_share_directory('strider_planner')
    pkg_miss = get_package_share_directory('strider_mission')

    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    autonomy_rviz = os.path.join(pkg_sim, 'rviz', 'strider_autonomy.rviz')

    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_trav, 'launch', 'sim_with_perception.launch.py')
        ),
        launch_arguments={
            'headless': headless,
            'rviz': rviz,
            'rviz_config': autonomy_rviz,
        }.items(),
    )

    planner_node = Node(
        package='strider_planner',
        executable='planner_node',
        name='strider_planner',
        output='screen',
        parameters=[os.path.join(pkg_plan, 'config', 'planner.yaml')],
    )

    mission_node = LifecycleNode(
        package='strider_mission',
        executable='mission_node',
        name='strider_mission',
        namespace='',
        output='screen',
        parameters=[os.path.join(pkg_miss, 'config', 'mission.yaml')],
    )

    # Auto-configure and auto-activate LifecycleNode cleanly on startup
    configure_event = RegisterEventHandler(
        OnProcessStart(
            target_action=mission_node,
            on_start=[
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(mission_node),
                    transition_id=Transition.TRANSITION_CONFIGURE,
                )),
            ],
        )
    )
    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=mission_node,
            goal_state='inactive',
            entities=[
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(mission_node),
                    transition_id=Transition.TRANSITION_ACTIVATE,
                )),
            ],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        perception_launch,
        planner_node,
        mission_node,
        configure_event,
        activate_event,
    ])
