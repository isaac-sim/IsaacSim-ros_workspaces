# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Start DD100 navigation only after the requested stage opens and plays."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessIO
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

READY_MESSAGE = "Stage loaded and simulation is playing."


class StageReady:
    """Match the stage-ready message even when process output splits it across chunks."""

    def __init__(self, actions):
        self.actions = actions
        self.output = {}
        self.started = False

    def __call__(self, event):
        if self.started:
            return None
        text = event.text.decode(errors="replace") if isinstance(event.text, bytes) else event.text
        output = self.output.get(event.pid, "") + text
        self.output[event.pid] = output[-len(READY_MESSAGE) :]
        if READY_MESSAGE not in output:
            return None
        self.started = True
        return self.actions


def generate_launch_description():
    share = get_package_share_directory("isaacsim_clearpath_nav2")
    nav2 = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(share, "launch", "dd100_navigation.launch.xml")),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "use_rviz": LaunchConfiguration("use_rviz"),
        }.items(),
    )
    goals = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("isaac_ros_navigation_goal"),
                "launch",
                "isaac_ros_navigation_goal.launch.xml",
            )
        ),
        condition=IfCondition(LaunchConfiguration("automatic_goals")),
        launch_arguments={
            "map_yaml_path": LaunchConfiguration("map"),
            "initial_pose": "[-6.0,-1.0,0.0,0.0,0.0,1.0,0.0]",
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )
    ready = StageReady([LogInfo(msg="DD100 stage is playing; starting Nav2."), nav2, goals])
    return LaunchDescription(
        [
            DeclareLaunchArgument("map", default_value=os.path.join(share, "maps", "warehouse_navigation.yaml")),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("automatic_goals", default_value="true"),
            RegisterEventHandler(OnProcessIO(on_stdout=ready, on_stderr=ready)),
        ]
    )
