# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare


def _launch_nav2(context, params_file):
    # Resolve substitutions before Nav2 rewrites the YAML; launch_ros may quote every string it dumps,
    # which would turn substituted booleans and numbers into strings.
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("nav2_bringup"), "launch", "bringup_launch.py"])
            ),
            launch_arguments={"params_file": str(params_file.evaluate(context))}.items(),
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            OpaqueFunction(
                function=_launch_nav2,
                args=[ParameterFile(LaunchConfiguration("params_file"), allow_substs=True)],
            )
        ]
    )
