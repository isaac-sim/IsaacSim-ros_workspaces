#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the exported ROS CLI, XML launches, and native rosbag storage plugins."""

import os
import subprocess
import tempfile
from importlib.metadata import entry_points
from pathlib import Path


def run_cli(*arguments: str, env: dict | None = None) -> str:
    result = subprocess.run(
        ["ros2", *arguments],
        check=False,
        capture_output=True,
        text=True,
        timeout=30,
        env=env,
    )
    output = result.stdout + result.stderr
    if result.returncode or "Failed to load entry point" in output:
        raise RuntimeError(f"ros2 {' '.join(arguments)} failed (exit {result.returncode}):\n{output}")
    return output


def main() -> None:
    commands = {entry.name: entry for entry in entry_points(group="ros2cli.command")}
    required = {
        "action",
        "bag",
        "component",
        "daemon",
        "doctor",
        "interface",
        "launch",
        "lifecycle",
        "multicast",
        "node",
        "param",
        "pkg",
        "plugin",
        "run",
        "security",
        "service",
        "topic",
        "wtf",
    }
    missing = required - commands.keys()
    if missing:
        raise RuntimeError(f"missing ROS CLI commands: {sorted(missing)}")
    for name, entry in sorted(commands.items()):
        entry.load()
        run_cli(name, "--help")

    for command in (["fastdds", "shm", "--help"], ["ros-discovery", "--help"]):
        subprocess.run(command, check=True, timeout=30)

    with tempfile.TemporaryDirectory(prefix="ros-cli-check-") as temporary:
        root = Path(temporary)
        launch_file = root / "check.launch.xml"
        launch_file.write_text('<launch><log message="ROS XML launch passed"/></launch>\n')
        output = run_cli("launch", str(launch_file), env={**os.environ, "ROS_LOG_DIR": str(root / "logs")})
        if "ROS XML launch passed" not in output:
            raise RuntimeError(f"XML launch did not execute its action: {output}")

        from rclpy.serialization import deserialize_message, serialize_message
        from rosbag2_py import ConverterOptions, SequentialReader, SequentialWriter, StorageOptions, TopicMetadata
        from std_msgs.msg import String

        # Help alone does not load rosbag's native storage plugins. Verify both
        # default backends can write and read an actual serialized ROS message.
        for backend in ("sqlite3", "mcap"):
            storage = StorageOptions(uri=str(root / backend), storage_id=backend)
            converter = ConverterOptions("cdr", "cdr")
            writer = SequentialWriter()
            writer.open(storage, converter)
            writer.create_topic(
                TopicMetadata(id=0, name="/check", type="std_msgs/msg/String", serialization_format="cdr")
            )
            writer.write("/check", serialize_message(String(data="rosbag storage passed")), 1)
            writer.close()
            reader = SequentialReader()
            reader.open(storage, converter)
            topic, data, timestamp = reader.read_next()
            if (topic, deserialize_message(data, String).data, timestamp) != ("/check", "rosbag storage passed", 1):
                raise RuntimeError(f"{backend} storage round trip failed")
            reader.close()

    print("ROS CLI commands, XML launch, and SQLite/MCAP bag storage passed")


if __name__ == "__main__":
    main()
