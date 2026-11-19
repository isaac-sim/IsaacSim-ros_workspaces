#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Start and configure the exported Carter and DD100 navigation stacks.

Run after sourcing the underlay and overlay. No display or simulator is needed:
the test disables RViz and lifecycle autostart, discovers real ROS nodes, and
configures their plugins without activating navigation or requiring sensor/TF
data. RViz's executable and Nav2 plugin shared-library dependencies are checked
separately. FastDDS is the default; use --rmw to select CycloneDDS. This checks
bringup, not robot navigation performance.
"""

import argparse
import os
import re
import signal
import subprocess
import tempfile
import time
from pathlib import Path

LIFECYCLE_NODES = (
    "keepout_filter_mask_server",
    "keepout_costmap_filter_info_server",
    "speed_filter_mask_server",
    "speed_costmap_filter_info_server",
    "map_server",
    "amcl",
    "controller_server",
    "smoother_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "velocity_smoother",
    "collision_monitor",
    "route_server",
    "docking_server",
    "following_server",
)
LOAD_ERRORS = re.compile(
    r"No module named|PackageNotFoundError|cannot open shared object file|"
    r"Failed to load library|Failed to load node|Failed to load entry point|"
    r"Caught exception in launch|process has died",
    re.IGNORECASE,
)
OPTIONAL_CUDA_DRIVER_MISSING = re.compile(
    r"[^\n]*\[rosidl_buffer_backend_registry\]: Failed to instantiate backend 'cuda': "
    r"Failed to load library [^\n]+/libcuda_buffer_backend\.so\. "
    r"Make sure that you are calling the PLUGINLIB_EXPORT_CLASS macro in the library code, "
    r"and that names are consistent between this macro and your XML\. "
    r"Error string: Could not load library dlopen error: libcuda\.so\.1: "
    r"cannot open shared object file: No such file or directory, at [^\n]+:\d+"
)


def has_load_errors(log):
    # On a CPU-only host pluginlib cannot load the optional CUDA backend without
    # the host's driver library. FastDDS then keeps CPU serialization available.
    # Other missing dependencies, including CUDA runtime libraries, are errors.
    return any(
        LOAD_ERRORS.search(line) and not OPTIONAL_CUDA_DRIVER_MISSING.fullmatch(line) for line in log.splitlines()
    )


def check_libraries():
    from ament_index_python.packages import get_package_prefix, get_package_share_directory

    for package in (
        "navigation2",
        "nav2_bringup",
        "pointcloud_to_laserscan",
        "robot_state_publisher",
        "xacro",
        "carter_navigation",
        "isaacsim_clearpath_nav2",
    ):
        get_package_share_directory(package)

    rviz = Path(get_package_prefix("rviz2")) / "lib" / "rviz2" / "rviz2"
    plugins = list((Path(get_package_prefix("nav2_rviz_plugins")) / "lib").glob("libnav2_rviz_plugins.so*"))
    if not rviz.is_file() or not plugins:
        raise RuntimeError("RViz executable or Nav2 RViz plugin library is missing")
    for binary in (rviz, *plugins):
        result = subprocess.run(["ldd", str(binary)], capture_output=True, text=True, check=True, timeout=30)
        if "not found" in result.stdout:
            raise RuntimeError(f"Unresolved libraries for {binary}:\n{result.stdout}")
    # --help initializes Qt but does not create an Ogre renderer or need an X
    # server. This also catches absent Qt platform-plugin runtime dependencies.
    result = subprocess.run(
        [str(rviz), "--help"],
        env={**os.environ, "QT_QPA_PLATFORM": "offscreen"},
        capture_output=True,
        text=True,
        timeout=30,
    )
    if result.returncode:
        raise RuntimeError(f"RViz Qt initialization failed:\n{result.stdout}{result.stderr}")


def launch_returncode(process):
    """Observe the session leader without releasing its process-group ID."""
    status = os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
    if status is None:
        return None
    return status.si_status if status.si_code == os.CLD_EXITED else -status.si_status


def stop_launch(process, timeout=10):
    """Stop the owned session before reaping its leader, including orphaned nodes."""
    try:
        os.kill(process.pid, signal.SIGINT)
        deadline = time.monotonic() + timeout
        while launch_returncode(process) is None and time.monotonic() < deadline:
            time.sleep(0.05)
        # Keep the session leader unreaped even after a graceful exit: its PID
        # cannot be reused for another process group until this final signal.
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    finally:
        process.wait()


def check_launch(package, launch_file, expected_extra_nodes, domain_id, timeout, log_directory):
    import rclpy
    from lifecycle_msgs.msg import State, Transition
    from lifecycle_msgs.srv import ChangeState, GetState
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    log_file = log_directory / f"{package}.log"
    arguments = [
        "ros2",
        "launch",
        package,
        launch_file,
        "use_rviz:=false",
        "use_sim_time:=false",
        "autostart:=false",
        "use_composition:=false",
    ]
    environment = {
        **os.environ,
        "ROS_DOMAIN_ID": str(domain_id),
        "ROS_LOG_DIR": str(log_directory / package),
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
    }
    context = Context()
    rclpy.init(context=context, domain_id=domain_id)
    observer = rclpy.create_node("nav2_export_check", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(observer)
    with log_file.open("w") as output:
        process = subprocess.Popen(
            arguments, env=environment, stdout=output, stderr=subprocess.STDOUT, start_new_session=True
        )
        try:
            required = set(LIFECYCLE_NODES) | set(expected_extra_nodes)
            deadline = time.monotonic() + timeout
            while True:
                returncode = launch_returncode(process)
                if returncode is not None:
                    raise RuntimeError(f"{package} launch exited early with status {returncode}")
                errors = log_file.read_text(errors="replace")
                if has_load_errors(errors):
                    raise RuntimeError(f"{package} reported a process or dependency failure")
                discovered = set(observer.get_node_names())
                if required <= discovered:
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"{package} did not start nodes: {sorted(required - discovered)}")
                executor.spin_once(timeout_sec=0.2)

            # Lifecycle configuration loads controller/planner/behavior plugins,
            # BT libraries and the map. Activation would require simulator TF.
            for name in LIFECYCLE_NODES:
                change = observer.create_client(ChangeState, f"/{name}/change_state")
                state = observer.create_client(GetState, f"/{name}/get_state")
                try:
                    if not change.wait_for_service(timeout_sec=10) or not state.wait_for_service(timeout_sec=10):
                        raise RuntimeError(f"{name} lifecycle services are unavailable")
                    request = ChangeState.Request()
                    request.transition.id = Transition.TRANSITION_CONFIGURE
                    future = change.call_async(request)
                    executor.spin_until_future_complete(future, timeout_sec=timeout)
                    if not future.done() or future.result() is None or not future.result().success:
                        raise RuntimeError(f"{name} failed to configure")
                    future = state.call_async(GetState.Request())
                    executor.spin_until_future_complete(future, timeout_sec=10)
                    if (
                        not future.done()
                        or future.result() is None
                        or future.result().current_state.id != State.PRIMARY_STATE_INACTIVE
                    ):
                        raise RuntimeError(f"{name} did not reach the inactive state")
                finally:
                    observer.destroy_client(change)
                    observer.destroy_client(state)

            if launch_returncode(process) is not None or has_load_errors(log_file.read_text(errors="replace")):
                raise RuntimeError(f"{package} failed during lifecycle configuration")
            print(f"{package}: {len(required)} nodes discovered; {len(LIFECYCLE_NODES)} lifecycle nodes configured")
        except Exception as error:
            detail = log_file.read_text(errors="replace")[-24000:]
            raise RuntimeError(f"{error}\nLaunch log ({log_file}):\n{detail}") from error
        finally:
            stop_launch(process)
            executor.shutdown()
            observer.destroy_node()
            rclpy.shutdown(context=context)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--timeout", type=float, default=60, help="Maximum seconds for discovery or each configure call"
    )
    parser.add_argument("--log-directory", type=Path, help="Keep launch logs in this directory")
    parser.add_argument(
        "--rmw",
        choices=("rmw_cyclonedds_cpp", "rmw_fastrtps_cpp"),
        default="rmw_fastrtps_cpp",
        help="Middleware for the check (default: rmw_fastrtps_cpp)",
    )
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    os.environ["RMW_IMPLEMENTATION"] = args.rmw
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ["RCUTILS_COLORIZED_OUTPUT"] = "0"
    check_libraries()
    with tempfile.TemporaryDirectory(prefix="nav2-export-check-") as temporary:
        logs = args.log_directory or Path(temporary)
        logs.mkdir(parents=True, exist_ok=True)
        domain = 100 + os.getpid() % 90
        check_launch(
            "carter_navigation",
            "carter_navigation.launch.xml",
            ("pointcloud_to_laserscan",),
            domain,
            args.timeout,
            logs,
        )
        check_launch(
            "isaacsim_clearpath_nav2",
            "dd100_navigation.launch.xml",
            ("robot_state_publisher", "localization_scan_filter"),
            domain + 1,
            args.timeout,
            logs,
        )
    print(f"Carter and DD100 navigation bringup passed ({args.rmw})")


if __name__ == "__main__":
    main()
