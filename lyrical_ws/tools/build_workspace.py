#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Bootstrap ROS 2 Lyrical, source it, and build this workspace."""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from bootstrap_ros import (
    INSTALL_ROOT,
    WINDOWS_PYTHON_SYNC_COMPAT_FILE,
    WORKSPACE_INSTALL_ROOT,
    WORKSPACE_OVERLAY_READY_FILE,
    WORKSPACE_OVERLAY_READY_TEXT,
    WORKSPACE_ROOT,
    BootstrapError,
    bootstrap,
    invalidate_workspace_overlay,
    prepare_clean_ros_environment,
    python_build_environment,
    python_cmake_args,
    read_package_names,
    require_active_pixi_environment,
    require_python_312,
    require_unredirected_managed_path,
    require_workspace_output_roots,
    windows_environment_from_setup,
)

_UNDERLAY_OWNED_LOCAL_PACKAGES = frozenset(read_package_names(WORKSPACE_ROOT / "ros2.workspace.skip-packages"))
_INTENTIONAL_UNDERLAY_OVERRIDES = frozenset(
    {
        "moveit_resources",
        "moveit_resources_panda_description",
        "moveit_resources_panda_moveit_config",
    }
)


def _mark_overlay_complete() -> None:
    """Atomically mark the workspace overlay ready after colcon succeeds."""

    require_unredirected_managed_path(WORKSPACE_INSTALL_ROOT, "workspace install path")
    require_unredirected_managed_path(WORKSPACE_OVERLAY_READY_FILE, "workspace completion marker")
    WORKSPACE_OVERLAY_READY_FILE.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        dir=WORKSPACE_OVERLAY_READY_FILE.parent,
        prefix=f"{WORKSPACE_OVERLAY_READY_FILE.name}-",
        suffix=".tmp",
        delete=False,
    ) as stream:
        stream.write(WORKSPACE_OVERLAY_READY_TEXT)
        temporary = Path(stream.name)
    require_unredirected_managed_path(WORKSPACE_OVERLAY_READY_FILE, "workspace completion marker")
    temporary.replace(WORKSPACE_OVERLAY_READY_FILE)


def _local_underlay_package_policy(
    colcon: str,
    environment: dict[str, str],
) -> tuple[list[str], list[str], tuple[str, ...]]:
    """Return underlay policy and the packages required in a complete overlay."""

    package_index = INSTALL_ROOT / "share" / "ament_index" / "resource_index" / "packages"
    if not package_index.is_dir():
        raise BootstrapError(f"underlay package index is missing: {package_index}")
    underlay_packages = {path.name for path in package_index.iterdir() if path.is_file()}
    result = subprocess.run(
        [
            colcon,
            "list",
            "--ignore-user-meta",
            "--base-paths",
            str(WORKSPACE_ROOT / "src"),
            "--names-only",
        ],
        check=True,
        capture_output=True,
        text=True,
        cwd=WORKSPACE_ROOT,
        env=environment,
    )
    local_packages = {line.strip() for line in result.stdout.splitlines() if line.strip()}
    expected_underlay_packages = local_packages & _UNDERLAY_OWNED_LOCAL_PACKAGES
    missing_underlay_packages = expected_underlay_packages - underlay_packages
    if missing_underlay_packages:
        raise BootstrapError(
            "the Lyrical underlay is missing workspace packages it owns: "
            + ", ".join(sorted(missing_underlay_packages))
        )

    overlaps = local_packages & underlay_packages
    known_overlaps = _UNDERLAY_OWNED_LOCAL_PACKAGES | _INTENTIONAL_UNDERLAY_OVERRIDES
    unexpected_overlaps = overlaps - known_overlaps
    if unexpected_overlaps:
        raise BootstrapError(
            "local packages unexpectedly overlap the Lyrical underlay: " + ", ".join(sorted(unexpected_overlaps))
        )

    packages_to_skip = sorted(expected_underlay_packages)
    intentional_overrides = sorted(overlaps & _INTENTIONAL_UNDERLAY_OVERRIDES)
    expected_overlay_packages = tuple(sorted(local_packages - expected_underlay_packages))
    return packages_to_skip, intentional_overrides, expected_overlay_packages


def _validate_completed_overlay(expected_packages: tuple[str, ...]) -> None:
    """Require every locally owned package before publishing overlay readiness."""

    require_unredirected_managed_path(WORKSPACE_INSTALL_ROOT, "workspace install path")
    setup_name = "setup.bat" if os.name == "nt" else "setup.bash"
    setup_path = WORKSPACE_INSTALL_ROOT / setup_name
    require_unredirected_managed_path(setup_path, "workspace setup script")
    if not setup_path.is_file():
        raise BootstrapError(f"workspace overlay is missing its setup script: {setup_path}")

    package_index = WORKSPACE_INSTALL_ROOT / "share" / "ament_index" / "resource_index" / "packages"
    require_unredirected_managed_path(package_index, "workspace package index")
    if not package_index.is_dir():
        raise BootstrapError(f"workspace overlay package index is missing: {package_index}")
    installed_packages = {path.name for path in package_index.iterdir() if path.is_file()}
    missing_packages = sorted(set(expected_packages) - installed_packages)
    if missing_packages:
        raise BootstrapError(
            "workspace overlay is incomplete; missing locally owned packages: " + ", ".join(missing_packages)
        )


def _environment_from_setup(setup_path: Path) -> dict[str, str]:
    require_unredirected_managed_path(setup_path, "underlay setup script")
    base_environment = python_build_environment()
    if os.name == "nt":
        return windows_environment_from_setup(setup_path)

    result = subprocess.run(
        [
            "/bin/bash",
            "-c",
            'set -e; source "$1" >/dev/null; env -0',
            "lyrical-underlay",
            str(setup_path),
        ],
        check=True,
        capture_output=True,
        env=base_environment,
    )
    environment: dict[str, str] = {}
    for entry in result.stdout.split(b"\0"):
        if not entry or b"=" not in entry:
            continue
        name, value = entry.split(b"=", 1)
        environment[os.fsdecode(name)] = os.fsdecode(value)
    return environment


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    bootstrap_mode = parser.add_mutually_exclusive_group()
    bootstrap_mode.add_argument(
        "--skip-bootstrap",
        action="store_true",
        help="use an already-created underlay without checking or updating it",
    )
    bootstrap_mode.add_argument(
        "--force-bootstrap",
        action="store_true",
        help="recreate the script-managed underlay before building",
    )
    parser.add_argument(
        "--build-testing",
        action="store_true",
        help="configure workspace packages with BUILD_TESTING=ON",
    )
    parser.add_argument(
        "colcon_args",
        nargs=argparse.REMAINDER,
        help="additional colcon build arguments after '--'",
    )
    args = parser.parse_args(argv)
    if args.colcon_args[:1] == ["--"]:
        args.colcon_args = args.colcon_args[1:]
    return args


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    try:
        prepare_clean_ros_environment()
        require_python_312()
        require_active_pixi_environment()
        require_workspace_output_roots()
        invalidate_workspace_overlay()
        if args.skip_bootstrap:
            suffix = "setup.bat" if os.name == "nt" else "setup.bash"
            setup_path = WORKSPACE_ROOT / ".ros" / "underlay" / "install" / suffix
            require_unredirected_managed_path(setup_path, "underlay setup script")
            if not setup_path.is_file():
                raise BootstrapError(f"--skip-bootstrap requested, but {setup_path} does not exist")
        else:
            setup_path = bootstrap(force=args.force_bootstrap)

        environment = python_build_environment(_environment_from_setup(setup_path))
        environment.update(
            {
                "ROS_DISTRO": "lyrical",
                "ROS_VERSION": "2",
                "ROS_PYTHON_VERSION": "3",
            }
        )
        colcon = shutil.which("colcon", path=environment.get("PATH"))
        if colcon is None:
            raise BootstrapError("required executable 'colcon' is unavailable after activating the " "Lyrical underlay")

        testing = "ON" if args.build_testing else "OFF"
        cmake_args = [
            f"-DBUILD_TESTING={testing}",
            "-DCMAKE_C_STANDARD=17",
            "-DCMAKE_C_STANDARD_REQUIRED=ON",
            "-DCMAKE_CXX_STANDARD=20",
            "-DCMAKE_CXX_STANDARD_REQUIRED=ON",
            "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON",
            *python_cmake_args(),
        ]
        if os.name == "nt":
            cmake_args[:0] = [
                "-G",
                "Ninja",
                "-DCMAKE_BUILD_TYPE=Release",
                f"-DCMAKE_PROJECT_TOP_LEVEL_INCLUDES={WINDOWS_PYTHON_SYNC_COMPAT_FILE.resolve().as_posix()}",
            ]

        skipped_packages, overridden_packages, expected_overlay_packages = _local_underlay_package_policy(
            colcon,
            environment,
        )
        skip_args: list[str] = []
        if skipped_packages:
            print(
                "Using the pinned underlay instead of duplicate local packages: " + ", ".join(skipped_packages),
                flush=True,
            )
            skip_args = ["--packages-skip", *skipped_packages]

        override_args: list[str] = []
        if overridden_packages:
            print(
                "Building the workspace's pinned overrides of underlay packages: " + ", ".join(overridden_packages),
                flush=True,
            )
            override_args = ["--allow-overriding", *overridden_packages]

        command = [
            colcon,
            "--log-base",
            str(WORKSPACE_ROOT / "log"),
            "build",
            "--ignore-user-meta",
            "--base-paths",
            str(WORKSPACE_ROOT / "src"),
            "--build-base",
            str(WORKSPACE_ROOT / "build"),
            "--install-base",
            str(WORKSPACE_ROOT / "install"),
            "--merge-install",
            "--executor",
            "sequential",
            "--event-handlers",
            "console_cohesion+",
            *skip_args,
            *override_args,
            "--cmake-args",
            *cmake_args,
            *args.colcon_args,
        ]
        require_workspace_output_roots()
        print(f"+ {subprocess.list2cmdline(command)}", flush=True)
        subprocess.run(command, check=True, cwd=WORKSPACE_ROOT, env=environment)
        _validate_completed_overlay(expected_overlay_packages)
        _mark_overlay_complete()
    except (BootstrapError, OSError, subprocess.CalledProcessError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
