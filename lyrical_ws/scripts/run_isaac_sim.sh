#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail

case "${1:-}" in
    sim) launcher=isaac-sim.sh ;;
    headless) launcher=isaac-sim.streaming.sh ;;
    *) echo "Usage: $0 {sim|headless} [Isaac Sim arguments...]" >&2; exit 2 ;;
esac
shift

: "${CONDA_PREFIX:?Run this launcher through pixi run sim or pixi run headless}"
: "${isaac_sim_package_path:?Set isaac_sim_package_path in pixi.toml}"

# RoboStack uses RPATH instead of ROS library-path hooks. Isaac Sim's external
# compatibility probe also needs to find ROS libraries by name. Kit must retain
# its own libpython: Conda's libpython does not provide Kit's built-in modules.
# Preserve overlay/caller order before the Pixi fallback, without empty entries
# (which would search the current directory) or duplicate paths.
library_path="$isaac_sim_package_path/kit/python/lib"
IFS=: read -r -a inherited_paths <<< "${LD_LIBRARY_PATH:-}"
for directory in "${inherited_paths[@]}" "$CONDA_PREFIX/lib"; do
    [[ -n "$directory" ]] || continue
    case ":$library_path:" in
        *":$directory:"*) ;;
        *) library_path+=":$directory" ;;
    esac
done
export LD_LIBRARY_PATH="$library_path"

exec "$isaac_sim_package_path/$launcher" \
    --/isaac/startup/ros_bridge_extension=isaacsim.ros2.bridge "$@"
