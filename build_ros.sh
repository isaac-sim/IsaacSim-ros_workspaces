#!/bin/bash

# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

set -e
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

# Display help function
function display_help {
  echo "Usage: $0 [options]"
  echo ""
  echo "Build the ROS2 workspace using Docker."
  echo ""
  echo "Options:"
  echo "  -d DISTRO     Specify ROS2 distro (jazzy or lyrical)"
  echo "  -v VERSION    Specify Ubuntu version (22.04, 24.04, or 26.04)"
  echo "  -n            Build without Docker cache (--no-cache)"
  echo "  -h            Display this help message"
  echo ""
  echo "Supported combinations:"
  echo "  - jazzy:  Ubuntu 22.04 or 24.04"
  echo "  - lyrical: Ubuntu 24.04 or 26.04"
  echo ""
  echo "If no options are specified, the script will detect your current Ubuntu version"
  echo "and select: Ubuntu 22.04 or 24.04 -> Jazzy, Ubuntu 26.04 -> Lyrical"
}

# Add command-line arguments
UBUNTU_VERSION=""
ROS_DISTRO=""
NO_CACHE=""
while getopts "v:d:hn" opt; do
  case $opt in
    v) UBUNTU_VERSION=$OPTARG ;;
    d) ROS_DISTRO=$OPTARG ;;
    n) NO_CACHE="--no-cache" ;;
    h) display_help; exit 0 ;;
    \?) echo "Invalid option -$OPTARG" >&2; display_help; exit 1 ;;
    *) echo "Unexpected option -$OPTARG" >&2; display_help; exit 1 ;;
  esac
done

# Update git submodules in the repo
echo "Updating git submodules..."
git submodule update --init --recursive

# Detect Ubuntu version if not specified through flag
if [ -z "$UBUNTU_VERSION" ]; then
    echo "No Ubuntu version specified, detecting from system..."
    if [ -f /etc/os-release ]; then
        . /etc/os-release
        UBUNTU_VERSION=${VERSION_ID}
        echo "Detected Ubuntu version: $UBUNTU_VERSION"
    else
        echo "Cannot detect Ubuntu version"
        exit 1
    fi
fi

# Set default ROS distro based on Ubuntu version if not specified
if [ -z "$ROS_DISTRO" ]; then
    if [ "$UBUNTU_VERSION" = "22.04" ]; then
        ROS_DISTRO="jazzy"
    elif [ "$UBUNTU_VERSION" = "24.04" ]; then
        ROS_DISTRO="jazzy"
    elif [ "$UBUNTU_VERSION" = "26.04" ]; then
        ROS_DISTRO="lyrical"
    else
        echo "Unsupported Ubuntu version: $UBUNTU_VERSION"
        echo "Supported versions are: 22.04, 24.04, 26.04"
        exit 1
    fi
    echo "No ROS distro specified, defaulting to $ROS_DISTRO based on Ubuntu version"
fi

# Validate the combination of Ubuntu version and ROS distro
if [ "$ROS_DISTRO" = "jazzy" ] && [ "$UBUNTU_VERSION" != "22.04" ] && [ "$UBUNTU_VERSION" != "24.04" ]; then
    echo "Error: ROS Jazzy is only supported on Ubuntu 22.04 or 24.04"
    exit 1
fi

if [ "$ROS_DISTRO" = "lyrical" ] && [ "$UBUNTU_VERSION" != "24.04" ] && [ "$UBUNTU_VERSION" != "26.04" ]; then
    echo "Error: ROS Lyrical is only supported on Ubuntu 24.04 or 26.04"
    exit 1
fi

DOCKER_BUILD_ARGS=()

# Select the appropriate Docker file
if [ "$ROS_DISTRO" = "jazzy" ]; then
    if [ "$UBUNTU_VERSION" = "22.04" ]; then
        DOCKERFILE="dockerfiles/ubuntu_22_jazzy_python_312_minimal.dockerfile"
        echo "Using Ubuntu 22.04 with ROS Jazzy"
    elif [ "$UBUNTU_VERSION" = "24.04" ]; then
        DOCKERFILE="dockerfiles/ubuntu_24_jazzy_python_312_minimal.dockerfile" 
        echo "Using Ubuntu 24.04 with ROS Jazzy"
    fi
elif [ "$ROS_DISTRO" = "lyrical" ]; then
    DOCKERFILE="dockerfiles/ubuntu_24_26_lyrical_minimal.dockerfile"
    PYTHON_VERSION="3.12"
    if [ "$UBUNTU_VERSION" = "24.04" ]; then
        BASE_IMAGE="nvidia/cuda:12.8.1-devel-ubuntu24.04"
    else
        BASE_IMAGE="ubuntu:${UBUNTU_VERSION}"
    fi
    DOCKER_BUILD_ARGS+=(
        --build-arg "BASE_IMAGE=${BASE_IMAGE}"
        --build-arg "PYTHON_VERSION=${PYTHON_VERSION}"
    )
    echo "Using Ubuntu ${UBUNTU_VERSION} with ROS Lyrical and Python ${PYTHON_VERSION}"
else
    echo "Unsupported ROS distro: $ROS_DISTRO"
    echo "Supported distros are: jazzy, lyrical"
    exit 1
fi

# Build the Docker image
docker build . --network=host $NO_CACHE "${DOCKER_BUILD_ARGS[@]}" -f $DOCKERFILE -t isaac_sim_ros:ubuntu_${UBUNTU_VERSION%.*}_${ROS_DISTRO}

# Prepare the target directory
OUTPUT_DIR="${ROS_DISTRO}"
if [ "$ROS_DISTRO" = "lyrical" ]; then
    OUTPUT_DIR="${ROS_DISTRO}_ubuntu_${UBUNTU_VERSION%.*}"
fi
rm -rf build_ws/${OUTPUT_DIR}
mkdir -p build_ws/${OUTPUT_DIR}

pushd build_ws/${OUTPUT_DIR}

# Extract files from Docker container
docker cp $(docker create --rm isaac_sim_ros:ubuntu_${UBUNTU_VERSION%.*}_${ROS_DISTRO}):/workspace/${ROS_DISTRO}_ws ${ROS_DISTRO}_ws

docker cp $(docker create --rm isaac_sim_ros:ubuntu_${UBUNTU_VERSION%.*}_${ROS_DISTRO}):/workspace/build_ws isaac_sim_ros_ws

popd

echo "Build complete for $ROS_DISTRO on Ubuntu $UBUNTU_VERSION"
if [ "$ROS_DISTRO" = "lyrical" ]; then
    RUNTIME_INSTALLER="${SCRIPT_DIR}/build_ws/${OUTPUT_DIR}/${ROS_DISTRO}_ws/install/install_runtime_dependencies.sh"
    echo "Before sourcing these artifacts on a matching Ubuntu host, install their native runtime prerequisites."
    echo "Review the package list without installing anything:"
    printf '  bash %q --print\n' "$RUNTIME_INSTALLER"
    echo "Install the prerequisites when ready:"
    printf '  bash %q\n' "$RUNTIME_INSTALLER"
fi
