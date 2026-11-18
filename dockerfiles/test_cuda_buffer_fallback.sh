#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

# Run against an image built with the CUDA capability-query patch. GPU mode
# also checks a real CUDA buffer transfer before hiding the GPU for CPU fallback.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
image="${1:-isaac_sim_ros:ubuntu_26_lyrical}"
mode="${2:-cpu}"
docker_args=()
case "$mode" in
    cpu) ;;
    gpu) docker_args+=(--gpus all) ;;
    *) echo "Usage: $0 [build-image] [cpu|gpu]" >&2; exit 2 ;;
esac
docker run --rm -i --network none "${docker_args[@]}" --entrypoint /bin/bash \
    -e FALLBACK_TEST_MODE="$mode" \
    --mount "type=bind,src=$script_dir/tests,dst=/tmp/fallback-src,readonly" \
    "$image" -s <<'CHECK'
set -eo pipefail
source /workspace/lyrical_ws/install/setup.bash
cmake -S /tmp/fallback-src -B /tmp/fallback-build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/fallback-build --parallel 2
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
/tmp/fallback-build/cuda_buffer_capability
run_roundtrip() {
    timeout --kill-after=2s 12s /tmp/fallback-build/cuda_buffer_cpu_roundtrip "publish${1:-}" &
    publisher_pid=$!
    trap 'kill "$publisher_pid" 2>/dev/null || true; wait "$publisher_pid" 2>/dev/null || true' EXIT
    /tmp/fallback-build/cuda_buffer_cpu_roundtrip "subscribe${1:-}"
    kill "$publisher_pid" 2>/dev/null || true
    wait "$publisher_pid" 2>/dev/null || true
    trap - EXIT
}
if [[ "$FALLBACK_TEST_MODE" == gpu ]]; then
    /tmp/fallback-build/cuda_buffer_cpu_roundtrip gpu
    run_roundtrip -cuda
fi
export CUDA_VISIBLE_DEVICES=-1
/tmp/fallback-build/cuda_buffer_cpu_roundtrip no-device
run_roundtrip
CHECK
