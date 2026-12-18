#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

# This script runs only when explicitly invoked by the artifact's user.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$script_dir/runtime-platform.env"
source /etc/os-release
actual_arch="$(dpkg --print-architecture)"
if [[ "$ID" != "$RUNTIME_OS_ID" || "$VERSION_ID" != "$RUNTIME_OS_VERSION" || "$actual_arch" != "$RUNTIME_ARCH" ]]; then
    echo "This export requires $RUNTIME_OS_ID $RUNTIME_OS_VERSION ($RUNTIME_ARCH); found $ID $VERSION_ID ($actual_arch)." >&2
    exit 1
fi
mapfile -t packages < "$script_dir/runtime-apt-packages.txt"
if [[ ${#packages[@]} == 0 ]]; then
    echo "The runtime package manifest is empty." >&2
    exit 1
fi
for package in "${packages[@]}"; do
    if [[ ! "$package" =~ ^[a-z0-9][a-z0-9+.-]*(:[a-z0-9][a-z0-9-]*)?$ ]]; then
        echo "Invalid runtime package name: $package" >&2
        exit 1
    fi
    case "${package%%:*}" in
        nvidia-driver*|nvidia-dkms*|nvidia-kernel*|nvidia-utils*|nvidia-compute-utils*|nvidia-headless*|nvidia-open*|nvidia-firmware*|libnvidia-*|libcuda1|libcuda1-*|cuda-drivers*|linux-modules-nvidia*)
            echo "GPU driver packages must be managed separately: $package" >&2
            exit 1 ;;
        *) ;;
    esac
done
if [[ "${1:-}" == --print && $# == 1 ]]; then
    printf 'sudo apt-get update\nsudo apt-get install --no-install-recommends'
    printf ' %q' "${packages[@]}"
    printf '\n'
    exit 0
elif [[ $# != 0 ]]; then
    echo "Usage: $0 [--print]" >&2
    exit 2
fi
if [[ $(id -u) == 0 ]]; then
    apt-get update
    apt-get install --no-install-recommends "${packages[@]}"
else
    sudo apt-get update
    sudo apt-get install --no-install-recommends "${packages[@]}"
fi
