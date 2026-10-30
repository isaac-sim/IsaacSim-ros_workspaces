#!/usr/bin/env bash

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# Pixi runs activation before a first-time bootstrap or workspace build. Source
# the managed prefixes only after bootstrap has recorded a complete underlay so
# clean checkouts and interrupted builds remain recoverable through Pixi.
_lyrical_activation_dir="${BASH_SOURCE[0]%/*}"
if [[ "${_lyrical_activation_dir}" == "${BASH_SOURCE[0]}" ]]; then
    _lyrical_activation_dir="."
fi
_lyrical_workspace_root="$(cd "${_lyrical_activation_dir}/.." && pwd -P)"
_lyrical_ros_root="${_lyrical_workspace_root}/.ros"
_lyrical_underlay_root="${_lyrical_ros_root}/underlay"
_lyrical_underlay_install="${_lyrical_underlay_root}/install"
_lyrical_windows_base="${_lyrical_underlay_root}/base"
_lyrical_overlay_install="${_lyrical_workspace_root}/install"
_lyrical_underlay_setup="${_lyrical_workspace_root}/.ros/underlay/install/setup.bash"
_lyrical_overlay_setup="${_lyrical_workspace_root}/install/setup.bash"
_lyrical_bootstrap_state="${_lyrical_workspace_root}/.ros/underlay/.bootstrap-state.json"
_lyrical_overlay_state="${_lyrical_workspace_root}/install/.workspace-build-complete"
_lyrical_zenoh_library_dir="${_lyrical_workspace_root}/.ros/underlay/install/lib"
_lyrical_zenoh_library="${_lyrical_workspace_root}/.ros/underlay/install/lib/librmw_zenoh_cpp.so"

# Existence tests and source follow links. Inspect every managed prefix and the
# files executed as shell code first, and skip unsafe prefixes without making
# Pixi activation unusable for a subsequent cleanup.
_lyrical_underlay_redirect=""
_lyrical_underlay_paths=(
    "${_lyrical_ros_root}"
    "${_lyrical_underlay_root}"
    "${_lyrical_underlay_install}"
    "${_lyrical_windows_base}"
    "${_lyrical_bootstrap_state}"
    "${_lyrical_underlay_setup}"
)
for _lyrical_managed_path in "${_lyrical_underlay_paths[@]}"; do
    if [[ -L "${_lyrical_managed_path}" ]]; then
        _lyrical_underlay_redirect="${_lyrical_managed_path}"
        break
    fi
done

_lyrical_overlay_redirect=""
_lyrical_overlay_paths=(
    "${_lyrical_overlay_install}"
    "${_lyrical_overlay_state}"
    "${_lyrical_overlay_setup}"
)
for _lyrical_managed_path in "${_lyrical_overlay_paths[@]}"; do
    if [[ -L "${_lyrical_managed_path}" ]]; then
        _lyrical_overlay_redirect="${_lyrical_managed_path}"
        break
    fi
done

if [[ -n "${_lyrical_underlay_redirect}" ]]; then
    printf 'warning: skipping redirected Lyrical underlay path: %s\n' "${_lyrical_underlay_redirect}" >&2
fi
if [[ -n "${_lyrical_overlay_redirect}" ]]; then
    printf 'warning: skipping redirected Lyrical overlay path: %s\n' "${_lyrical_overlay_redirect}" >&2
fi

_lyrical_zenoh_redirect=""
for _lyrical_managed_path in "${_lyrical_zenoh_library_dir}" "${_lyrical_zenoh_library}"; do
    if [[ -L "${_lyrical_managed_path}" ]]; then
        _lyrical_zenoh_redirect="${_lyrical_managed_path}"
        break
    fi
done
if [[ -n "${_lyrical_zenoh_redirect}" ]]; then
    printf 'warning: skipping redirected Lyrical Zenoh preload path: %s\n' "${_lyrical_zenoh_redirect}" >&2
fi

# Remove every inherited copy of this workspace's preload first. Nested Pixi
# environments and interrupted forced rebuilds must not retain a stale path.
_lyrical_filtered_preloads=()
_lyrical_preload_entries="${LD_PRELOAD:-}"
_lyrical_preload_entries="${_lyrical_preload_entries//:/ }"
read -r -a _lyrical_preload_entries <<< "${_lyrical_preload_entries}"
for _lyrical_preload_entry in "${_lyrical_preload_entries[@]}"; do
    if [[ "${_lyrical_preload_entry}" != "${_lyrical_zenoh_library}" ]]; then
        _lyrical_filtered_preloads+=("${_lyrical_preload_entry}")
    fi
done
if ((${#_lyrical_filtered_preloads[@]})); then
    _lyrical_old_ifs="${IFS}"
    IFS=:
    export LD_PRELOAD="${_lyrical_filtered_preloads[*]}"
    IFS="${_lyrical_old_ifs}"
else
    unset LD_PRELOAD
fi

if [[ -z "${_lyrical_underlay_redirect}" && -f "${_lyrical_bootstrap_state}" ]]; then
    if [[ -f "${_lyrical_underlay_setup}" ]]; then
        # shellcheck disable=SC1090
        source "${_lyrical_underlay_setup}"
    fi

    if [[ -z "${_lyrical_overlay_redirect}" && -f "${_lyrical_overlay_state}" && \
        -f "${_lyrical_overlay_setup}" ]]; then
        # shellcheck disable=SC1090
        source "${_lyrical_overlay_setup}"
    fi
fi

# A failed bootstrap can leave the Zenoh library present before all of its
# dependencies have been installed. Only preload from a completed underlay,
# and keep activation usable if that underlay was later damaged.
if [[ -z "${_lyrical_underlay_redirect}" && -z "${_lyrical_zenoh_redirect}" && \
    -f "${_lyrical_bootstrap_state}" && -f "${_lyrical_zenoh_library}" ]] && \
    command -v ldd >/dev/null 2>&1; then
    if _lyrical_ldd_output="$(ldd "${_lyrical_zenoh_library}" 2>&1)" && \
        [[ "${_lyrical_ldd_output}" != *"not found"* ]]; then
        export LD_PRELOAD="${_lyrical_zenoh_library}${LD_PRELOAD:+:${LD_PRELOAD}}"
    fi
fi

unset _lyrical_workspace_root
unset _lyrical_activation_dir
unset _lyrical_ros_root
unset _lyrical_underlay_root
unset _lyrical_underlay_install
unset _lyrical_windows_base
unset _lyrical_overlay_install
unset _lyrical_underlay_setup
unset _lyrical_overlay_setup
unset _lyrical_bootstrap_state
unset _lyrical_overlay_state
unset _lyrical_zenoh_library_dir
unset _lyrical_zenoh_library
unset _lyrical_underlay_redirect
unset _lyrical_underlay_paths
unset _lyrical_overlay_redirect
unset _lyrical_overlay_paths
unset _lyrical_zenoh_redirect
unset _lyrical_managed_path
unset _lyrical_filtered_preloads
unset _lyrical_preload_entries
unset _lyrical_preload_entry
unset _lyrical_old_ifs
unset _lyrical_ldd_output
