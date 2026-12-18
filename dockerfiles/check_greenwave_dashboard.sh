#!/usr/bin/env bash

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# Exercise the installed Greenwave launcher from a sourced Lyrical workspace.
set -eo pipefail
export TERM=xterm-256color RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$((20 + $$ % 70))
dashboard_log="$(mktemp)"
cleanup() {
    local status=$?
    if [[ -n ${dashboard_pid:-} ]] && jobs -pr | grep -Fxq "$dashboard_pid"; then
        kill -TERM "$dashboard_pid" 2>/dev/null || true
        wait "$dashboard_pid" 2>/dev/null || true
    fi
    if (( status != 0 )); then cat "$dashboard_log" >&2; fi
    rm -f "$dashboard_log"
}
trap cleanup EXIT

# Wait for the real curses screen before querying the monitor and typing q.
coproc DASHBOARD {
    exec timeout -k 2 35 script -qec 'stty rows 36 cols 180
        exec ros2 run greenwave_monitor ncurses_dashboard --hide-unmonitored \
            --ros-args -p use_sim_time:=true -p "gw_monitored_topics:=[\"/rgb\"]"' /dev/null >"$dashboard_log"
}
dashboard_pid=$DASHBOARD_PID
dashboard_input=${DASHBOARD[1]}
while kill -0 "$dashboard_pid" 2>/dev/null && ! grep -aFq 'q=quit' "$dashboard_log"; do
    sleep 0.1
done
grep -aFq 'Topic Name' "$dashboard_log"
grep -aFq 'monitored only' "$dashboard_log"
timeout 12 ros2 param get --no-daemon /greenwave_monitor gw_monitored_topics | grep -F '/rgb'
printf q >&"$dashboard_input"
wait "$dashboard_pid"
if grep -aFq 'Traceback (most recent call last)' "$dashboard_log"; then exit 1; fi
echo 'Greenwave rendered the filtered topic table, accepted /rgb, and exited on q'
