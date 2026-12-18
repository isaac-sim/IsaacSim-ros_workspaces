#!/usr/bin/env bash

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# Exercise the export using a disposable Ubuntu 26.04 build container. Existing
# images are supported so the packaging step can be tested without rebuilding ROS.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
image="${1:-isaac_sim_ros:ubuntu_26_lyrical}"

docker run --rm -i --network none --entrypoint /bin/bash \
    --mount "type=bind,src=${script_dir}/package_python_runtime.py,dst=/tmp/package_python_runtime.py,readonly" \
    --mount "type=bind,src=${script_dir}/check_greenwave_dashboard.sh,dst=/tmp/check_greenwave_dashboard.sh,readonly" \
    "$image" -s <<'BASH'
set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
/usr/bin/python3.14 --version

# Also exercise an exported Python node with interpreter arguments.
mkdir -p /workspace/build_ws/install/bin
cat > /workspace/build_ws/install/bin/check_exported_python <<'PY'
#!/opt/ros-python/bin/python -u
import sys
assert sys.version_info[:2] == (3, 12), sys.version
assert "/export with spaces/" in sys.executable, sys.executable
assert sys.stdout.write_through
print("Exported node uses bundled Python 3.12 and preserves interpreter flags")
PY
chmod +x /workspace/build_ws/install/bin/check_exported_python
/opt/ros-python/bin/python /tmp/package_python_runtime.py \
    /workspace/lyrical_ws/install /workspace/build_ws/install
test ! -e /workspace/lyrical_ws/install/lib/libpython3.12.so.1.0
test ! -e /workspace/build_ws/install/lib/libpython3.12.so.1.0

mkdir -p '/tmp/export with spaces/lyrical_ws' '/tmp/export with spaces/isaac_sim_ros_ws'
mv /workspace/lyrical_ws/install '/tmp/export with spaces/lyrical_ws/install'
mv /workspace/build_ws/install '/tmp/export with spaces/isaac_sim_ros_ws/install'

# Remove all original Python 3.12 locations and restore Ubuntu 26's interpreter.
# These changes affect only this disposable container.
build_python_shared="$(/opt/ros-python/bin/python -c 'import pathlib, sysconfig; print((pathlib.Path(sysconfig.get_config_var("LIBDIR")) / sysconfig.get_config_var("LDLIBRARY")).resolve())')"
mv "$build_python_shared" "$build_python_shared.hidden-for-export-test"
mv /opt/ros-python /opt/hidden-build-python
mv /usr/bin/python3.12 /usr/bin/hidden-python3.12
mv /usr/lib/python3.12 /usr/lib/hidden-python3.12
ln -sfn python3.14 /usr/bin/python3

env -i HOME=/tmp PATH=/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 /bin/bash --noprofile --norc <<'CHECK'
set -eo pipefail
test "$(python3 -c 'import sys; print(sys.version_info[:2])')" = '(3, 14)'
source '/tmp/export with spaces/lyrical_ws/install/setup.bash'
source '/tmp/export with spaces/isaac_sim_ros_ws/install/local_setup.bash'
test "$(python3 -c 'import sys; print(sys.version_info[:2])')" = '(3, 14)'
python3.12 - <<'PY'
import sys
import numpy
import rclpy
import yaml
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import String
from custom_message.msg import SampleMsg
assert sys.version_info[:2] == (3, 12), sys.version
assert '/export with spaces/' in sys.executable, sys.executable
assert '.cpython-312-' in rclpy_implementation.__file__, rclpy_implementation.__file__
assert all('/opt/ros-python' not in path for path in sys.path), sys.path
assert deserialize_message(serialize_message(String(data='export works')), String).data == 'export works'
assert deserialize_message(serialize_message(SampleMsg(my_num=42)), SampleMsg).my_num == 42
print('Relocated CPython 3.12 imports dependencies and serializes generated ROS messages')
PY
ros2 pkg prefix isaac_ros2_messages
ros2 pkg prefix greenwave_monitor
# The discovery wrapper must forward a filename containing spaces as one argument.
missing_profile='/tmp/missing Fast DDS profile.xml'
if discovery_error="$(ros-discovery --xml-file "$missing_profile" 2>&1)"; then
    echo "Discovery server accepted a missing XML profile" >&2
    exit 1
fi
grep -Fq "$missing_profile" <<< "$discovery_error"
bash /tmp/check_greenwave_dashboard.sh

# Exercise a silent nonzero frontend exit after it renders and processes q.
# Only the relocated module in this disposable container is modified.
frontend="$(python3.12 -c 'import importlib.util; print(importlib.util.find_spec("greenwave_monitor.ncurses_frontend").origin)')"
cat >> "$frontend" <<'PYTHON'

if __name__ == '__main__':
    raise SystemExit(23)
PYTHON
status=0
bash /tmp/check_greenwave_dashboard.sh >/tmp/greenwave-negative.log 2>&1 || status=$?
if (( status != 23 )); then
    cat /tmp/greenwave-negative.log >&2
    echo "Expected dashboard exit 23 from the failed frontend, got $status" >&2
    exit 1
fi
echo "Greenwave propagated the failed frontend exit status"
'/tmp/export with spaces/isaac_sim_ros_ws/install/bin/check_exported_python'
CHECK
BASH
