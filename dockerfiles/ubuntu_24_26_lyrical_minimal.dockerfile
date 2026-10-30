ARG BASE_IMAGE=ubuntu:24.04
FROM ${BASE_IMAGE}

ARG PYTHON_VERSION=3.12

ENV ROS_DISTRO=lyrical \
    ROS_ROOT=lyrical_ws \
    ROS_PYTHON_VERSION=3 \
    DEBIAN_FRONTEND=noninteractive \
    CARGO_COMMAND=cargo-1.91

ENV VIRTUAL_ENV=/opt/ros-python

WORKDIR /workspace

RUN apt-get update && \
    apt-get upgrade -y && \
    apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        cmake \
        curl \
        git \
        gnupg2 \
        locales \
        lsb-release \
        wget && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*

RUN locale-gen en_US en_US.UTF-8 && \
    update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

ENV LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8

# Ubuntu 24.04 provides Python 3.12 directly. Ubuntu 26.04 uses the
# deadsnakes build.
RUN apt-get update && \
    if ! apt-cache show "python${PYTHON_VERSION}" >/dev/null 2>&1; then \
        apt-get install -y --no-install-recommends software-properties-common && \
        add-apt-repository -y ppa:deadsnakes/ppa; \
    fi && \
    apt-get update && \
    apt-get install -y --no-install-recommends \
        "python${PYTHON_VERSION}" \
        "python${PYTHON_VERSION}-dev" \
        "python${PYTHON_VERSION}-venv" && \
    "python${PYTHON_VERSION}" -m venv "${VIRTUAL_ENV}" && \
    test "$("${VIRTUAL_ENV}/bin/python" -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')" = "${PYTHON_VERSION}" && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*

ENV PATH="${VIRTUAL_ENV}/bin:${PATH}" \
    PYTHONNOUSERSITE=1 \
    COLCON_PYTHON_EXECUTABLE="${VIRTUAL_ENV}/bin/python" \
    Python3_EXECUTABLE="${VIRTUAL_ENV}/bin/python" \
    Python_EXECUTABLE="${VIRTUAL_ENV}/bin/python" \
    PYTHON_EXECUTABLE="${VIRTUAL_ENV}/bin/python"

RUN curl -fsSL --proto '=https' --proto-redir '=https' \
        https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /tmp/ros.key && \
    gpg --batch --yes --dearmor \
        -o /usr/share/keyrings/ros-archive-keyring.gpg /tmp/ros.key && \
    rm /tmp/ros.key && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/ros2.list

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        cargo-1.91 \
        clang \
        cmake-extras \
        freeglut3-dev \
        libacl1-dev \
        libasio-dev \
        libassimp-dev \
        libboost-all-dev \
        libbullet-dev \
        libcap-dev \
        libconsole-bridge-dev \
        libcunit1-dev \
        libeigen3-dev \
        libexpected-dev \
        libfcl-dev \
        libfmt-dev \
        libfontconfig1-dev \
        libfreetype-dev \
        libglew-dev \
        libgl1-mesa-dev \
        libgles2-mesa-dev \
        libglu1-mesa-dev \
        libjpeg-dev \
        liblttng-ust-dev \
        liboctomap-dev \
        libogre-1.9-dev \
        libopengl-dev \
        liborocos-kdl-dev \
        libpng-dev \
        libqhull-dev \
        libqt5opengl5-dev \
        libssl-dev \
        libtinyxml-dev \
        libtinyxml2-dev \
        liburdfdom-dev \
        libx11-dev \
        libxaw7-dev \
        libxcursor-dev \
        libxi-dev \
        libxinerama-dev \
        libxrandr-dev \
        libyaml-cpp-dev \
        libyaml-dev \
        libzstd-dev \
        libzzip-dev \
        nlohmann-json3-dev \
        pkg-config \
        pybind11-dev \
        qt5-qmake \
        qtbase5-dev \
        qtbase5-dev-tools \
        qtchooser && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*

# Ubuntu 24.04 uses a CUDA development base. Install the native toolkit only
# when the selected base image does not already provide it (Ubuntu 26.04).
RUN if ! command -v nvcc >/dev/null; then \
        apt-get update && \
        apt-get install -y --no-install-recommends nvidia-cuda-toolkit && \
        apt-get clean && \
        rm -rf /var/lib/apt/lists/*; \
    fi

RUN ${PYTHON_EXECUTABLE} -m pip install --no-cache-dir \
        pip==24.0 \
        setuptools==68.1.2 \
        "argcomplete>=3.1,<4" \
        catkin_pkg==1.0.0 \
        colcon-common-extensions==0.3.0 \
        empy==3.3.4 \
        jinja2==3.1.6 \
        lark==1.1.9 \
        numpy==1.26.4 \
        pybind11==2.11.1 \
        PyQt5==5.15.11 \
        PyQtWebEngine==5.15.7 \
        PyQt-builder==1.18.2 \
        PyQt5-sip==12.17.0 \
        PyYAML==6.0.1 \
        rosdistro==1.0.0 \
        rosinstall-generator==0.1.23 \
        rospkg==1.5.1 \
        sip==6.8.6 \
        typeguard==4.4.2 \
        vcstool==0.3.0

RUN mkdir -p ${ROS_ROOT}/src && \
    cd ${ROS_ROOT} && \
    ${VIRTUAL_ENV}/bin/rosinstall_generator --deps --rosdistro ${ROS_DISTRO} \
        ament_cmake_auto \
        ament_cmake_gen_version_h \
        ament_cmake_python \
        angles \
        backward_ros \
        control_msgs \
        diagnostic_updater \
        generate_parameter_library \
        libstatistics_collector \
        pluginlib \
        rclcpp_lifecycle \
        realtime_tools \
        ros2param \
        rosidl_default_generators \
        cuda_buffer \
        cuda_buffer_backend \
        cuda_buffer_backend_msgs \
        sdformat_urdf \
        urdf \
        rosidl_runtime_c \
        rcutils \
        rcl \
        rmw \
        tf2 \
        tf2_msgs \
        common_interfaces \
        geometry_msgs \
        nav_msgs \
        std_msgs \
        rosgraph_msgs \
        sensor_msgs \
        vision_msgs \
        rclpy \
        ros2topic \
        ros2pkg \
        ros2doctor \
        ros2run \
        ros2node \
        ros_environment \
        ackermann_msgs \
        example_interfaces \
        > ros2.${ROS_DISTRO}.rosinstall && \
    ${VIRTUAL_ENV}/bin/vcs import --workers 1 src < ros2.${ROS_DISTRO}.rosinstall && \
    test -n "$(find src -path '*/rosidl_buffer/package.xml' -print -quit)"

# Keep the released CUDA backend relocatable and shut its recycler down before
# the CUDA runtime unloads.
RUN CUDA_BUFFER_ROOT="${ROS_ROOT}/src/rosidl_buffer_backends/cuda_buffer" && \
    CUDA_BUFFER_SOURCE="${CUDA_BUFFER_ROOT}/src/cuda_buffer.cpp" && \
    CUDA_BUFFER_CMAKE="${CUDA_BUFFER_ROOT}/CMakeLists.txt" && \
    CUDA_BACKEND_CMAKE="${ROS_ROOT}/src/rosidl_buffer_backends/cuda_buffer_backend/CMakeLists.txt" && \
    grep -Fq 'new BufferRecycler(), [](BufferRecycler *) {});' "${CUDA_BUFFER_SOURCE}" && \
    grep -Fq '  INSTALL_RPATH_USE_LINK_PATH TRUE' "${CUDA_BACKEND_CMAKE}" && \
    sed -i '/Process-lifetime CUDA cleanup service/,+2c\  // Drain pending work and join the cleanup thread before CUDA unloads.' "${CUDA_BUFFER_SOURCE}" && \
    sed -i 's/new BufferRecycler(), \[\](BufferRecycler \*) {}/new BufferRecycler()/' "${CUDA_BUFFER_SOURCE}" && \
    sed -i 's|  ${CUDAToolkit_INCLUDE_DIRS}|  $<BUILD_INTERFACE:${CUDAToolkit_INCLUDE_DIRS}>|' "${CUDA_BUFFER_CMAKE}" && \
    sed -i '/cuda_buffer_backend_msgs_TARGETS/a\    CUDA::cudart' "${CUDA_BUFFER_CMAKE}" && \
    sed -i '/^  PRIVATE$/{n;/^    CUDA::cudart$/d;}' "${CUDA_BUFFER_CMAKE}" && \
    sed -i 's/rmw rcutils)/rmw rcutils CUDAToolkit)/' "${CUDA_BUFFER_CMAKE}" && \
    sed -i 's/  INSTALL_RPATH_USE_LINK_PATH TRUE/  INSTALL_RPATH "$ORIGIN"/' "${CUDA_BACKEND_CMAKE}" && \
    grep -Fq 'new BufferRecycler());' "${CUDA_BUFFER_SOURCE}" && \
    grep -Fq '$<BUILD_INTERFACE:${CUDAToolkit_INCLUDE_DIRS}>' "${CUDA_BUFFER_CMAKE}" && \
    grep -Fq '    CUDA::cudart' "${CUDA_BUFFER_CMAKE}" && \
    grep -Fq 'rmw rcutils CUDAToolkit)' "${CUDA_BUFFER_CMAKE}" && \
    grep -Fq '  INSTALL_RPATH "$ORIGIN"' "${CUDA_BACKEND_CMAKE}"

RUN cd ${ROS_ROOT} && \
    ${VIRTUAL_ENV}/bin/colcon build \
        --event-handlers console_direct+ \
        --merge-install \
        --cmake-args \
            -DBUILD_TESTING=OFF \
            -DCMAKE_C_STANDARD=17 \
            -DCMAKE_CXX_STANDARD=20 \
            -DPython3_EXECUTABLE=${PYTHON_EXECUTABLE} \
            -DPython_EXECUTABLE=${PYTHON_EXECUTABLE} \
            -DPYTHON_EXECUTABLE=${PYTHON_EXECUTABLE} \
            -DPython3_FIND_STRATEGY=LOCATION \
            -DPython_FIND_STRATEGY=LOCATION \
            -DPython3_FIND_UNVERSIONED_NAMES=FIRST \
            -DPython_FIND_UNVERSIONED_NAMES=FIRST \
            -DPython3_FIND_VIRTUALENV=ONLY \
            -DPython_FIND_VIRTUALENV=ONLY

# Verify that Lyrical generated standard sensor messages with ROSIDL buffers.
RUN IMAGE_HEADER="$(find ${ROS_ROOT}/install/include -path '*/sensor_msgs/msg/detail/image__struct.hpp' -print -quit)" && \
    test -n "${IMAGE_HEADER}" && \
    grep -Fq 'rosidl::Buffer<' "${IMAGE_HEADER}" && \
    test -f ${ROS_ROOT}/install/share/ament_index/resource_index/packages/rosidl_buffer && \
    test -f ${ROS_ROOT}/install/share/ament_index/resource_index/packages/sensor_msgs

# Require Python artifacts for the Isaac Sim CPython 3.12 ABI only.
RUN RCLPY_EXTENSION="$(find ${ROS_ROOT}/install -path '*/rclpy/_rclpy_pybind11.cpython-312-*.so' -print -quit)" && \
    test -n "${RCLPY_EXTENSION}" && \
    test -z "$(find ${ROS_ROOT}/install \
        \( -path '*python3.14*' -o -name '*.cpython-314-*.so' \) \
        -print -quit)"

RUN MULTIARCH="$(dpkg-architecture -qDEB_HOST_MULTIARCH)" && \
    cp /usr/lib/${MULTIARCH}/libtinyxml2.so* ${ROS_ROOT}/install/lib/ || true
RUN MULTIARCH="$(dpkg-architecture -qDEB_HOST_MULTIARCH)" && \
    cp /usr/lib/${MULTIARCH}/libssl.so* ${ROS_ROOT}/install/lib/ || true
RUN MULTIARCH="$(dpkg-architecture -qDEB_HOST_MULTIARCH)" && \
    cp /usr/lib/${MULTIARCH}/libcrypto.so* ${ROS_ROOT}/install/lib/ || true
RUN CUDART="$(find -L /usr/local/cuda /usr/lib -name 'libcudart.so.12' ! -path '*/stubs/*' -print -quit 2>/dev/null || true)" && \
    test -n "${CUDART}" && \
    cp -L "${CUDART}" ${ROS_ROOT}/install/lib/

# Verify that the extracted Lyrical underlay contains the complete CUDA backend.
RUN test -f ${ROS_ROOT}/install/lib/libcuda_buffer.so && \
    test -f ${ROS_ROOT}/install/lib/libcuda_buffer_backend.so && \
    test -f ${ROS_ROOT}/install/share/cuda_buffer_backend/cuda_buffer_plugin.xml && \
    test -f ${ROS_ROOT}/install/share/ament_index/resource_index/rosidl_buffer_backend__pluginlib__plugin/cuda_buffer_backend && \
    readelf -d ${ROS_ROOT}/install/lib/libcuda_buffer_backend.so | grep -Fq 'Library runpath: [$ORIGIN]'

COPY lyrical_ws/src /workspace/build_ws/src

RUN /bin/bash -c "source ${ROS_ROOT}/install/setup.sh && \
    cd build_ws && \
    ${VIRTUAL_ENV}/bin/colcon build --cmake-args \
        -DBUILD_TESTING=OFF \
        -DCMAKE_C_STANDARD=17 \
        -DCMAKE_CXX_STANDARD=20 \
        -DPython3_EXECUTABLE=${PYTHON_EXECUTABLE} \
        -DPython_EXECUTABLE=${PYTHON_EXECUTABLE} \
        -DPYTHON_EXECUTABLE=${PYTHON_EXECUTABLE} \
        -DPython3_FIND_STRATEGY=LOCATION \
        -DPython_FIND_STRATEGY=LOCATION \
        -DPython3_FIND_UNVERSIONED_NAMES=FIRST \
        -DPython_FIND_UNVERSIONED_NAMES=FIRST \
        -DPython3_FIND_VIRTUALENV=ONLY \
        -DPython_FIND_VIRTUALENV=ONLY"

# Match the Jazzy images by making Python 3.12 the default Python 3 runtime.
RUN update-alternatives --install /usr/bin/python3 python3 \
        "/usr/bin/python${PYTHON_VERSION}" 1

ENV PYTHONPATH="${VIRTUAL_ENV}/lib/python${PYTHON_VERSION}/site-packages"

# Exported entry points must use the image's Python 3.12, not the build-only
# virtual environment. Rewrite only first-line Python shebangs and preserve any
# interpreter arguments.
RUN ${PYTHON_EXECUTABLE} - "${ROS_ROOT}/install" /workspace/build_ws/install <<'PY'
from pathlib import Path
import sys

venv_shebang = b"#!/opt/ros-python/bin/python"
system_shebang = b"#!/usr/bin/python3"

install_roots = [Path(root) for root in sys.argv[1:]]
for root in install_roots:
    if not root.is_dir():
        raise SystemExit(f"missing install tree: {root}")
    for path in root.rglob("*"):
        if path.is_symlink() or not path.is_file():
            continue
        with path.open("rb") as stream:
            first_line = stream.readline()
            if not first_line.startswith(venv_shebang):
                continue
            remainder = stream.read()

        suffix = first_line[len(venv_shebang):]
        argument_offset = next(
            (index for index, byte in enumerate(suffix) if byte in b" \t\r\n"),
            len(suffix),
        )
        with path.open("wb") as stream:
            stream.write(system_shebang + suffix[argument_offset:])
            stream.write(remainder)

remaining = []
for root in install_roots:
    for path in root.rglob("*"):
        if path.is_symlink() or not path.is_file():
            continue
        with path.open("rb") as stream:
            if stream.readline().startswith(venv_shebang):
                remaining.append(str(path))

if remaining:
    raise SystemExit("build-only Python shebangs remain: " + ", ".join(remaining))
PY

# Ensure exported entry points select Python 3.12 and discover the workspace
# overlay.
RUN /bin/bash -c "source ${ROS_ROOT}/install/setup.sh && \
    source /workspace/build_ws/install/setup.sh && \
    python3 -c 'import sys; assert sys.version_info[:2] == (3, 12)' && \
    ros2 pkg prefix isaac_ros2_messages >/dev/null"

# The overlay must likewise contain only CPython 3.12 artifacts.
RUN OVERLAY_PYTHON_312="$(find /workspace/build_ws/install \
        \( -path '*python3.12*' -o -name '*.cpython-312-*.so' \) \
        -print -quit)" && \
    test -n "${OVERLAY_PYTHON_312}" && \
    test -z "$(find /workspace/build_ws/install \
        \( -path '*python3.14*' -o -name '*.cpython-314-*.so' \) \
        -print -quit)"
