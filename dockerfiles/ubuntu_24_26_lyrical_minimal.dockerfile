ARG BASE_IMAGE=ubuntu:24.04
FROM nvidia/cuda:12.8.1-devel-ubuntu24.04 AS cuda_runtime
RUN cp -L /usr/local/cuda/lib64/libcudart.so.12 /tmp/libcudart.so.12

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
        patchelf \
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

# Bound both the number of packages and the compiler jobs within each package.
ENV CMAKE_BUILD_PARALLEL_LEVEL=4 MAKEFLAGS=-j4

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
        graphviz \
        libacl1-dev \
        libasio-dev \
        libasound2t64 \
        libassimp-dev \
        libboost-all-dev \
        libbullet-dev \
        libcap-dev \
        libceres-dev \
        libconsole-bridge-dev \
        libcunit1-dev \
        libdraco-dev \
        libdw-dev \
        libeigen3-dev \
        libexpected-dev \
        libfcl-dev \
        libflann-dev \
        libfmt-dev \
        libfontconfig1-dev \
        libfreetype-dev \
        libgeographiclib-dev \
        libglew-dev \
        libgl1-mesa-dev \
        libgles2-mesa-dev \
        libglu1-mesa-dev \
        libgraphicsmagick++1-dev \
        libgmock-dev \
        libgtest-dev \
        libjpeg-dev \
        liblapack-dev \
        liblttng-ust-dev \
        liblz4-dev \
        libnanoflann-dev \
        libnspr4 \
        libnss3 \
        liboctomap-dev \
        libogre-1.9-dev \
        libomp-dev \
        libopencv-dev \
        libopengl-dev \
        liborocos-kdl-dev \
        libpng-dev \
        libpulse-mainloop-glib0 \
        libqhull-dev \
        libqt5opengl5-dev \
        libssl-dev \
        libsqlite3-dev \
        libsuitesparse-dev \
        libtbb-dev \
        libtinyxml-dev \
        libtinyxml2-dev \
        liburdfdom-dev \
        libwayland-cursor0 \
        libwayland-egl1 \
        libx11-dev \
        libxaw7-dev \
        libxcursor-dev \
        libxcomposite1 \
        libxdamage1 \
        libxi-dev \
        libxinerama-dev \
        libxrandr-dev \
        libxtst6 \
        libyaml-cpp-dev \
        libyaml-dev \
        libzmq3-dev \
        libzstd-dev \
        libzzip-dev \
        nlohmann-json3-dev \
        pkg-config \
        pybind11-dev \
        qt5-qmake \
        qt6-base-dev \
        qt6-scxml-dev \
        qt6-svg-dev \
        qtbase5-dev \
        qtbase5-dev-tools \
        qtchooser \
        uuid-dev && \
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

# PyQt5 and PyQtWebEngine have no aarch64 wheels. The ROS underlay does not
# include Python rqt bindings, so avoid their expensive source builds there.
RUN ${PYTHON_EXECUTABLE} -m pip install --no-cache-dir \
        pip==24.0 \
        setuptools==68.1.2 \
        "argcomplete>=3.1,<4" \
        catkin_pkg==1.0.0 \
        colcon-common-extensions==0.3.0 \
        cryptography==46.0.3 \
        empy==3.3.4 \
        graphviz==0.21 \
        jinja2==3.1.6 \
        lark==1.1.9 \
        lxml==6.0.2 \
        numpy==1.26.4 \
        psutil==7.1.3 \
        pybind11==2.11.1 \
        "PyQt5==5.15.11; platform_machine == 'x86_64'" \
        "PyQtWebEngine==5.15.7; platform_machine == 'x86_64'" \
        "PyQt-builder==1.18.2; platform_machine == 'x86_64'" \
        "PyQt5-sip==12.17.0; platform_machine == 'x86_64'" \
        PyYAML==6.0.1 \
        rosdistro==1.0.0 \
        rosinstall-generator==0.1.23 \
        rospkg==1.5.1 \
        "sip==6.8.6; platform_machine == 'x86_64'" \
        typeguard==4.4.2 \
        vcstool==0.3.0

# Released slam_toolbox uses CMP0167, introduced after Ubuntu 24.04's CMake.
# Keep the native toolchain when it already supports that policy.
# Clear the shell's cached path after pip adds CMake to the virtual environment.
RUN if ! cmake --help-policy CMP0167 >/dev/null 2>&1; then \
        ${PYTHON_EXECUTABLE} -m pip install --no-cache-dir cmake==3.31.6; \
    fi && hash -r && cmake --help-policy CMP0167 >/dev/null

# Exclude only nav2_bringup's upstream TurtleBot/Gazebo simulation dependencies;
# Isaac Sim supplies simulation for the Carter and Clearpath tutorials.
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
        navigation2 \
        nav2_bringup \
        osrf_pycommon \
        pointcloud_to_laserscan \
        robot_state_publisher \
        ros2bag \
        ros2cli_common_extensions \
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
        rviz2 \
        xacro \
        --exclude \
        ros_gz_bridge ros_gz_sim nav2_minimal_tb3_sim nav2_minimal_tb4_sim \
        diff_drive_controller joint_state_broadcaster \
        > ros2.${ROS_DISTRO}.rosinstall && \
    ${VIRTUAL_ENV}/bin/vcs import --workers 1 src < ros2.${ROS_DISTRO}.rosinstall && \
    test -n "$(find src -path '*/rosidl_buffer/package.xml' -print -quit)"

# Match the 6.3 bridge's rmw_fastrtps release. Version 9.4.11 added a CDR
# encapsulation header to CUDA image descriptors that 9.4.10 cannot exchange.
RUN cd "${ROS_ROOT}" && \
    for package in rmw_fastrtps_cpp rmw_fastrtps_dynamic_cpp rmw_fastrtps_shared_cpp; do \
        release="release/${ROS_DISTRO}/${package}" && \
        tag="${release}/9.4.10-1" && \
        git -C "src/rmw_fastrtps/${package}" checkout --detach "${tag}" && \
        sed -i "s|^    version: ${release}/.*|    version: ${tag}|" "ros2.${ROS_DISTRO}.rosinstall" && \
        grep -Fxq "    version: ${tag}" "ros2.${ROS_DISTRO}.rosinstall" || exit 1; \
    done

# CPU endpoints also discover the CUDA plugin on hosts without visible GPUs.
# Backport ros2/rosidl_buffer_backends#29 so the FD worker exits before plugin unload.
COPY dockerfiles/patches/cuda_buffer_cpu_fallback.patch dockerfiles/patches/cuda_buffer_dispatcher_lifetime.patch /tmp/
RUN git -C "${ROS_ROOT}/src/rosidl_buffer_backends/cuda_buffer" \
    apply /tmp/cuda_buffer_cpu_fallback.patch /tmp/cuda_buffer_dispatcher_lifetime.patch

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

# Nav2 uses cv_bridge's C++ API. Disable its optional Python binding because
# Ubuntu 26.04's Boost.Python targets 3.14, while Isaac Sim requires Python 3.12.
# Select the same Qt major for SLAM's generic QT lookup as RViz/Nav2.
RUN cd ${ROS_ROOT} && \
    ${VIRTUAL_ENV}/bin/colcon build \
        --parallel-workers 4 \
        --event-handlers console_direct+ \
        --merge-install \
        --cmake-args \
            -DBUILD_TESTING=OFF \
            -DCV_BRIDGE_DISABLE_PYTHON=ON \
            -DQT_DIR=/usr/lib/$(dpkg-architecture -qDEB_HOST_MULTIARCH)/cmake/Qt6 \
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

# Ogre's OctreeZone plugin links a sibling plugin, but the vendor build skips
# install RPATHs. Keep that dependency resolvable after the workspace is moved.
RUN OGRE_PLUGIN="$(readlink -f ${ROS_ROOT}/install/opt/rviz_ogre_vendor/lib/OGRE/Plugin_OctreeZone.so)" && \
    test -f "${OGRE_PLUGIN}" && \
    patchelf --add-rpath '$ORIGIN' "${OGRE_PLUGIN}"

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
# Isaac Sim's CUDA dependencies require the 12.8 runtime. Ubuntu 26.04's
# toolkit provides 12.4, so use the same compatible CUDA 12 runtime on both.
COPY --from=cuda_runtime /tmp/libcudart.so.12 /workspace/lyrical_ws/install/lib/libcudart.so.12

# Verify that the extracted Lyrical underlay contains the complete CUDA backend.
RUN test -f ${ROS_ROOT}/install/lib/libcuda_buffer.so && \
    test -f ${ROS_ROOT}/install/lib/libcuda_buffer_backend.so && \
    test -f ${ROS_ROOT}/install/share/cuda_buffer_backend/cuda_buffer_plugin.xml && \
    test -f ${ROS_ROOT}/install/share/ament_index/resource_index/rosidl_buffer_backend__pluginlib__plugin/cuda_buffer_backend && \
    readelf -d ${ROS_ROOT}/install/lib/libcuda_buffer_backend.so | grep -Fq 'Library runpath: [$ORIGIN]' && \
    readelf --wide -Ws ${ROS_ROOT}/install/lib/libcudart.so.12 | grep -Fq 'cudaGetDriverEntryPointByVersion@@libcudart.so.12'

COPY lyrical_ws/src /workspace/build_ws/src
COPY dockerfiles/lyrical_src /workspace/build_ws/src

RUN /bin/bash -c "source ${ROS_ROOT}/install/setup.sh && \
    cd build_ws && \
    ${VIRTUAL_ENV}/bin/colcon build --parallel-workers 4 --cmake-args \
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

# Keep exported Python tools independent of the host's default Python version
# and of the build-only virtual environment. The runtime is extracted together
# with the underlay by build_ros.sh, including its third-party dependencies.
COPY dockerfiles/package_python_runtime.py /tmp/package_python_runtime.py
RUN ${PYTHON_EXECUTABLE} /tmp/package_python_runtime.py \
        ${ROS_ROOT}/install /workspace/build_ws/install

# Ensure exported entry points select Python 3.12 and discover the workspace
# overlay, and require the standard CLI commands and launch frontends to work.
COPY dockerfiles/check_ros_cli.py /tmp/check_ros_cli.py
COPY dockerfiles/check_nav2_launch.py /tmp/check_nav2_launch.py
COPY dockerfiles/export_runtime_requirements.py /tmp/export_runtime_requirements.py
COPY dockerfiles/install_runtime_dependencies.sh /tmp/install_runtime_dependencies.sh
RUN env -u PYTHONPATH -u COLCON_PYTHON_EXECUTABLE \
    PATH=/usr/bin:/bin /bin/bash -c "source ${ROS_ROOT}/install/setup.bash && \
    source /workspace/build_ws/install/local_setup.bash && \
    python3.12 -c 'import sys; assert sys.version_info[:2] == (3, 12)' && \
    ros2 pkg prefix isaac_ros2_messages >/dev/null && \
    python3.12 /tmp/check_ros_cli.py && \
    python3.12 /tmp/check_nav2_launch.py && \
    python3.12 /tmp/export_runtime_requirements.py ${ROS_ROOT}/install /workspace/build_ws/install"

# The overlay must likewise contain only CPython 3.12 artifacts.
RUN OVERLAY_PYTHON_312="$(find /workspace/build_ws/install \
        \( -path '*python3.12*' -o -name '*.cpython-312-*.so' \) \
        -print -quit)" && \
    test -n "${OVERLAY_PYTHON_312}" && \
    test -z "$(find /workspace/build_ws/install \
        \( -path '*python3.14*' -o -name '*.cpython-314-*.so' \) \
        -print -quit)"

# Check the real curses dashboard in a private network namespace so that an
# existing ROS graph on the build host cannot satisfy the monitor check.
COPY dockerfiles/check_greenwave_dashboard.sh /tmp/check_greenwave_dashboard.sh
RUN --network=none env -i HOME=/tmp PATH=/usr/bin:/bin /bin/bash -c "source ${ROS_ROOT}/install/setup.bash && \
    source /workspace/build_ws/install/local_setup.bash && bash /tmp/check_greenwave_dashboard.sh"
