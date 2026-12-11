# Isaac Sim ROS & ROS2 Workspaces

This repository contains two workspaces: `jazzy_ws` (ROS 2 Jazzy) and `lyrical_ws` (ROS 2 Lyrical).

[Click here for usage and installation instructions with Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/latest/index.html)

When cloning this repository, both workspaces are downloaded. Depending on which ROS distro you are using, follow the [setup instructions](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/install_ros.html#setting-up-workspaces) for building your specific workspace.

Debian and Pixi build the same Lyrical packages. Both use ros2_control and
pal_statistics from their ROS underlays. Docker builds those dependencies from
the pinned sources in `dockerfiles/lyrical_src`. The Isaac Sim 6.3 bridge,
Docker export and locked Pixi environment use `rmw_fastrtps_cpp` 9.4.10.

When updating an existing checkout, run `git submodule update --init --recursive`
from the repository root. Git can leave untracked copies of `pal_statistics`,
`ros2_control`, and `ros2_control_cmake` in `lyrical_ws/src`. If any are still
there, move them outside the workspace before running rosdep or colcon. Both
tools discover packages in those directories.

On Ubuntu 26.04, install `build-essential` before building the native workspace.
The Lyrical workspace's `colcon_defaults.yaml` selects `/usr/bin/gcc-15` and
`/usr/bin/g++-15`, supplied by that package, so plain `colcon build` uses the
native ROS toolchain even if another project selected GCC 11 as the system
default. When these defaults change, colcon configures CMake with a fresh cache
so an older compiler's cached settings cannot discard the workspace install prefix.
The documented `pixi run build` tasks supply their own CMake arguments and use
RoboStack's toolchain; Docker builds use their configured source-build toolchain.
Custom builds that supply `--cmake-args` replace the native compiler defaults
and are responsible for selecting a compiler compatible with their ROS underlay.

To install the native dependencies, run the following in
`lyrical_ws` with `/opt/ros/lyrical/setup.bash` sourced. **If the GPU is
absent or hidden**, add `--skip-keys cuda_buffer_backend` to the rosdep
command on the first install. Fast DDS discovers installed backends even
for CPU subscriptions. The stock 0.1.2 backend requires a visible GPU
for endpoint discovery.

```bash
rosdep install --from-paths src --ignore-src --rosdistro lyrical -y
source /opt/ros/lyrical/setup.bash  # Load environment hooks from newly installed packages.
```

On Ubuntu 26.04, rosdep installs `ros-lyrical-cuda-buffer-backend` for the
native image subscriber. Run `ros2 pkg prefix cuda_buffer_backend` to verify
that the subscriber shell discovers it.

For the CUDA benchmark with the bundled Isaac Sim 6.3 publisher, also check
`ros2 pkg xml rmw_fastrtps_cpp --tag version` in the subscriber shell. If it
prints `9.4.10`, you can run the benchmark. If it prints `9.4.11`, the
subscriber and bridge use different formats for CUDA buffer descriptors.
Build the bridge's version once in a separate workspace from a fresh terminal:

```bash
source /opt/ros/lyrical/setup.bash
mkdir -p ~/isaac-lyrical-rmw-9.4.10/src
cd ~/isaac-lyrical-rmw-9.4.10
git clone --depth 1 --branch 9.4.10 https://github.com/ros2/rmw_fastrtps.git src/rmw_fastrtps
rosdep install --from-paths src --ignore-src --rosdistro lyrical -y
colcon build --packages-up-to rmw_fastrtps_cpp --cmake-args -DBUILD_TESTING=OFF
```

If you built this overlay, source ROS and your Isaac workspace as usual in
each native benchmark terminal, then run `source ~/isaac-lyrical-rmw-9.4.10/install/local_setup.bash`.
Verify that `ros2 pkg xml rmw_fastrtps_cpp --tag version` prints `9.4.10`.

If you previously built the 34-package native overlay, move its generated
`build`, `install`, and `log` directories aside and rebuild in a fresh shell.
This keeps the old control libraries out of the new overlay.

## Pixi workspaces

The Pixi workflows are documented separately for [Jazzy](jazzy_ws/README_PIXI.md)
and [Lyrical](lyrical_ws/README_PIXI.md). Both install RoboStack ROS packages
with Python 3.12 for Linux x86_64, Linux aarch64, and Windows x86_64. The Lyrical
build compiles only the local workspace packages; it no longer bootstraps a
source ROS underlay. Existing Lyrical checkouts must run `pixi run clean` before
their first RoboStack build.

The Lyrical Pixi environment includes `rosidl_buffer` and its Python bindings,
plus RoboStack's CUDA buffer backend on Linux x86_64 and aarch64. The published
Linux CUDA packages require a CUDA 13-compatible NVIDIA driver (580 or newer).
Windows includes the buffer message package and supports CPU buffer transport;
the CUDA backend still requires an upstream Windows port. The Docker workflow
below includes its own CUDA backend.

## Docker builds

Build Lyrical for Ubuntu 24.04 or 26.04 with:

```bash
./build_ros.sh -d lyrical -v 24.04
./build_ros.sh -d lyrical -v 26.04
```

Artifacts are written to `build_ws/lyrical_ubuntu_24` and
`build_ws/lyrical_ubuntu_26`. Both builds use Python 3.12 for compatibility
with current Isaac Sim releases and include the CUDA ROSIDL buffer backend.

The exported underlay includes its Python 3.12 interpreter and Python
dependencies. Source the underlay and overlay for your Ubuntu release, for
example on Ubuntu 26.04:

```bash
bash build_ws/lyrical_ubuntu_26/lyrical_ws/install/install_runtime_dependencies.sh
source build_ws/lyrical_ubuntu_26/lyrical_ws/install/setup.bash
source build_ws/lyrical_ubuntu_26/isaac_sim_ros_ws/install/local_setup.bash
ros2 pkg prefix isaac_ros2_messages
```

Exported ROS commands select the bundled interpreter. Use `python3.12` for
your own Python scripts in this environment; the host's default `python3`
is unchanged. The binaries still require the matching Ubuntu release,
architecture, and native runtime dependencies.

The generated `install_runtime_dependencies.sh` installs the native Ubuntu
packages recorded in `runtime-apt-packages.txt`, including the libraries needed
by Nav2 and RViz. Pass `--print` to inspect its commands. It checks that the
Ubuntu release and architecture match the export. Building and exporting the
workspace does not install packages on the host or replace its GPU driver.

Docker exports include the standard ROS CLI commands, including `launch`,
`bag`, `interface`, and `lifecycle`, with XML launch support, plus the Nav2
runtime needed by the workspace's navigation tutorials. With Isaac Sim
publishing the tutorial's sensor data and transforms, launch Carter navigation
from the sourced Docker export:

```bash
ros2 launch carter_navigation carter_navigation.launch.xml
```

The Docker build checks CLI entry points, executes an XML launch, and tests
SQLite and MCAP bag storage before exporting the workspace.
It also starts Carter and Clearpath with FastDDS and configures their
navigation plugins without simulator data or a GPU. CPU buffer transport
remains available when no CUDA device is present; explicit CUDA buffer
allocations still require a CUDA device.

The export includes the C++ `cv_bridge` library for Nav2, without the optional Python
bindings: Ubuntu 26.04's system Boost.Python targets Python 3.14 rather than
the export's Python 3.12. Use the Pixi workspace if you need Python `cv_bridge`.

## Camera images in RViz2

In a sourced Jazzy or Lyrical workspace, run the command for your camera's ROS message type. Both nodes discover input topics and publish RGB8 images with the source header and frame dimensions. The Pixi workspaces include PyAV. On a native Ubuntu ROS installation, install it with `sudo apt install python3-av`.

| Camera input | Command | Default RGB8 output example |
| --- | --- | --- |
| H.264 or HEVC/H.265 in `sensor_msgs/msg/CompressedImage` | `ros2 run isaac_compressed_image_decoder decoder_node` | `/rgb/compressed` → `/rgb` |
| NV12, NV21, or NV24 in `sensor_msgs/msg/Image` | `ros2 run isaac_image_converter image_converter` | `/camera/nv21` → `/camera/nv21/raw` |

The converter reads the pixel format from each image's `encoding` field. To convert one camera topic and choose the RViz2 display topic, run

```bash
ros2 run isaac_image_converter image_converter --ros-args -p input_topic:=/camera/nv21 -p output_topic:=/camera/rgb
```

## Formatting

Run `./format_code.sh` on Linux/macOS or `.\format_code.bat` on Windows from the repository root, with Python 3.10 or newer installed. Both install the same pinned Black, isort, and clang-format packages into `.venv-format` on first use. Add `--check` to verify formatting without modifying files, or pass file/directory paths to limit the scope (for example, `.\format_code.bat --check lyrical_ws/src/isaac_tutorials`).
