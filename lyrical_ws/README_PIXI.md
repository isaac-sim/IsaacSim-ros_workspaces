# Pixi ROS 2 Lyrical workspace

This workspace installs [RoboStack](https://robostack.github.io/) ROS 2 Lyrical
packages with Python 3.12 through [Pixi](https://pixi.sh). The lockfile records
dependencies for Linux x86_64, Linux aarch64, and Windows x86_64. The build task
compiles the local packages in `src`; ROS itself comes from binary packages.

## Getting started

Install Pixi 0.72.0 or newer. On Windows, install Visual Studio 2022 C++ Build
Tools and use an **x64 Native Tools Command Prompt for Visual Studio 2022**.
Clone into a short path such as `C:\ros_ws`.

Linux requires a CUDA 13-compatible NVIDIA driver (580 or newer) for the
published CUDA buffer packages. Pixi installs their CUDA 13.5 runtime;
Torch retains its CUDA 12.8 wheel. A system CUDA toolkit is not needed.

Start from a fresh terminal without another ROS environment sourced.
From the repository root, initialize the submodules:

```bash
git submodule update --init --recursive
```

From `lyrical_ws`, install the locked environment and build:

```bash
pixi install --locked
pixi run build
```

Debian and Pixi build the packages in `src`, including the local MoveIt tutorial
resources. For the Isaac Sim 6.3 workspace this gives 20 overlay packages with
either installation. Both use packaged ros2_control and pal_statistics. Docker
also builds the pinned sources in `dockerfiles/lyrical_src` at the repository
root.

The Pixi task in `pixi.toml` runs colcon sequentially with four compilation jobs.

## Migrating an existing source-underlay checkout

Before rebuilding, check `src` for old submodule directories as described in the
[workspace setup instructions](../README.md). Run these commands from a fresh
terminal in `lyrical_ws`:

```bash
pixi install --locked
pixi run clean
pixi run build
```

Cleaning removes the local `build`, `install`, and `log` directories.
It is required because old CMake caches and installed binaries refer to the
source underlay.

The old source-bootstrap scripts, manifests, and bootstrap-only patches have
been removed. The previous `.ros` directory is obsolete and can be deleted
after migration. No source bootstrap is needed to run `ros2` after installing
the RoboStack environment.

## Use the environment

Enter a shell or prefix individual commands with `pixi run`:

```bash
pixi shell
```

RoboStack supplies the ROS environment. As in Jazzy, Pixi also sources the
generated `install/setup.bash` on Linux or `install\setup.bat` on Windows.
Before the first build, Pixi skips the missing script with a warning.

Set `isaac_sim_package_path` in the platform activation settings in
`pixi.toml` to your Isaac Sim installation. Defaults are `~/isaacsim` on
Linux and `C:\isaacsim` on Windows.

Run these in separate terminals, leaving the Zenoh router running:

```bash
pixi run zenoh
pixi run sim
pixi run ros2 topic list
```

On Linux, `sim` and `headless` add the Pixi environment's library directory to
the simulator process's search path. This lets the ROS bridge find RoboStack
libraries such as `librcl_yaml_param_parser.so`, while preserving existing
workspace overlay paths. Kit's own Python library stays first so that Conda's
Python library cannot replace it. Extra simulator arguments can be passed after
the task name, for example `pixi run sim --no-window`.

## ROSIDL buffers and CUDA support

The environment includes `rosidl_buffer`, `rosidl_buffer_py`, and
`cuda_buffer_backend_msgs` on all three platforms. Linux x86_64 and aarch64
also install `cuda_buffer` and `cuda_buffer_backend` from RoboStack.

For CUDA buffer transport on Linux, activate Pixi and select Fast DDS:

```bash
pixi shell
unset LD_PRELOAD
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 run isaac_tutorials ros2_native_buffer_subscriber
```

Use the same Fast DDS settings in the publisher terminal. Run commands directly
in these shells; another `pixi run` restores the default Zenoh preload. Add
`--ros-args -p backend:=cpu` to the subscriber command to compare CPU transport.

On Windows, select CPU buffer transport explicitly:

```bash
pixi run ros2 run isaac_tutorials ros2_native_buffer_subscriber --ros-args -p backend:=cpu
```

CUDA buffer sharing requires a GPU with CUDA virtual memory support and
compatible publishers. The separate Docker workflow retains its CUDA backend
build. Windows CUDA buffer support requires an upstream platform port;
the core and backend packages are therefore Linux-only dependencies.

## Tests and cleanup

To build and run local ROS package tests:

```bash
pixi run build -DBUILD_TESTING=ON
pixi run test
pixi run colcon test-result --verbose
```

Use `pixi run clean` to remove local build artifacts. The installed Pixi
environment remains available for the next build.

The Windows build includes `patches/ros2.windows-python-sync.cmake` to order
generated Python module copying after extension linking. No MoveIt patches
or custom build/activation scripts are needed. Linux simulator launch tasks use
`scripts/run_isaac_sim.sh` to set up their library search path before launch.

## Adding dependencies

Place custom ROS packages under `src`. Add their dependencies to the manifest:

```bash
pixi add ros-lyrical-<package-name>
pixi add <conda-package>
pixi add --pypi <python-package>
```

Keep `python = "3.12.*"` and all three target platforms when updating the
lockfile with `pixi lock`. Verify native builds on each target separately;
a lockfile resolving all platforms does not establish runtime compatibility.

## Learn more

- [Pixi documentation](https://pixi.sh)
- [ROS 2 Lyrical documentation](https://docs.ros.org/en/lyrical/)
- [Isaac Sim ROS 2 installation](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/install_ros.html)
