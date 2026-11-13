# Isaac Sim ROS & ROS2 Workspaces

This repository contains two workspaces: `jazzy_ws` (ROS 2 Jazzy) and `lyrical_ws` (ROS 2 Lyrical).

[Click here for usage and installation instructions with Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/latest/index.html)

When cloning this repository, both workspaces are downloaded. Depending on which ROS distro you are using, follow the [setup instructions](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/install_ros.html#setting-up-workspaces) for building your specific workspace.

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

## Formatting

Run `./format_code.sh` on Linux/macOS or `.\format_code.bat` on Windows from the repository root, with Python 3.10 or newer installed. Both install the same pinned Black, isort, and clang-format packages into `.venv-format` on first use. Add `--check` to verify formatting without modifying files, or pass file/directory paths to limit the scope (for example, `.\format_code.bat --check lyrical_ws/src/isaac_tutorials`).
