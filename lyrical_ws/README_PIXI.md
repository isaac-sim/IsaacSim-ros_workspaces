# Pixi ROS 2 Lyrical workspace

This workspace uses [Pixi](https://pixi.sh) to provide the Python 3.12 ABI,
build tools, native dependencies, and runtime packages used by current Isaac
Sim releases. It supports Linux x86_64, Linux aarch64, and Windows x86_64.

Public RoboStack Lyrical packages currently use CPython 3.14, so this
environment does not mix those packages into Isaac Sim's Python 3.12 process.
Pixi instead creates a pinned Python 3.12 toolchain and the build task prepares
a matching ROS underlay:

- Linux imports the immutable source graph in `ros2.underlay.repos`, builds
  the dependency closure selected by `ros2.underlay.packages`, and installs
  it into `.ros/underlay/install`.
- Windows verifies and relocates the official Lyrical Python 3.12 archive into
  `.ros/underlay/base`, then builds the pinned feature and Qt 5 overlay from
  `ros2.windows-overlay.repos` into `.ros/underlay/install`.

The unified Qt 5 stack is intentional: Lyrical MoveIt 2.14 is Qt 5-only, so
RViz, Nav2, MoveIt, and their Python bindings must use the same Qt ABI. Source
manifests, package-selection lists, compatibility patches, scripts, and the
Pixi lockfile are hashed into the bootstrap state.

## Getting started

On Windows, use an x64 Native Tools Command Prompt for Visual Studio 2022 and
clone into a short path such as `C:\ros_ws`. Windows path-length limits can
otherwise break source extraction or compilation.

### 1. Fetch submodules

From the repository root:

```bash
git submodule update --init --recursive
```

### 2. Install the locked environment

From `lyrical_ws`:

```bash
pixi install --frozen
```

If Pixi reports an unsupported lock-file version, update Pixi first with
`pixi self-update`.

### 3. Build

```bash
pixi run build
```

The first build takes substantially longer than later builds. Linux compiles
the selected ROS source closure; Windows downloads the verified release archive
and compiles its feature/Qt 5 overlay. A successful underlay is reused until
one of its pinned inputs changes.

Native builds default to four parallel jobs to stay within standard CI memory
limits. Set matching `CMAKE_BUILD_PARALLEL_LEVEL` and `MAKEFLAGS` job counts
before running Pixi to override that default.

You can prepare only the ROS underlay with:

```bash
pixi run bootstrap-ros
```

To validate all bootstrap inputs and report whether an existing underlay is
current without changing it:

```bash
pixi run bootstrap-ros --check
```

To recreate a script-managed underlay explicitly:

```bash
pixi run bootstrap-ros --force
```

### 4. Use the environment

```bash
pixi shell
```

The activation scripts source the ROS underlay and, after the first workspace
build, `install/setup.bash` or `install/setup.bat`. They deliberately tolerate
a clean checkout where neither prefix exists yet.

Commands can also run without entering a shell:

```bash
pixi run ros2 topic list
pixi run zenoh
pixi run sim
```

## Adding dependencies

Add ordinary Conda or PyPI dependencies with `pixi add` or `pixi add --pypi`.
For a ROS package, update the appropriate pinned source manifest and package
selection file, add any required native library to `pixi.toml`, then
regenerate `pixi.lock`:

```bash
pixi lock
```

Do not add `ros-lyrical-*` packages from the public RoboStack channel to this
environment: those packages currently require CPython 3.14.

## Troubleshooting

If a build was interrupted, rerun `pixi run build`; the bootstrap validates its
state before reuse. Use `pixi run bootstrap-ros --force` when you intentionally
want a clean ROS underlay.

Use `pixi run clean` to remove only the workspace `build`, `install`, and `log`
artifacts while retaining the validated Lyrical underlay for the next build.

If `ros2` is not found, complete `pixi run build` first and run the command via
Pixi or from `pixi shell`. The bootstrap discards inherited ROS prefixes before
building the managed environment. It also disables Python's user site
so packages in `~/.local` cannot override the locked environment.

## Learn more

- [Pixi documentation](https://pixi.sh)
- [ROS 2 Lyrical documentation](https://docs.ros.org/en/lyrical/)
- [Isaac Sim ROS 2 installation](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/install_ros.html)
