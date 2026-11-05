#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Create the Python 3.12 ROS 2 Lyrical underlay used by this workspace.

Linux builds the selected packages from ``ros2.underlay.repos``. Windows
relocates the official Python 3.12 archive into ``.ros/underlay/base`` and
builds a pinned Qt 5 feature overlay into ``.ros/underlay/install``. Both
paths expose their final setup script from ``.ros/underlay/install``.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import urllib.request
import zipfile
from pathlib import Path, PurePosixPath

WORKSPACE_ROOT = Path(__file__).resolve().parents[1]
ROS_ROOT = WORKSPACE_ROOT / ".ros"
UNDERLAY_ROOT = ROS_ROOT / "underlay"
INSTALL_ROOT = UNDERLAY_ROOT / "install"
WORKSPACE_INSTALL_ROOT = WORKSPACE_ROOT / "install"
WORKSPACE_OVERLAY_READY_FILE = WORKSPACE_INSTALL_ROOT / ".workspace-build-complete"
WORKSPACE_OVERLAY_READY_TEXT = "isaac_sim_ros_workspaces lyrical overlay v1\n"
WINDOWS_BASE_ROOT = UNDERLAY_ROOT / "base"
REPOSITORIES_FILE = WORKSPACE_ROOT / "ros2.underlay.repos"
WINDOWS_REPOSITORIES_FILE = WORKSPACE_ROOT / "ros2.windows-overlay.repos"
LINUX_PACKAGES_FILE = WORKSPACE_ROOT / "ros2.underlay.packages"
WINDOWS_PACKAGES_FILE = WORKSPACE_ROOT / "ros2.windows-overlay.packages"
UNDERLAY_SKIP_PACKAGES_FILE = WORKSPACE_ROOT / "ros2.underlay.skip-packages"
OGRE_PIN_PATCH_FILE = WORKSPACE_ROOT / "patches" / "ros2.ogre-pin.patch"
RVIZ_VISUAL_TOOLS_QT5_PATCH_FILE = WORKSPACE_ROOT / "patches" / "ros2.rviz-visual-tools-qt5.patch"
MOVEIT_BENCHMARKS_REGEX_PATCH_FILE = WORKSPACE_ROOT / "patches" / "ros2.moveit-benchmarks-regex.patch"
AMENT_TARGET_DEPENDENCIES_COMPAT_FILE = WORKSPACE_ROOT / "patches" / "ros2.ament-target-dependencies-compat.cmake"
WINDOWS_PYTHON_SYNC_COMPAT_FILE = WORKSPACE_ROOT / "patches" / "ros2.windows-python-sync.cmake"
WINDOWS_AMENT_VENDOR_POWERSHELL_PATCH_FILE = WORKSPACE_ROOT / "patches" / "ros2.ament-vendor-powershell.patch"
WINDOWS_PATCH_FILE = WORKSPACE_ROOT / "patches" / "ros2.windows-overlay.patch"
PIXI_LOCK_FILE = WORKSPACE_ROOT / "pixi.lock"
BOOTSTRAP_SCRIPT_FILE = Path(__file__).resolve()
BUILD_SCRIPT_FILE = Path(__file__).with_name("build_workspace.py").resolve()

WINDOWS_ARCHIVE_NAME = "ros2-lyrical-2026-08-07-windows-AMD64.zip"
WINDOWS_ARCHIVE_URL = (
    "https://github.com/ros2/ros2/releases/download/" "release-lyrical-20260807/" f"{WINDOWS_ARCHIVE_NAME}"
)
WINDOWS_ARCHIVE_SHA256 = "ab3305fc9961848072d0665e7a7f2a772d4ae5a9499a3ac4c902e9d6f9f6bc5c"

_WINDOWS_OCTOMAP_METADATA_RELATIVE_PATH = Path("conda-meta") / "octomap-1.9.8-h91493d7_0.json"
_WINDOWS_OCTOMAP_HEADER_RELATIVE_PATH = Path("Library") / "include" / "octomap" / "ScanGraph.h"
_WINDOWS_OCTOMAP_PACKAGE_IDENTITY = {
    "name": "octomap",
    "version": "1.9.8",
    "build": "h91493d7_0",
    "subdir": "win-64",
    "sha256": "4e07819438aca92a0ccfad5abfbb20a3c196f89e88e9307b119c5426524ed8cc",
}
_WINDOWS_OCTOMAP_HEADER_SHA256 = "67e26dbafb52555d8d3d065a9b8d96574ab00bfa9d78954ca594ad81ace003dd"
_WINDOWS_OCTOMAP_PATCHED_HEADER_SHA256 = "6f68e4d064030e1e1d04579ffb1e76936b91a0842ba78fe39bed87251c98025a"
# Exact two-line backport of OctoMap PR #398, commit 0ce797165b48f5fdda0a578dc3d0c6065c8cd67b.
_WINDOWS_OCTOMAP_HEADER_REPLACEMENTS = (
    (
        b"bool operator == (const ScanNode& other) {",
        b"bool operator == (const ScanNode& other) const {",
    ),
    (
        b"bool operator == (const ScanEdge& other) {",
        b"bool operator == (const ScanEdge& other) const {",
    ),
)

_WINDOWS_AMENT_VENDOR_PACKAGE_RELATIVE_PATH = Path("share") / "ament_cmake_vendor_package"
_WINDOWS_AMENT_VENDOR_VERSION = "2.8.8"
_WINDOWS_AMENT_VENDOR_CMAKE_RELATIVE_PATH = Path("cmake") / "ament_vendor.cmake"
_WINDOWS_AMENT_VENDOR_CMAKE_SHA256 = "1c27fb61d62e5f1f4f4fef3f7bf17199795b0223f148986a4b813859c4958925"
_WINDOWS_AMENT_VENDOR_CMAKE_PATCHED_SHA256 = "7b914dc0dc2e14dd7981ea5974a015a7804f17cbb9350b1ae23b5fce24f7ad68"
_WINDOWS_AMENT_VENDOR_POWERSHELL_TEMPLATE_SHA256 = {
    Path("cmake")
    / "templates"
    / "local_setup.ps1.in": ("8f3d7684e89a8e7ee9ddcd1b8f54a1154afdcc73465ebffd71a67adcb56e9cdd"),
    Path("cmake")
    / "templates"
    / "vendor_package.ps1.in": ("4341d9a1e6bdfdd6da83064290a4a1e29fa1dfcbac34912a090981366db4259b"),
    Path("cmake")
    / "templates"
    / "vendor_package_cmake_prefix.ps1.in": ("6a0b14c3c2d1148427d0bbba25359b48da112c5c6b4082683d48589ee8147875"),
}

_STATE_SCHEMA = 3
_OWNER_MARKER = UNDERLAY_ROOT / ".managed-by-bootstrap_ros"
_OWNER_TEXT = "isaac_sim_ros_workspaces lyrical bootstrap v1\n"
_STATE_FILE = UNDERLAY_ROOT / ".bootstrap-state.json"
_PINNED_REVISION = re.compile(r"[0-9a-fA-F]{40}")
_PACKAGE_NAME = re.compile(r"[a-z][a-z0-9_]*")
_MAKE_JOB_COUNT = re.compile(r"(?:^|\s)(?:-?j\s*([0-9]+)|(?:--)?jobs(?:=|\s+)([0-9]+))(?=\s|$)")
_MAKE_LOAD_LIMIT = re.compile(r"(?:^|\s)(?:-?l\s*[0-9]+|(?:--)?load-average(?:=|\s+)[0-9]+)(?=\s|$)")
_DEFAULT_NATIVE_BUILD_JOBS = 4
_WINDOWS_ENVIRONMENT_MARKER = "__ISAAC_ROS_ENVIRONMENT_BEGIN__"
_WINDOWS_SETUP_PATH = "_ISAAC_ROS_SETUP_PATH"
_WINDOWS_SETUP_STATUS = "_ISAAC_ROS_SETUP_STATUS"
_CUDA_ONLY_PACKAGES = (
    "cuda_buffer",
    "cuda_buffer_backend",
    "cuda_buffer_backend_msgs",
)
_PLAIN_CMAKE_PACKAGE_FILES = {
    "nanoflann": (
        Path("include/nanoflann.hpp"),
        Path("share/cmake/nanoflann/nanoflannConfig.cmake"),
    ),
}


class BootstrapError(RuntimeError):
    """An actionable bootstrap failure."""


def managed_path_redirect_kind(path: Path) -> str | None:
    """Return the redirect type for a symlink or Windows directory junction."""

    if path.is_symlink():
        return "symbolic link"
    if path.is_junction():
        return "junction or directory reparse point"
    return None


def require_unredirected_managed_path(path: Path, description: str) -> None:
    """Reject redirects in a managed path without resolving through them."""

    try:
        relative_path = path.relative_to(WORKSPACE_ROOT)
    except ValueError as exc:
        raise BootstrapError(f"{description} is outside the Lyrical workspace: {path}") from exc

    current_path = WORKSPACE_ROOT
    for component in relative_path.parts:
        current_path /= component
        redirect_kind = managed_path_redirect_kind(current_path)
        if redirect_kind is not None:
            raise BootstrapError(f"refusing redirected {description}: {current_path} is a {redirect_kind}")


def require_workspace_output_roots() -> None:
    """Reject redirects for every root written by the workspace build."""

    for name in ("build", "install", "log"):
        require_unredirected_managed_path(WORKSPACE_ROOT / name, f"workspace {name} path")


def _require_underlay_output_roots() -> None:
    """Reject redirects for every root written by the underlay bootstrap."""

    for path, description in (
        (ROS_ROOT, "ROS state path"),
        (UNDERLAY_ROOT, "underlay path"),
        (UNDERLAY_ROOT / "src", "underlay source path"),
        (UNDERLAY_ROOT / "build", "underlay build path"),
        (INSTALL_ROOT, "underlay install path"),
        (UNDERLAY_ROOT / "log", "underlay log path"),
        (WINDOWS_BASE_ROOT, "Windows base-underlay path"),
    ):
        require_unredirected_managed_path(path, description)


def invalidate_workspace_overlay() -> None:
    """Revoke workspace-overlay readiness before changing its underlay."""

    require_unredirected_managed_path(WORKSPACE_INSTALL_ROOT, "workspace install path")
    WORKSPACE_OVERLAY_READY_FILE.unlink(missing_ok=True)


def require_python_312() -> None:
    if sys.version_info[:2] != (3, 12):
        raise BootstrapError(
            "ROS 2 Lyrical must be bootstrapped with CPython 3.12; "
            f"the active interpreter is {platform.python_implementation()} "
            f"{platform.python_version()} at {sys.executable}"
        )


def prepare_clean_ros_environment() -> None:
    """Remove inherited ROS prefixes before using the managed environment."""

    path_variables = {
        "AMENT_PREFIX_PATH",
        "CMAKE_PREFIX_PATH",
        "COLCON_PREFIX_PATH",
        "GAZEBO_MODEL_PATH",
        "GZ_CONFIG_PATH",
        "LD_LIBRARY_PATH",
        "LD_PRELOAD",
        "PATH",
        "PKG_CONFIG_PATH",
        "PYTHONPATH",
        "ROS_PACKAGE_PATH",
    }
    managed_roots = (
        os.path.normcase(os.path.normpath(str(UNDERLAY_ROOT.resolve()))),
        os.path.normcase(os.path.normpath(str((WORKSPACE_ROOT / "install").resolve()))),
    )
    allowed_ros_roots = (
        *managed_roots,
        os.path.normcase(os.path.normpath(str(Path(sys.prefix).resolve()))),
    )

    def normalized_path(value: str) -> str:
        return os.path.normcase(os.path.normpath(os.path.abspath(os.path.expanduser(value))))

    def is_within(candidate: str, roots: tuple[str, ...]) -> bool:
        for managed_root in roots:
            try:
                if os.path.commonpath((candidate, managed_root)) == managed_root:
                    return True
            except ValueError:
                # Windows paths on different drives have no common path.
                continue
        return False

    detected_ros_roots: set[str] = set()
    for name in ("AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH"):
        for value in os.environ.get(name, "").split(os.pathsep):
            if value:
                detected_ros_roots.add(normalized_path(value))
    for value in os.environ.get("ROS_PACKAGE_PATH", "").split(os.pathsep):
        if not value:
            continue
        package_path = Path(value).expanduser().resolve()
        if package_path.name == "share":
            package_path = package_path.parent
        detected_ros_roots.add(normalized_path(str(package_path)))
    for value in os.environ.get("CMAKE_PREFIX_PATH", "").split(os.pathsep):
        if not value:
            continue
        prefix_path = Path(value).expanduser().resolve()
        if (
            (prefix_path / "share" / "ament_index").is_dir()
            or (prefix_path / ".catkin").exists()
            or (prefix_path / "share" / "catkin" / "cmake").is_dir()
        ):
            detected_ros_roots.add(normalized_path(value))

    foreign_ros_roots = sorted(root for root in detected_ros_roots if not is_within(root, allowed_ros_roots))
    if foreign_ros_roots:
        print(
            "Ignoring inherited ROS prefixes: " + ", ".join(foreign_ros_roots),
            flush=True,
        )

    roots_to_remove = (*managed_roots, *foreign_ros_roots)

    for name in tuple(os.environ):
        if name.upper() not in path_variables:
            continue
        filtered = [
            value
            for value in os.environ[name].split(os.pathsep)
            if not value or not is_within(normalized_path(value), roots_to_remove)
        ]
        if filtered:
            os.environ[name] = os.pathsep.join(filtered)
        else:
            os.environ.pop(name, None)
    # The locked interpreter finds Pixi's site-packages without PYTHONPATH;
    # colcon adds each newly built ROS Python prefix as the build progresses.
    os.environ.pop("PYTHONPATH", None)
    for name in (
        "ROSLISP_PACKAGE_DIRECTORIES",
        "ROS_ETC_DIR",
        "ROS_ROOT",
        "ROS_TEST_RESULTS_DIR",
        "ROS_WORKSPACE",
    ):
        os.environ.pop(name, None)


def python_build_environment(
    environment: dict[str, str] | None = None,
) -> dict[str, str]:
    """Return a Python-pinned environment with bounded native build jobs."""

    result = os.environ.copy() if environment is None else environment.copy()
    result.pop("PYTHONHOME", None)
    result.pop("VIRTUAL_ENV", None)
    result.update(
        {
            "COLCON_DEFAULTS_FILE": os.devnull,
            "COLCON_PYTHON_EXECUTABLE": sys.executable,
            "PYTHONNOUSERSITE": "1",
            "Python3_EXECUTABLE": sys.executable,
            "Python_EXECUTABLE": sys.executable,
            "PYTHON_EXECUTABLE": sys.executable,
        }
    )
    makeflags = result.get("MAKEFLAGS", "")
    make_job_match = _MAKE_JOB_COUNT.search(makeflags)
    make_jobs = next((value for value in make_job_match.groups() if value), None) if make_job_match else None
    parallel_level = result.get("CMAKE_BUILD_PARALLEL_LEVEL", "").strip()
    if not parallel_level:
        parallel_level = make_jobs or str(_DEFAULT_NATIVE_BUILD_JOBS)
    if not parallel_level.isdecimal() or int(parallel_level) < 1:
        raise BootstrapError("CMAKE_BUILD_PARALLEL_LEVEL must be a positive integer, " f"not {parallel_level!r}")
    if make_jobs is not None and (int(make_jobs) < 1 or make_jobs != parallel_level):
        raise BootstrapError("MAKEFLAGS and CMAKE_BUILD_PARALLEL_LEVEL must use the same positive job count")
    result["CMAKE_BUILD_PARALLEL_LEVEL"] = parallel_level
    if make_job_match is None:
        makeflags = " ".join(value for value in (makeflags, f"-j{parallel_level}") if value)
    if not _MAKE_LOAD_LIMIT.search(makeflags):
        makeflags = " ".join(value for value in (makeflags, f"-l{parallel_level}") if value)
    result["MAKEFLAGS"] = makeflags
    return result


def python_cmake_args() -> list[str]:
    """Return consistent CMake Python discovery arguments."""

    python_executable = sys.executable.replace("\\", "/")
    python_prefix = sys.prefix.replace("\\", "/")
    return [
        f"-DPython3_EXECUTABLE={python_executable}",
        f"-DPython_EXECUTABLE={python_executable}",
        f"-DPYTHON_EXECUTABLE={python_executable}",
        f"-DPython3_ROOT_DIR={python_prefix}",
        f"-DPython_ROOT_DIR={python_prefix}",
        "-DPython3_FIND_STRATEGY=LOCATION",
        "-DPython_FIND_STRATEGY=LOCATION",
        "-DPython3_FIND_UNVERSIONED_NAMES=FIRST",
        "-DPython_FIND_UNVERSIONED_NAMES=FIRST",
        "-DPython3_FIND_VIRTUALENV=ONLY",
        "-DPython_FIND_VIRTUALENV=ONLY",
    ]


def _platform_key() -> str:
    machine = platform.machine().lower()
    if os.name == "nt":
        if machine not in {"amd64", "x86_64"}:
            raise BootstrapError(f"the official Lyrical Windows archive only supports AMD64, not {machine}")
        return "windows-amd64"
    if sys.platform == "linux":
        aliases = {
            "amd64": "x86_64",
            "x86_64": "x86_64",
            "aarch64": "aarch64",
            "arm64": "aarch64",
        }
        if machine not in aliases:
            raise BootstrapError(
                "the Lyrical source underlay supports Linux x86_64 and aarch64; " f"detected {machine}"
            )
        return f"linux-{aliases[machine]}"
    raise BootstrapError(f"unsupported host platform: {sys.platform} ({machine})")


def _find_cuda_compiler() -> str | None:
    cuda_compiler = shutil.which("nvcc")
    configured_cuda_compiler = os.environ.get("CUDACXX")
    if cuda_compiler is None and configured_cuda_compiler:
        cuda_compiler = shutil.which(configured_cuda_compiler)
        if cuda_compiler is None and Path(configured_cuda_compiler).is_file():
            cuda_compiler = configured_cuda_compiler
    return cuda_compiler


def _cuda_packages_to_skip(platform_key: str) -> tuple[str, ...]:
    if platform_key.startswith("linux-") and _find_cuda_compiler() is None:
        return _CUDA_ONLY_PACKAGES
    return ()


def require_active_pixi_environment() -> str:
    conda_prefix = os.environ.get("CONDA_PREFIX")
    if not conda_prefix:
        raise BootstrapError("CONDA_PREFIX is required; run the Lyrical bootstrap through Pixi")
    conda_root = Path(conda_prefix).resolve()
    prefix_root = Path(sys.prefix).resolve()
    if os.path.normcase(str(prefix_root)) != os.path.normcase(str(conda_root)):
        raise BootstrapError(
            "the active Python prefix does not match CONDA_PREFIX: "
            f"sys.prefix={prefix_root}, CONDA_PREFIX={conda_root}"
        )
    executable_root = Path(sys.executable).resolve()
    try:
        executable_root.relative_to(conda_root)
    except ValueError as exc:
        raise BootstrapError(f"the active Python executable is outside CONDA_PREFIX: {executable_root}") from exc
    return conda_prefix


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _normalized_lf_sha256(path: Path) -> str:
    """Hash a text file while tolerating only the platform line-ending form."""

    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()


def _inspect_windows_octomap_header() -> tuple[Path, bool]:
    """Return the locked OctoMap header and whether PR #398 is applied."""

    conda_root = Path(require_active_pixi_environment()).resolve()
    metadata_path = conda_root / _WINDOWS_OCTOMAP_METADATA_RELATIVE_PATH
    if not metadata_path.is_file():
        raise BootstrapError(f"locked Windows OctoMap metadata is missing: {metadata_path}")
    try:
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise BootstrapError(f"cannot read locked Windows OctoMap metadata: {metadata_path}") from exc
    if not isinstance(metadata, dict):
        raise BootstrapError(f"locked Windows OctoMap metadata is not an object: {metadata_path}")
    mismatches = [
        f"{name}={metadata.get(name)!r} (expected {expected!r})"
        for name, expected in _WINDOWS_OCTOMAP_PACKAGE_IDENTITY.items()
        if metadata.get(name) != expected
    ]
    if mismatches:
        raise BootstrapError("unexpected Windows OctoMap package identity: " + ", ".join(mismatches))

    header_path = conda_root / _WINDOWS_OCTOMAP_HEADER_RELATIVE_PATH
    if not header_path.is_file():
        raise BootstrapError(f"locked Windows OctoMap header is missing: {header_path}")
    try:
        header_path.resolve().relative_to(conda_root)
    except ValueError as exc:
        raise BootstrapError(f"locked Windows OctoMap header resolves outside CONDA_PREFIX: {header_path}") from exc

    digest = _sha256(header_path)
    if digest == _WINDOWS_OCTOMAP_HEADER_SHA256:
        return header_path, False
    if digest == _WINDOWS_OCTOMAP_PATCHED_HEADER_SHA256:
        return header_path, True
    raise BootstrapError(
        f"locked Windows OctoMap header has unexpected SHA-256 at {header_path}: "
        f"expected {_WINDOWS_OCTOMAP_HEADER_SHA256} before the PR #398 backport or "
        f"{_WINDOWS_OCTOMAP_PATCHED_HEADER_SHA256} after it, got {digest}"
    )


def _validate_windows_octomap_header_compatibility() -> None:
    """Require the exact OctoMap PR #398 backport in the active Pixi prefix."""

    header_path, patched = _inspect_windows_octomap_header()
    if not patched:
        raise BootstrapError(f"Windows OctoMap C++20 compatibility patch is not applied: {header_path}")


def _ensure_windows_octomap_header_compatibility() -> None:
    """Apply the exact OctoMap PR #398 backport to locked Windows 1.9.8."""

    header_path, patched = _inspect_windows_octomap_header()
    if patched:
        return

    original = header_path.read_bytes()
    updated = original
    for before, after in _WINDOWS_OCTOMAP_HEADER_REPLACEMENTS:
        if updated.count(before) != 1 or updated.count(after) != 0:
            raise BootstrapError(
                f"locked Windows OctoMap header does not contain the expected PR #398 hunk: {header_path}"
            )
        updated = updated.replace(before, after, 1)
    updated_digest = hashlib.sha256(updated).hexdigest()
    if updated_digest != _WINDOWS_OCTOMAP_PATCHED_HEADER_SHA256:
        raise BootstrapError(
            "Windows OctoMap PR #398 backport produced an unexpected SHA-256: "
            f"expected {_WINDOWS_OCTOMAP_PATCHED_HEADER_SHA256}, got {updated_digest}"
        )

    temporary_path = header_path.with_name(f".{header_path.name}.isaac-ros-{os.getpid()}.tmp")
    try:
        with temporary_path.open("xb") as stream:
            stream.write(updated)
        os.chmod(temporary_path, stat.S_IMODE(header_path.stat().st_mode))
        os.replace(temporary_path, header_path)
    finally:
        temporary_path.unlink(missing_ok=True)
    _validate_windows_octomap_header_compatibility()
    print(f"Applied OctoMap PR #398 C++20 compatibility patch: {header_path}", flush=True)


def _windows_ament_vendor_patch_state(base_root: Path) -> bool:
    """Return whether the exact upstream PowerShell vendor-hook patch is applied."""

    package_root = base_root / _WINDOWS_AMENT_VENDOR_PACKAGE_RELATIVE_PATH
    package_xml = package_root / "package.xml"
    if not package_xml.is_file():
        raise BootstrapError(f"Windows base is missing ament_cmake_vendor_package metadata: {package_xml}")
    try:
        versions = re.findall(r"<version>([^<]+)</version>", package_xml.read_text(encoding="utf-8"))
    except (OSError, UnicodeError) as exc:
        raise BootstrapError(f"cannot read Windows ament_cmake_vendor_package metadata: {package_xml}") from exc
    if versions != [_WINDOWS_AMENT_VENDOR_VERSION]:
        raise BootstrapError(
            "unexpected Windows ament_cmake_vendor_package version: "
            f"expected {_WINDOWS_AMENT_VENDOR_VERSION!r}, got {versions!r}"
        )
    if not WINDOWS_AMENT_VENDOR_POWERSHELL_PATCH_FILE.is_file():
        raise BootstrapError(
            f"required ament_cmake_vendor PowerShell patch is missing: {WINDOWS_AMENT_VENDOR_POWERSHELL_PATCH_FILE}"
        )

    cmake_path = package_root / _WINDOWS_AMENT_VENDOR_CMAKE_RELATIVE_PATH
    if not cmake_path.is_file():
        raise BootstrapError(f"Windows base is missing ament_vendor.cmake: {cmake_path}")
    cmake_digest = _normalized_lf_sha256(cmake_path)
    if cmake_digest == _WINDOWS_AMENT_VENDOR_CMAKE_SHA256:
        expected_patched = False
        unexpected_templates = [
            package_root / relative_path
            for relative_path in _WINDOWS_AMENT_VENDOR_POWERSHELL_TEMPLATE_SHA256
            if (package_root / relative_path).exists()
        ]
        if unexpected_templates:
            raise BootstrapError(
                "unpatched Windows ament_cmake_vendor_package has unexpected PowerShell templates: "
                + ", ".join(str(path) for path in unexpected_templates)
            )
    elif cmake_digest == _WINDOWS_AMENT_VENDOR_CMAKE_PATCHED_SHA256:
        expected_patched = True
        for relative_path, expected_digest in _WINDOWS_AMENT_VENDOR_POWERSHELL_TEMPLATE_SHA256.items():
            template_path = package_root / relative_path
            if not template_path.is_file():
                raise BootstrapError(f"patched Windows ament_cmake_vendor_package is missing {template_path}")
            actual_digest = _normalized_lf_sha256(template_path)
            if actual_digest != expected_digest:
                raise BootstrapError(
                    f"patched Windows ament_cmake_vendor_package template has unexpected SHA-256 at {template_path}: "
                    f"expected {expected_digest}, got {actual_digest}"
                )
    else:
        raise BootstrapError(
            f"Windows ament_vendor.cmake has unexpected normalized SHA-256 at {cmake_path}: "
            f"expected {_WINDOWS_AMENT_VENDOR_CMAKE_SHA256} before upstream commit 233911d or "
            f"{_WINDOWS_AMENT_VENDOR_CMAKE_PATCHED_SHA256} after it, got {cmake_digest}"
        )

    patch_root = next(
        (candidate for candidate in (WORKSPACE_ROOT, *WORKSPACE_ROOT.parents) if (candidate / ".git").exists()),
        WORKSPACE_ROOT,
    )
    try:
        share_directory = (base_root / "share").resolve().relative_to(patch_root.resolve()).as_posix()
    except ValueError as exc:
        raise BootstrapError(f"Windows base is outside the workspace: {base_root}") from exc

    git = _require_tool("git")

    def patch_applies(*, reverse: bool) -> tuple[bool, str]:
        command = [git, "apply", "--check", f"--directory={share_directory}"]
        if reverse:
            command.append("--reverse")
        command.append(str(WINDOWS_AMENT_VENDOR_POWERSHELL_PATCH_FILE))
        result = subprocess.run(
            command,
            check=False,
            capture_output=True,
            cwd=patch_root,
            text=True,
        )
        diagnostics = (result.stderr or result.stdout).strip()
        return result.returncode == 0, diagnostics

    applies_forward, forward_diagnostics = patch_applies(reverse=False)
    applies_reverse, reverse_diagnostics = patch_applies(reverse=True)
    if expected_patched and applies_reverse and not applies_forward:
        return True
    if not expected_patched and applies_forward and not applies_reverse:
        return False
    raise BootstrapError(
        "Windows ament_cmake_vendor_package does not have an unambiguous upstream 233911d patch state; "
        f"forward check: {forward_diagnostics or 'succeeded'}; "
        f"reverse check: {reverse_diagnostics or 'succeeded'}"
    )


def _validate_windows_ament_vendor_powershell_backport(base_root: Path) -> None:
    """Require upstream ament_cmake commit 233911d in the Windows base."""

    try:
        patched = _windows_ament_vendor_patch_state(base_root)
    except BootstrapError as exc:
        raise BootstrapError(
            f"{exc}; rerun the frozen Lyrical bootstrap with --force to recreate the managed underlay"
        ) from exc
    if not patched:
        raise BootstrapError(
            "Windows ament_cmake_vendor_package is missing upstream PowerShell hook commit "
            "233911da1dddb474c3b63be81fdfc0d6c983dbce; rerun the frozen Lyrical bootstrap "
            "with --force to recreate the managed underlay"
        )


def _ensure_windows_ament_vendor_powershell_backport(base_root: Path) -> None:
    """Apply upstream ament_cmake commit 233911d to the locked Windows base."""

    if _windows_ament_vendor_patch_state(base_root):
        return
    patch_root = next(
        (candidate for candidate in (WORKSPACE_ROOT, *WORKSPACE_ROOT.parents) if (candidate / ".git").exists()),
        WORKSPACE_ROOT,
    )
    share_directory = (base_root / "share").resolve().relative_to(patch_root.resolve()).as_posix()
    git = _require_tool("git")
    _run(
        [
            git,
            "apply",
            "--verbose",
            f"--directory={share_directory}",
            str(WINDOWS_AMENT_VENDOR_POWERSHELL_PATCH_FILE),
        ],
        cwd=patch_root,
    )
    _validate_windows_ament_vendor_powershell_backport(base_root)
    print(
        "Applied ament_cmake vendor PowerShell hook backport " "233911da1dddb474c3b63be81fdfc0d6c983dbce",
        flush=True,
    )


def _command_text(command: list[str]) -> str:
    if os.name == "nt":
        return subprocess.list2cmdline(command)
    import shlex

    return shlex.join(command)


def _run(
    command: list[str],
    *,
    env: dict[str, str] | None = None,
    cwd: Path | None = None,
) -> None:
    print(f"+ {_command_text(command)}", flush=True)
    subprocess.run(command, check=True, env=env, cwd=cwd)


def _require_tool(name: str) -> str:
    executable = shutil.which(name)
    if executable is None:
        raise BootstrapError(
            f"required executable '{name}' is unavailable; run this through the " "Lyrical Pixi environment"
        )
    return executable


def _ensure_owned_root() -> None:
    require_unredirected_managed_path(UNDERLAY_ROOT, "underlay path")
    if UNDERLAY_ROOT.exists() and not UNDERLAY_ROOT.is_dir():
        raise BootstrapError(f"underlay path is not a directory: {UNDERLAY_ROOT}")

    UNDERLAY_ROOT.mkdir(parents=True, exist_ok=True)
    require_unredirected_managed_path(UNDERLAY_ROOT, "underlay path")
    if _OWNER_MARKER.is_symlink():
        raise BootstrapError(f"refusing to use symlinked ownership marker {_OWNER_MARKER}")
    if _OWNER_MARKER.exists():
        if _OWNER_MARKER.read_text(encoding="utf-8") != _OWNER_TEXT:
            raise BootstrapError(f"unrecognized ownership marker at {_OWNER_MARKER}")
        return

    unmanaged_entries = list(UNDERLAY_ROOT.iterdir())
    if unmanaged_entries:
        raise BootstrapError(
            f"refusing to modify non-empty unmanaged directory {UNDERLAY_ROOT}; "
            "move it aside or remove it explicitly"
        )
    _OWNER_MARKER.write_text(_OWNER_TEXT, encoding="utf-8")


def _remove_generated_underlay() -> None:
    """Remove only paths created by this script, after ownership was verified."""

    _require_underlay_output_roots()
    if _OWNER_MARKER.is_symlink():
        raise BootstrapError(f"refusing to use symlinked ownership marker {_OWNER_MARKER}")
    if _OWNER_MARKER.read_text(encoding="utf-8") != _OWNER_TEXT:
        raise BootstrapError(f"refusing to clean unmanaged directory {UNDERLAY_ROOT}")
    # Revoke both dependent prefixes before deleting anything so interrupted
    # cleanup cannot leave a readiness marker beside incompatible contents.
    invalidate_workspace_overlay()
    _STATE_FILE.unlink(missing_ok=True)
    for name in ("src", "build", "install", "log", "base"):
        path = UNDERLAY_ROOT / name
        if path.is_symlink() or path.is_file():
            path.unlink()
        elif path.is_dir():
            shutil.rmtree(path)
    for path in UNDERLAY_ROOT.glob(".extracting-*"):
        redirect_kind = managed_path_redirect_kind(path)
        if redirect_kind is not None:
            if path.is_symlink():
                path.unlink()
            else:
                path.rmdir()
        elif path.is_file():
            path.unlink()
        elif path.is_dir():
            shutil.rmtree(path)


def _read_state() -> dict[str, object] | None:
    require_unredirected_managed_path(_STATE_FILE, "bootstrap state file")
    if not _STATE_FILE.is_file():
        return None
    try:
        data = json.loads(_STATE_FILE.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise BootstrapError(f"invalid bootstrap state {_STATE_FILE}: {exc}") from exc
    if not isinstance(data, dict):
        raise BootstrapError(f"invalid bootstrap state {_STATE_FILE}: expected an object")
    return data


def _write_state(state_data: dict[str, object]) -> None:
    require_unredirected_managed_path(_STATE_FILE, "bootstrap state file")
    with tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        dir=UNDERLAY_ROOT,
        prefix=".bootstrap-state-",
        suffix=".tmp",
        delete=False,
    ) as stream:
        json.dump(state_data, stream, indent=2, sort_keys=True)
        stream.write("\n")
        temporary = Path(stream.name)
    require_unredirected_managed_path(_STATE_FILE, "bootstrap state file")
    temporary.replace(_STATE_FILE)


def _setup_path(platform_key: str, install_root: Path = INSTALL_ROOT) -> Path:
    if platform_key.startswith("windows-"):
        return install_root / "setup.bat"
    return install_root / "setup.bash"


def _validate_completed_underlay(install_root: Path, platform_key: str) -> Path:
    """Return the CPython 3.12 rclpy extension in a complete underlay."""

    require_unredirected_managed_path(install_root, "underlay install path")
    setup_path = _setup_path(platform_key, install_root)
    require_unredirected_managed_path(setup_path, "underlay setup script")
    if not setup_path.is_file():
        raise BootstrapError(f"underlay is missing its setup script: {setup_path}")

    if platform_key.startswith("windows-"):
        rclpy_root = install_root / "Lib" / "site-packages" / "rclpy"
        pattern = "_rclpy_pybind11.cp312-*.pyd"
    else:
        rclpy_root = install_root / "lib" / "python3.12" / "site-packages" / "rclpy"
        pattern = "_rclpy_pybind11.cpython-312-*.so"

    extensions = sorted(path for path in rclpy_root.glob(pattern) if path.is_file())
    if not extensions:
        candidates = sorted(path.name for path in rclpy_root.glob("_rclpy_pybind11*"))
        found = f"; found {', '.join(candidates)}" if candidates else ""
        raise BootstrapError(
            f"underlay does not contain a CPython 3.12 rclpy extension matching " f"{rclpy_root / pattern}{found}"
        )
    _validate_no_cp314_artifacts(install_root)
    return extensions[0]


def _validate_no_cp314_artifacts(install_root: Path) -> None:
    for path in install_root.rglob("*"):
        relative_name = str(path.relative_to(install_root)).casefold()
        if "cp314" not in relative_name and "cpython-314" not in relative_name:
            continue
        raise BootstrapError(f"underlay contains a CPython 3.14 artifact: {path}")


def _validate_windows_relocation(install_root: Path) -> None:
    local_setup = install_root / "local_setup.bat"
    require_unredirected_managed_path(local_setup, "Windows underlay setup script")
    if not local_setup.is_file():
        raise BootstrapError(f"Windows underlay is missing {local_setup}")
    text = local_setup.read_text(encoding="utf-8")
    expected_assignment = f'set "_colcon_python_executable={sys.executable}"'
    assignments = [
        line.strip().casefold()
        for line in text.splitlines()
        if line.strip().casefold().startswith('set "_colcon_python_executable=')
    ]
    if expected_assignment.casefold() not in assignments:
        raise BootstrapError(
            "Windows local_setup.bat was not relocated to the active Python: " f"expected {expected_assignment!r}"
        )


def _file_identity(path: Path) -> dict[str, str]:
    if not path.is_file():
        raise BootstrapError(f"required bootstrap identity input is missing: {path}")
    return {
        "path": str(path.relative_to(WORKSPACE_ROOT)),
        "sha256": _sha256(path),
    }


def read_package_names(path: Path) -> tuple[str, ...]:
    if not path.is_file():
        raise BootstrapError(f"required package selection file is missing: {path}")
    names: list[str] = []
    seen: set[str] = set()
    for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        name = line.split("#", 1)[0].strip()
        if not name:
            continue
        if not _PACKAGE_NAME.fullmatch(name):
            raise BootstrapError(f"invalid ROS package name in {path}:{line_number}: {name!r}")
        if name in seen:
            raise BootstrapError(f"duplicate ROS package name in {path}: {name}")
        seen.add(name)
        names.append(name)
    if not names:
        raise BootstrapError(f"package selection file is empty: {path}")
    return tuple(names)


def _expected_state(platform_key: str) -> dict[str, object]:
    packages_file = WINDOWS_PACKAGES_FILE if platform_key.startswith("windows-") else LINUX_PACKAGES_FILE
    packages_up_to = read_package_names(packages_file)
    packages_skip = read_package_names(UNDERLAY_SKIP_PACKAGES_FILE)
    source_patches = [
        OGRE_PIN_PATCH_FILE,
        RVIZ_VISUAL_TOOLS_QT5_PATCH_FILE,
        MOVEIT_BENCHMARKS_REGEX_PATCH_FILE,
    ]
    if platform_key.startswith("windows-"):
        source_patches.append(WINDOWS_PATCH_FILE)
    cmake_compatibility = [AMENT_TARGET_DEPENDENCIES_COMPAT_FILE]
    if platform_key.startswith("windows-"):
        cmake_compatibility.append(WINDOWS_AMENT_VENDOR_POWERSHELL_PATCH_FILE)
        cmake_compatibility.append(WINDOWS_PYTHON_SYNC_COMPAT_FILE)

    common: dict[str, object] = {
        "schema": _STATE_SCHEMA,
        "platform": platform_key,
        "python_abi": "cp312",
        "install": str(INSTALL_ROOT.relative_to(WORKSPACE_ROOT)),
        "python": {
            "executable": sys.executable,
            "prefix": sys.prefix,
            "conda_prefix": require_active_pixi_environment(),
        },
        "workspace_inputs": {
            "pixi_lock": _file_identity(PIXI_LOCK_FILE),
            "package_selection": {
                "packages_up_to": list(packages_up_to),
                "packages_up_to_file": _file_identity(packages_file),
                "packages_skip": list(packages_skip),
                "packages_skip_file": _file_identity(UNDERLAY_SKIP_PACKAGES_FILE),
            },
            "source_patches": [_file_identity(path) for path in source_patches],
            "cmake_compatibility": [_file_identity(path) for path in cmake_compatibility],
            "scripts": [
                _file_identity(BOOTSTRAP_SCRIPT_FILE),
                _file_identity(BUILD_SCRIPT_FILE),
            ],
        },
        "cuda_policy": {
            "optional_packages": list(_CUDA_ONLY_PACKAGES),
            "skipped_packages": list(_cuda_packages_to_skip(platform_key)),
        },
    }
    if platform_key.startswith("windows-"):
        common["input"] = {
            "kind": "official-release-archive-with-source-overlay",
            "archive": {
                "url": WINDOWS_ARCHIVE_URL,
                "sha256": WINDOWS_ARCHIVE_SHA256,
            },
            "overlay": _file_identity(WINDOWS_REPOSITORIES_FILE),
        }
        common["base"] = str(WINDOWS_BASE_ROOT.relative_to(WORKSPACE_ROOT))
        common["cmake_standards"] = {"c": 17, "cxx": 20, "qt": 5}
    else:
        if not REPOSITORIES_FILE.is_file():
            raise BootstrapError(
                f"missing pinned underlay manifest {REPOSITORIES_FILE}; " "it must be committed with the workspace"
            )
        common["input"] = {
            "kind": "vcstool-repositories",
            "path": str(REPOSITORIES_FILE.relative_to(WORKSPACE_ROOT)),
            "sha256": _sha256(REPOSITORIES_FILE),
        }
        common["cmake_standards"] = {"c": 17, "cxx": 20}
    return common


def _validate_pinned_repositories(
    repositories_file: Path = REPOSITORIES_FILE,
) -> None:
    if not repositories_file.is_file():
        raise BootstrapError(
            f"missing pinned underlay manifest {repositories_file}; " "it must be committed with the workspace"
        )
    text = repositories_file.read_text(encoding="utf-8")
    if not re.search(r"^repositories\s*:\s*$", text, flags=re.MULTILINE):
        raise BootstrapError(f"{repositories_file} is not a vcstool repositories file")

    revisions: list[str] = []
    for line in text.splitlines():
        content = line.split("#", 1)[0].strip()
        if not content.startswith("version:"):
            continue
        value = content.partition(":")[2].strip().strip("'\"")
        revisions.append(value)
    if not revisions:
        raise BootstrapError(f"{repositories_file} does not contain any pinned revisions")
    unpinned = [revision for revision in revisions if not _PINNED_REVISION.fullmatch(revision)]
    if unpinned:
        examples = ", ".join(repr(value) for value in unpinned[:3])
        raise BootstrapError(f"{repositories_file} must use full 40-character commit SHAs; " f"found {examples}")


def _validate_windows_archive_constants() -> None:
    if not WINDOWS_ARCHIVE_URL.startswith("https://"):
        raise BootstrapError("the official Lyrical archive URL must use HTTPS")
    if WINDOWS_ARCHIVE_URL.rsplit("/", 1)[-1] != WINDOWS_ARCHIVE_NAME:
        raise BootstrapError("the official Lyrical archive URL does not match WINDOWS_ARCHIVE_NAME")
    if not re.fullmatch(r"[0-9a-f]{64}", WINDOWS_ARCHIVE_SHA256):
        raise BootstrapError("the official Lyrical archive SHA-256 must be 64 lowercase hexadecimal characters")


def _inspect_windows_archive_cache() -> tuple[Path, bool]:
    """Validate the downloads path and a cached archive without changing either."""

    downloads_root = ROS_ROOT / "downloads"
    require_unredirected_managed_path(downloads_root, "archive downloads path")
    if downloads_root.exists() and not downloads_root.is_dir():
        raise BootstrapError(f"downloads path is not a directory: {downloads_root}")

    archive_path = downloads_root / WINDOWS_ARCHIVE_NAME
    require_unredirected_managed_path(archive_path, "cached Windows archive")
    if not archive_path.exists():
        return archive_path, False
    if not archive_path.is_file():
        raise BootstrapError(f"archive cache path is not a file: {archive_path}")

    actual_digest = _sha256(archive_path)
    if actual_digest != WINDOWS_ARCHIVE_SHA256:
        raise BootstrapError(
            f"cached official Lyrical archive has unexpected SHA-256 at {archive_path}: "
            f"expected {WINDOWS_ARCHIVE_SHA256}, got {actual_digest}; move or remove "
            "the cached file explicitly before retrying"
        )
    return archive_path, True


def _apply_source_patches(source_root: Path, patches: tuple[Path, ...]) -> None:
    git = _require_tool("git")
    patch_root = next(
        (candidate for candidate in (WORKSPACE_ROOT, *WORKSPACE_ROOT.parents) if (candidate / ".git").exists()),
        WORKSPACE_ROOT,
    )
    try:
        source_directory = source_root.resolve().relative_to(patch_root.resolve()).as_posix()
    except ValueError as exc:
        raise BootstrapError(f"source patch root is outside the workspace: {source_root}") from exc

    for patch in patches:
        if not patch.is_file():
            raise BootstrapError(f"required source patch is missing: {patch}")
        apply_args = ["apply", "--verbose", f"--directory={source_directory}"]
        _run([git, *apply_args, "--check", str(patch)], cwd=patch_root)
        _run([git, *apply_args, str(patch)], cwd=patch_root)


def _import_pinned_sources(
    repositories_file: Path,
    source_root: Path,
    patches: tuple[Path, ...],
) -> None:
    _validate_pinned_repositories(repositories_file)
    vcs = _require_tool("vcs")
    require_unredirected_managed_path(source_root, "underlay source path")
    source_root.mkdir(parents=True, exist_ok=True)
    require_unredirected_managed_path(source_root, "underlay source path")
    _run(
        [
            vcs,
            "import",
            "--input",
            str(repositories_file),
            "--recursive",
            "--retry",
            "3",
            str(source_root),
        ]
    )
    _apply_source_patches(source_root, patches)


def _source_overrides(
    colcon: str,
    source_root: Path,
    base_root: Path | None,
    environment: dict[str, str],
) -> tuple[str, ...]:
    if base_root is None:
        return ()
    package_index = base_root / "share" / "ament_index" / "resource_index" / "packages"
    if not package_index.is_dir():
        raise BootstrapError(f"base underlay package index is missing: {package_index}")
    installed = {path.name for path in package_index.iterdir() if path.is_file()}
    result = subprocess.run(
        [
            colcon,
            "list",
            "--ignore-user-meta",
            "--base-paths",
            str(source_root),
            "--names-only",
        ],
        check=True,
        capture_output=True,
        text=True,
        env=environment,
    )
    source_packages = {line.strip() for line in result.stdout.splitlines() if line.strip()}
    return tuple(sorted(source_packages & installed))


def _windows_environment_value(environment: dict[str, str], name: str) -> str:
    for current_name, value in environment.items():
        if current_name.casefold() == name.casefold():
            return value
    return ""


def _normalized_windows_path(path: str | Path) -> str:
    return os.path.normcase(os.path.normpath(str(path)))


def _windows_environment_paths(environment: dict[str, str], name: str) -> set[str]:
    return {
        _normalized_windows_path(value.strip().strip('"'))
        for value in _windows_environment_value(environment, name).split(";")
        if value.strip().strip('"')
    }


def _validate_windows_vendor_powershell_setup(install_root: Path, package_name: str) -> None:
    """Exercise the upstream 27d9782 PowerShell test logic for one vendor."""

    if not _PACKAGE_NAME.fullmatch(package_name):
        raise BootstrapError(f"invalid vendor package name for PowerShell validation: {package_name!r}")
    setup_path = install_root / "share" / package_name / "local_setup.ps1"
    if not setup_path.is_file():
        raise BootstrapError(f"Windows vendor package is missing PowerShell setup: {setup_path}")

    marker_path = "__AMENT_VENDOR_PATH__="
    marker_cmake = "__AMENT_VENDOR_CMAKE_PREFIX_PATH__="
    script = "\n".join(
        (
            "param([string]$SetupFile)",
            '$ErrorActionPreference = "Stop"',
            '$env:PATH = ""',
            '$env:CMAKE_PREFIX_PATH = ""',
            ". $SetupFile",
            f'Write-Output "{marker_path}$env:PATH"',
            f'Write-Output "{marker_cmake}$env:CMAKE_PREFIX_PATH"',
            "",
        )
    )
    with tempfile.TemporaryDirectory(prefix="isaac-ros-vendor-hook-") as temporary_directory:
        script_path = Path(temporary_directory) / "test_powershell_setup.ps1"
        script_path.write_text(script, encoding="utf-8")
        result = subprocess.run(
            [
                _require_tool("powershell.exe"),
                "-NoLogo",
                "-NoProfile",
                "-NonInteractive",
                "-ExecutionPolicy",
                "Bypass",
                "-File",
                str(script_path),
                str(setup_path),
            ],
            check=False,
            capture_output=True,
            text=True,
            env=python_build_environment(),
        )
    if result.returncode != 0:
        diagnostics = (result.stderr or result.stdout).strip()
        raise BootstrapError(
            f"Windows vendor PowerShell setup failed for {package_name} with exit code {result.returncode}: "
            f"{diagnostics}"
        )

    values: dict[str, str] = {}
    for line in result.stdout.splitlines():
        if line.startswith(marker_path):
            values["PATH"] = line.removeprefix(marker_path)
        elif line.startswith(marker_cmake):
            values["CMAKE_PREFIX_PATH"] = line.removeprefix(marker_cmake)
    expected_paths = {
        "PATH": install_root / "opt" / package_name / "bin",
        "CMAKE_PREFIX_PATH": install_root / "opt" / package_name,
    }
    missing = [
        f"{name}={expected}"
        for name, expected in expected_paths.items()
        if _normalized_windows_path(expected)
        not in {_normalized_windows_path(value) for value in values.get(name, "").split(";") if value}
    ]
    if missing:
        raise BootstrapError(
            f"Windows vendor PowerShell setup for {package_name} did not prepend " + ", ".join(missing)
        )


def _windows_setup_diagnostics(output: str) -> str:
    diagnostics = output.strip()
    limit = 4000
    if len(diagnostics) > limit:
        return f"... setup output truncated ...\n{diagnostics[-limit:]}"
    return diagnostics


def windows_environment_from_setup(setup_path: Path) -> dict[str, str]:
    """Activate a Windows ROS prefix and validate the resulting environment."""

    require_unredirected_managed_path(setup_path, "Windows ROS setup script")
    if not setup_path.is_file():
        raise BootstrapError(f"Windows ROS setup script is missing: {setup_path}")

    base_environment = python_build_environment()
    base_environment[_WINDOWS_SETUP_PATH] = str(setup_path)
    # Generated ROS batch hooks can leave a stale nonzero ERRORLEVEL after
    # successfully configuring the environment. A multi-line wrapper captures
    # that status without delayed expansion, then always emits the environment.
    with tempfile.TemporaryDirectory(prefix="isaac-ros-setup-") as temporary_directory:
        wrapper_path = Path(temporary_directory) / "capture_environment.cmd"
        wrapper_path.write_text(
            "\r\n".join(
                (
                    "@echo off",
                    f'@call "%{_WINDOWS_SETUP_PATH}%"',
                    f'@set "{_WINDOWS_SETUP_STATUS}=%ERRORLEVEL%"',
                    f"@echo {_WINDOWS_ENVIRONMENT_MARKER}",
                    "@set",
                    "@exit /b 0",
                    "",
                )
            ),
            encoding="utf-8",
            newline="",
        )
        # Keep quote-requiring paths out of cmd.exe's /c argument. Python can
        # safely serialize this simple command line, while the wrapper reads
        # the setup path from the environment and quotes it for CALL.
        result = subprocess.run(
            ["cmd.exe", "/d", "/q", "/v:off", "/c", f".\\{wrapper_path.name}"],
            check=False,
            capture_output=True,
            cwd=temporary_directory,
            text=True,
            env=base_environment,
        )

    output_lines = result.stdout.splitlines()
    try:
        marker_index = next(
            index for index, line in enumerate(output_lines) if line.strip() == _WINDOWS_ENVIRONMENT_MARKER
        )
    except StopIteration as exc:
        diagnostics = _windows_setup_diagnostics(result.stderr)
        detail = f"; cmd.exe exit code {result.returncode}"
        if diagnostics:
            detail += f"; output: {diagnostics}"
        raise BootstrapError(f"Windows ROS setup did not emit its environment{detail}") from exc

    environment: dict[str, str] = {}
    for line in output_lines[marker_index + 1 :]:
        name, separator, value = line.partition("=")
        if separator and name:
            # Environment names are case-insensitive on Windows. Canonicalize
            # them because the captured mapping is a regular Python dict.
            environment[name.upper()] = value

    setup_status = _windows_environment_value(environment, _WINDOWS_SETUP_STATUS)
    internal_names = {_WINDOWS_SETUP_PATH.casefold(), _WINDOWS_SETUP_STATUS.casefold()}
    for name in tuple(environment):
        if name.casefold() in internal_names:
            environment.pop(name)

    prefix = setup_path.parent
    required_paths = {
        "COLCON_PREFIX_PATH": prefix,
        "AMENT_PREFIX_PATH": prefix,
        "CMAKE_PREFIX_PATH": prefix,
        "PATH": prefix / "bin",
        "PYTHONPATH": prefix / "Lib" / "site-packages",
    }
    missing = [
        f"{name}={expected}"
        for name, expected in required_paths.items()
        if _normalized_windows_path(expected) not in _windows_environment_paths(environment, name)
    ]
    invalid_status = setup_status not in {"0", "1"}
    if result.returncode != 0 or invalid_status or missing:
        details = []
        if result.returncode != 0:
            details.append(f"cmd.exe returned {result.returncode}")
        if not setup_status:
            details.append("setup status was not captured")
        elif invalid_status:
            details.append(f"unexpected setup status {setup_status}")
        if missing:
            details.append("missing " + ", ".join(missing))
        diagnostics = _windows_setup_diagnostics(result.stderr)
        if diagnostics:
            details.append(f"output: {diagnostics}")
        raise BootstrapError(f"Windows ROS setup validation failed: {'; '.join(details)}")

    if setup_status != "0":
        print(
            f"warning: {setup_path} returned {setup_status} after configuring "
            "the expected ROS environment; continuing",
            file=sys.stderr,
            flush=True,
        )
        diagnostics = _windows_setup_diagnostics(result.stderr)
        if diagnostics:
            print(diagnostics, file=sys.stderr, flush=True)

    return python_build_environment(environment)


def _build_source_underlay(
    platform_key: str,
    source_root: Path,
    packages_file: Path,
    environment: dict[str, str],
    *,
    base_root: Path | None = None,
) -> None:
    colcon = _require_tool("colcon")
    build_root = UNDERLAY_ROOT / "build"
    log_root = UNDERLAY_ROOT / "log"
    _require_underlay_output_roots()
    if platform_key.startswith("windows-"):
        if base_root is None:
            raise BootstrapError("Windows source-underlay builds require the official base underlay")
        _ensure_windows_ament_vendor_powershell_backport(base_root)
        _ensure_windows_octomap_header_compatibility()
    packages_up_to = read_package_names(packages_file)
    packages_skip = list(read_package_names(UNDERLAY_SKIP_PACKAGES_FILE))
    packages_skip.extend(_cuda_packages_to_skip(platform_key))
    packages_skip = list(dict.fromkeys(packages_skip))

    cmake_includes = [AMENT_TARGET_DEPENDENCIES_COMPAT_FILE.resolve().as_posix()]
    if platform_key.startswith("windows-"):
        cmake_includes.append(WINDOWS_PYTHON_SYNC_COMPAT_FILE.resolve().as_posix())
    cmake_args = [
        "-DBUILD_TESTING=OFF",
        "-DOMPL_BUILD_DEMOS=OFF",
        "-DOMPL_BUILD_TESTS=OFF",
        "-DCMAKE_C_STANDARD=17",
        "-DCMAKE_C_STANDARD_REQUIRED=ON",
        "-DCMAKE_CXX_STANDARD=20",
        "-DCMAKE_CXX_STANDARD_REQUIRED=ON",
        "-DCMAKE_DISABLE_FIND_PACKAGE_Qt6=ON",
        "-DQT_DEFAULT_MAJOR_VERSION=5",
        f"-DCMAKE_PROJECT_TOP_LEVEL_INCLUDES={';'.join(cmake_includes)}",
        *python_cmake_args(),
    ]
    if platform_key.startswith("windows-"):
        boilerplate_config_dir = INSTALL_ROOT / "lib" / "cmake" / "ros_industrial_cmake_boilerplate"
        cmake_args[:0] = [
            "-G",
            "Ninja",
            "-DCMAKE_BUILD_TYPE=Release",
            "-DOMPL_BUILD_VAMP=OFF",
            # stomp finds this helper before project(). Limit the hint to that
            # package: a global CMAKE_PREFIX_PATH leaks into vendor builds and
            # shadows bundled dependencies, such as gz-tools' Backward library.
            f"-Dros_industrial_cmake_boilerplate_DIR={boilerplate_config_dir.as_posix()}",
        ]
    else:
        # conda-forge provides LTTng UST but not liblttng-ctl. Keep tracing
        # enabled while disabling only its unavailable Python ctl binding.
        cmake_args[:0] = ["-DCMAKE_BUILD_TYPE=Release", "-DLTTNGPY_DISABLED=ON"]

    if packages_skip:
        print(
            "Skipping optional underlay packages: " + ", ".join(packages_skip),
            flush=True,
        )

    overrides = _source_overrides(colcon, source_root, base_root, environment)
    override_args: list[str] = []
    if overrides:
        print(
            "Building source overrides of base underlay packages: " + ", ".join(overrides),
            flush=True,
        )
        override_args = ["--allow-overriding", *overrides]

    _run(
        [
            colcon,
            "--log-base",
            str(log_root),
            "build",
            "--ignore-user-meta",
            "--base-paths",
            str(source_root),
            "--build-base",
            str(build_root),
            "--install-base",
            str(INSTALL_ROOT),
            "--merge-install",
            "--executor",
            "sequential",
            "--event-handlers",
            "console_cohesion+",
            *override_args,
            "--packages-up-to",
            *packages_up_to,
            "--packages-skip",
            *packages_skip,
            "--cmake-args",
            *cmake_args,
        ],
        env=environment,
    )


def _bootstrap_linux(platform_key: str) -> None:
    source_root = UNDERLAY_ROOT / "src"
    _import_pinned_sources(
        REPOSITORIES_FILE,
        source_root,
        (
            OGRE_PIN_PATCH_FILE,
            RVIZ_VISUAL_TOOLS_QT5_PATCH_FILE,
            MOVEIT_BENCHMARKS_REGEX_PATCH_FILE,
        ),
    )
    environment = python_build_environment()
    environment.update(
        {
            "ROS_DISTRO": "lyrical",
            "ROS_VERSION": "2",
            "ROS_PYTHON_VERSION": "3",
        }
    )
    _build_source_underlay(
        platform_key,
        source_root,
        LINUX_PACKAGES_FILE,
        environment,
    )


def _download_windows_archive() -> Path:
    _validate_windows_archive_constants()
    archive_path, cached = _inspect_windows_archive_cache()
    if cached:
        print(f"Using verified archive {archive_path}")
        return archive_path

    downloads_root = archive_path.parent
    downloads_root.mkdir(parents=True, exist_ok=True)
    partial_path = archive_path.with_suffix(archive_path.suffix + ".part")
    partial_path.unlink(missing_ok=True)
    request = urllib.request.Request(
        WINDOWS_ARCHIVE_URL,
        headers={"User-Agent": "isaac-sim-ros-workspaces-lyrical-bootstrap/1"},
    )
    print(f"Downloading {WINDOWS_ARCHIVE_URL}")
    digest = hashlib.sha256()
    try:
        with (
            urllib.request.urlopen(request, timeout=60) as response,
            partial_path.open("wb") as output,
        ):
            while chunk := response.read(1024 * 1024):
                digest.update(chunk)
                output.write(chunk)
    except Exception:
        partial_path.unlink(missing_ok=True)
        raise

    actual_digest = digest.hexdigest()
    if actual_digest != WINDOWS_ARCHIVE_SHA256:
        partial_path.unlink(missing_ok=True)
        raise BootstrapError(
            "official Lyrical archive SHA-256 mismatch: " f"expected {WINDOWS_ARCHIVE_SHA256}, got {actual_digest}"
        )
    partial_path.replace(archive_path)
    return archive_path


def _archive_relative_path(info: zipfile.ZipInfo) -> Path | None:
    """Validate an archive member and strip its required ros2-windows root."""

    if "\\" in info.filename:
        raise BootstrapError(f"unsafe backslash in archive member {info.filename!r}")
    parts = PurePosixPath(info.filename).parts
    if not parts:
        return None
    if parts[0] != "ros2-windows":
        raise BootstrapError(f"unexpected top-level entry {parts[0]!r} in official Lyrical archive")
    relative_parts = parts[1:]
    if not relative_parts:
        return None
    if any(part in {"", ".", ".."} for part in relative_parts):
        raise BootstrapError(f"unsafe archive member {info.filename!r}")
    unix_mode = info.external_attr >> 16
    if stat.S_ISLNK(unix_mode):
        raise BootstrapError(f"refusing symbolic link in archive: {info.filename!r}")
    return Path(*relative_parts)


def _extract_windows_archive(archive_path: Path) -> None:
    staging_root = UNDERLAY_ROOT / f".extracting-{os.getpid()}"
    require_unredirected_managed_path(staging_root, "Windows archive staging path")
    if staging_root.exists():
        shutil.rmtree(staging_root)
    staging_root.mkdir()
    require_unredirected_managed_path(staging_root, "Windows archive staging path")

    try:
        with zipfile.ZipFile(archive_path) as archive:
            for info in archive.infolist():
                relative_path = _archive_relative_path(info)
                if relative_path is None:
                    continue
                destination = staging_root / relative_path
                if info.is_dir():
                    destination.mkdir(parents=True, exist_ok=True)
                    continue
                destination.parent.mkdir(parents=True, exist_ok=True)
                with archive.open(info) as source, destination.open("wb") as output:
                    shutil.copyfileobj(source, output, length=1024 * 1024)

        _validate_completed_underlay(staging_root, "windows-amd64")
        require_unredirected_managed_path(WINDOWS_BASE_ROOT, "Windows base-underlay path")
        if WINDOWS_BASE_ROOT.exists():
            shutil.rmtree(WINDOWS_BASE_ROOT)
        require_unredirected_managed_path(WINDOWS_BASE_ROOT, "Windows base-underlay path")
        staging_root.replace(WINDOWS_BASE_ROOT)
    finally:
        if staging_root.exists():
            shutil.rmtree(staging_root)


def _run_windows_preinstall(install_root: Path) -> None:
    script_path = install_root / "preinstall_setup_windows.py"
    if not script_path.is_file():
        raise BootstrapError(f"official Lyrical archive is missing {script_path}")
    conda_prefix = require_active_pixi_environment()
    environment = python_build_environment()
    environment["CONDA_PREFIX"] = conda_prefix
    _run(
        [sys.executable, str(script_path)],
        env=environment,
        cwd=install_root,
    )
    _validate_windows_relocation(install_root)


def _bootstrap_windows(platform_key: str) -> None:
    archive_path = _download_windows_archive()
    _extract_windows_archive(archive_path)
    _run_windows_preinstall(WINDOWS_BASE_ROOT)

    source_root = UNDERLAY_ROOT / "src"
    _import_pinned_sources(
        WINDOWS_REPOSITORIES_FILE,
        source_root,
        (
            OGRE_PIN_PATCH_FILE,
            RVIZ_VISUAL_TOOLS_QT5_PATCH_FILE,
            MOVEIT_BENCHMARKS_REGEX_PATCH_FILE,
            WINDOWS_PATCH_FILE,
        ),
    )
    environment = windows_environment_from_setup(_setup_path(platform_key, WINDOWS_BASE_ROOT))
    environment.update(
        {
            "ROS_DISTRO": "lyrical",
            "ROS_VERSION": "2",
            "ROS_PYTHON_VERSION": "3",
        }
    )
    _build_source_underlay(
        platform_key,
        source_root,
        WINDOWS_PACKAGES_FILE,
        environment,
        base_root=WINDOWS_BASE_ROOT,
    )


def _validate_installed_packages(
    install_root: Path,
    package_names: tuple[str, ...],
) -> None:
    package_index = install_root / "share" / "ament_index" / "resource_index" / "packages"
    missing = []
    for name in package_names:
        if (package_index / name).is_file():
            continue
        required_files = _PLAIN_CMAKE_PACKAGE_FILES.get(name)
        if required_files is None or not all((install_root / path).is_file() for path in required_files):
            missing.append(name)
    if missing:
        raise BootstrapError(f"{install_root} is missing selected packages: " + ", ".join(missing))


def _validate_ready_underlay(platform_key: str) -> Path:
    if not platform_key.startswith("windows-"):
        extension = _validate_completed_underlay(INSTALL_ROOT, platform_key)
        skipped_packages = set(_cuda_packages_to_skip(platform_key))
        required_packages = tuple(
            name for name in read_package_names(LINUX_PACKAGES_FILE) if name not in skipped_packages
        )
        _validate_installed_packages(INSTALL_ROOT, required_packages)
        return extension

    _validate_windows_octomap_header_compatibility()
    _validate_windows_ament_vendor_powershell_backport(WINDOWS_BASE_ROOT)
    extension = _validate_completed_underlay(WINDOWS_BASE_ROOT, platform_key)
    _validate_windows_relocation(WINDOWS_BASE_ROOT)
    setup_path = _setup_path(platform_key)
    if not setup_path.is_file():
        raise BootstrapError(f"Windows source overlay is missing {setup_path}")
    _validate_windows_relocation(INSTALL_ROOT)
    _validate_no_cp314_artifacts(INSTALL_ROOT)
    environment = windows_environment_from_setup(setup_path)
    prefix_paths = {
        os.path.normcase(str(Path(path).resolve()))
        for path in environment.get("AMENT_PREFIX_PATH", "").split(os.pathsep)
        if path
    }
    required_prefixes = {
        os.path.normcase(str(INSTALL_ROOT.resolve())),
        os.path.normcase(str(WINDOWS_BASE_ROOT.resolve())),
    }
    missing_prefixes = sorted(required_prefixes - prefix_paths)
    if missing_prefixes:
        raise BootstrapError("Windows overlay setup does not chain required prefixes: " + ", ".join(missing_prefixes))
    _validate_installed_packages(
        INSTALL_ROOT,
        read_package_names(WINDOWS_PACKAGES_FILE),
    )
    _validate_installed_packages(WINDOWS_BASE_ROOT, ("rmw_zenoh_cpp",))
    sdformat_config = INSTALL_ROOT / "opt" / "sdformat_vendor" / "lib" / "cmake" / "sdformat" / "sdformat-config.cmake"
    if not sdformat_config.is_file():
        raise BootstrapError(f"Windows sdformat_vendor external-project config is missing: {sdformat_config}")
    _validate_windows_vendor_powershell_setup(INSTALL_ROOT, "sdformat_vendor")
    return extension


def bootstrap(*, force: bool = False) -> Path:
    """Ensure the platform underlay exists and return its setup script."""

    prepare_clean_ros_environment()
    require_python_312()
    platform_key = _platform_key()
    if platform_key.startswith("windows-"):
        _validate_windows_archive_constants()
    expected_state = _expected_state(platform_key)
    _ensure_owned_root()
    _require_underlay_output_roots()
    if platform_key.startswith("windows-"):
        _ensure_windows_octomap_header_compatibility()
    setup_path = _setup_path(platform_key)

    if force:
        _remove_generated_underlay()
    else:
        current_state = _read_state()
        if current_state == expected_state and setup_path.is_file():
            _validate_ready_underlay(platform_key)
            print(f"ROS 2 Lyrical underlay is ready: {INSTALL_ROOT}")
            return setup_path

        _remove_generated_underlay()

    if platform_key.startswith("windows-"):
        _bootstrap_windows(platform_key)
    else:
        _bootstrap_linux(platform_key)

    _validate_ready_underlay(platform_key)
    _write_state(expected_state)
    print(f"ROS 2 Lyrical underlay is ready: {INSTALL_ROOT}")
    return setup_path


def _underlay_readiness(platform_key: str, expected_state: dict[str, object]) -> tuple[bool, str]:
    require_unredirected_managed_path(UNDERLAY_ROOT, "underlay path")
    if not UNDERLAY_ROOT.exists():
        return False, f"{UNDERLAY_ROOT} does not exist"
    if not UNDERLAY_ROOT.is_dir():
        raise BootstrapError(f"underlay path is not a directory: {UNDERLAY_ROOT}")
    if _OWNER_MARKER.is_symlink():
        raise BootstrapError(f"refusing to inspect symlinked ownership marker {_OWNER_MARKER}")
    if not _OWNER_MARKER.is_file():
        return False, f"ownership marker is missing: {_OWNER_MARKER}"
    if _OWNER_MARKER.read_text(encoding="utf-8") != _OWNER_TEXT:
        return False, f"ownership marker is unrecognized: {_OWNER_MARKER}"

    try:
        current_state = _read_state()
    except BootstrapError as exc:
        return False, str(exc)
    if current_state != expected_state:
        return False, f"bootstrap state is absent or does not match {_STATE_FILE}"

    try:
        extension = _validate_ready_underlay(platform_key)
    except BootstrapError as exc:
        return False, str(exc)
    return True, f"validated {extension}"


def check() -> bool:
    """Validate bootstrap inputs and report underlay readiness without mutation."""

    prepare_clean_ros_environment()
    require_python_312()
    platform_key = _platform_key()
    require_active_pixi_environment()
    if platform_key.startswith("windows-"):
        _validate_windows_archive_constants()
        _validate_pinned_repositories(WINDOWS_REPOSITORIES_FILE)
        _, cached = _inspect_windows_archive_cache()
        cache_status = "verified" if cached else "not present"
        print(f"Official Lyrical archive cache: {cache_status}")
    else:
        _validate_pinned_repositories()

    expected_state = _expected_state(platform_key)
    print(f"Bootstrap inputs are valid for {platform_key}")
    ready, detail = _underlay_readiness(platform_key, expected_state)
    status = "ready" if ready else "not ready"
    print(f"ROS 2 Lyrical underlay is {status}: {detail}")
    return ready


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--force",
        action="store_true",
        help="recreate the script-managed underlay even when its state is current",
    )
    mode.add_argument(
        "--check",
        action="store_true",
        help="validate inputs and report underlay readiness without changing anything",
    )
    parser.add_argument(
        "--print-setup",
        action="store_true",
        help="print only the resulting setup-script path on the final output line",
    )
    args = parser.parse_args(argv)
    if args.check and args.print_setup:
        parser.error("--print-setup cannot be used with --check")
    return args


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    try:
        if args.check:
            return 0 if check() else 1
        setup_path = bootstrap(force=args.force)
    except (
        BootstrapError,
        OSError,
        subprocess.CalledProcessError,
        zipfile.BadZipFile,
    ) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    if args.print_setup:
        print(setup_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
