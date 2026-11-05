#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Regression tests for the Lyrical bootstrap helpers."""

from __future__ import annotations

import contextlib
import hashlib
import io
import json
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import bootstrap_ros


class PythonCMakeArgsTest(unittest.TestCase):
    def test_uses_cmake_path_separators(self) -> None:
        with (
            mock.patch.object(bootstrap_ros.sys, "executable", r"C:\pixi env\python.exe"),
            mock.patch.object(bootstrap_ros.sys, "prefix", r"C:\pixi env"),
        ):
            arguments = bootstrap_ros.python_cmake_args()

        self.assertIn("-DPython3_EXECUTABLE=C:/pixi env/python.exe", arguments)
        self.assertIn("-DPython3_ROOT_DIR=C:/pixi env", arguments)
        self.assertNotIn("\\", "\n".join(arguments))


@unittest.skipUnless(shutil.which("cmake") and shutil.which("ninja"), "requires CMake and Ninja")
class WindowsCMakeCompatibilityTest(unittest.TestCase):
    def _underlay_cmake_args(self, install_root: Path) -> list[str]:
        with (
            mock.patch.object(bootstrap_ros, "INSTALL_ROOT", install_root),
            mock.patch.object(bootstrap_ros, "_require_tool", return_value="colcon"),
            mock.patch.object(bootstrap_ros, "_require_underlay_output_roots"),
            mock.patch.object(bootstrap_ros, "_ensure_windows_ament_vendor_powershell_backport"),
            mock.patch.object(bootstrap_ros, "_ensure_windows_octomap_header_compatibility"),
            mock.patch.object(bootstrap_ros, "_source_overrides", return_value=[]),
            mock.patch.object(bootstrap_ros, "_run") as run,
            contextlib.redirect_stdout(io.StringIO()),
        ):
            bootstrap_ros._build_source_underlay(
                "windows-amd64",
                bootstrap_ros.UNDERLAY_ROOT / "src",
                bootstrap_ros.WINDOWS_PACKAGES_FILE,
                {},
                base_root=bootstrap_ros.WINDOWS_BASE_ROOT,
            )
        command = run.call_args.args[0]
        return command[command.index("--cmake-args") + 1 :]

    def _cmake(self, *arguments: str, environment: dict[str, str] | None = None) -> None:
        result = subprocess.run([shutil.which("cmake"), *arguments], env=environment, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_finds_dependency_before_project_without_colcon_prefix_hook(self) -> None:
        with tempfile.TemporaryDirectory(dir=bootstrap_ros.WORKSPACE_ROOT) as temporary:
            root = Path(temporary)
            install_root = root / "merged install"
            base_root = root / "base prefix"
            for prefix, name in (
                (install_root, "ros_industrial_cmake_boilerplate"),
                (base_root, "base_dependency"),
            ):
                config = prefix / "lib" / "cmake" / name / f"{name}-config.cmake"
                config.parent.mkdir(parents=True)
                config.write_text(f"set({name}_FOUND TRUE)\n", encoding="utf-8")
            source_root = root / "src"
            source_root.mkdir()
            (source_root / "CMakeLists.txt").write_text(
                "cmake_minimum_required(VERSION 3.6)\n"
                # stomp needs its metadata helper before its first project().
                "find_package(ros_industrial_cmake_boilerplate REQUIRED CONFIG)\n"
                # Keep the base/vendor prefixes supplied by environment hooks.
                "find_package(base_dependency REQUIRED CONFIG)\n" "project(prefix_probe LANGUAGES NONE)\n",
                encoding="utf-8",
            )
            environment = os.environ.copy()
            environment["CMAKE_PREFIX_PATH"] = str(base_root)
            self._cmake(
                "-S",
                str(source_root),
                "-B",
                str(root / "build"),
                *self._underlay_cmake_args(install_root),
                f"-DCMAKE_INSTALL_PREFIX={install_root.as_posix()}",
                environment=environment,
            )

    def test_preserves_vendored_package_precedence(self) -> None:
        with tempfile.TemporaryDirectory(dir=bootstrap_ros.WORKSPACE_ROOT) as temporary:
            root = Path(temporary)
            install_root = root / "merged install"
            installed_config = install_root / "share" / "backward_ros" / "cmake" / "BackwardConfig.cmake"
            installed_config.parent.mkdir(parents=True)
            installed_config.write_text(
                'message(FATAL_ERROR "Merged install prefix shadowed bundled Backward")\n', encoding="utf-8"
            )
            bundled_config = root / "src" / "Backward" / "BackwardConfig.cmake"
            bundled_config.parent.mkdir(parents=True)
            bundled_config.write_text("set(Backward_FOUND TRUE)\n", encoding="utf-8")
            (root / "src" / "CMakeLists.txt").write_text(
                "cmake_minimum_required(VERSION 3.20)\n" "project(vendor_probe LANGUAGES NONE)\n"
                # Match gz-tools' bundled Backward selection.
                'list(APPEND CMAKE_PREFIX_PATH "${CMAKE_CURRENT_SOURCE_DIR}/Backward")\n'
                "find_package(Backward REQUIRED CONFIG)\n",
                encoding="utf-8",
            )
            environment = os.environ.copy()
            # Colcon may expose the merged prefix through environment hooks.
            environment["CMAKE_PREFIX_PATH"] = str(install_root)
            self._cmake(
                "-S",
                str(root / "src"),
                "-B",
                str(root / "build"),
                *self._underlay_cmake_args(install_root),
                f"-DCMAKE_INSTALL_PREFIX={(install_root / 'opt' / 'vendor_probe').as_posix()}",
                environment=environment,
            )

    @unittest.skipUnless(os.name == "nt", "Windows typesupport copy ordering")
    def test_python_sync_waits_for_all_typesupport_modules(self) -> None:
        with tempfile.TemporaryDirectory(dir=bootstrap_ros.WORKSPACE_ROOT) as temporary:
            root = Path(temporary)
            (root / "CMakeLists.txt").write_text(
                "cmake_minimum_required(VERSION 3.20)\n"
                "project(sync_probe LANGUAGES NONE)\n"
                'file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/generated")\n'
                'file(WRITE "${CMAKE_BINARY_DIR}/generated/__init__.py" "")\n'
                "foreach(impl IN ITEMS c fastrtps_c introspection_c)\n"
                "  add_custom_target(messages_s__rosidl_typesupport_${impl}\n"
                "    COMMAND ${CMAKE_COMMAND} -E touch\n"
                '      "${CMAKE_BINARY_DIR}/generated/${impl}.pyd")\n'
                "endforeach()\n"
                # Only building the consumer must also build every producer.
                "add_custom_target(ament_cmake_python_sync_messages\n"
                "  COMMAND ${CMAKE_COMMAND} -E copy_directory\n"
                '    "${CMAKE_BINARY_DIR}/generated" "${CMAKE_BINARY_DIR}/synced")\n',
                encoding="utf-8",
            )
            build = root / "build"
            self._cmake("-S", str(root), "-B", str(build), *self._underlay_cmake_args(root / "install"))
            self._cmake("--build", str(build), "--target", "ament_cmake_python_sync_messages", "--parallel", "4")
            for name in ("__init__.py", "c.pyd", "fastrtps_c.pyd", "introspection_c.pyd"):
                self.assertTrue((build / "synced" / name).is_file(), f"sync ran before {name} was produced")


class WindowsOctomapHeaderCompatibilityTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary_directory = tempfile.TemporaryDirectory(dir=bootstrap_ros.WORKSPACE_ROOT)
        self.addCleanup(self.temporary_directory.cleanup)
        self.conda_root = Path(self.temporary_directory.name)
        self.metadata_path = self.conda_root / bootstrap_ros._WINDOWS_OCTOMAP_METADATA_RELATIVE_PATH
        self.header_path = self.conda_root / bootstrap_ros._WINDOWS_OCTOMAP_HEADER_RELATIVE_PATH
        self.metadata_path.parent.mkdir(parents=True)
        self.header_path.parent.mkdir(parents=True)
        self.original = b"\n".join(before for before, _ in bootstrap_ros._WINDOWS_OCTOMAP_HEADER_REPLACEMENTS)
        self.updated = b"\n".join(after for _, after in bootstrap_ros._WINDOWS_OCTOMAP_HEADER_REPLACEMENTS)
        self.metadata = dict(bootstrap_ros._WINDOWS_OCTOMAP_PACKAGE_IDENTITY)
        self._write_metadata()

    def _write_metadata(self) -> None:
        self.metadata_path.write_text(json.dumps(self.metadata), encoding="utf-8")

    @contextlib.contextmanager
    def _configured_bootstrap(self):
        with (
            mock.patch.object(
                bootstrap_ros,
                "require_active_pixi_environment",
                return_value=str(self.conda_root),
            ),
            mock.patch.object(
                bootstrap_ros,
                "_WINDOWS_OCTOMAP_HEADER_SHA256",
                hashlib.sha256(self.original).hexdigest(),
            ),
            mock.patch.object(
                bootstrap_ros,
                "_WINDOWS_OCTOMAP_PATCHED_HEADER_SHA256",
                hashlib.sha256(self.updated).hexdigest(),
            ),
        ):
            yield

    def test_applies_exact_patch_idempotently_without_mutating_hardlink_source(self) -> None:
        cache_path = self.conda_root / "package-cache" / "ScanGraph.h"
        cache_path.parent.mkdir()
        cache_path.write_bytes(self.original)
        os.link(cache_path, self.header_path)

        with self._configured_bootstrap():
            bootstrap_ros._ensure_windows_octomap_header_compatibility()
            bootstrap_ros._ensure_windows_octomap_header_compatibility()
            bootstrap_ros._validate_windows_octomap_header_compatibility()

        self.assertEqual(self.updated, self.header_path.read_bytes())
        self.assertEqual(self.original, cache_path.read_bytes())

    def test_rejects_unexpected_header_without_changing_it(self) -> None:
        unexpected = self.original + b"\nunexpected"
        self.header_path.write_bytes(unexpected)

        with self._configured_bootstrap():
            with self.assertRaisesRegex(bootstrap_ros.BootstrapError, "unexpected SHA-256"):
                bootstrap_ros._ensure_windows_octomap_header_compatibility()

        self.assertEqual(unexpected, self.header_path.read_bytes())

    def test_rejects_unexpected_package_version(self) -> None:
        self.metadata["version"] = "1.10.0"
        self._write_metadata()
        self.header_path.write_bytes(self.original)

        with self._configured_bootstrap():
            with self.assertRaisesRegex(bootstrap_ros.BootstrapError, "version='1.10.0'"):
                bootstrap_ros._ensure_windows_octomap_header_compatibility()

        self.assertEqual(self.original, self.header_path.read_bytes())


class WindowsAmentVendorPowerShellBackportTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary_directory = tempfile.TemporaryDirectory(dir=bootstrap_ros.WORKSPACE_ROOT)
        self.addCleanup(self.temporary_directory.cleanup)
        self.base_root = Path(self.temporary_directory.name) / "base"
        self.package_root = self.base_root / bootstrap_ros._WINDOWS_AMENT_VENDOR_PACKAGE_RELATIVE_PATH
        self.cmake_path = self.package_root / bootstrap_ros._WINDOWS_AMENT_VENDOR_CMAKE_RELATIVE_PATH
        self.cmake_path.parent.mkdir(parents=True)
        (self.package_root / "package.xml").write_text(
            '<package format="3"><version>2.8.8</version></package>\n',
            encoding="utf-8",
        )
        self.original = "\n".join(
            (
                "      if(_ARG_GLOBAL_HOOK)",
                "        ament_environment_hooks(${ament_cmake_vendor_package_DIR}/templates/vendor_package_cmake_prefix.bat.in)",
                "        ament_environment_hooks(${ament_cmake_vendor_package_DIR}/templates/vendor_package_cmake_prefix.dsv.in)",
                "        ament_environment_hooks(${ament_cmake_vendor_package_DIR}/templates/vendor_package_cmake_prefix.sh.in)",
                "      else()",
                "        list(APPEND ${PROJECT_NAME}_CONFIG_EXTRAS ${ament_cmake_vendor_package_DIR}/templates/vendor_package_cmake_prefix.cmake.in)",
                "      endif()",
                "",
                "      # Hooks for PATH and the system's library path",
                "      if(APPLE)",
                '        set(_LIBDIR_VAR_NAME "DYLD_LIBRARY_PATH")',
                "      elseif(WIN32)",
                '        set(_LIBDIR_VAR_NAME "PATH")',
                "      else()",
                '        set(_LIBDIR_VAR_NAME "LD_LIBRARY_PATH")',
                "      endif()",
                "      ament_environment_hooks(${ament_cmake_vendor_package_DIR}/templates/vendor_package.bat.in)",
                "      ament_environment_hooks(${ament_cmake_vendor_package_DIR}/templates/vendor_package.dsv.in)",
                "      ament_environment_hooks(${ament_cmake_vendor_package_DIR}/templates/vendor_package.sh.in)",
                "",
                "      # Resource index marker",
                '      ament_index_register_resource("vendor_packages" CONTENT "opt/${PROJECT_NAME}")',
                "",
            )
        )
        first_hook = (
            "        ament_environment_hooks(${ament_cmake_vendor_package_DIR}/templates/"
            "vendor_package_cmake_prefix.sh.in)"
        )
        second_hook = "      ament_environment_hooks(${ament_cmake_vendor_package_DIR}/templates/vendor_package.sh.in)"
        self.updated = self.original.replace(
            first_hook,
            first_hook + "\n        ament_environment_hooks(${ament_cmake_vendor_package_DIR}/templates/"
            "vendor_package_cmake_prefix.ps1.in)",
            1,
        ).replace(
            second_hook,
            second_hook
            + "\n      ament_environment_hooks(${ament_cmake_vendor_package_DIR}/templates/vendor_package.ps1.in)"
            + "\n"
            + "\n      # Generate and install local_setup.ps1 for PowerShell support on Windows"
            + "\n      configure_file("
            + '\n        "${ament_cmake_vendor_package_DIR}/templates/local_setup.ps1.in"'
            + '\n        "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_vendor_package/local_setup.ps1"'
            + "\n        @ONLY"
            + "\n      )"
            + "\n      install("
            + '\n        FILES "${CMAKE_CURRENT_BINARY_DIR}/ament_cmake_vendor_package/local_setup.ps1"'
            + '\n        DESTINATION "share/${PROJECT_NAME}"'
            + "\n      )",
            1,
        )
        self.cmake_path.write_text(self.original, encoding="utf-8")

    @contextlib.contextmanager
    def _configured_bootstrap(self):
        with (
            mock.patch.object(
                bootstrap_ros,
                "_WINDOWS_AMENT_VENDOR_CMAKE_SHA256",
                hashlib.sha256(self.original.encode()).hexdigest(),
            ),
            mock.patch.object(
                bootstrap_ros,
                "_WINDOWS_AMENT_VENDOR_CMAKE_PATCHED_SHA256",
                hashlib.sha256(self.updated.encode()).hexdigest(),
            ),
        ):
            yield

    def test_applies_exact_upstream_patch_idempotently(self) -> None:
        with self._configured_bootstrap():
            bootstrap_ros._ensure_windows_ament_vendor_powershell_backport(self.base_root)
            bootstrap_ros._ensure_windows_ament_vendor_powershell_backport(self.base_root)
            bootstrap_ros._validate_windows_ament_vendor_powershell_backport(self.base_root)

        self.assertEqual(self.updated, self.cmake_path.read_text(encoding="utf-8"))
        for relative_path in bootstrap_ros._WINDOWS_AMENT_VENDOR_POWERSHELL_TEMPLATE_SHA256:
            self.assertTrue((self.package_root / relative_path).is_file())

    def test_rejects_unexpected_cmake_file_without_changing_it(self) -> None:
        unexpected = self.original + "unexpected\n"
        self.cmake_path.write_text(unexpected, encoding="utf-8")

        with self._configured_bootstrap():
            with self.assertRaisesRegex(bootstrap_ros.BootstrapError, "unexpected normalized SHA-256"):
                bootstrap_ros._ensure_windows_ament_vendor_powershell_backport(self.base_root)
            with self.assertRaisesRegex(bootstrap_ros.BootstrapError, "--force"):
                bootstrap_ros._validate_windows_ament_vendor_powershell_backport(self.base_root)

        self.assertEqual(unexpected, self.cmake_path.read_text(encoding="utf-8"))

    def test_validation_rejects_preimage_with_force_guidance(self) -> None:
        with self._configured_bootstrap():
            with self.assertRaisesRegex(bootstrap_ros.BootstrapError, "--force"):
                bootstrap_ros._validate_windows_ament_vendor_powershell_backport(self.base_root)

        self.assertEqual(self.original, self.cmake_path.read_text(encoding="utf-8"))

    def test_rejects_unexpected_package_version(self) -> None:
        (self.package_root / "package.xml").write_text(
            '<package format="3"><version>2.8.9</version></package>\n',
            encoding="utf-8",
        )

        with self._configured_bootstrap():
            with self.assertRaisesRegex(bootstrap_ros.BootstrapError, "expected '2.8.8'"):
                bootstrap_ros._ensure_windows_ament_vendor_powershell_backport(self.base_root)

        self.assertEqual(self.original, self.cmake_path.read_text(encoding="utf-8"))


class WindowsBootstrapRecoveryTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary_directory = tempfile.TemporaryDirectory(dir=bootstrap_ros.WORKSPACE_ROOT)
        self.addCleanup(self.temporary_directory.cleanup)
        self.root = Path(self.temporary_directory.name)
        self.base_root = self.root / "base"
        self.base_root.mkdir()
        self.setup_path = self.root / "setup.bat"
        self.setup_path.write_text("@echo off\n", encoding="utf-8")

    @contextlib.contextmanager
    def _bootstrap_mocks(self):
        with (
            mock.patch.object(bootstrap_ros, "prepare_clean_ros_environment"),
            mock.patch.object(bootstrap_ros, "require_python_312"),
            mock.patch.object(bootstrap_ros, "_platform_key", return_value="windows-amd64"),
            mock.patch.object(bootstrap_ros, "_validate_windows_archive_constants"),
            mock.patch.object(bootstrap_ros, "_expected_state", return_value={"current": True}),
            mock.patch.object(bootstrap_ros, "_ensure_owned_root"),
            mock.patch.object(bootstrap_ros, "_require_underlay_output_roots"),
            mock.patch.object(bootstrap_ros, "_ensure_windows_octomap_header_compatibility"),
            mock.patch.object(bootstrap_ros, "_setup_path", return_value=self.setup_path),
            mock.patch.object(bootstrap_ros, "WINDOWS_BASE_ROOT", self.base_root),
            mock.patch.object(bootstrap_ros, "_validate_ready_underlay", return_value=self.setup_path),
            mock.patch.object(bootstrap_ros, "_write_state"),
        ):
            yield

    def test_force_cleans_before_inspecting_existing_base(self) -> None:
        with (
            self._bootstrap_mocks(),
            mock.patch.object(bootstrap_ros, "_remove_generated_underlay") as remove,
            mock.patch.object(bootstrap_ros, "_bootstrap_windows") as rebuild,
            mock.patch.object(
                bootstrap_ros,
                "_ensure_windows_ament_vendor_powershell_backport",
                side_effect=AssertionError("force must not inspect the stale base"),
            ),
        ):
            bootstrap_ros.bootstrap(force=True)

        remove.assert_called_once_with()
        rebuild.assert_called_once_with("windows-amd64")

    def test_stale_state_cleans_before_inspecting_existing_base(self) -> None:
        calls: list[str] = []
        with (
            self._bootstrap_mocks(),
            mock.patch.object(bootstrap_ros, "_read_state", return_value={"current": False}),
            mock.patch.object(
                bootstrap_ros,
                "_remove_generated_underlay",
                side_effect=lambda: calls.append("remove"),
            ),
            mock.patch.object(
                bootstrap_ros,
                "_bootstrap_windows",
                side_effect=lambda _platform: calls.append("rebuild"),
            ),
            mock.patch.object(
                bootstrap_ros,
                "_ensure_windows_ament_vendor_powershell_backport",
                side_effect=AssertionError("stale state must not inspect the old base"),
            ),
        ):
            bootstrap_ros.bootstrap()

        self.assertEqual(["remove", "rebuild"], calls)

    def test_ready_fast_path_only_validates(self) -> None:
        with (
            self._bootstrap_mocks(),
            mock.patch.object(bootstrap_ros, "_read_state", return_value={"current": True}),
            mock.patch.object(
                bootstrap_ros,
                "_ensure_windows_ament_vendor_powershell_backport",
                side_effect=AssertionError("ready fast path must not mutate the base"),
            ),
            mock.patch.object(
                bootstrap_ros,
                "_validate_ready_underlay",
                return_value=self.setup_path,
            ) as validate,
        ):
            result = bootstrap_ros.bootstrap()

        self.assertEqual(self.setup_path, result)
        validate.assert_called_once_with("windows-amd64")


class WindowsEnvironmentFromSetupTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary_directory = tempfile.TemporaryDirectory(dir=bootstrap_ros.WORKSPACE_ROOT)
        self.addCleanup(self.temporary_directory.cleanup)
        self.setup_path = Path(self.temporary_directory.name) / "setup.bat"
        self.setup_path.write_text("@echo off\n", encoding="utf-8")

    def _completed_setup(
        self,
        *,
        setup_status: str = "1",
        include_python_path: bool = True,
    ) -> subprocess.CompletedProcess[str]:
        prefix = self.setup_path.parent
        environment = [
            "setup diagnostic before marker",
            bootstrap_ros._WINDOWS_ENVIRONMENT_MARKER,
            f"{bootstrap_ros._WINDOWS_SETUP_PATH}={self.setup_path}",
            f"{bootstrap_ros._WINDOWS_SETUP_STATUS}={setup_status}",
            f"COLCON_PREFIX_PATH={prefix}",
            f"AMENT_PREFIX_PATH={prefix}",
            f"CMAKE_PREFIX_PATH={prefix}",
            f"Path={prefix / 'bin'}",
        ]
        if include_python_path:
            environment.append(f"PYTHONPATH={prefix / 'Lib' / 'site-packages'}")
        return subprocess.CompletedProcess(
            args=[],
            returncode=0,
            stdout="\n".join(environment),
            stderr="setup diagnostic",
        )

    def test_accepts_nonzero_status_after_complete_activation(self) -> None:
        completed = self._completed_setup()
        stderr = io.StringIO()
        with (
            mock.patch.object(bootstrap_ros.subprocess, "run", return_value=completed) as run,
            contextlib.redirect_stderr(stderr),
        ):
            environment = bootstrap_ros.windows_environment_from_setup(self.setup_path)

        self.assertEqual(environment["AMENT_PREFIX_PATH"], str(self.setup_path.parent))
        self.assertNotIn(bootstrap_ros._WINDOWS_SETUP_PATH, environment)
        self.assertNotIn(bootstrap_ros._WINDOWS_SETUP_STATUS, environment)
        self.assertIn("returned 1 after configuring the expected ROS environment", stderr.getvalue())
        command = run.call_args.args[0]
        self.assertEqual(
            ["cmd.exe", "/d", "/q", "/v:off", "/c", r".\capture_environment.cmd"],
            command,
        )
        self.assertNotIn("/v:on", command)
        self.assertNotIn("input", run.call_args.kwargs)
        self.assertTrue(Path(run.call_args.kwargs["cwd"]).name.startswith("isaac-ros-setup-"))
        self.assertEqual(
            str(self.setup_path),
            run.call_args.kwargs["env"][bootstrap_ros._WINDOWS_SETUP_PATH],
        )
        self.assertNotIn(str(self.setup_path), " ".join(command))
        self.assertNotIn('\\"', " ".join(command))

    def test_rejects_nonzero_status_after_partial_activation(self) -> None:
        completed = self._completed_setup(include_python_path=False)
        with mock.patch.object(bootstrap_ros.subprocess, "run", return_value=completed):
            with self.assertRaisesRegex(bootstrap_ros.BootstrapError, "missing PYTHONPATH="):
                bootstrap_ros.windows_environment_from_setup(self.setup_path)

    def test_rejects_unexpected_nonzero_status(self) -> None:
        completed = self._completed_setup(setup_status="2")
        with mock.patch.object(bootstrap_ros.subprocess, "run", return_value=completed):
            with self.assertRaisesRegex(bootstrap_ros.BootstrapError, "unexpected setup status 2"):
                bootstrap_ros.windows_environment_from_setup(self.setup_path)

    @unittest.skipUnless(os.name == "nt", "requires cmd.exe")
    def test_real_cmd_accepts_complete_activation_with_status_one(self) -> None:
        prefix = self.setup_path.parent / "prefix with spaces & (meta)!"
        prefix.mkdir()
        hook_path = prefix / "local_setup.bat"
        hook_path.write_text(
            "\n".join(
                (
                    "@echo off",
                    'set "COLCON_PREFIX_PATH=%~dp0"',
                    'set "AMENT_PREFIX_PATH=%~dp0"',
                    'set "CMAKE_PREFIX_PATH=%~dp0"',
                    'set "PATH=%~dp0bin;%PATH%"',
                    'set "PYTHONPATH=%~dp0Lib\\site-packages"',
                    "exit /b 1",
                    "",
                )
            ),
            encoding="utf-8",
        )
        setup_path = prefix / "setup.bat"
        setup_path.write_text(
            "\n".join(
                (
                    "@echo off",
                    'call "%~dp0local_setup.bat"',
                    "exit /b %ERRORLEVEL%",
                    "",
                )
            ),
            encoding="utf-8",
        )
        stderr = io.StringIO()
        with contextlib.redirect_stderr(stderr):
            environment = bootstrap_ros.windows_environment_from_setup(setup_path)

        self.assertEqual(environment["AMENT_PREFIX_PATH"], f"{prefix}\\")
        self.assertIn("returned 1 after configuring the expected ROS environment", stderr.getvalue())


if __name__ == "__main__":
    unittest.main()
