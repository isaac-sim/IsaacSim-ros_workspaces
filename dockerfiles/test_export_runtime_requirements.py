#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Check dependency resolution and the exported installer's mutation guards."""

import importlib.util
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

DIRECTORY = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location("runtime_export", DIRECTORY / "export_runtime_requirements.py")
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class DependencyTests(unittest.TestCase):
    def test_missing_library_fails_but_host_driver_does_not(self):
        scanner = MODULE.DependencyScanner([Path("/export")])
        output = "libcuda.so.1 => not found\nlibmissing.so.1 => not found\n"
        with patch.object(MODULE.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, output, "")):
            with self.assertRaisesRegex(RuntimeError, "libmissing.so.1"):
                scanner.scan(Path("/export/node"))

    def test_bundled_paths_with_spaces_do_not_become_apt_dependencies(self):
        scanner = MODULE.DependencyScanner([Path("/export with spaces")])
        output = (
            "libros.so => /export with spaces/lib/libros.so (0x1234)\n"
            "libcuda.so.1 => /usr/lib/libcuda.so.1 (0x1234)\n"
            "libcudart.so.12 => /usr/lib/libcudart.so.12 (0x1234)\n"
        )
        with patch.object(MODULE.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, output, "")):
            with patch.object(MODULE, "package_owners", return_value={"libcudart12:amd64"}) as owners:
                scanner.scan(Path("/export with spaces/bin/node"))
        owners.assert_called_once_with(Path("/usr/lib/libcudart.so.12"))
        self.assertEqual(scanner.packages, {"python3", "libcudart12:amd64"})

    def test_real_elf_exports_its_system_library_owners(self):
        with tempfile.TemporaryDirectory(prefix="native runtime ") as temporary:
            root = Path(temporary)
            shutil.copy2("/bin/true", root / "node")
            packages = MODULE.DependencyScanner([root]).collect()
            self.assertIn("python3", packages)
            self.assertTrue(any(package.split(":", 1)[0] == "libc6" for package in packages), packages)
            self.assertFalse(any(MODULE.is_driver_package(package) for package in packages))

    def test_escaping_elf_symlink_is_not_a_relocatable_export(self):
        with tempfile.TemporaryDirectory(prefix="native runtime ") as temporary:
            root = Path(temporary)
            (root / "node").symlink_to(os.path.relpath("/bin/true", root))
            with self.assertRaisesRegex(RuntimeError, "ELF symlink escapes"):
                MODULE.DependencyScanner([root]).collect()

    def test_absolute_internal_elf_symlink_is_not_relocatable(self):
        with tempfile.TemporaryDirectory(prefix="native runtime ") as temporary:
            root = Path(temporary)
            shutil.copy2("/bin/true", root / "target")
            (root / "node").symlink_to(root / "target")
            with self.assertRaisesRegex(RuntimeError, "Absolute ELF symlink"):
                MODULE.DependencyScanner([root]).collect()

    def test_usrmerge_owner_lookup_and_unowned_library(self):
        def query(command, **kwargs):
            location = command[-1]
            output = (
                "libexample1:amd64: /lib/x86_64-linux-gnu/libexample.so.1\n" if location.startswith("/lib/") else ""
            )
            return subprocess.CompletedProcess(command, 0 if output else 1, output, "")

        with patch.object(MODULE.subprocess, "run", side_effect=query):
            self.assertEqual(
                MODULE.package_owners(Path("/usr/lib/x86_64-linux-gnu/libexample.so.1")), {"libexample1:amd64"}
            )
        with patch.object(MODULE.subprocess, "run", return_value=subprocess.CompletedProcess([], 1, "", "")):
            with self.assertRaisesRegex(RuntimeError, "no Debian package owner"):
                MODULE.package_owners(Path("/usr/local/lib/unowned.so"))

    def test_private_wheel_dependencies_need_a_resolving_parent_context(self):
        scanner = MODULE.DependencyScanner([Path("/export")])
        scanner.bundled_names = {"libhelper.so"}
        responses = [
            "libhelper.so => not found\n",
            "libhelper.so => /export/private/libhelper.so (0x1234)\n",
            "librequester.so => /export/private/librequester.so (0x1234)\n"
            "libhelper.so => /export/private/libhelper.so (0x1234)\n",
        ]
        with patch.object(
            MODULE.subprocess,
            "run",
            side_effect=[subprocess.CompletedProcess([], 0, output, "") for output in responses],
        ):
            scanner.scan(Path("/export/private/librequester.so"))
            scanner.scan(Path("/export/unrelated.so"))
            with self.assertRaisesRegex(RuntimeError, "Unresolved bundled runtime dependency"):
                scanner.validate_bundled_dependencies()
            scanner.scan(Path("/export/parent-extension.so"))
            scanner.validate_bundled_dependencies()

    def test_incomplete_parent_cannot_validate_a_private_dependency(self):
        scanner = MODULE.DependencyScanner([Path("/export")])
        scanner.bundled_names = {"libhelper.so", "libother.so"}
        responses = [
            "libhelper.so => not found\n",
            "librequester.so => /export/private/librequester.so (0x1234)\n"
            "libhelper.so => /export/private/libhelper.so (0x1234)\n"
            "libother.so => not found\n",
        ]
        with patch.object(
            MODULE.subprocess,
            "run",
            side_effect=[subprocess.CompletedProcess([], 0, output, "") for output in responses],
        ):
            scanner.scan(Path("/export/private/librequester.so"))
            scanner.scan(Path("/export/parent.so"))
        with self.assertRaisesRegex(RuntimeError, "libhelper.so"):
            scanner.validate_bundled_dependencies()

    def test_only_optional_vendored_qt_roots_are_excluded(self):
        prefix = Path("/export/lib/python3.12/dist-packages/PyQt5")
        for relative in (
            "QtCore.abi3.so",
            "QtWebEngine.abi3.so",
            "Qt5/plugins/platforms/libqxcb.so",
            "Qt5/plugins/imageformats/libqsvg.so",
            "Qt5/plugins/iconengines/libqsvgicon.so",
        ):
            with self.subTest(path=relative):
                self.assertTrue(MODULE.is_runtime_root(prefix / relative))
        for relative in (
            "Qt5/lib/libQt5Core.so.5",
            "Qt5/qml/Qt3D/plugin.so",
            "Qt5/plugins/imageformats/libqpdf.so",
            "Qt5/plugins/sqldrivers/libqsqlpsql.so",
        ):
            with self.subTest(path=relative):
                self.assertFalse(MODULE.is_runtime_root(prefix / relative))
        self.assertTrue(MODULE.is_runtime_root(Path("/export/lib/libnav2_controller.so")))
        self.assertTrue(MODULE.is_runtime_root(Path("/export/lib/another_vendor/lib/libplugin.so")))

    def test_installer_checks_platform_and_never_installs_in_print_mode(self):
        with tempfile.TemporaryDirectory(prefix="runtime export ") as temporary:
            root = Path(temporary)
            installer = root / "install_runtime_dependencies.sh"
            shutil.copyfile(DIRECTORY / installer.name, installer)
            fake_bin = root / "fake-bin"
            fake_bin.mkdir()
            sentinel = root / "apt-was-called"
            for command in ("apt-get", "sudo"):
                executable = fake_bin / command
                executable.write_text('#!/usr/bin/env bash\nprintf called > "$APT_SENTINEL"\nexit 99\n')
                executable.chmod(0o755)
            environment = {
                **os.environ,
                "PATH": str(fake_bin) + os.pathsep + os.environ["PATH"],
                "APT_SENTINEL": str(sentinel),
            }
            os_values = subprocess.check_output(
                ["bash", "-c", 'source /etc/os-release; printf "%s\\n%s\\n" "$ID" "$VERSION_ID"'], text=True
            ).splitlines()
            architecture = subprocess.check_output(["dpkg", "--print-architecture"], text=True).strip()
            platform = root / "runtime-platform.env"
            platform.write_text(
                f"RUNTIME_OS_ID={os_values[0]}\nRUNTIME_OS_VERSION={os_values[1]}\nRUNTIME_ARCH={architecture}\n"
            )
            manifest = root / "runtime-apt-packages.txt"
            manifest.write_text(f"libc6:{architecture}\n")
            result = subprocess.run(
                ["bash", str(installer), "--print"], capture_output=True, text=True, env=environment
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("sudo apt-get install --no-install-recommends", result.stdout)
            platform.write_text(f"RUNTIME_OS_ID={os_values[0]}\nRUNTIME_OS_VERSION=0.00\nRUNTIME_ARCH={architecture}\n")
            result = subprocess.run(
                ["bash", str(installer), "--print"], capture_output=True, text=True, env=environment
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("requires", result.stderr)
            platform.write_text(
                f"RUNTIME_OS_ID={os_values[0]}\nRUNTIME_OS_VERSION={os_values[1]}\nRUNTIME_ARCH={architecture}\n"
            )
            manifest.write_text("nvidia-driver-999\n")
            result = subprocess.run(
                ["bash", str(installer), "--print"], capture_output=True, text=True, env=environment
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("GPU driver packages", result.stderr)
            self.assertFalse(sentinel.exists(), "printing or invalid manifests must not invoke apt")


if __name__ == "__main__":
    unittest.main()
