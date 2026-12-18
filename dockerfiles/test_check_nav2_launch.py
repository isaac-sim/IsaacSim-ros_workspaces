#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Keep the optional host-driver diagnostic distinct from broken Nav2 plugins."""

import importlib.util
import os
import subprocess
import sys
import time
import unittest
from pathlib import Path

SPEC = importlib.util.spec_from_file_location("nav2_check", Path(__file__).with_name("check_nav2_launch.py"))
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)

MISSING_DRIVER = (
    "[controller_server-7] [ERROR] [1794950854.791904122] [rosidl_buffer_backend_registry]: "
    "Failed to instantiate backend 'cuda': Failed to load library "
    "/export with spaces/install/lib/libcuda_buffer_backend.so. "
    "Make sure that you are calling the PLUGINLIB_EXPORT_CLASS macro in the library code, "
    "and that names are consistent between this macro and your XML. "
    "Error string: Could not load library dlopen error: libcuda.so.1: "
    "cannot open shared object file: No such file or directory, "
    "at /workspace/lyrical_ws/src/rcutils/src/shared_library.c:96"
)


class LoadErrorTests(unittest.TestCase):
    def test_only_optional_host_driver_may_be_missing(self):
        self.assertFalse(MODULE.has_load_errors(MISSING_DRIVER))
        for dependency in ("libcuda_buffer.so", "libcudart.so.12", "libnav2_controller.so"):
            with self.subTest(dependency=dependency):
                self.assertTrue(
                    MODULE.has_load_errors(
                        MISSING_DRIVER.replace("dlopen error: libcuda.so.1:", f"dlopen error: {dependency}:")
                    )
                )

    def test_other_plugins_cannot_use_the_optional_driver_exception(self):
        self.assertTrue(MODULE.has_load_errors(MISSING_DRIVER.replace("backend 'cuda'", "backend 'other'")))
        self.assertTrue(MODULE.has_load_errors(MISSING_DRIVER.replace("/libcuda_buffer_backend.so.", "/libother.so.")))

    def test_real_failure_still_fails_next_to_optional_driver_warning(self):
        for failure in (
            "[controller_server-7] process has died [pid 123, exit code -6]",
            "ModuleNotFoundError: No module named 'rclpy'",
            "Failed to load library /export/lib/libnav2_controller.so",
        ):
            with self.subTest(failure=failure):
                self.assertTrue(MODULE.has_load_errors(MISSING_DRIVER + "\n" + failure))
                self.assertTrue(MODULE.has_load_errors(failure + "\n" + MISSING_DRIVER))


@unittest.skipUnless(hasattr(os, "WNOWAIT"), "Requires Linux non-reaping child observation")
class LaunchCleanupTests(unittest.TestCase):
    def test_exited_leader_still_owns_its_lingering_child(self):
        child_code = (
            "import signal,time; signal.signal(signal.SIGINT, signal.SIG_IGN); "
            "print('ready', flush=True); time.sleep(30)"
        )
        leader_code = (
            "import subprocess,sys; "
            f"child=subprocess.Popen([sys.executable, '-c', {child_code!r}], stdout=subprocess.PIPE); "
            "child.stdout.readline(); print(child.pid, flush=True)"
        )
        process = subprocess.Popen(
            [sys.executable, "-c", leader_code], stdout=subprocess.PIPE, text=True, start_new_session=True
        )
        try:
            child_pid = int(process.stdout.readline())
            deadline = time.monotonic() + 5
            while MODULE.launch_returncode(process) is None and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual(MODULE.launch_returncode(process), 0)
            MODULE.stop_launch(process, timeout=0.1)
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                try:
                    state = Path(f"/proc/{child_pid}/stat").read_text().split(") ", 1)[1].split()[0]
                except FileNotFoundError:
                    return
                if state == "Z":
                    return
                time.sleep(0.01)
            self.fail("Launch descendant survived cleanup after its leader exited")
        finally:
            if process.returncode is None:
                MODULE.stop_launch(process, timeout=0)
            process.stdout.close()

    def test_unresponsive_launch_is_killed_and_reaped(self):
        code = (
            "import signal,time; signal.signal(signal.SIGINT, signal.SIG_IGN); "
            "print('ready', flush=True); time.sleep(30)"
        )
        process = subprocess.Popen(
            [sys.executable, "-c", code], stdout=subprocess.PIPE, text=True, start_new_session=True
        )
        try:
            self.assertEqual(process.stdout.readline().strip(), "ready")
            MODULE.stop_launch(process, timeout=0.05)
            self.assertEqual(process.returncode, -9)
            with self.assertRaises(ChildProcessError):
                os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
        finally:
            if process.returncode is None:
                MODULE.stop_launch(process, timeout=0)
            process.stdout.close()


if __name__ == "__main__":
    unittest.main()
