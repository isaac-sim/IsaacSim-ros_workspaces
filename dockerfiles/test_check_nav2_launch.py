#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Keep the optional host-driver diagnostic distinct from broken Nav2 plugins."""

import importlib.util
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


if __name__ == "__main__":
    unittest.main()
