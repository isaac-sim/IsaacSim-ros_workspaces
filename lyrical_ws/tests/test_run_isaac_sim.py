# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the Unix Pixi launcher contract without starting Kit."""

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

LAUNCHER = Path(__file__).resolve().parents[1] / "scripts" / "run_isaac_sim.sh"
BRIDGE_FLAG = "--/isaac/startup/ros_bridge_extension=isaacsim.ros2.bridge"


class IsaacSimLauncherTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="pixi launcher ")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.prefix = self.root / "pixi environment"
        self.install = self.root / "Isaac Sim"
        self.kit_python_lib = self.install / "kit" / "python" / "lib"
        self.install.mkdir()
        for name in ("isaac-sim.sh", "isaac-sim.streaming.sh"):
            executable = self.install / name
            executable.write_text(
                f"#!{sys.executable}\n"
                "import json, os, sys\n"
                "print(json.dumps({'launcher': os.path.basename(sys.argv[0]), "
                "'args': sys.argv[1:], 'library_path': os.environ.get('LD_LIBRARY_PATH'), "
                "'rmw': os.environ.get('RMW_IMPLEMENTATION')}))\n"
                "sys.exit(int(os.environ.get('LAUNCHER_EXIT_CODE', '0')))\n"
            )
            executable.chmod(0o755)
        self.env = dict(os.environ)
        self.env.pop("LD_LIBRARY_PATH", None)
        self.env.pop("LD_PRELOAD", None)
        self.env.update(
            CONDA_PREFIX=str(self.prefix),
            isaac_sim_package_path=str(self.install),
            RMW_IMPLEMENTATION="rmw_zenoh_cpp",
        )

    def run_launcher(self, *args):
        return subprocess.run(
            ["bash", str(LAUNCHER), *args],
            env=self.env,
            text=True,
            capture_output=True,
        )

    def test_both_modes_forward_arguments_and_paths_with_spaces(self):
        arguments = ["--no-window", "--/test/value=two words", "literal;$value"]
        for mode, executable in (
            ("sim", "isaac-sim.sh"),
            ("headless", "isaac-sim.streaming.sh"),
        ):
            with self.subTest(mode=mode):
                result = self.run_launcher(mode, *arguments)
                self.assertEqual(result.returncode, 0, result.stderr)
                output = json.loads(result.stdout)
                self.assertEqual(output["launcher"], executable)
                self.assertEqual(output["args"], [BRIDGE_FLAG, *arguments])
                self.assertEqual(output["library_path"], f"{self.kit_python_lib}:{self.prefix}/lib")
                self.assertEqual(output["rmw"], "rmw_zenoh_cpp")

    def test_existing_overlay_order_is_preserved(self):
        self.env["LD_LIBRARY_PATH"] = "/overlay/lib:/another workspace/lib"
        result = self.run_launcher("sim")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            json.loads(result.stdout)["library_path"],
            f"{self.kit_python_lib}:/overlay/lib:/another workspace/lib:{self.prefix}/lib",
        )

    def test_existing_pixi_path_is_not_duplicated(self):
        value = f"/overlay/lib:{self.prefix}/lib:/other/lib"
        self.env["LD_LIBRARY_PATH"] = value
        result = self.run_launcher("sim")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout)["library_path"], f"{self.kit_python_lib}:{value}")

    def test_empty_library_path_does_not_add_current_directory(self):
        self.env["LD_LIBRARY_PATH"] = ""
        result = self.run_launcher("sim")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            json.loads(result.stdout)["library_path"].split(":"),
            [str(self.kit_python_lib), str(self.prefix / "lib")],
        )

    def test_kit_python_wins_over_existing_conda_path(self):
        self.env["LD_LIBRARY_PATH"] = f"{self.prefix}/lib::{self.kit_python_lib}:/overlay/lib:"
        result = self.run_launcher("sim")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            json.loads(result.stdout)["library_path"].split(":"),
            [str(self.kit_python_lib), str(self.prefix / "lib"), "/overlay/lib"],
        )

    def test_launcher_failure_is_returned(self):
        self.env["LAUNCHER_EXIT_CODE"] = "17"
        self.assertEqual(self.run_launcher("headless").returncode, 17)

    def test_missing_environment_and_bad_mode_fail_before_launch(self):
        for variable in ("CONDA_PREFIX", "isaac_sim_package_path"):
            with self.subTest(variable=variable):
                value = self.env.pop(variable)
                result = self.run_launcher("sim")
                self.env[variable] = value
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(variable, result.stderr)
                self.assertEqual(result.stdout, "")
        result = self.run_launcher("unknown")
        self.assertEqual(result.returncode, 2)
        self.assertIn("Usage:", result.stderr)


if __name__ == "__main__":
    unittest.main()
