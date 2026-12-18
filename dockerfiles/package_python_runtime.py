#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Export the build's Python runtime alongside a relocatable ROS underlay.

Run with the build virtual environment's interpreter. The Ubuntu Python runtime
discovers its standard library relative to its executable and its third-party
modules in dist-packages. ROS packages retain their colcon-managed site-packages
directory, which is added to PYTHONPATH when the workspace is sourced.
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import sysconfig
from pathlib import Path


def rewrite_entry_points(install_root: Path, version: str) -> None:
    """Select the bundled interpreter while preserving interpreter arguments."""
    python_shebang = re.compile(
        rb"^#!(?:/\S*/python(?:3(?:\.\d+)?)?|/usr/bin/env(?:\s+-S)?\s+python(?:3(?:\.\d+)?)?)"
        rb"(?P<args>[ \t][^\r\n]*)?\r?\n$"
    )
    for path in install_root.rglob("*"):
        if path.is_symlink() or not path.is_file():
            continue
        with path.open("rb") as stream:
            first_line = stream.readline(4096)
            match = python_shebang.fullmatch(first_line)
            if match is None:
                continue
            remainder = stream.read()
        arguments = (match.group("args") or b"").strip()
        interpreter = f"python{version}".encode()
        shebang = b"#!/usr/bin/env "
        if arguments:
            shebang += b"-S " + interpreter + b" " + arguments
        else:
            shebang += interpreter
        path.write_bytes(shebang + b"\n" + remainder)


def configure_shell_launchers(underlay: Path, overlay: Path, version: str) -> None:
    """Pin Python children of installed shell entry points to the exported runtime."""
    dashboard = overlay / "greenwave_monitor/lib/greenwave_monitor/ncurses_dashboard"
    for path in (dashboard, underlay / "bin/fastdds", underlay / "bin/ros-discovery"):
        source = path.read_text()
        # These are released scripts with known command lines. Fail the export
        # if upstream changes how one of them invokes its Python child.
        if path == dashboard:
            arguments = r"-m[ \t]+greenwave_monitor\.ncurses_frontend"
        else:
            arguments = re.escape('"$dir/../tools/fastdds/fastdds.py"')
            # Preserve spaces, glob characters and empty arguments from the CLI.
            source = source.replace(" ${@}\n", ' "$@"\n')
        source, count = re.subn(
            rf"^([ \t]*(?:exec[ \t]+)?)(?:python3|python{re.escape(version)})(?=[ \t]+{arguments}(?:[ \t]|$))",
            rf"\g<1>python{version}",
            source,
            flags=re.MULTILINE,
        )
        if count != 1:
            raise ValueError(f"{path}: expected one invocation of the Python entry point, found {count}")
        if path == dashboard:
            # The pinned launcher's cleanup calls exit 0, masking Python failures.
            source = source.replace("\n\texit 0\n}", '\n\texit "$1"\n}')
            traps = """trap 'cleanup "$?"' EXIT
trap 'exit 130' SIGINT
trap 'exit 143' SIGTERM"""
            source = source.replace("trap cleanup SIGINT SIGTERM EXIT", traps)
            if source.count('\n\texit "$1"\n}') != 1 or source.count(traps) != 1:
                raise ValueError(f"{path}: unrecognized cleanup trap")
        path.write_text(source)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("underlay", type=Path)
    parser.add_argument("overlay", type=Path)
    args = parser.parse_args()
    if sys.version_info[:2] != (3, 12):
        parser.error("the Lyrical export must be packaged with its build's Python 3.12 interpreter")
    if sys.prefix == sys.base_prefix:
        parser.error("run this helper with the build virtual environment's interpreter")
    for root in (args.underlay, args.overlay):
        if not root.is_dir():
            parser.error(f"missing install tree: {root}")

    for tool in ("readelf", "patchelf"):
        if shutil.which(tool) is None:
            parser.error(f"the build image must provide {tool} to package private Python libraries")

    version = "3.12"
    runtime_lib = args.underlay / "lib" / f"python{version}"
    runtime_bin = args.underlay / "bin" / f"python{version}"
    runtime_bin.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(Path(sys._base_executable).resolve(), runtime_bin)
    # Keep libpython private: placing it on the sourced workspace's global
    # LD_LIBRARY_PATH can override Isaac Sim's own Python library at startup.
    shared_library = Path(sysconfig.get_config_var("LIBDIR")) / sysconfig.get_config_var("LDLIBRARY")
    shared_target = shared_library.resolve(strict=True)
    # Dereference links so the export does not depend on /etc/python3.12 or
    # /usr/lib/python3.12 from the build container.
    shutil.copytree(sysconfig.get_path("stdlib"), runtime_lib, dirs_exist_ok=True)
    for source in {sysconfig.get_path("purelib"), sysconfig.get_path("platlib")}:
        shutil.copytree(source, runtime_lib / "dist-packages", dirs_exist_ok=True)

    configure_shell_launchers(args.underlay, args.overlay, version)

    for root in (args.underlay, args.overlay):
        # The two install trees are renamed independently when exported, so
        # consumers must never rely on an RPATH crossing between their roots.
        shared_directory = root / "lib" / f"python{version}" / "runtime"
        shared_directory.mkdir(parents=True, exist_ok=True)
        shutil.copy2(shared_target, shared_directory / shared_target.name)
        rewrite_entry_points(root, version)
        for path in root.rglob("*"):
            if path.is_symlink() or not path.is_file():
                continue
            with path.open("rb") as stream:
                if stream.read(4) != b"\x7fELF":
                    continue
            dynamic = subprocess.check_output(["readelf", "-d", str(path)], text=True)
            if f"Shared library: [{shared_target.name}]" not in dynamic:
                continue
            # Each direct consumer gets its own relative search path, including
            # generated message libraries in the overlay's isolated installs.
            private_path = "$ORIGIN/" + os.path.relpath(shared_directory, path.parent)
            current = subprocess.check_output(["patchelf", "--print-rpath", str(path)], text=True).strip()
            entries = current.split(":") if current else []
            if private_path not in entries:
                entries.append(private_path)
                subprocess.run(["patchelf", "--set-rpath", ":".join(entries), str(path)], check=True)


if __name__ == "__main__":
    main()
