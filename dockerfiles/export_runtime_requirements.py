#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Record native Ubuntu packages required by relocated ROS install trees.

Run after sourcing the underlay and overlay, so ldd resolves their libraries.
Libraries inside either export are already bundled. External dependencies must
be supplied by Debian packages; missing dependencies fail the build. NVIDIA
driver libraries remain the host driver's responsibility.

Scan ordinary ROS executables/libraries/plugins and Python extension modules.
Private PyQt5 wheel libraries are resolved through their consumers, with Qt
platform and standard widget image/icon plugins included explicitly. Optional
vendored QML, SQL, multimedia and Qt add-on plugins are not Nav2/rqt runtime
roots; some require separately distributed Qt modules absent from the wheel.
"""

import argparse
import re
import shlex
import shutil
import subprocess
from pathlib import Path

PACKAGE_NAME = re.compile(r"[a-z0-9][a-z0-9+.-]*(?::[a-z0-9][a-z0-9-]*)?")
DRIVER_LIBRARY = re.compile(r"lib(?:cuda\.|nvidia|nvoptix|GLX_nvidia|EGL_nvidia|GLESv[12]_nvidia)")


def is_runtime_root(path: Path) -> bool:
    parts = path.parts
    for index in range(len(parts) - 2):
        if parts[index : index + 2] != ("PyQt5", "Qt5"):
            continue
        relative = parts[index + 2 :]
        if relative[0] in ("lib", "qml"):
            return False
        if relative[0] == "plugins":
            if len(relative) < 3:
                return False
            if relative[1] == "platforms":
                return True
            if relative[1] == "iconengines":
                return path.name == "libqsvgicon.so"
            if relative[1] == "imageformats":
                return path.name in {
                    "libqgif.so",
                    "libqicns.so",
                    "libqico.so",
                    "libqjpeg.so",
                    "libqsvg.so",
                    "libqtga.so",
                    "libqtiff.so",
                    "libqwbmp.so",
                    "libqwebp.so",
                }
            return False
    return True


def is_driver_package(package: str) -> bool:
    name = package.split(":", 1)[0]
    return name == "libcuda1" or name.startswith(
        (
            "nvidia-driver",
            "nvidia-dkms",
            "nvidia-kernel",
            "nvidia-utils",
            "nvidia-compute-utils",
            "nvidia-headless",
            "nvidia-open",
            "nvidia-firmware",
            "libnvidia-",
            "libcuda1-",
            "cuda-drivers",
            "linux-modules-nvidia",
        )
    )


def package_owners(path: Path) -> set[str]:
    """Handle both canonical and pre-usrmerge paths in dpkg's file database."""
    candidates = {str(path), str(path.resolve())}
    for candidate in tuple(candidates):
        if candidate.startswith(("/lib/", "/lib64/", "/bin/", "/sbin/")):
            candidates.add("/usr" + candidate)
        elif candidate.startswith(("/usr/lib/", "/usr/lib64/", "/usr/bin/", "/usr/sbin/")):
            candidates.add(candidate[4:])
    for candidate in sorted(candidates):
        result = subprocess.run(["dpkg-query", "-S", "--", candidate], capture_output=True, text=True, check=False)
        owners = set()
        for line in result.stdout.splitlines():
            owner, separator, owned_path = line.rpartition(": ")
            if separator and owned_path == candidate:
                owners.update(name for name in owner.split(", ") if PACKAGE_NAME.fullmatch(name))
        if owners:
            return owners
    raise RuntimeError(f"External runtime file has no Debian package owner: {path}")


class DependencyScanner:
    def __init__(self, roots: list[Path]):
        self.roots = [root.resolve() for root in roots]
        # Colcon's initial setup utility runs before the bundled interpreter's
        # bin directory has been added to PATH.
        self.packages: set[str] = {"python3"}
        self.external_files: set[Path] = set()
        self.scanned_files: set[Path] = set()
        self.qt_versions: set[str] = set()
        self.bundled_names: set[str] = set()
        self.pending_dependencies: list[tuple[str, Path]] = []
        self.loader_contexts: list[tuple[set[Path], dict[str, Path]]] = []

    def add_external(self, path: Path) -> None:
        resolved = path.resolve()
        if any(resolved.is_relative_to(root) for root in self.roots) or resolved in self.external_files:
            return
        self.external_files.add(resolved)
        self.packages.update(package for package in package_owners(path) if not is_driver_package(package))

    def scan(self, path: Path) -> None:
        resolved = path.resolve()
        if resolved in self.scanned_files:
            return
        self.scanned_files.add(resolved)
        result = subprocess.run(["ldd", str(path)], capture_output=True, text=True, check=False)
        output = result.stdout + result.stderr
        if result.returncode and ("not a dynamic executable" in output or "statically linked" in output):
            return
        if result.returncode:
            raise RuntimeError(f"Cannot inspect runtime dependencies of {path}:\n{output}")
        context_files = {resolved}
        context_dependencies = {}
        fully_resolved = True
        for line in result.stdout.splitlines():
            if "=>" in line:
                name, location = (part.strip() for part in line.split("=>", 1))
                if DRIVER_LIBRARY.match(name):
                    continue
                if location == "not found":
                    if name in self.bundled_names:
                        self.pending_dependencies.append((name, resolved))
                        fully_resolved = False
                        continue
                    raise RuntimeError(f"Unresolved runtime dependency {name} required by {path}")
                location = location.rsplit(" (", 1)[0].strip()
                dependency = Path(location).resolve()
                if any(dependency.is_relative_to(root) for root in self.roots):
                    context_files.add(dependency)
                    context_dependencies[name] = dependency
                match = re.match(r"libQt([56])(?:Gui|Widgets)\.", name)
                if match and not any(Path(location).resolve().is_relative_to(root) for root in self.roots):
                    self.qt_versions.add(match[1])
            else:
                location = line.strip().rsplit(" (", 1)[0]
            if location.startswith("/"):
                self.add_external(Path(location))
        if fully_resolved:
            self.loader_contexts.append((context_files, context_dependencies))

    def validate_bundled_dependencies(self) -> None:
        # Wheel helper libraries can rely on the importing extension's inherited
        # RPATH (NumPy is one example). Their direct ldd result is insufficient:
        # require a loader context that resolves both the helper and its missing
        # dependency, not merely a matching filename somewhere in the export.
        for name, requester in self.pending_dependencies:
            if not any(requester in files and name in dependencies for files, dependencies in self.loader_contexts):
                raise RuntimeError(f"Unresolved bundled runtime dependency {name} required by {requester}")

    def scan_plugin_directory(self, pattern: str) -> int:
        count = 0
        for plugin in Path("/usr/lib").glob(pattern):
            if plugin.is_file():
                self.add_external(plugin)
                self.scan(plugin)
                count += 1
        return count

    def collect(self) -> set[str]:
        controller_graph = False
        elf_files = []
        for root in self.roots:
            for path in root.rglob("*"):
                if not path.is_file():
                    continue
                if path.name == "view_controller_chains.py" and path.parent.parent.name == "ros2controlcli":
                    controller_graph = True
                with path.open("rb") as stream:
                    if stream.read(4) == b"\x7fELF":
                        if path.is_symlink() and path.readlink().is_absolute():
                            raise RuntimeError(f"Absolute ELF symlink is not relocatable: {path}")
                        if not any(path.resolve().is_relative_to(install_root) for install_root in self.roots):
                            raise RuntimeError(f"ELF symlink escapes the exported install trees: {path}")
                        elf_files.append(path)

        if not elf_files:
            raise RuntimeError("No ELF runtime files found; check the install trees")
        self.bundled_names = {path.name for path in elf_files}
        for path in elf_files:
            if is_runtime_root(path):
                self.scan(path)

        # These providers are loaded dynamically and are absent from ldd output.
        for version in sorted(self.qt_versions):
            count = self.scan_plugin_directory(f"*/qt{version}/plugins/platforms/*.so")
            count += self.scan_plugin_directory(f"qt{version}/plugins/platforms/*.so")
            if not count:
                raise RuntimeError(f"System Qt {version} GUI libraries require their platform plugins")
        if controller_graph:
            dot = shutil.which("dot")
            if dot is None:
                raise RuntimeError("ros2 control view_controller_chains requires the Ubuntu graphviz package (dot)")
            self.add_external(Path(dot))
            self.scan(Path(dot))
            self.scan_plugin_directory("*/graphviz/libgvplugin*.so*")
            self.scan_plugin_directory("graphviz/libgvplugin*.so*")
        self.validate_bundled_dependencies()
        return self.packages


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("underlay", type=Path)
    parser.add_argument("overlay", type=Path)
    args = parser.parse_args()
    roots = [args.underlay, args.overlay]
    for root in roots:
        if not root.is_dir():
            parser.error(f"missing install tree: {root}")
    os_release = {}
    for line in Path("/etc/os-release").read_text().splitlines():
        if "=" in line and not line.startswith("#"):
            key, value = line.split("=", 1)
            os_release[key] = shlex.split(value)[0]
    if os_release.get("ID") != "ubuntu":
        parser.error("this export supports Ubuntu runtime packages only")
    architecture = subprocess.check_output(["dpkg", "--print-architecture"], text=True).strip()
    packages = DependencyScanner(roots).collect()
    (args.underlay / "runtime-apt-packages.txt").write_text("".join(package + "\n" for package in sorted(packages)))
    platform = {
        "RUNTIME_OS_ID": os_release["ID"],
        "RUNTIME_OS_VERSION": os_release["VERSION_ID"],
        "RUNTIME_ARCH": architecture,
    }
    (args.underlay / "runtime-platform.env").write_text(
        "".join(f"{name}={shlex.quote(value)}\n" for name, value in platform.items())
    )
    installer = args.underlay / "install_runtime_dependencies.sh"
    shutil.copyfile(Path(__file__).with_name(installer.name), installer)
    installer.chmod(0o755)
    print(f"Recorded {len(packages)} native runtime packages; run {installer} on the matching Ubuntu host")


if __name__ == "__main__":
    main()
