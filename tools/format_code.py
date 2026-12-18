#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run the repository's pinned formatters on Windows, Linux, and macOS."""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FORMATTER_VERSIONS = {"black": "26.3.1", "isort": "8.0.1", "clang-format": "16.0.6"}
EXTENSIONS = {
    "python": {".py", ".pyi"},
    "cpp": {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".inl"},
}
SKIP_PARTS = {
    ".git",
    ".pixi",
    ".ros",
    ".pytest_cache",
    ".venv",
    ".venv-format",
    "__pycache__",
    "build",
    "build_ws",
    "install",
    "log",
}


def collect_files(paths: list[Path], format_venv: Path) -> dict[str, list[str]]:
    excluded_roots = [format_venv]
    gitmodules = ROOT / ".gitmodules"
    if gitmodules.is_file():
        for line in gitmodules.read_text(encoding="utf-8").splitlines():
            key, separator, value = line.strip().partition("=")
            if separator and key.strip() == "path":
                excluded_roots.append((ROOT / value.strip()).resolve())

    def skipped(path: Path) -> bool:
        resolved = path.resolve()
        relative = resolved.relative_to(ROOT) if resolved.is_relative_to(ROOT) else resolved
        return bool(SKIP_PARTS.intersection(relative.parts)) or any(
            resolved.is_relative_to(excluded) for excluded in excluded_roots
        )

    files: dict[str, list[str]] = {kind: [] for kind in EXTENSIONS}
    seen: set[Path] = set()

    def add(path: Path) -> None:
        if skipped(path):
            return
        resolved = path.resolve()
        if resolved in seen:
            return
        seen.add(resolved)
        for kind, extensions in EXTENSIONS.items():
            if path.suffix in extensions:
                files[kind].append(str(resolved))

    for path in paths:
        if not path.exists():
            raise FileNotFoundError(f"Formatting path does not exist: {path}")
        if skipped(path):
            continue
        if path.is_file():
            add(path)
        else:
            for directory, subdirectories, names in os.walk(path):
                current = Path(directory)
                subdirectories[:] = sorted(name for name in subdirectories if not skipped(current / name))
                for name in sorted(names):
                    add(current / name)
    return files


def ensure_tools(format_venv: Path) -> tuple[Path, Path, dict[str, str]]:
    scripts = format_venv / ("Scripts" if os.name == "nt" else "bin")
    python = scripts / ("python.exe" if os.name == "nt" else "python")
    clang_format = scripts / ("clang-format.exe" if os.name == "nt" else "clang-format")
    environment = os.environ.copy()
    environment.pop("PYTHONHOME", None)
    environment.pop("PYTHONPATH", None)
    environment["PYTHONNOUSERSITE"] = "1"
    requirements = [f"{name}=={version}" for name, version in FORMATTER_VERSIONS.items()]
    version_check = (
        "from importlib.metadata import version; import sys; "
        "raise SystemExit(any(version(name) != expected "
        "for name, expected in (arg.split('==') for arg in sys.argv[1:])))"
    )
    if not (
        python.is_file()
        and clang_format.is_file()
        and subprocess.run(
            [str(python), "-c", version_check, *requirements],
            env=environment,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        ).returncode
        == 0
    ):
        print(f"Installing formatter tools into {format_venv}", flush=True)
        if not python.is_file():
            result = subprocess.run([sys.executable, "-m", "venv", str(format_venv)], env=environment)
            if result.returncode:
                subprocess.run([sys.executable, "-m", "virtualenv", str(format_venv)], env=environment, check=True)
        if subprocess.run(
            [str(python), "-m", "pip", "--version"],
            env=environment,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        ).returncode:
            subprocess.run([str(python), "-m", "ensurepip", "--upgrade"], env=environment, check=True)
        subprocess.run(
            [str(python), "-m", "pip", "install", "--disable-pip-version-check", *requirements],
            env=environment,
            check=True,
        )
    environment["VIRTUAL_ENV"] = str(format_venv)
    environment["PATH"] = str(scripts) + os.pathsep + environment.get("PATH", "")
    return python, clang_format, environment


def batches(files: list[str]):
    """Stay below Windows' command-line limit even for whole-repository runs."""
    batch: list[str] = []
    size = 0
    for filename in files:
        if batch and size + len(filename) + 3 > 24000:
            yield batch
            batch, size = [], 0
        batch.append(filename)
        size += len(filename) + 3
    if batch:
        yield batch


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="report formatting differences without changing files")
    parser.add_argument("paths", nargs="*", type=Path, help="files or directories relative to the repository root")
    args = parser.parse_intermixed_args(argv)
    os.chdir(ROOT)
    format_venv = Path(os.environ.get("FORMAT_VENV", str(ROOT / ".venv-format"))).expanduser().resolve()
    try:
        files = collect_files(args.paths or [Path(".")], format_venv)
        if not any(files.values()):
            print("No supported source files found.")
            return 0
        python, clang_format, environment = ensure_tools(format_venv)
        commands = [
            (
                [
                    str(python),
                    "-m",
                    "isort",
                    *(["--check-only", "--diff"] if args.check else []),
                    "--settings-path",
                    str(ROOT),
                ],
                files["python"],
            ),
            (
                [
                    str(python),
                    "-m",
                    "black",
                    *(["--check", "--diff"] if args.check else []),
                    "--config",
                    str(ROOT / "pyproject.toml"),
                ],
                files["python"],
            ),
            (
                [str(clang_format), *(["--dry-run", "--Werror"] if args.check else ["-i"]), "--style=file"],
                files["cpp"],
            ),
        ]
        status = 0
        for command, targets in commands:
            for batch in batches(targets):
                result = subprocess.run([*command, *batch], env=environment)
                if result.returncode:
                    status = 1
                    if not args.check:
                        return status
        return status
    except (OSError, subprocess.CalledProcessError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
