#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Safely remove generated Lyrical workspace build artifacts."""

from __future__ import annotations

import shutil
import sys
from pathlib import Path

from bootstrap_ros import (
    WORKSPACE_ROOT,
    BootstrapError,
    invalidate_workspace_overlay,
    managed_path_redirect_kind,
)


def _remove_generated_path(path: Path) -> None:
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


def main() -> int:
    try:
        # Revoke readiness before touching the install tree so interrupted
        # cleanup can never advertise a partially removed overlay.
        install_root = WORKSPACE_ROOT / "install"
        if managed_path_redirect_kind(install_root) is not None:
            # Removing the redirect itself revokes readiness without following
            # it and deleting a marker in an unrelated target directory.
            _remove_generated_path(install_root)
        else:
            invalidate_workspace_overlay()
        for name in ("build", "install", "log"):
            _remove_generated_path(WORKSPACE_ROOT / name)
    except (BootstrapError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
