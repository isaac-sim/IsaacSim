# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate nested native package discovery in example subprocesses."""

import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from test_examples_runner import core


@pytest.mark.parametrize("installed", [False, True], ids=["developer", "installed"])
def test_cmeel_packages_are_importable(tmp_path: Path, installed: bool) -> None:
    """Expose nested packages with installed dependencies before the runtime.

    Args:
        tmp_path: Isolated dependency trees.
        installed: Include an installed dependency directory ahead of the runtime.
    """
    runtime = tmp_path / "runtime"
    dependencies = tmp_path / "dependencies"
    for prefix in (runtime, dependencies):
        nested = prefix / f"cmeel.prefix/lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages"
        nested.mkdir(parents=True)
        (nested / "cmeel_example_probe.py").write_text(f"SOURCE = {prefix.name!r}\n", encoding="utf-8")
    example = SimpleNamespace(run=SimpleNamespace(adapter="python"), build=SimpleNamespace(adapter="none"))
    with patch.dict(os.environ, {"PYTHONPATH": str(runtime)}):
        environment = core.build._create_runtime_environment(
            example, tmp_path / "build", dependencies if installed else None
        )
    completed = subprocess.run(
        [sys.executable, "-S", "-c", "import cmeel_example_probe; print(cmeel_example_probe.SOURCE)"],
        env=environment,
        cwd=tmp_path,
        capture_output=True,
        text=True,
        check=True,
    )
    assert completed.stdout.strip() == ("dependencies" if installed else "runtime")
