# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Keep the basic application host independent of optional simulation adapters."""

import ast
import os
import subprocess
import sys
from pathlib import Path

import isaacsim.application.host as host


def test_host_type_stub_matches_public_exports() -> None:
    """Installed type stubs expose every lazy export to editors and type checkers."""
    stub = Path(host.__file__).with_suffix(".pyi")
    names = {
        alias.asname
        for statement in ast.parse(stub.read_text()).body
        if isinstance(statement, ast.ImportFrom)
        for alias in statement.names
    }
    assert names == set(host.__all__)


def test_host_exports_load_on_demand() -> None:
    """Host exports load only when requested and retain their identity."""
    script = """
import sys
import isaacsim.application.host as host
assert 'ApplicationHost' in dir(host)
assert 'AppHost' in dir(host)
assert 'isaacsim.application.host.impl.service' not in sys.modules
first = host.ApplicationHost
assert first is host.ApplicationHost
for name in host.__all__:
    assert getattr(host, name) is getattr(host, name), name
assert 'isaacsim.application.host.impl.service' in sys.modules
try:
    host.unknown_component
except AttributeError:
    pass
else:
    raise AssertionError('Unknown exports must raise AttributeError')
"""
    result = subprocess.run(
        [sys.executable, "-c", script],
        env={**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)},
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
