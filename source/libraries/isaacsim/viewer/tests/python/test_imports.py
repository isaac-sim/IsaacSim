# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Keep viewer imports independent of full application orchestration."""

import os
import subprocess
import sys


def test_viewer_import_does_not_load_application_orchestration() -> None:
    """The standalone facade loads without a renderer, the full application host, or the picking adapter."""
    # Host impl module names are pinned on purpose: service holds the full AppHost, renderer_picking the picking
    # adapter, and stage_access the stage readers viewer.py imports lazily. Renaming one of them in
    # isaacsim.application.host must update this test.
    script = """
import sys
from isaacsim.viewer import Viewer, ViewerConfig
assert Viewer.__module__ == 'isaacsim.viewer.impl.viewer'
assert ViewerConfig.__module__ == 'isaacsim.viewer.impl.config'
assert 'isaacsim.application.host.impl.service' not in sys.modules
assert 'isaacsim.application.host.impl.renderer_picking' not in sys.modules
assert 'isaacsim.application.host.impl.stage_access' not in sys.modules
assert not any(name.startswith('isaacsim.rendering') for name in sys.modules)
"""
    result = subprocess.run(
        [sys.executable, "-c", script],
        env={**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)},
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
