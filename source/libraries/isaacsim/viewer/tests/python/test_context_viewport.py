# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Attached viewers report malformed context viewport frames."""

import numpy as np
import pytest
from cameras import PRODUCT, define_camera
from isaacsim.client.prims import Prim
from isaacsim.common.frames import frame_attribute
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports.adapters import RenderProductSource, Viewport


def test_corrupt_frame_is_reported_instead_of_waiting() -> None:
    """Malformed buffer attributes fail capture promptly instead of looking like an unpublished frame."""
    simulation = pytest.importorskip("isaacsim.context.local")
    stage = simulation.make_local_context()
    stage.create()
    define_camera(stage)
    stage.finalize()
    try:
        attribute = frame_attribute("/Render/ViewportProduct")
        Prim(stage, "/Render/ViewportProduct/LdrColor").create_attribute(attribute, "int64[]")
        stage.write("/Render/ViewportProduct/LdrColor", attribute, np.asarray([[1, 2, 3]], dtype=np.int64))
        with (
            Viewport(RenderProductSource(stage, PRODUCT)) as viewport,
            Viewer(viewport, ViewerConfig(desktop=False)) as viewer,
        ):
            with pytest.raises(RuntimeError, match="runtime frame"):
                viewer.read_frame(timeout=2)
    finally:
        stage.close()
