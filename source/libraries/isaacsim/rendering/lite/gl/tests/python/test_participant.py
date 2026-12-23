# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Exercise real OpenGL rendering on an orchestration worker."""

import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.rendering import manager
from isaacsim.rendering.lite import gl


def test_selection_capability_reports_unsupported() -> None:
    """Expose the common hook without pretending OpenGL can draw selection outlines."""
    config = manager.RendererConfig()
    config.render_products = ["/Product"]
    config.provider_config = gl.GlConfig()
    renderer = manager.make_renderer(config)
    assert not renderer.supports_selection_outline
    with pytest.raises(StatusError) as caught:
        renderer.set_selection_outline(["/Cube"])
    assert caught.value.code == StatusCode.NOT_SUPPORTED


def test_the_renderer_id_names_the_tier_and_the_renderer() -> None:
    """Export the ID that selects OpenGL, which a sensor participant also uses as its render provider's token."""
    assert gl.RENDERER_ID == "lite.gl"
