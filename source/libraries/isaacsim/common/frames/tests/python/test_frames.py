# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Render-output attribute naming and metadata decoding without renderer dependencies."""

import subprocess
import sys

import numpy as np
import pytest
from isaacsim.common.frames import (
    decode_frame_metadata,
    frame_attribute,
    frame_metadata_attribute,
)


def test_frame_import_does_not_load_renderers() -> None:
    """Keep common frame consumers independent of renderer/physics/USD runtimes."""
    subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; import isaacsim.common.frames; "
            "assert not any(m.startswith(('isaacsim.rendering', 'isaacsim.usd', 'pxr')) for m in sys.modules)",
        ],
        check=True,
    )


def test_product_attribute_is_collision_free() -> None:
    """Disambiguate shared RenderVars without lossy path-to-property sanitization."""
    assert frame_attribute("/A/B") != frame_attribute("/A_B")
    with pytest.raises(TypeError):
        frame_attribute()
    with pytest.raises(ValueError, match="absolute"):
        frame_attribute("")


def test_metadata_attribute_and_decoder() -> None:
    """Name the metadata attribute after the frame attribute and decode its identity columns."""
    assert frame_metadata_attribute("/Render/Product") == frame_attribute("/Render/Product") + ":metadata"
    decoded = decode_frame_metadata(np.array([[7, 11, 12, 5]], dtype=np.uint64))
    assert (decoded.generation, decoded.input_ordinal, decoded.output_ordinal, decoded.time) == (7, 11, 12, 5)
    with pytest.raises(ValueError):
        decode_frame_metadata(np.array([[7, 11, 12]], dtype=np.uint64))
