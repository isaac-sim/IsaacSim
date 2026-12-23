# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify URL path handling for standalone URDF export."""

from __future__ import annotations

import pytest
from isaacsim.asset.exporter.urdf.converter.usd_to_urdf import _split_omniverse_url


@pytest.mark.parametrize(
    ("url", "directory", "basename"),
    [
        ("omniverse://server/Robots/robot.usd", "omniverse://server/Robots", "robot.usd"),
        ("omniverse://server/robot.usd", "omniverse://server", "robot.usd"),
        (
            "omniverse://user:password@server:3009/Robots/robot.usd",
            "omniverse://user:password@server:3009/Robots",
            "robot.usd",
        ),
        ("omniverse://server/My%20Robots/robot%20one.usd", "omniverse://server/My%20Robots", "robot%20one.usd"),
        (
            "omniverse://server/Robots/robot.usd?checkpoint=42#revision",
            "omniverse://server/Robots",
            "robot.usd",
        ),
        ("omniverse://server/Robots/", "omniverse://server/Robots", ""),
        ("omniverse://server", "omniverse://server", ""),
    ],
)
def test_split_omniverse_url(url: str, directory: str, basename: str) -> None:
    """Preserve URL authorities and encoding while extracting only path components.

    Args:
        url: Source asset URL.
        directory: Expected parent URL.
        basename: Expected encoded file name.
    """
    assert _split_omniverse_url(url) == (directory, basename)
