# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Shared render-output attribute convention."""

from isaacsim.common.frames.bindings._bindings import (
    FrameMetadata,
    decode_frame_metadata,
    frame_attribute,
    frame_metadata_attribute,
)

__all__ = [
    "FrameMetadata",
    "decode_frame_metadata",
    "frame_attribute",
    "frame_metadata_attribute",
]
