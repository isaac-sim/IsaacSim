# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Describe a calibrated frame for transport, restore it, and convert its pixels for encoding."""

# [start-frames]
import numpy as np
from isaacsim.viewports.manager import CameraSnapshot, ViewportFrame, to_rgba8

camera = CameraSnapshot(view=np.eye(4), projection=np.eye(4), width=64, height=48)
frame = ViewportFrame(
    pixels=np.zeros((48, 64, 3), np.float32), frame_id=7, camera=camera, source="camera", generation=1
)

# Send the metadata beside the pixels; 64-bit identities are decimal strings.
metadata = frame.metadata()
received = ViewportFrame.from_metadata(frame.read_pixels(), metadata)
rgba = to_rgba8(received.read_pixels())
# [end-frames]

assert metadata["sequence"] == "7"
assert received.camera == camera and received.capture_id == 7
assert rgba.shape == (48, 64, 4) and rgba[0, 0, 3] == 255
