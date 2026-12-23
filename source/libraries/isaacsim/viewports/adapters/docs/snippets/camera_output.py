# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Attach the camera of each capture to the frames of an application callback."""

# [start-camera-output]
import numpy as np

pixels = np.zeros((48, 64, 4), np.uint8)

from isaacsim.viewports.adapters import CameraOutput, RendererOutput
from isaacsim.viewports.manager import CameraSnapshot, ViewportFrame

cameras = {1: CameraSnapshot(np.eye(4), np.eye(4), 64, 48)}  # Calibration recorded when each frame was captured.
output = CameraOutput(
    RendererOutput(lambda: ViewportFrame(pixels, 1)),
    lambda frame: cameras.get(frame.frame_id),
)
frame = output.read_frame()  # The callback's frame, with the camera of capture 1.
output.close()  # Also closes the RendererOutput.
# [end-camera-output]

assert frame.camera is not None and frame.camera.width == 64
assert output.closed and output.read_frame() is None
