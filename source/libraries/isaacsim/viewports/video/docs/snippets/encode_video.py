# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Encode viewport captures as VP8 video frames without a WebRTC session."""

# [start-encode]
import numpy as np
from isaacsim.viewports.manager import ViewportFrame
from isaacsim.viewports.video import VideoEncoder

encoder = VideoEncoder(max_fps=30, encoder="cpu")
codec = encoder.select_codec(width=128, height=96)  # "vp8"; "auto" prefers NVENC H.264.
pixels = np.zeros((96, 128, 4), np.uint8)
first = encoder.encode(ViewportFrame(pixels, 1), timestamp=0)  # The first frame is a keyframe.
second = encoder.encode(ViewportFrame(pixels, 2), timestamp=3000)  # 1/30 s later on the 90 kHz clock.
print(encoder.statistics())  # {'codec': 'vp8', 'encoder': 'vp8', ...}
# [end-encode]

# RFC 6386: a VP8 keyframe has a clear low bit in its frame tag and a 9d 01 2a start code.
assert codec == "vp8" and first[0] & 1 == 0 and first[3:6] == b"\x9d\x01\x2a", "Expected a VP8 keyframe"
assert second[0] & 1 == 1, "Expected a VP8 delta frame"
