# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Encode RGBA pixels as a browser image on the CPU and, when nvJPEG is available, on the GPU."""

# [start-cpu]
import numpy as np
from isaacsim.viewports.presentation import FrameEncoder

encoder = FrameEncoder("auto", quality=90)
payload, codec = encoder.encode(np.zeros((720, 1280, 4), np.uint8))
print(codec)  # jpeg
encoder.close()
# [end-cpu]

assert codec == "jpeg" and bytes(payload[:2]) == b"\xff\xd8", "Expected a JPEG payload"

# [start-nvjpeg]
from isaacsim.viewports.presentation import FrameEncoder, load_nvjpeg_encoder

nvjpeg, reason = load_nvjpeg_encoder(quality=90, device=0)
encoder = FrameEncoder.from_provider(
    nvjpeg.encode if nvjpeg else None,
    reason,
    close=nvjpeg.close if nvjpeg else None,
)
# [end-nvjpeg]

payload, codec = encoder.encode(np.zeros((720, 1280, 4), np.uint8))
print(f"nvJPEG {'loaded' if nvjpeg else 'unavailable: ' + str(reason)}; encoded {codec}")
if nvjpeg:
    assert codec == "jpeg" and bytes(payload[:2]) == b"\xff\xd8", "Expected an nvJPEG payload"
else:
    assert reason and codec == "png" and bytes(payload[:8]) == b"\x89PNG\r\n\x1a\n", "Expected the PNG fallback"
encoder.close()
