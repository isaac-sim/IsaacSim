# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Read a render product's output from a context through its frame attribute."""

import numpy as np
from isaacsim.common.frames import decode_frame_metadata, frame_attribute
from isaacsim.context.usd import Backend, make_usd_context

# Stand in for a renderer: publish one 3x4 RGBA frame for the product on its RenderVar.
context = make_usd_context(Backend.OVSTAGE)
context.create_from_string(
    '#usda 1.0\n(upAxis = "Z"; metersPerUnit = 1; kilogramsPerUnit = 1)\n'
    'def Scope "Render" {\n'
    ' def RenderProduct "Product" {\n  rel orderedVars = [</Render/Vars/LdrColor>]\n  int2 resolution = (4, 3)\n }\n'
    ' def Scope "Vars" {\n  def RenderVar "LdrColor" {\n   string sourceName = "LdrColor"\n  }\n }\n'
    "}\n"
)
published = np.arange(3 * 4 * 4, dtype=np.uint8).reshape(1, 3, 4, 4)
context.write(
    "/Render/Vars/LdrColor",
    frame_attribute("/Render/Product"),
    (
        np.asarray([[7, 1, 5, 0]], dtype=np.uint64),
        published,
        np.zeros((1, 0), np.uint8),
        np.zeros((1, 0), np.uint64),
    ),
)

# [start-read]
from isaacsim.common.frames import frame_attribute

metadata, pixels, error, image_reference = context.read(
    "/Render/Vars/LdrColor",
    frame_attribute("/Render/Product"),
)
# Every array has a leading dimension for the selected prims.
image = pixels.numpy()[0]
# [end-read]

assert image.shape == (3, 4, 4)
assert np.array_equal(image, published[0])
assert error.numpy().size == 0
assert decode_frame_metadata(metadata).output_ordinal == 5
context.close()
