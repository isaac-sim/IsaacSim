# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Runtime buffers through client prim operations."""

import numpy as np


def test_client_prims_read_and_write_buffers() -> None:
    """Client prim operations use the ordinary context buffer values."""
    from isaacsim.client.prims import Prim, Xform
    from isaacsim.context.local import make_local_context

    context = make_local_context()
    context.create()
    Xform.define(context, "/Output")
    context.finalize()
    try:
        output = Prim(context, "/Output")
        sample = np.ones((1, 2, 3), dtype=np.float32)
        output.set_attribute_values("image", (sample,))
        values = output.get_attribute_values("image")
        assert isinstance(values, tuple)
        output.set_attribute_values("image", values)
        received = output.get_attribute_values("image")[0]
        np.testing.assert_array_equal(received.numpy(), sample)
    finally:
        context.close()
