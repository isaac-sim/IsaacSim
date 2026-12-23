# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Capture reads retain immutable numeric storage without intermediate Warp arrays."""

import numpy as np
import pytest
from isaacsim.common.exceptions import StatusError
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.viewports.authoring import read_capture_value


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
def test_capture_values_keep_shape_type_and_storage(backend: Backend) -> None:
    """Retain captured vectors across writes and reject missing attributes.

    Args:
        backend: Stage implementation under test.
    """
    stage = make_usd_context(backend)
    stage.create()
    stage.define_prim(["/Object"], "Xform")
    for name, kind, value in [
        ("offset", "double3", np.array([[1, 2, 3]], dtype=np.float64)),
        ("count", "int", np.array([7], dtype=np.int32)),
        ("label", "string", ["camera"]),
    ]:
        stage.create_prim_attribute(["/Object"], name, kind)
        stage.write(["/Object"], name, value)
    if backend == Backend.OPENUSD:
        stage.create_prim_attribute(["/Object"], "tags", "string[]")
        stage.write(["/Object"], "tags", [["color", "depth"]])
        assert read_capture_value(stage, "/Object", "tags") == ["color", "depth"]
    values = read_capture_value(stage, "/Object", "offset")
    assert isinstance(values, np.ndarray)
    assert values.shape == (3,)
    assert values.dtype == np.float64
    assert not values.flags.writeable
    assert read_capture_value(stage, "/Object", "count") == 7
    assert read_capture_value(stage, "/Object", "label") == "camera"
    with pytest.raises(ValueError):
        values[0] = 100
    stage.write(["/Object"], "offset", np.array([[4, 5, 6]], dtype=np.float64))
    np.testing.assert_array_equal(values, [1, 2, 3])
    np.testing.assert_array_equal(read_capture_value(stage, "/Object", "offset"), [4, 5, 6])
    with pytest.raises(StatusError):
        read_capture_value(stage, "/Object", "missing")
    with pytest.raises(StatusError):
        read_capture_value(stage, "/missing", "offset")


def test_multi_array_values_read_as_a_tuple_of_read_only_rows() -> None:
    """A multi-array attribute reads back as the prim's row of each array, each read-only on the CPU."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    stage.define_prim(["/Object"], "Xform")
    stage.write(["/Object"], "multi", (np.array([[1.0, 2.0]]), np.array([[3, 4, 5]], dtype=np.int32)))
    first, second = read_capture_value(stage, "/Object", "multi")
    np.testing.assert_array_equal(first, [1.0, 2.0])
    np.testing.assert_array_equal(second, [3, 4, 5])
    assert second.dtype == np.int32
    assert not first.flags.writeable and not second.flags.writeable
