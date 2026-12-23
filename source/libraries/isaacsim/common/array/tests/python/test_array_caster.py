# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check Array, Device and Dtype conversions through the nanobind casters."""

from __future__ import annotations

import pytest


def test_float16_arrays_round_trip_exactly() -> None:
    """Float16 arrays from NumPy and Warp convert as float16 and keep every bit pattern."""
    import numpy as np
    import warp as wp
    from _array_caster_test import dtype_name, round_trip

    wp.init()
    bits = np.array([0x3C00, 0xC000, 0x0001, 0x7E01, 0xFC00], dtype=np.uint16)
    values = bits.view(np.float16)
    assert dtype_name(values) == "float16"
    result = round_trip(values)
    assert result.dtype == wp.float16
    assert result.numpy().view(np.uint16).tolist() == bits.tolist()
    assert dtype_name(wp.array(values, dtype=wp.float16)) == "float16"


def test_device_caster_accepts_canonical_devices() -> None:
    """Device strings and ordinals convert to their canonical string form."""
    from _array_caster_test import round_trip_device

    assert round_trip_device("cpu") == "cpu"
    assert round_trip_device("cuda") == "cuda:0"
    assert round_trip_device("cuda:3") == "cuda:3"
    assert round_trip_device(-1) == "cpu"
    assert round_trip_device(2) == "cuda:2"


@pytest.mark.parametrize("device", ["cuda:1abc", "cuda: 1", "cuda:+1", "cuda:", "cuda:2147483648", -5, 2**31, True])
def test_device_caster_rejects_malformed_devices(device: object) -> None:
    """Malformed device strings and out-of-range ordinals fail conversion instead of selecting a device."""
    from _array_caster_test import round_trip_device

    with pytest.raises(TypeError):
        round_trip_device(device)


@pytest.mark.parametrize(
    "name",
    [
        "bool",
        "int8",
        "int16",
        "int32",
        "int64",
        "uint8",
        "uint16",
        "uint32",
        "uint64",
        "float16",
        "float32",
        "float64",
    ],
)
def test_dtype_caster_round_trips_warp_scalar_types(name: str) -> None:
    """All supported scalar types survive input and output conversion."""
    import warp as wp
    from _array_caster_test import round_trip_dtype

    dtype = getattr(wp, name)
    assert round_trip_dtype(dtype) is dtype


@pytest.mark.parametrize(
    "value",
    [
        None,
        "float32",
        3,
        type("float32", (), {}),
        type("InvalidName", (), {}),
        type("BadName", (), {"__name__": 1})(),
    ],
)
def test_dtype_caster_rejects_non_warp_types(value: object) -> None:
    """Names alone must not impersonate Warp scalar types."""
    from _array_caster_test import round_trip_dtype

    with pytest.raises(TypeError):
        round_trip_dtype(value)
