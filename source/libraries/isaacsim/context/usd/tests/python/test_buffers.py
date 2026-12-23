# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Ordinary multi-array attributes retain CPU and CUDA allocations."""

import threading
import time

import isaacsim_test
import numpy as np
import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim_test import SIMULATION_STAGE_HEADER


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_arrays_retain_storage_after_replacement_and_close(device: str) -> None:
    """Keep a read array's allocation alive after the writer drops it, the value is replaced and the stage closes."""
    import gc

    import warp as wp

    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA is unavailable")
    expected = np.arange(12, dtype=np.float32).reshape(1, 3, 4)
    data = wp.array(expected, device=device)
    pointer = data.ptr
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Output" {}')
    try:
        stage.write("/Output", "image", (data,))
        del data
        gc.collect()
        values = stage.read("/Output", "image")
        assert isinstance(values, tuple)
        stage.write("/Output", "image", values)
        del values
        held = stage.read("/Output", "image")[0]
        assert held.ptr == pointer
        stage.write("/Output", "image", (wp.zeros((1, 2, 2), device=device),))
        current = stage.read("/Output", "image")[0]
        assert current.shape == (1, 2, 2)
    finally:
        stage.close()
    gc.collect()
    np.testing.assert_array_equal(held.numpy(), expected)


def test_multi_arrays_validate_batch_size_and_preserve_path_order() -> None:
    """Reject a multi-array batch that does not match the paths, and read rows back in the requested order."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "A" {}\ndef Xform "B" {}')
    try:
        data = np.arange(12, dtype=np.float32).reshape(2, 2, 3)
        with pytest.raises(StatusError, match="batch size"):
            stage.write(["/A", "/B"], "image", (data[:1],))
        stage.write(["/A", "/B"], "image", (data,))
        result = stage.read(["/B", "/A"], "image")[0]
        np.testing.assert_array_equal(result.numpy(), data[::-1])
    finally:
        stage.close()


def test_multi_arrays_require_ovstage() -> None:
    """Reject multi-array writes on OpenUSD, as a type mismatch when the attribute is declared."""
    stage = make_usd_context(Backend.OPENUSD)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Output" {\n    double mass = 1\n}')
    try:
        values = (np.zeros((1, 2), dtype=np.float32),)
        with pytest.raises(StatusError) as undeclared:
            stage.write("/Output", "image", values)
        assert undeclared.value.code == StatusCode.NOT_SUPPORTED
        with pytest.raises(StatusError) as declared:
            stage.write("/Output", "mass", values)
        assert declared.value.code == StatusCode.INVALID_ARGUMENT
    finally:
        stage.close()


def test_removal_discards_multi_arrays() -> None:
    """Forget multi-array values with their prim or attribute, so a recreated attribute accepts ordinary values."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Output" {\n    def Xform "Child" {\n    }\n}')
    try:
        stage.write("/Output/Child", "image", (np.ones((1, 2, 2), dtype=np.float32),))
        stage.remove_prim("/Output")
        stage.define_prim(["/Output", "/Output/Child"], "Xform")
        with pytest.raises(StatusError) as missing:
            stage.read("/Output/Child", "image")
        assert missing.value.code == StatusCode.INVALID_ARGUMENT and "absent" in missing.value.details
        stage.create_prim_attribute("/Output/Child", "image", "float[]")
        stage.write("/Output/Child", "image", np.zeros((1, 3), dtype=np.float32))
        np.testing.assert_array_equal(np.asarray(stage.read("/Output/Child", "image")).ravel(), np.zeros(3))

        stage.write("/Output", "image", (np.ones((1, 2, 2), dtype=np.float32),))
        stage.remove_prim_attribute("/Output", "image")
        stage.create_prim_attribute("/Output", "image", "float[]")
        stage.write("/Output", "image", np.zeros((1, 3), dtype=np.float32))
        np.testing.assert_array_equal(np.asarray(stage.read("/Output", "image")).ravel(), np.zeros(3))
    finally:
        stage.close()


def _close_while_another_thread_calls_the_stage() -> None:
    """Close a stage that retains Python-owned rows of two writers while another thread keeps calling it."""
    # The other thread may be between calls when `close()` releases the rows, so each attempt can miss a deadlock.
    for _ in range(20):
        _close_once_while_another_thread_calls_the_stage()


def _close_once_while_another_thread_calls_the_stage() -> None:
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Prim"\n{\n}\n')
    stage.write("/Prim", "multi", (np.zeros((1, 3), np.float32), np.zeros((1, 2), np.float32)))
    # Closing the stage also releases the rows of its other writers.
    other = make_usd_context(Backend.OVSTAGE)
    other.attach(stage.stage_id)
    other.write("/Prim", "other", (np.zeros((1, 4), np.float32),))
    stop = threading.Event()
    calls = 0

    def call() -> None:
        nonlocal calls
        while not stop.is_set():
            # Holds the interpreter lock while it waits for the stage.
            try:
                stage.remove_prim_attribute("/Prim", "absent")
            except StatusError:
                pass
            calls += 1

    caller = threading.Thread(target=call, daemon=True)
    caller.start()
    try:
        while calls == 0:
            time.sleep(0.001)
        stage.close()
    finally:
        stop.set()
        caller.join()
        other.close()


def test_close_does_not_deadlock_with_a_call_that_holds_the_interpreter_lock() -> None:
    """Check `close()` releases rows that Python owns only after it lets a waiting call that holds the GIL continue.

    The rows' release takes the interpreter lock.
    """
    isaacsim_test.run_in_subprocess(__file__, "_close_while_another_thread_calls_the_stage")
