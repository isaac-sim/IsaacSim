# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Queue CUDA work behind work that has not finished, and ask from the host whether it is still running.

A test that removes a stream wait must see the code return too early. That needs a stall that outlasts whatever
the test does beside it, so :func:`calibrate_stall` checks that premise before the test relies on it.

Whether a stall has ended is asked with ``Event.is_complete``, which queries the driver and queues nothing. A
read on a second stream does not answer it: once CUDA memory is released beside the stall, as a garbage
collection does at any time, later work on every Warp stream waits for the stalled one, and the read reports a
stall that it has just waited for as finished.
"""

from __future__ import annotations

from collections.abc import Callable

import numpy as np
import warp as wp


@wp.func_native("""
    const unsigned long long start = clock64();
    while (clock64() - start < cycles) {}
    return 1;
""")
def _delay_cuda(cycles: wp.uint64) -> int: ...


@wp.kernel
def _stall_cuda_stream(cycles: wp.uint64, scratch: wp.array(dtype=wp.int32)) -> None:
    scratch[0] = _delay_cuda(cycles)


def prepare_cuda_stall(device: wp.Device | str) -> wp.array:
    """Compile the stall kernel and leave the device idle.

    Args:
        device: CUDA device whose streams the test will stall.

    Returns:
        One-element array that :func:`stall_cuda_stream` writes to.
    """
    scratch = wp.zeros(1, dtype=wp.int32, device=device)
    stall_cuda_stream(0, scratch)
    wp.synchronize_device(device)
    return scratch


def stall_cuda_stream(cycles: int, scratch: wp.array) -> wp.Event:
    """Queue a busy wait on the current stream of the array's device.

    Args:
        cycles: GPU clock cycles to wait.
        scratch: Array from :func:`prepare_cuda_stall`.

    Returns:
        Event whose ``is_complete`` turns true once this wait has ended. It stays false while the wait is
        running and while it is still queued behind other work.
    """
    wp.launch(_stall_cuda_stream, 1, inputs=[wp.uint64(cycles), scratch], device=scratch.device)
    return wp.get_stream(scratch.device).record_event()


def read_on_stream(values: wp.array, stream: wp.Stream) -> np.ndarray:
    """Copy a CUDA array to the host on one stream, as a consumer with a stream of its own does.

    The copy is ordered after the work on ``stream`` only, unless CUDA memory was released since that work was
    queued; see the module docstring. Use it to read values, not to tell whether other work has ended.

    Args:
        values: Contiguous CUDA array to read.
        stream: Stream that performs the copy.

    Returns:
        Host copy of the values the stream observed.
    """
    host = wp.empty(values.shape, dtype=values.dtype, device="cpu")
    with wp.ScopedStream(stream, sync_enter=False, sync_exit=False):
        wp.copy(host, values)
    wp.synchronize_stream(stream)
    return host.numpy().copy()


def write_on_stream(target: wp.array, source: wp.array, stream: wp.Stream) -> None:
    """Overwrite a CUDA array on one stream and wait for that stream only.

    Args:
        target: CUDA array to overwrite.
        source: Same-shape CUDA array with the new values.
        stream: Stream that performs and completes the copy.
    """
    with wp.ScopedStream(stream, sync_enter=False, sync_exit=False):
        wp.copy(target, source)
    # Leaving the scope with ``sync_exit`` would only order the caller's stream after this one on the device.
    wp.synchronize_stream(stream)


def calibrate_stall(work: Callable[[], None], scratch: wp.array) -> int:
    """Find a stall on the current stream that is still running when ``work`` returns.

    The first use of a Warp operation can block the host for as long as a stall. A test that ran such
    work beside a stall would pass with the wait under test removed, so ``work`` runs once beforehand
    and the premise is checked instead of assumed.

    Args:
        work: The operations the test will run beside the stall, on buffers the test does not check.
        scratch: Array from :func:`prepare_cuda_stall`.

    Returns:
        Cycles for :func:`stall_cuda_stream`.

    Raises:
        AssertionError: Even the longest stall ends before ``work`` returns.
    """
    device = scratch.device
    work()
    wp.synchronize_device(device)
    for cycles in (250_000_000, 1_000_000_000, 4_000_000_000):
        stall = stall_cuda_stream(cycles, scratch)
        work()
        running = not stall.is_complete
        wp.synchronize_device(device)
        if running:
            return cycles
    raise AssertionError("No stall outlasts the work beside it, so this test cannot detect a missing wait.")
