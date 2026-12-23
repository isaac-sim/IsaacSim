# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify the policy stream-ordering edges, as a call sequence and on real CUDA streams."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
from types import SimpleNamespace

import numpy as np
import pytest
import warp as wp
from cuda_stall import calibrate_stall, prepare_cuda_stall, stall_cuda_stream
from isaacsim.robot_motion.policy.impl import execution


def test_device_work_orders_each_distinct_dependency_once(monkeypatch: pytest.MonkeyPatch) -> None:
    """Wait for the producer and previous consumer, then publish to this caller."""
    events = []
    device = SimpleNamespace(is_cuda=True)

    class Stream:
        def __init__(self, name: str) -> None:
            self.name = name

        def wait_stream(self, other: Stream) -> None:
            events.append((self.name, "waits", other.name))

    first, second, owner = (Stream(name) for name in ("first", "second", "owner"))
    active = first

    @contextmanager
    def scope(stream: Stream, *, sync_enter: bool = True, sync_exit: bool = False) -> Iterator[None]:
        assert stream is owner
        assert not sync_enter and not sync_exit, "Explicit edges must not be repeated by the context manager."
        yield

    monkeypatch.setattr(
        execution,
        "wp",
        SimpleNamespace(
            get_device=lambda _: device,
            Stream=lambda _: owner,
            get_stream=lambda _: active,
            ScopedStream=scope,
        ),
    )
    work = execution.DeviceWork("cuda:0")
    with work.activate():
        events.append("work")
    active = second
    with pytest.raises(RuntimeError, match="inference failed"), work.activate():
        events.append("failing work")
        raise RuntimeError("inference failed")
    with work.activate():
        events.append("next work")
    assert events == [
        ("owner", "waits", "first"),
        "work",
        ("first", "waits", "owner"),
        ("owner", "waits", "first"),
        ("owner", "waits", "second"),
        "failing work",
        ("second", "waits", "owner"),
        ("owner", "waits", "second"),
        "next work",
        ("second", "waits", "owner"),
    ]


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_consumer_on_the_caller_stream_follows_unfinished_owner_work() -> None:
    """Order a borrowed result's consumer after owner work that is still running when the scope ends."""
    work = execution.DeviceWork("cuda:0")
    produced = wp.full(1, 7.0, dtype=wp.float32, device="cuda:0")
    result = wp.zeros_like(produced)
    consumed = wp.zeros_like(produced)
    spare = wp.zeros_like(produced)
    scratch = prepare_cuda_stall("cuda:0")
    # Queuing the owner's write behind a stall must not block the host, or the consumer below would run late.
    cycles = calibrate_stall(lambda: wp.copy(spare, produced), scratch)
    try:
        with work.activate():
            # The owner's stream is still busy when the caller continues.
            stall_cuda_stream(cycles, scratch)
            wp.copy(result, produced)
        wp.copy(consumed, result)
        np.testing.assert_array_equal(consumed.numpy(), [7.0])
    finally:
        work.close()


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_cuda_owner_follows_the_unfinished_consumer_of_the_previous_caller() -> None:
    """Order reuse of the owner's state after a consumer that an earlier caller still has queued."""
    work = execution.DeviceWork("cuda:0")
    first = wp.full(1, 1.0, dtype=wp.float32, device="cuda:0")
    second = wp.full(1, 2.0, dtype=wp.float32, device="cuda:0")
    state = wp.zeros_like(first)
    consumed = wp.zeros_like(first)
    spare = wp.zeros_like(first)
    scratch = prepare_cuda_stall("cuda:0")
    earlier, later = wp.Stream("cuda:0"), wp.Stream("cuda:0")
    try:
        with wp.ScopedStream(earlier, sync_enter=False, sync_exit=False):
            # The next caller's write must not block the host, or the consumer below would run first anyway.
            cycles = calibrate_stall(lambda: wp.copy(spare, second), scratch)
            with work.activate():
                wp.copy(state, first)
            # The consumer of the borrowed state is still queued when the next caller reuses the state.
            stall_cuda_stream(cycles, scratch)
            wp.copy(consumed, state)
        with wp.ScopedStream(later, sync_enter=False, sync_exit=False), work.activate():
            wp.copy(state, second)
        wp.synchronize_device("cuda:0")
        np.testing.assert_array_equal(consumed.numpy(), [1.0])
    finally:
        work.close()


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
@pytest.mark.parametrize("pending", ["owner work", "caller's consumer"])
def test_cuda_close_returns_after_pending_work_has_finished(pending: str) -> None:
    """Finish the owner's work and the last caller's consumers before the owner frees its storage.

    Args:
        pending: Which stream still has unfinished work when the owner is closed.
    """
    work = execution.DeviceWork("cuda:0")
    scratch = prepare_cuda_stall("cuda:0")
    if pending == "owner work":
        with work.activate():
            stall = stall_cuda_stream(250_000_000, scratch)
    else:
        with work.activate():
            pass
        stall = stall_cuda_stream(250_000_000, scratch)
    work.close()
    assert stall.is_complete
