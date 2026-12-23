# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Contract of the CUDA stall helper that the stream-ordering tests rely on."""

from __future__ import annotations

import pytest
import warp as wp
from cuda_stall import prepare_cuda_stall, stall_cuda_stream


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_stall_reports_itself_as_running_until_it_has_ended() -> None:
    """Report a stall as running while it waits behind other work, also after CUDA memory was released."""
    device = wp.get_device("cuda:0")
    scratch = prepare_cuda_stall(device)
    for cycles in (250_000_000, 1_000_000_000, 4_000_000_000):
        # The caller's stream is busy, so the second stall has not started when it is asked about.
        blocking = stall_cuda_stream(cycles, scratch)
        queued = stall_cuda_stream(0, scratch)
        # Releasing memory makes later work on other streams wait for this one; the answer must not.
        wp.zeros(8, dtype=wp.float32, device=device)
        running = not queued.is_complete
        blocked = not blocking.is_complete
        wp.synchronize_device(device)
        if blocked:
            break
    assert blocked, "The blocking stall ended before it was asked about, so this run shows nothing."
    assert running
    assert blocking.is_complete and queued.is_complete
