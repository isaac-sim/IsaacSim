# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Stream ownership for stateful policy operations."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager

import warp as wp


class DeviceWork:
    """Serialize stateful device work and borrowed consumers across caller streams.

    Instances are not reentrant. CPU work is synchronous and needs no stream.

    Args:
        device: Prepared CPU or CUDA device.
        stream: Optional provider-owned Warp view of a CUDA stream on ``device``.

    Raises:
        ValueError: The supplied stream belongs to a different device.
    """

    def __init__(self, device: str | wp.Device, *, stream: wp.Stream | None = None) -> None:
        self.device = wp.get_device(device)
        if stream is not None and stream.device != self.device:
            raise ValueError("The device work stream must belong to the configured device.")
        self.stream = (stream if stream is not None else wp.Stream(self.device)) if self.device.is_cuda else None
        self._last_caller = wp.get_stream(self.device) if self.stream is not None else None

    @contextmanager
    def activate(self) -> Iterator[None]:
        """Order state reuse after previous consumers and current input producers.

        Yields:
            Work scope ordered before subsequent operations on the invoking stream.
        """
        if self.stream is None:
            yield
            return
        caller = wp.get_stream(self.device)
        if self._last_caller is not caller:
            self.stream.wait_stream(self._last_caller)
        self.stream.wait_stream(caller)
        try:
            with wp.ScopedStream(self.stream, sync_enter=False, sync_exit=False):
                yield
        finally:
            caller.wait_stream(self.stream)
            self._last_caller = caller

    def close(self) -> None:
        """Finish owner work and the last caller's consumers before freeing storage."""
        if self.stream is not None:
            wp.synchronize_stream(self.stream)
            wp.synchronize_stream(self._last_caller)
