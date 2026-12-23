# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Python process-handle transfer for the native shared frame buffer."""

from __future__ import annotations

import multiprocessing.reduction as reduction
import os
from typing import Any

from isaacsim.viewports.manager import ViewportFrame
from isaacsim.viewports.presentation.bindings._bindings import SharedFrameBuffer as _NativeBuffer


class SharedFrameBuffer:
    """Share retained images through anonymous native mappings.

    Pass this object directly to a spawned child. OS handles are transferred explicitly;
    there is no publicly named mapping or pickle endpoint. Retained image and depth views
    lease their slot, so slow readers cause publication to drop rather than overwrite.

    Args:
        capacity: Maximum bytes per capture, from 1 to 512 MiB. A capture with float32 depth splits it equally
            between color and depth.
        slots: Number of retained captures, from two to sixteen.

    Raises:
        TypeError: ``capacity`` or ``slots`` is not an integer, such as an ``int`` or ``numpy.int64``; a bool is
            rejected too.
        ValueError: ``capacity`` or ``slots`` is out of range.
        RuntimeError: The operating system cannot create the mapping or its mutex.
    """

    def __init__(self, capacity: int, *, slots: int = 3) -> None:
        self._native = _NativeBuffer(capacity, slots)

    def __getstate__(self) -> tuple[Any, ...]:
        """Duplicate anonymous OS handles for a spawned consumer.

        Returns:
            Picklable handle duplicates that ``multiprocessing`` transfers to the receiving process.
        """
        memory, synchronization = self._native.handles
        if os.name == "nt":
            # DuplicateHandle uses the receiver's existing process rights, without a named object.
            return (reduction.DupHandle(memory, 0xF001F), reduction.DupHandle(synchronization, 0x1F0001))
        return (reduction.DupFd(memory),)

    def __setstate__(self, state: tuple[Any, ...]) -> None:
        """Attach native storage and close the transferred handles, also when attaching fails.

        Args:
            state: Handle duplicates produced by ``__getstate__``.

        Raises:
            ValueError: A handle is invalid or the mapping has an unexpected size, format or layout.
            RuntimeError: The operating system cannot duplicate, query or map the handles.
        """
        handles = []
        try:
            for item in state:
                handles.append(item.detach())
            self._native = _NativeBuffer.attach(handles[0], handles[1] if len(handles) > 1 else -1)
        finally:
            for handle in handles:
                if os.name == "nt":
                    import _winapi

                    _winapi.CloseHandle(handle)
                else:
                    os.close(handle)

    def publish(self, frame: ViewportFrame) -> bool:
        """Copy a capture into an unleased slot. Device pixels are read to the CPU first.

        Args:
            frame: Capture with (height, width, 4) uint8 pixels and optional float32 CPU depth.

        Returns:
            True when the capture was stored, False when it was dropped because every slot except the newest is
            leased by a reader.

        Raises:
            ValueError: The frame metadata is invalid or exceeds 4096 bytes, the color or depth layout is unsupported,
                or the image does not fit in a slot.
            RuntimeError: The frame has no pixel array or the shared lock is unusable.
        """
        return self._native.publish(frame)

    def read_frame(self) -> ViewportFrame | None:
        """Return the newest retained capture without copying its pixels.

        The returned arrays are read-only and alias shared memory; their slot is not reused while any of them is alive.

        Returns:
            The newest capture, or None before the first publication.

        Raises:
            RuntimeError: The shared header is corrupt or the shared lock is unusable.
        """
        return self._native.read_frame()
