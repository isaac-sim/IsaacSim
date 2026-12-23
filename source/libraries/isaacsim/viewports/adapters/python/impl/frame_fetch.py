# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""How a sensor output source fetches frames: frame records apart from their pixels, behind one private seam.

Only the inline fetch exists. It reads the sensor output attributes through the context it is given, so pixels travel
however that context reads data. A transport that passes frames by reference, through shared memory or as a stream
would be another fetch with the same methods, and the source would not change.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Literal, Protocol

import numpy as np

if TYPE_CHECKING:
    from isaacsim.common.interfaces import IContext

#: Sensor outputs that a viewport shows as color images.
COLOR_OUTPUTS = frozenset({"LdrColor", "LdrColorSD"})


@dataclass(frozen=True)
class _FrameRecord:
    """Metadata of one published frame, never its pixels."""

    #: The sensor's own frame identity, ``sensor:frame:frameId``.
    frame_id: int
    #: Start of the capture interval, in simulation nanoseconds.
    start_ns: int
    #: End of the capture interval, in simulation nanoseconds.
    end_ns: int
    #: Simulation time of the state the record was read from.
    state_ns: int
    #: Image width, known only from a payload read.
    width: int | None = None
    #: Image height, known only from a payload read.
    height: int | None = None
    #: Pixel format, known only from a payload read: ``"rgba8"``.
    format: str | None = None


@dataclass(frozen=True)
class _Payload:
    """Pixels of one frame with the record they belong to."""

    #: Record of these pixels, with the size and format filled in.
    record: _FrameRecord
    #: Pixel storage, stable and unchanged for the owner's lifetime.
    pixels: Any
    #: Memory domain of the pixels: ``"cpu"`` or ``"cuda"``.
    memory: Literal["cpu", "cuda"]
    #: Keeps the storage alive, or None for storage the pixels own.
    owner: Any


class _FrameFetch(Protocol):
    """Fetch the frames of one RenderVar through a reader given to each call; a fetch keeps no reader."""

    def latest(self, reader: IContext) -> _FrameRecord | None:
        """Read the newest valid frame's record without its pixels.

        Args:
            reader: Context to read, used for this call only.

        Returns:
            The record, or None when no valid frame with an identity is published.
        """

    def payload(self, reader: IContext, record: _FrameRecord) -> _Payload | None:
        """Read the pixels of ``record``'s frame or of a newer one, with the record of what was read.

        Args:
            reader: Context to read, used for this call only.
            record: Record the caller saw last.

        Returns:
            The pixels with their own record, or None when no valid frame is published.
        """

    def close(self) -> None:
        """Release what the fetch holds; the source calls it at each close, so a second call does nothing."""


def _record(frame: Any, state_ns: int, **size: Any) -> _FrameRecord | None:
    # An invalid or unpublished frame, or a valid one without an identity, is no frame to show.
    from isaacsim.sensors.outputs import OutputFrameStatus

    if frame.status in (OutputFrameStatus.UNSUPPORTED_SCHEMA, OutputFrameStatus.MALFORMED):
        raise ValueError(f"{frame.path} cannot be read: {frame.status.name} {frame.error}".rstrip())
    if frame.status != OutputFrameStatus.VALID or frame.frame_id is None:
        return None
    return _FrameRecord(int(frame.frame_id), int(frame.start_time), int(frame.end_time), int(state_ns), **size)


class _InlineFetch:
    """Read a color output's attributes through the reader, metadata and pixels in separate reads.

    Args:
        render_var: RenderVar whose frames to read.
    """

    def __init__(self, render_var: str) -> None:
        self._render_var = render_var

    def latest(self, reader: IContext) -> _FrameRecord | None:
        """Read the newest frame's identity and capture interval, in one read without fields.

        Args:
            reader: Context to read, used for this call only.

        Returns:
            The record without size or format, or None when no valid frame is published.

        Raises:
            ValueError: The frame's schema is unsupported or its attributes are malformed.
        """
        from isaacsim.sensors.outputs import read_output_frames

        no_fields: list[str] = []
        frames = read_output_frames(reader, [self._render_var], fields=no_fields)
        return _record(frames.frames[0], frames.time)

    def payload(self, reader: IContext, record: _FrameRecord) -> _Payload | None:
        """Read the newest frame with its pixels in one read; it can be newer than ``record``.

        Args:
            reader: Context to read, used for this call only.
            record: Record the caller saw last; the read always takes the newest frame.

        Returns:
            The pixels as a (height, width, 4) uint8 array the payload owns, with their record, or None when no valid
            frame is published.

        Raises:
            ValueError: The frame's schema is unsupported, its attributes are malformed, or its color field is missing
                or is not a uint8 image of positive height and width with four channels.
        """
        from isaacsim.sensors.outputs import OutputFieldStatus, read_output_frames

        frames = read_output_frames(reader, [self._render_var])
        frame = frames.frames[0]
        if _record(frame, frames.time) is None:
            return None
        field = frame.fields[0] if frame.fields else None
        image: Any = frame.field()
        if field is None or field.status != OutputFieldStatus.PRESENT or image is None:
            status = field.status.name if field is not None else "absent"
            raise ValueError(f"{self._render_var} has no color image in frame {frame.frame_id}: {status}")
        # A context in this process can lend its own storage, which a later step overwrites, so the frame keeps a
        # copy. A field of rank 0 or above 4 arrives as a NumPy array rather than a tensor.
        pixels = np.array(image.numpy() if hasattr(image, "numpy") else image, copy=True)
        if pixels.dtype != np.uint8 or pixels.ndim != 3 or pixels.shape[2] != 4 or not all(pixels.shape[:2]):
            raise ValueError(
                f"{self._render_var} is not a uint8 image of shape (height, width, 4): "
                f"{pixels.dtype} {list(pixels.shape)}"
            )
        height, width = (int(size) for size in pixels.shape[:2])
        own = _record(frame, frames.time, width=width, height=height, format="rgba8")
        # The status was checked above, so the frame has a record.
        assert own is not None
        return _Payload(own, pixels, "cpu", None)

    def close(self) -> None:
        """Release nothing; the inline fetch holds no resources."""
