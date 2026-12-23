# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Stream identity and the newest-wins frame mailbox.

A viewport binds to a stream ``<render product>:<render var>``, not to a renderer. Every encoded frame carries its
simulation time and a ``frame_id`` that is monotonic per stream for the life of the process, so a client computes its
own drop count. Frames coalesce; commands never do.
"""

from __future__ import annotations

import copy
import math
import threading
import time
from dataclasses import dataclass
from typing import Any

__all__ = ["DEMAND_GRACE_SECONDS", "EncodedFrame", "StreamId", "StreamRegistry"]

#: How long a one-shot ``/frame`` read keeps a publisher encoding.
DEMAND_GRACE_SECONDS = 5.0


@dataclass(frozen=True)
class StreamId:
    """Names one presentable output."""

    #: RenderProduct prim path.
    render_product: str
    #: `RenderVar` name within that product, or an absolute path for a variable authored elsewhere.
    render_var: str

    @property
    def render_var_path(self) -> str:
        """Return the exact RenderVar prim path read by the renderer adapter."""
        return self.render_var if self.render_var.startswith("/") else f"{self.render_product}/{self.render_var}"

    def __str__(self) -> str:
        """Return the stable text representation.

        Returns:
            The stable text representation.
        """
        return f"{self.render_product}:{self.render_var}"

    @staticmethod
    def parse(text: str) -> StreamId:
        """Parse the inverse of ``str()``.

        Args:
            text: ``<product>:<var>``.

        Returns:
            The stream id.

        Raises:
            ValueError: Malformed id.
        """
        product, separator, var = text.rpartition(":")
        if not separator or not product or not var:
            raise ValueError(f"malformed stream id {text!r}; expected '<product>:<var>'")
        return StreamId(product, var)


@dataclass(frozen=True)
class EncodedFrame:
    """One encoded frame and its identity."""

    #: Encoded image bytes.
    payload: bytes
    #: Simulation time the frame depicts.
    sim_time_ns: int
    #: Monotonic per stream; gaps are drops.
    frame_id: int
    #: Pixel width.
    width: int
    #: Pixel height.
    height: int
    #: ``jpeg`` or ``png``.
    encoding: str

    #: Exact producer metadata carried with these encoded bytes.
    capture: dict[str, Any] | None = None

    def identity(self) -> dict[str, Any]:
        """Return the metadata a client reads without touching the payload.

        Returns:
            Frame metadata without the image payload.
        """
        return {
            "sim_time_ns": self.sim_time_ns,
            "frame_id": self.frame_id,
            "width": self.width,
            "height": self.height,
            "encoding": self.encoding,
            "capture": copy.deepcopy(self.capture),
        }


class _Mailbox:
    """Newest-wins slot for one stream, with a wait that wakes on publish."""

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._frame: EncodedFrame | None = None
        self._published = 0
        self._dropped = 0
        self._arrived: float | None = None
        self._closed = False

    def close(self) -> None:
        """Close the mailbox, clear its frame, and wake waiting readers."""
        with self._condition:
            self._closed = True
            self._frame = None
            self._condition.notify_all()

    def publish(self, frame: EncodedFrame) -> None:
        with self._condition:
            if self._closed:
                raise KeyError("The stream is closed")
            if self._frame is not None:
                self._dropped += 1
            self._frame = frame
            self._published += 1
            self._arrived = time.monotonic()
            self._condition.notify_all()

    def latest(self, newer_than: int | None, timeout_s: float | None) -> EncodedFrame | None:
        with self._condition:

            def ready() -> bool:
                return self._closed or (
                    self._frame is not None and (newer_than is None or self._frame.frame_id > newer_than)
                )

            if not ready():
                if not timeout_s or timeout_s <= 0:
                    return None
                if not self._condition.wait_for(ready, timeout=timeout_s):
                    return None
            if self._closed:
                raise KeyError("The stream is closed")
            return self._frame

    def stats(self) -> dict[str, Any]:
        with self._condition:
            age_ms = None if self._arrived is None else round((time.monotonic() - self._arrived) * 1000.0, 1)
            return {
                "published": self._published,
                "superseded": self._dropped,
                "frame_id": self._frame.frame_id if self._frame else -1,
                "sim_time_ns": self._frame.sim_time_ns if self._frame else None,
                "encoding": self._frame.encoding if self._frame else None,
                "age_ms": age_ms,
            }


class StreamRegistry:
    """Every presentable stream and the newest frame on each. Thread-safe."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._mailboxes: dict[StreamId, _Mailbox] = {}
        self._next_frame_id: dict[StreamId, int] = {}
        self._subscribers: dict[StreamId, list[float | None]] = {}
        self._last_demand: dict[StreamId, float] = {}
        self._closed = False

    def close(self) -> None:
        """End all streams and wake waiting readers. A closed registry cannot be reused."""
        with self._lock:
            self._closed = True
            for mailbox in self._mailboxes.values():
                mailbox.close()
            self._mailboxes.clear()
            self._subscribers.clear()
            self._last_demand.clear()

    def register(self, stream: StreamId) -> None:
        """Declare a stream presentable. Idempotent.

        Args:
            stream: Registered stream identifier.

        Raises:
            RuntimeError: If the stream registry is closed.
        """
        with self._lock:
            if self._closed:
                raise RuntimeError("The stream registry is closed")
            self._mailboxes.setdefault(stream, _Mailbox())
            self._next_frame_id.setdefault(stream, 0)

    def unregister(self, stream: StreamId) -> bool:
        """Drop a stream and wake readers; frame ids stay monotonic across a rebuild.

        Args:
            stream: Stream to drop.

        Returns:
            Whether it was registered.
        """
        with self._lock:
            mailbox = self._mailboxes.pop(stream, None)
            if mailbox is not None:
                mailbox.close()
            return mailbox is not None

    def subscribe(self, stream: StreamId, max_rate_hz: float | None = None) -> None:
        """Record a live subscriber. Pair with :meth:`unsubscribe`.

        Args:
            stream: Registered stream identifier.
            max_rate_hz: Subscriber ceiling; None consumes every available frame.

        Raises:
            ValueError: If ``max_rate_hz`` is not finite and positive.
        """
        if max_rate_hz is not None and (not math.isfinite(max_rate_hz) or max_rate_hz <= 0):
            raise ValueError("Subscriber rate must be finite and positive")
        with self._lock:
            self._subscribers.setdefault(stream, []).append(max_rate_hz)

    def unsubscribe(self, stream: StreamId, max_rate_hz: float | None = None) -> None:
        """Drop a subscriber recorded by :meth:`subscribe`.

        Args:
            stream: Registered stream identifier.
            max_rate_hz: Subscriber ceiling; None consumes every available frame.
        """
        with self._lock:
            rates = self._subscribers.get(stream, [])
            if max_rate_hz in rates:
                rates.remove(max_rate_hz)
            if not rates:
                self._subscribers.pop(stream, None)

    def subscriber_count(self, stream: StreamId) -> int:
        """Return the number of live subscriptions.

        Args:
            stream: Registered stream identifier.

        Returns:
            Number of live subscriptions.
        """
        with self._lock:
            return len(self._subscribers.get(stream, ()))

    def note_demand(self, stream: StreamId) -> None:
        """Record a one-shot read so the publisher keeps encoding for a while.

        Args:
            stream: Registered stream identifier.
        """
        with self._lock:
            self._last_demand[stream] = time.monotonic()

    def wanted(self, stream: StreamId, *, grace_s: float = DEMAND_GRACE_SECONDS) -> bool:
        """Check whether anyone consumes this stream.

        Args:
            stream: Stream to check.
            grace_s: How long a one-shot read counts as demand.

        Returns:
            Whether a subscriber exists or a recent one-shot read was made.
        """
        with self._lock:
            if self._subscribers.get(stream):
                return True
            last = self._last_demand.get(stream)
        return last is not None and (time.monotonic() - last) < grace_s

    def publish_interval(self, stream: StreamId) -> float:
        """Return the interval required by the fastest active consumer.

        Args:
            stream: Stream to check.

        Returns:
            Seconds between encodes, or zero for unrestricted or one-shot demand.
        """
        with self._lock:
            rates = self._subscribers.get(stream, ())
            last = self._last_demand.get(stream)
            if not rates or None in rates or (last is not None and time.monotonic() - last < DEMAND_GRACE_SECONDS):
                return 0.0
            return 1.0 / max(rates)

    def streams(self) -> tuple[StreamId, ...]:
        """Return every registered stream, sorted.

        Returns:
            Registered stream identifiers in sorted order.
        """
        with self._lock:
            return tuple(sorted(self._mailboxes, key=str))

    def publish(
        self,
        stream: StreamId,
        payload: bytes,
        *,
        sim_time_ns: int,
        width: int,
        height: int,
        encoding: str,
        capture: dict[str, Any] | None = None,
    ) -> EncodedFrame:
        """Publish a frame under the next ``frame_id``.

        Args:
            stream: Registered stream.
            payload: Encoded bytes.
            sim_time_ns: Simulation time depicted.
            width: Pixel width.
            height: Pixel height.
            encoding: ``jpeg`` or ``png``.
            capture: Producer metadata for these exact image bytes.

        Returns:
            The published frame.

        Raises:
            KeyError: The stream is not registered.
        """
        with self._lock:
            if stream not in self._mailboxes:
                raise KeyError(f"stream {stream} is not registered")
            frame_id = self._next_frame_id[stream]
            self._next_frame_id[stream] = frame_id + 1
            mailbox = self._mailboxes[stream]
        frame = EncodedFrame(
            payload, int(sim_time_ns), frame_id, int(width), int(height), encoding, copy.deepcopy(capture)
        )
        mailbox.publish(frame)
        return frame

    def latest(
        self, stream: StreamId, newer_than: int | None = None, timeout_s: float | None = None
    ) -> EncodedFrame | None:
        """Return the newest frame, optionally long-polling for one newer than ``newer_than``.

        Args:
            stream: Registered stream.
            newer_than: Only return a frame with a larger id.
            timeout_s: Seconds to wait; None or zero does not wait.

        Returns:
            The frame, or None when none qualifies in time.

        Raises:
            KeyError: The stream is not registered.
        """
        with self._lock:
            mailbox = self._mailboxes[stream]
        return mailbox.latest(newer_than, timeout_s)

    def stats(self) -> dict[str, dict[str, Any]]:
        """Return per-stream counters and freshness.

        Returns:
            Counters and current activity metadata.
        """
        with self._lock:
            items = list(self._mailboxes.items())
        return {str(stream): mailbox.stats() for stream, mailbox in items}
