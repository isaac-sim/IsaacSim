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

"""Stream identity and the newest-wins mailbox."""

from __future__ import annotations

import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace

import pytest
from isaacsim.application.host.impl.streams import StreamId, StreamRegistry

STREAM = StreamId("/Render/Viewport_0", "LdrColor")


def publish(registry: StreamRegistry, payload: bytes = b"x", time_ns: int = 0) -> int:
    """Provide publish behavior for the test.

    Args:
        registry: Test input for registry.
        payload: Test input for payload.
        time_ns: Simulation time in nanoseconds.

    Returns:
        Value supplied by the test fixture.
    """
    return registry.publish(STREAM, payload, sim_time_ns=time_ns, width=2, height=1, encoding="png").frame_id


def test_stream_ids_round_trip() -> None:
    """Verify stream ids round trip."""
    assert StreamId.parse(str(STREAM)) == STREAM
    assert StreamId.parse("/a:b:c") == StreamId("/a:b", "c")
    for text in ("nocolon", ":var", "/product:"):
        with pytest.raises(ValueError):
            StreamId.parse(text)


def test_newest_wins_and_counts_superseded_frames() -> None:
    """Verify newest wins and counts superseded frames."""
    registry = StreamRegistry()
    registry.register(STREAM)
    assert registry.latest(STREAM) is None
    assert [publish(registry, bytes([index])) for index in range(3)] == [0, 1, 2]
    frame = registry.latest(STREAM)
    assert frame.payload == b"\x02" and frame.identity()["frame_id"] == 2
    stats = registry.stats()[str(STREAM)]
    assert stats["published"] == 3 and stats["superseded"] == 2 and stats["encoding"] == "png"


def test_long_poll_wakes_on_publish_and_times_out() -> None:
    """Verify long poll wakes on publish and times out."""
    registry = StreamRegistry()
    registry.register(STREAM)
    publish(registry)
    assert registry.latest(STREAM, newer_than=0, timeout_s=0.05) is None
    timer = threading.Timer(0.05, publish, args=(registry, b"late"))
    timer.start()
    frame = registry.latest(STREAM, newer_than=0, timeout_s=5.0)
    timer.join()
    assert frame is not None and frame.payload == b"late"


def test_frame_ids_stay_monotonic_across_a_rebuild() -> None:
    """Verify frame ids stay monotonic across a rebuild."""
    registry = StreamRegistry()
    registry.register(STREAM)
    publish(registry)
    publish(registry)
    assert registry.unregister(STREAM) and not registry.unregister(STREAM)
    with pytest.raises(KeyError):
        registry.latest(STREAM)
    with pytest.raises(KeyError):
        publish(registry)
    registry.register(STREAM)
    assert publish(registry) == 2


@pytest.mark.parametrize("close_all", [False, True])
def test_stream_removal_wakes_blocked_readers(monkeypatch: pytest.MonkeyPatch, close_all: bool) -> None:
    """Retiring a stream cancels its long poll without waiting for the frame timeout."""
    registry = StreamRegistry()
    registry.register(STREAM)
    publish(registry)
    mailbox = registry._mailboxes[STREAM]
    previous = registry.latest(STREAM)
    waiting = threading.Event()
    original_wait = mailbox._condition.wait

    def wait(timeout: float | None = None) -> bool:
        waiting.set()
        return original_wait(timeout)

    monkeypatch.setattr(mailbox._condition, "wait", wait)
    with ThreadPoolExecutor(max_workers=1) as pool:
        reader = pool.submit(registry.latest, STREAM, newer_than=0, timeout_s=30)
        try:
            assert waiting.wait(2)
            if close_all:
                registry.close()
                registry.close()
                with pytest.raises(RuntimeError, match="closed"):
                    registry.register(STREAM)
            else:
                registry.unregister(STREAM)
                registry.register(STREAM)
                assert publish(registry) == 1
            with pytest.raises(KeyError, match="closed"):
                reader.result(timeout=1)
            with pytest.raises(KeyError, match="closed"):
                mailbox.publish(previous)
        finally:
            # Release the old mailbox even if the regression leaves its waiter asleep.
            with mailbox._condition:
                mailbox._closed = True
                mailbox._frame = replace(previous, frame_id=1)
                mailbox._condition.notify_all()


def test_demand_comes_from_subscribers_or_recent_one_shot_reads() -> None:
    """Verify demand comes from subscribers or recent one shot reads."""
    registry = StreamRegistry()
    registry.register(STREAM)
    assert not registry.wanted(STREAM)
    registry.subscribe(STREAM)
    registry.subscribe(STREAM)
    assert registry.wanted(STREAM) and registry.subscriber_count(STREAM) == 2
    registry.unsubscribe(STREAM)
    registry.unsubscribe(STREAM)
    registry.unsubscribe(STREAM)
    assert registry.subscriber_count(STREAM) == 0 and not registry.wanted(STREAM)
    registry.note_demand(STREAM)
    assert registry.wanted(STREAM)
    time.sleep(0.02)
    assert not registry.wanted(STREAM, grace_s=0.01)


def test_streams_are_listed_sorted() -> None:
    """Verify streams are listed sorted."""
    registry = StreamRegistry()
    for product in ("/b", "/a"):
        registry.register(StreamId(product, "LdrColor"))
    assert [str(stream) for stream in registry.streams()] == ["/a:LdrColor", "/b:LdrColor"]


def test_encoding_follows_fastest_subscriber_and_one_shot_demand() -> None:
    """A slow consumer cannot limit another, and departures restore the ceiling."""
    registry = StreamRegistry()
    registry.register(STREAM)
    registry.subscribe(STREAM, 10)
    registry.subscribe(STREAM, 30)
    assert registry.publish_interval(STREAM) == 1 / 30
    registry.unsubscribe(STREAM, 30)
    assert registry.publish_interval(STREAM) == 0.1
    registry.subscribe(STREAM)
    assert registry.publish_interval(STREAM) == 0
    registry.unsubscribe(STREAM)
    assert registry.publish_interval(STREAM) == 0.1
    registry.note_demand(STREAM)
    assert registry.publish_interval(STREAM) == 0


@pytest.mark.parametrize("rate", [0, -1, float("nan"), float("inf")])
def test_subscriber_rate_rejects_invalid_values(rate: float) -> None:
    """Reject invalid ceilings before recording demand.

    Args:
        rate: Invalid requested rate.
    """
    registry = StreamRegistry()
    with pytest.raises(ValueError):
        registry.subscribe(STREAM, rate)
    assert registry.subscriber_count(STREAM) == 0
