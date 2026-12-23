# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Presentation safety, fidelity, and process-boundary contracts."""

from __future__ import annotations

import gc
import math
import multiprocessing
import os
import pickle
import tempfile
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from isaacsim.viewports.manager import DepthAttachment, ViewportFrame
from isaacsim.viewports.presentation import (
    Deployment,
    PresentationOffer,
    PresentationRegistry,
    PresentationRequest,
    SharedFrameBuffer,
    negotiate,
)
from isaacsim.viewports.presentation.bindings import _bindings

# One offer per transport, listed against every preference order so that the first offer never wins by position.
_ROUTES = (
    PresentationOffer("http", "png"),
    PresentationOffer("webrtc", "h264", lossless=False, alpha=False),
    PresentationOffer("shared_cpu", "none"),
    PresentationOffer("shared_gpu", "none", "cuda"),
    PresentationOffer("direct", "none"),
    PresentationOffer("direct_gpu", "none", "cuda"),
)


@pytest.mark.parametrize(
    "deployment, order",
    [
        (Deployment.IN_PROCESS, ["direct_gpu", "direct", "shared_gpu", "shared_cpu", "webrtc", "http"]),
        (Deployment.LOCAL, ["shared_gpu", "shared_cpu", "webrtc", "http"]),
        (Deployment.REMOTE, ["webrtc", "http"]),
    ],
)
def test_each_deployment_prefers_its_transports_in_order(deployment: Deployment, order: list[str]) -> None:
    """Select transports in the deployment's preference order and never one it does not allow.

    Args:
        deployment: Relationship under test.
        order: Allowed transports, most preferred first.
    """
    offers = list(_ROUTES)
    selected = []
    while True:
        try:
            choice = negotiate(offers, _ROUTES, deployment=deployment)
        except ValueError:
            break
        selected.append(choice.transport)
        offers.remove(choice)
    assert selected == order


def test_codecs_rank_after_transport_and_the_first_tie_wins() -> None:
    """Prefer none, h264, av1, jpeg, then png within one transport; unknown codecs rank last."""
    offers = [PresentationOffer("http", codec) for codec in ("png", "custom", "jpeg", "av1", "h264", "none")]
    selected = []
    while offers:
        choice = negotiate(offers, offers, deployment="remote")
        selected.append(choice.codec)
        offers.remove(choice)
    assert selected == ["none", "h264", "av1", "jpeg", "png", "custom"]
    first, second = PresentationOffer("http", "x"), PresentationOffer("http", "x")
    assert negotiate((first, second), (second,), deployment=Deployment.REMOTE) is first


def test_only_routes_the_consumer_lists_identically_qualify() -> None:
    """Skip offers whose exact route, including memory and fidelity, the consumer does not support."""
    consumer = (PresentationOffer("direct_gpu", "none", "cpu"), PresentationOffer("shared_cpu", "none"))
    assert negotiate(_ROUTES, consumer, deployment=Deployment.IN_PROCESS) == PresentationOffer("shared_cpu", "none")
    request = PresentationRequest(transport="http", codec="png")
    assert negotiate(_ROUTES, _ROUTES, deployment=Deployment.IN_PROCESS, request=request) == _ROUTES[0]


def test_remote_never_selects_local_handles() -> None:
    """Verify remote never selects local handles."""
    offers = (PresentationOffer("shared_gpu", "none", "cuda"), PresentationOffer("http", "png"))
    assert negotiate(offers, offers, deployment=Deployment.REMOTE) == offers[1]
    with pytest.raises(ValueError, match="No compatible.*transport=shared_gpu"):
        negotiate(offers, offers, deployment=Deployment.REMOTE, request=PresentationRequest(transport="shared_gpu"))


def test_lossless_and_alpha_requirements_survive_negotiation() -> None:
    """Verify lossless and alpha requirements survive negotiation."""
    offers = (PresentationOffer("http", "jpeg", lossless=False, alpha=False), PresentationOffer("http", "png"))
    assert negotiate(offers, offers, deployment=Deployment.REMOTE) == offers[0]
    assert (
        negotiate(offers, offers, deployment=Deployment.REMOTE, request=PresentationRequest(lossless=True, alpha=True))
        == offers[1]
    )
    with pytest.raises(ValueError, match="lossless=true"):
        negotiate(
            offers, offers, deployment=Deployment.REMOTE, request=PresentationRequest(codec="jpeg", lossless=True)
        )


def test_negotiation_rejects_invalid_arguments_by_name() -> None:
    """Raise TypeError for values of the wrong type and ValueError for an unknown deployment."""
    offers = (PresentationOffer("http", "png"),)
    with pytest.raises(ValueError, match="satellite"):
        negotiate(offers, offers, deployment="satellite")
    with pytest.raises(TypeError, match=r"offers\[0\] must be a PresentationOffer, got tuple"):
        negotiate((("http", "png", "cpu", True, True),), offers, deployment=Deployment.REMOTE)
    with pytest.raises(TypeError, match=r"consumer\[0\] must be a PresentationOffer, got str"):
        negotiate(offers, ("http",), deployment=Deployment.REMOTE)
    with pytest.raises(TypeError, match="request must be a PresentationRequest, got dict"):
        negotiate(offers, offers, deployment=Deployment.REMOTE, request={"codec": "png"})
    with pytest.raises(TypeError):
        negotiate((PresentationOffer("http", 5),), offers, deployment=Deployment.REMOTE)


def test_native_negotiation_rejects_an_unknown_deployment_string() -> None:
    """The bindings check the deployment string themselves; the Python wrappers convert it to ``Deployment`` first."""
    offer = ("http", "png", "cpu", True, True)
    request = ("auto", "auto", False, False)
    message = "^Deployment must be in_process, local or remote, got satellite$"
    with pytest.raises(ValueError, match=message):
        _bindings.negotiate([offer], [offer], "satellite", request)
    registry = _bindings.PresentationRegistry()
    registry.register(offer, _Session)
    with pytest.raises(ValueError, match=message):
        registry.open([offer], "satellite", request, {})


class _Session:
    """Session stand-in that records its options and closure."""

    def __init__(self, **options: Any) -> None:
        self.options = options
        self.closed = False

    def close(self) -> None:
        """Record the closure."""
        self.closed = True


def test_registry_only_initializes_the_selected_provider() -> None:
    """Verify registry only initializes the selected provider."""
    registry = PresentationRegistry()
    calls = []
    local = PresentationOffer("shared_cpu", "none")
    remote = PresentationOffer("http", "png")

    def create_session(name: str, **options: Any) -> _Session:
        calls.append(name)
        return _Session(**options)

    registry.register(local, lambda **options: create_session("local", **options))
    registry.register(remote, lambda **options: create_session("remote", **options))
    assert registry.offers == (local, remote)
    selected, session = registry.open((local, remote), deployment=Deployment.REMOTE, options={"width": 4})
    assert selected == remote and calls == ["remote"] and session.options == {"width": 4}
    session.close()
    assert session.closed
    selected, session = registry.open((local, remote), deployment="local")
    assert selected == local and calls == ["remote", "local"] and session.options == {}
    with pytest.raises(ValueError, match="already registered.*shared_cpu"):
        registry.register(local, _Session)
    assert registry.offers == (local, remote)


def test_registries_are_independent() -> None:
    """Keep each registry's providers separate."""
    first, second = PresentationRegistry(), PresentationRegistry()
    first.register(PresentationOffer("http", "png"), _Session)
    second.register(PresentationOffer("http", "jpeg"), _Session)
    assert first.offers == (PresentationOffer("http", "png"),)
    assert second.offers == (PresentationOffer("http", "jpeg"),)
    assert PresentationRegistry().offers == ()
    with pytest.raises(ValueError, match="No compatible"):
        first.open((PresentationOffer("http", "jpeg"),), deployment=Deployment.REMOTE)


def test_registry_rejects_invalid_providers_and_sessions() -> None:
    """Raise TypeError for providers and sessions of the wrong type and keep factory errors."""
    registry = PresentationRegistry()
    offer = PresentationOffer("http", "png")
    with pytest.raises(TypeError, match="factory must be callable, got NoneType"):
        registry.register(offer, None)
    with pytest.raises(TypeError, match="factory must be callable, got str"):
        registry.register(offer, "factory")
    with pytest.raises(TypeError, match="offer must be a PresentationOffer, got tuple"):
        registry.register(("http", "png", "cpu", True, True), _Session)
    assert registry.offers == ()

    returns: dict[str, Any] = {}
    registry.register(offer, lambda: returns["value"])
    for value, name in ((None, "NoneType"), (object(), "object"), (SimpleNamespace(close=1), "SimpleNamespace")):
        returns["value"] = value
        with pytest.raises(TypeError, match=f"callable close\\(\\), got {name}"):
            registry.open((offer,), deployment=Deployment.REMOTE)

    def failing() -> _Session:
        raise OSError("no encoder")

    registry.register(PresentationOffer("webrtc", "h264"), failing)
    with pytest.raises(RuntimeError, match="no encoder"):
        registry.open((PresentationOffer("webrtc", "h264"),), deployment=Deployment.REMOTE)
    with pytest.raises(TypeError, match="options must be a mapping, got list"):
        registry.open((offer,), deployment=Deployment.REMOTE, options=[("width", 4)])
    with pytest.raises(ValueError):
        registry.open((offer,), deployment=Deployment.REMOTE, options={"scale": math.nan})
    with pytest.raises(ValueError, match="satellite"):
        registry.open((offer,), deployment="satellite")


def test_retained_frames_cannot_be_overwritten() -> None:
    """Verify retained frames cannot be overwritten."""
    buffer = SharedFrameBuffer(64, slots=2)
    assert buffer.read_frame() is None
    transforms = (("/Cube", tuple(np.eye(4).reshape(-1))),)
    first = ViewportFrame(np.full((4, 4, 4), 7, dtype=np.uint8), 1, transforms=transforms)
    assert buffer.publish(first)
    retained = buffer.read_frame()
    assert buffer.publish(ViewportFrame(np.zeros((4, 4, 4), dtype=np.uint8), 2))
    assert not buffer.publish(first)
    assert np.all(retained.pixels == 7)
    assert retained.transforms == transforms
    assert not retained.pixels.flags.writeable
    del retained
    gc.collect()
    assert buffer.publish(first)


@pytest.mark.parametrize(
    "capacity, slots, error, message",
    [
        (0, 3, ValueError, "^SharedFrameBuffer capacity must be in \\[1, 536870912\\], got 0$"),
        (
            512 * 1024 * 1024 + 1,
            3,
            ValueError,
            "^SharedFrameBuffer capacity must be in \\[1, 536870912\\], got 536870913$",
        ),
        (2**63, 3, ValueError, "^SharedFrameBuffer capacity must be in \\[1, 536870912\\], got 9223372036854775808$"),
        (-1, 3, ValueError, "^SharedFrameBuffer capacity must be in \\[1, 536870912\\], got -1$"),
        (2**64, 3, ValueError, "^SharedFrameBuffer capacity must be in \\[1, 536870912\\], got 18446744073709551616$"),
        (64, 1, ValueError, "^SharedFrameBuffer slots must be in \\[2, 16\\], got 1$"),
        (64, 17, ValueError, "^SharedFrameBuffer slots must be in \\[2, 16\\], got 17$"),
        (64, -2, ValueError, "^SharedFrameBuffer slots must be in \\[2, 16\\], got -2$"),
        ("64", 3, TypeError, "capacity must be an integer, got str"),
        (64.0, 3, TypeError, "capacity must be an integer, got float"),
        (True, 3, TypeError, "capacity must be an integer, got bool"),
        (64, 2.0, TypeError, "slots must be an integer, got float"),
        (None, 3, TypeError, "^SharedFrameBuffer capacity must be an integer, got NoneType$"),
        (64, None, TypeError, "^SharedFrameBuffer slots must be an integer, got NoneType$"),
    ],
)
def test_shared_buffer_rejects_out_of_range_layouts(capacity: Any, slots: Any, error: type, message: str) -> None:
    """Reject layouts outside the native limits with the offending value.

    Args:
        capacity: Bytes per slot to request.
        slots: Number of slots to request.
        error: Expected exception type.
        message: Pattern the message must match.
    """
    with pytest.raises(error, match=message):
        SharedFrameBuffer(capacity, slots=slots)


def test_shared_buffer_accepts_the_layout_limits() -> None:
    """Accept the smallest and largest supported layouts."""
    assert SharedFrameBuffer(1, slots=16).read_frame() is None
    assert SharedFrameBuffer(np.int64(64), slots=np.uint8(2)).read_frame() is None
    assert SharedFrameBuffer(512 * 1024 * 1024, slots=2).read_frame() is None


def _read_child(buffer: SharedFrameBuffer, result: object) -> None:
    frame = buffer.read_frame()
    result.send((frame.frame_id, frame.time_ns, frame.pixels.tolist()))
    del frame
    result.close()


def test_spawned_consumer_reads_shared_image() -> None:
    """Verify spawned consumer reads shared image."""
    context = multiprocessing.get_context("spawn")
    buffer = SharedFrameBuffer(64)
    expected = np.arange(64, dtype=np.uint8).reshape(4, 4, 4)
    buffer.publish(ViewportFrame(expected, 42, 123))
    receiver, sender = context.Pipe(duplex=False)
    child = context.Process(target=_read_child, args=(buffer, sender))
    child.start()
    sender.close()
    try:
        assert receiver.poll(15)
        assert receiver.recv() == (42, 123, expected.tolist())
        child.join(15)
        assert child.exitcode == 0
    finally:
        receiver.close()
        if child.is_alive():
            child.kill()
            child.join()


@pytest.mark.skipif(os.name == "nt", reason="POSIX descriptor transfer")
def test_pickled_buffer_shares_slots_in_process() -> None:
    """Attach a second buffer through the pickle protocol; both see each other's captures."""
    producer = SharedFrameBuffer(64, slots=2)
    consumer = pickle.loads(pickle.dumps(producer))
    expected = np.arange(64, dtype=np.uint8).reshape(4, 4, 4)
    assert producer.publish(ViewportFrame(expected, 5))
    frame = consumer.read_frame()
    np.testing.assert_array_equal(frame.pixels, expected)
    assert frame.frame_id == 5
    del frame
    gc.collect()
    assert consumer.publish(ViewportFrame(np.zeros((4, 4, 4), np.uint8), 6))
    assert producer.read_frame().frame_id == 6


class _Handle:
    """Transferred handle stand-in whose detach returns a descriptor or raises."""

    def __init__(self, descriptor: int | None) -> None:
        self.descriptor = descriptor

    def detach(self) -> int:
        """Return the descriptor, or raise when there is none."""
        if self.descriptor is None:
            raise OSError("transfer failed")
        return self.descriptor


def _is_open(descriptor: int) -> bool:
    try:
        os.fstat(descriptor)
    except OSError:
        return False
    return True


@pytest.mark.skipif(os.name == "nt", reason="POSIX descriptor transfer")
def test_unpickling_closes_received_handles_when_attaching_fails() -> None:
    """Close every handle received so far when a later transfer or the attachment fails."""
    buffer = SharedFrameBuffer.__new__(SharedFrameBuffer)
    with tempfile.TemporaryFile() as file:
        received = os.dup(file.fileno())
        with pytest.raises(OSError, match="transfer failed"):
            buffer.__setstate__((_Handle(received), _Handle(None)))
        assert not _is_open(received)
        # A regular file has no sealed dimensions, so the native attachment rejects it.
        received = os.dup(file.fileno())
        with pytest.raises(ValueError):
            buffer.__setstate__((_Handle(received),))
        assert not _is_open(received)


def test_shared_buffer_retains_capture_provenance() -> None:
    """Preserve producer metadata atomically with shared image pixels."""
    buffer = SharedFrameBuffer(64)
    frame = ViewportFrame(
        np.zeros((4, 4, 4), np.uint8),
        12,
        50,
        source="camera",
        generation=3,
        input_ordinal=2**60,
        output_ordinal=2**60 + 1,
        capture_id=7,
    )
    assert buffer.publish(frame)
    received = buffer.read_frame()
    assert received.metadata() == frame.metadata()


def test_shared_depth_retains_slot_independently_of_color() -> None:
    """Transport matched depth atomically and lease storage for retained depth views."""
    buffer = SharedFrameBuffer(128, slots=2)
    pixels = np.zeros((4, 4, 4), np.uint8)
    depth = np.full((4, 4), 2.5, np.float32)
    frame = ViewportFrame(pixels, 7, source="camera", generation=2, depth=DepthAttachment(depth, "camera", 2, 7))
    assert buffer.publish(frame)
    received = buffer.read_frame()
    assert received.metadata() == frame.metadata()
    retained_depth = received.depth.pixels[:]
    assert not retained_depth.flags.writeable
    del received
    gc.collect()
    assert buffer.publish(ViewportFrame(pixels, 8))
    assert not buffer.publish(ViewportFrame(pixels, 9))
    np.testing.assert_array_equal(retained_depth, depth)
    del retained_depth
    gc.collect()
    assert buffer.publish(ViewportFrame(pixels, 9))


def test_shared_depth_rejects_mismatched_layout_or_capacity() -> None:
    """Reject incomplete captures instead of publishing color without matching depth."""
    pixels = np.zeros((4, 4, 4), np.uint8)
    frame = ViewportFrame(pixels, 1, depth=DepthAttachment(np.zeros((4, 4), np.float32), "", 0, 1))
    with pytest.raises(ValueError, match="Color and depth of 128 bytes exceed the shared buffer capacity of 64"):
        SharedFrameBuffer(64).publish(frame)
    frame = ViewportFrame(pixels, 1, depth=DepthAttachment(np.zeros((2, 2), np.float32), "", 0, 1))
    with pytest.raises(ValueError, match="same dimensions"):
        SharedFrameBuffer(128).publish(frame)
    with pytest.raises(ValueError, match=r"got shape \(4, 4, 3\)"):
        SharedFrameBuffer(128).publish(ViewportFrame(np.zeros((4, 4, 3), np.uint8), 1))
