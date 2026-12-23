# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Frame provenance, calibrated attachments, and lossless wire identities."""

from decimal import Decimal

import numpy as np
import pytest
from isaacsim.viewports.manager import CameraSnapshot, DepthAttachment, ViewportFrame, to_rgba8


def test_metadata_preserves_large_ordinals_and_does_not_copy_pixels() -> None:
    """Keep exact identifiers without materializing device storage."""
    frame = ViewportFrame(object(), 2**60, input_ordinal=2**61, source="camera", generation=4)
    metadata = frame.metadata()
    assert metadata["sequence"] == str(2**60)
    assert metadata["input_ordinal"] == str(2**61)
    assert metadata["camera"] is None
    assert metadata["generation"] == "4"


def test_depth_requires_the_same_source_generation_and_capture() -> None:
    """Reject stale attachments even when frame sequence numbers repeat."""
    depth = DepthAttachment(object(), "camera", 4, 7)
    frame = ViewportFrame(object(), 8, source="camera", generation=4, capture_id=7, depth=depth)
    assert frame.metadata()["depth"]["capture_id"] == "7"
    with pytest.raises(ValueError, match="same source"):
        ViewportFrame(object(), 8, source="camera", generation=5, capture_id=7, depth=depth)
    with pytest.raises(ValueError, match="same source"):
        ViewportFrame(object(), 8, source="other", generation=4, capture_id=7, depth=depth)


def test_camera_snapshot_copies_mutable_matrices() -> None:
    """Prevent later camera motion from relabeling an older image."""
    matrix = np.eye(4)
    camera = CameraSnapshot(matrix, matrix, 640, 480)
    matrix[0, 0] = 9
    assert camera.view[0][0] == 1
    with pytest.raises(ValueError, match="finite"):
        CameraSnapshot(np.full((4, 4), np.nan), np.eye(4), 640, 480)


def test_retained_readonly_frame_roundtrip_keeps_storage() -> None:
    """Reimporting a native frame must preserve its pixels without requiring writable storage."""
    pixels = np.zeros((16, 16, 4), np.uint8)
    frame = ViewportFrame(pixels, 12)
    cpu = frame.read_pixels()
    assert not cpu.flags.writeable
    assert np.shares_memory(cpu, pixels)
    restored = ViewportFrame.from_metadata(cpu, frame.metadata())
    assert np.shares_memory(restored.read_pixels(), pixels)


def test_transform_capture_is_immutable_and_survives_transport() -> None:
    """Keep a gizmo attached to its image instead of a later mutable scene pose."""
    matrix = np.eye(4).reshape(-1)
    frame = ViewportFrame(object(), 1, transforms=(("/Cube", matrix),))
    matrix[12] = 99
    metadata = frame.metadata()
    assert metadata["transforms"]["/Cube"][12] == 0
    restored = ViewportFrame.from_metadata(None, metadata)
    assert restored.transforms == frame.transforms
    with pytest.raises(ValueError, match="finite"):
        ViewportFrame(None, 1, transforms=(("/Cube", [np.nan] * 16),))


@pytest.mark.parametrize(
    "arguments",
    [
        (np.eye(3), np.eye(4), 640, 480),
        (np.eye(4), np.eye(4), 0, 480),
        (np.eye(4), np.eye(4), 640, 480, 0.0),
    ],
)
def test_camera_snapshot_rejects_bad_shapes_and_sizes(arguments: tuple) -> None:
    """Reject a matrix that is not 4 by 4, a zero dimension, and a nonpositive unit scale.

    Args:
        arguments: CameraSnapshot constructor arguments.
    """
    with pytest.raises(ValueError):
        CameraSnapshot(*arguments)


def test_frame_rejects_a_negative_sequence() -> None:
    """Frame sequences are unsigned on the wire."""
    with pytest.raises(ValueError, match="nonnegative"):
        ViewportFrame(None, -1)


def test_python_frames_follow_the_native_rules() -> None:
    """Python construction rejects every value the native frame and camera cannot hold or reject."""
    camera = CameraSnapshot(np.eye(4), np.eye(4), 2**32 - 1, 1)
    assert camera.width == 2**32 - 1
    for arguments in ((np.eye(4), np.eye(4), 2**32, 1), (np.eye(4), np.eye(4), -1, 1)):
        with pytest.raises(ValueError, match="32-bit"):
            CameraSnapshot(*arguments)
    with pytest.raises(ValueError, match="positive"):
        CameraSnapshot(np.eye(4), np.eye(4), 64, 48, float("inf"))
    with pytest.raises(ValueError, match="nonnegative 64-bit"):
        ViewportFrame(None, 2**64)
    with pytest.raises(ValueError, match="nonnegative 64-bit"):
        ViewportFrame(None, 1, generation=-1)
    with pytest.raises(ValueError, match="nonnegative 64-bit"):
        ViewportFrame(None, 1, input_ordinal=-1)
    with pytest.raises(ValueError, match="finite"):
        ViewportFrame(None, 1, transforms=(("/Cube", [float("inf")] + [0.0] * 15),))
    # A frame carrying a camera snapshot is checked with the camera rules too.
    stale = object.__new__(CameraSnapshot)
    for name, value in (("view", camera.view), ("projection", camera.projection), ("width", 0), ("height", 1)):
        object.__setattr__(stale, name, value)
    object.__setattr__(stale, "meters_per_unit", 1.0)
    with pytest.raises(ValueError, match="positive"):
        ViewportFrame(None, 1, camera=stale)


def _camera(**fields: object) -> CameraSnapshot:
    return CameraSnapshot(**{"view": np.eye(4), "projection": np.eye(4), "width": 64, "height": 48, **fields})


@pytest.mark.parametrize(
    ("build", "name"),
    [
        (lambda: _camera(width="64"), "width"),
        (lambda: _camera(width=Decimal(64)), "width"),
        (lambda: _camera(width=64.0), "width"),
        (lambda: _camera(height=True), "height"),
        (lambda: _camera(height=np.bool_(True)), "height"),
        (lambda: _camera(meters_per_unit="1"), "meters_per_unit"),
        (lambda: _camera(meters_per_unit=True), "meters_per_unit"),
        (lambda: ViewportFrame(None, " 12 "), "frame_id"),
        (lambda: ViewportFrame(None, True), "frame_id"),
        (lambda: ViewportFrame(None, np.float32(-0.5)), "frame_id"),
        (lambda: ViewportFrame(None, 1, time_ns=1.0), "time_ns"),
        (lambda: ViewportFrame(None, 1, generation=np.bool_(True)), "generation"),
        (lambda: ViewportFrame(None, 1, input_ordinal=1.5), "input_ordinal"),
        (lambda: ViewportFrame(None, 1, output_ordinal="2"), "output_ordinal"),
        (lambda: ViewportFrame(None, 1, capture_id=Decimal(1)), "capture_id"),
        (lambda: ViewportFrame(None, 1, source=5), "source"),
        (lambda: ViewportFrame(None, 1, timeline=None), "timeline"),
        (lambda: ViewportFrame(None, 1, memory=3), "memory"),
        (lambda: ViewportFrame(None, 1, camera="cam"), "camera"),
        (lambda: ViewportFrame(None, 1, depth=object()), "depth"),
        (lambda: DepthAttachment(None, 5, 0, 1), "source"),
        (lambda: DepthAttachment(None, "", True, 1), "generation"),
        (lambda: DepthAttachment(None, "", 0, np.float32(1.9)), "capture_id"),
        (lambda: DepthAttachment(None, "", 0, 1, memory=None), "memory"),
    ],
)
def test_fields_of_the_wrong_type_raise_type_error(build: object, name: str) -> None:
    """A bool, float, str or Decimal identity or size, or a field of another wrong type, is a TypeError.

    Args:
        build: Constructs the frame, camera or depth attachment.
        name: Field the error names.
    """
    with pytest.raises(TypeError, match=f"^{name} must be"):
        build()


def test_a_unit_scale_too_large_for_a_float_raises_value_error() -> None:
    """A real number that a float cannot hold is a range error naming the field, not an OverflowError."""
    with pytest.raises(ValueError, match="^meters_per_unit must be finite"):
        _camera(meters_per_unit=2**2000)


def test_numeric_fields_are_stored_as_python_numbers() -> None:
    """NumPy integers and reals are accepted and stored as int and float, so the stored value is the checked one."""
    camera = _camera(width=np.uint16(64), height=np.int64(48), meters_per_unit=np.float32(0.5))
    assert (type(camera.width), type(camera.height), type(camera.meters_per_unit)) == (int, int, float)
    assert camera.meters_per_unit == 0.5
    depth = DepthAttachment(None, "camera", np.uint64(2), np.int32(3))
    assert (type(depth.generation), type(depth.capture_id)) == (int, int)
    frame = ViewportFrame(None, np.int64(3), time_ns=np.int64(-5), source="camera", generation=2, depth=depth)
    assert (type(frame.frame_id), type(frame.time_ns), type(frame.capture_id)) == (int, int, int)
    assert frame.metadata()["sequence"] == "3"


def test_camera_and_depth_round_trip_through_metadata() -> None:
    """Restore calibration and depth, and reject a camera matrix of the wrong shape."""
    camera = CameraSnapshot(np.eye(4), np.eye(4), 64, 48, 0.01)
    frame = ViewportFrame(
        None, 3, camera=camera, source="camera", generation=2, depth=DepthAttachment(None, "camera", 2, 3)
    )
    metadata = frame.metadata()
    restored = ViewportFrame.from_metadata(None, metadata, depth_pixels=np.zeros((2, 2), np.float32))
    assert restored.camera == camera and restored.depth.capture_id == 3
    metadata["camera"]["view"] = np.eye(3).tolist()
    with pytest.raises(ValueError, match="4 by 4"):
        ViewportFrame.from_metadata(None, metadata, depth_pixels=np.zeros((2, 2), np.float32))
    del metadata["camera"]
    with pytest.raises(ValueError, match="Malformed capture metadata"):
        ViewportFrame.from_metadata(None, metadata, depth_pixels=np.zeros((2, 2), np.float32))


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"timeline": 5}, "Malformed capture metadata"),
        ({"generation": str(2**64)}, "does not fit in 64 bits"),
        ({"time_ns": str(2**63)}, "does not fit in 64 bits"),
        ({"time_ns": "1.5"}, "Invalid capture timestamp"),
        ({"transforms": [1.0] * 16}, "map prim paths"),
        ({"transforms": {"/Cube": [1.0] * 15}}, "4 by 4"),
        ({"extra": float("nan")}, "Malformed capture metadata"),
        ({"extra": object()}, "Malformed capture metadata"),
        ({"source": "\ud800"}, "Malformed capture metadata"),
        ({"extra": 10**310}, "Malformed capture metadata"),
    ],
)
def test_malformed_metadata_raises_value_error(change: dict, message: str) -> None:
    """Every malformed metadata value, including a wrong JSON type or a 64-bit overflow, is a ValueError.

    Args:
        change: Metadata entries to replace.
        message: Expected error message pattern.
    """
    metadata = ViewportFrame(None, 3).metadata()
    metadata.update(change)
    with pytest.raises(ValueError, match=message):
        ViewportFrame.from_metadata(None, metadata)


def test_to_rgba8_accepts_array_likes_and_half_floats() -> None:
    """Convert any CPU array-like, including float16, to read-only RGBA8."""
    rgba = to_rgba8([[[0.0, 0.5, 1.0]]])
    assert rgba.tolist() == [[[0, 128, 255, 255]]] and not rgba.flags.writeable
    assert to_rgba8(np.full((1, 1, 4), 1, np.float16)).tolist() == [[[255, 255, 255, 255]]]
    with pytest.raises(ValueError):
        to_rgba8(np.zeros((2, 2, 2), np.uint8))


def test_read_pixels_requires_pixels() -> None:
    """A frame without pixels cannot be read back."""
    with pytest.raises(RuntimeError, match="no pixel array"):
        ViewportFrame(None, 1).read_pixels()
