# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Retained image snapshots exchanged between producers and presenters."""

from __future__ import annotations

import numbers
import operator
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Literal, Protocol

if TYPE_CHECKING:
    import numpy
    import numpy.typing

#: Memory domain of frame storage.
MemoryDomain = Literal["cpu", "cuda"]

__all__ = ["CameraSnapshot", "DepthAttachment", "DLPackStorage", "MemoryDomain", "ViewportFrame", "to_rgba8"]


def _type_name(value: object) -> str:
    # Same format as the bindings' native typeName, so Python and native TypeError messages match.
    kind = type(value)
    return kind.__qualname__ if kind.__module__ == "builtins" else f"{kind.__module__}.{kind.__qualname__}"


def _check_types(instance: object, fields: dict[str, str]) -> None:
    """Check field types before the native validator converts them, and store numbers as int or float.

    The native conversion would accept a str, float or bool where an integer is expected and validate the converted
    value instead of the stored one, so every field is checked here first; ranges stay native.

    Args:
        instance: Frozen dataclass instance to check.
        fields: Field name to kind: ``"int"``, ``"int?"`` (or None), ``"real"`` or ``"str"``.

    Raises:
        TypeError: A field is a bool or has another type than its kind.
        ValueError: A real field is too large for a float.
    """
    for name, kind in fields.items():
        value = getattr(instance, name)
        if kind == "int?" and value is None:
            continue
        if kind == "str":
            if not isinstance(value, str):
                raise TypeError(f"{name} must be a str, got {_type_name(value)}")
            continue
        integer = kind != "real"
        if isinstance(value, bool) or not isinstance(value, numbers.Integral if integer else numbers.Real):
            expected = "an integer" if integer else "a real number"
            raise TypeError(f"{name} must be {expected}, got {_type_name(value)}")
        if integer:
            object.__setattr__(instance, name, operator.index(value))
            continue
        try:
            object.__setattr__(instance, name, float(value))
        except OverflowError:
            raise ValueError(f"{name} must be finite, got {value}") from None


class DLPackStorage(Protocol):
    """Pixel storage of a frame: a CPU or CUDA array that exports DLPack, such as a NumPy array.

    Storage must not have negative strides, with one exception: when ``read_pixels`` or a native consumer reads a
    frame's pixels, an array that also exposes ``__array_interface__`` and ``strides``, such as a reversed NumPy view,
    is first copied to a contiguous NumPy array. ``ViewportFrame.from_metadata`` makes no such copy.
    """

    @property
    def shape(self) -> tuple[int, ...]:
        """Array dimensions."""
        ...

    @property
    def dtype(self) -> Any:
        """Element type, such as a NumPy dtype; presenters read it to choose a conversion."""
        ...

    def __dlpack__(self, *args: Any, **kwargs: Any) -> Any:
        """Export the array as a DLPack capsule.

        Args:
            *args: DLPack export arguments.
            **kwargs: DLPack export keyword arguments, such as ``stream``.

        Returns:
            A DLPack capsule.
        """
        ...

    def __dlpack_device__(self) -> tuple[int, int]:
        """Return the DLPack device type and index.

        Returns:
            The device type and device index.
        """
        ...


@dataclass(frozen=True)
class CameraSnapshot:
    """Immutable calibration for one captured image, using column-vector matrices.

    Raises:
        TypeError: The width or height is a bool or not an integer, or the unit scale is a bool or not a real number.
        ValueError: A matrix is not a finite 4 by 4 matrix, the width or height is not a positive 32-bit integer, or
            the unit scale is not finite and positive.
    """

    #: World-to-camera matrix; camera looks along negative Z, with Y up.
    view: tuple[tuple[float, ...], ...]
    #: Camera-to-clip matrix; normalized depth is in [-1, 1].
    projection: tuple[tuple[float, ...], ...]
    #: Captured image width; no implicit crop or resize.
    width: int
    #: Captured image height.
    height: int
    #: Scale converting world coordinates to meters.
    meters_per_unit: float = 1.0

    def __post_init__(self) -> None:
        """Copy the matrices and validate them with the native calibration rules.

        Raises:
            TypeError: A field has the wrong type; see the class docstring.
            ValueError: A field is invalid; see the class docstring.
        """
        from isaacsim.viewports.manager.bindings._bindings import validate_camera

        _check_types(self, {"width": "int", "height": "int", "meters_per_unit": "real"})
        for name in ("view", "projection"):
            matrix = tuple(tuple(float(value) for value in row) for row in getattr(self, name))
            if len(matrix) != 4 or any(len(row) != 4 for row in matrix):
                raise ValueError("Camera matrices must be 4 by 4")
            object.__setattr__(self, name, matrix)
        validate_camera(self)


@dataclass(frozen=True)
class DepthAttachment:
    """Retain calibrated depth from the same source generation and render capture.

    Its identities are checked against the frame's native rules when a frame is built with it.

    Raises:
        TypeError: The source or memory is not a str, or the generation or capture is a bool or not an integer.
    """

    #: Positive camera-forward distance in meters; zero/nonfinite values are invalid.
    pixels: DLPackStorage | None
    #: Producer identity, including the render product.
    source: str
    #: Producer lifetime, changed when its world is replaced.
    generation: int
    #: Shared capture identity, not a per-RenderVar buffer sequence.
    capture_id: int
    #: Storage domain; ready for consumers under the producer's synchronization contract.
    memory: MemoryDomain = "cpu"
    #: Keeps the attachment and its synchronization resources alive.
    owner: object = None

    def __post_init__(self) -> None:
        """Check the field types and store the identities as int.

        Raises:
            TypeError: A field has the wrong type; see the class docstring.
        """
        _check_types(self, {"source": "str", "generation": "int", "capture_id": "int", "memory": "str"})


@dataclass(frozen=True)
class ViewportFrame:
    """Retain one image with its exact capture metadata.

    Frame sequences identify produced images. Ordinals identify stage state and
    publication; timestamps belong to the named participant timeline. GPU producers
    must complete writes before publishing, or provide synchronization through the
    retained owner. Consumers retain the owner until their last device use completes.

    Raises:
        TypeError: An identity or ``time_ns`` is a bool or not an integer, ``source``, ``timeline`` or ``memory`` is
            not a str, or ``camera`` or ``depth`` is not a ``CameraSnapshot`` or ``DepthAttachment`` or None.
        ValueError: A captured transform is not a finite 4 by 4 matrix, an identity is not a nonnegative 64-bit
            integer, the camera is invalid, or the depth source, generation or capture differs from the frame's.
    """

    #: Image storage; top-left origin.
    pixels: DLPackStorage | None
    #: Existing producer sequence, distinct from transport counters.
    frame_id: int
    #: Time on the producer timeline, not necessarily simulation time.
    time_ns: int = 0
    #: Calibration captured with this image; absent means world overlays are unavailable.
    camera: CameraSnapshot | None = None
    #: Optional same-capture depth; no transport or CPU conversion is implied.
    depth: DepthAttachment | None = None
    #: Memory domain of pixels; CPU conversion must be requested explicitly.
    memory: MemoryDomain = "cpu"
    #: Retains producer storage until consumers release the frame.
    owner: object = None
    #: Source identity; assigned by the owner before external presentation.
    source: str = ""
    #: Source lifetime; incremented on replacement, scoped to the host session.
    generation: int = 0
    #: Stage snapshot read by the renderer, scoped to the source generation.
    input_ordinal: int | None = None
    #: Publication ordinal, when the producer uses orchestration.
    output_ordinal: int | None = None
    #: Common identity for outputs of one capture; defaults to the frame sequence.
    capture_id: int | None = None
    #: Identity of the clock for time_ns.
    timeline: str = "participant"
    #: Optional prim world matrices captured with the image, row-vector convention.
    transforms: tuple[tuple[str, tuple[float, ...]], ...] = ()

    def __post_init__(self) -> None:
        """Copy the transforms and validate the frame with the native frame rules.

        Raises:
            TypeError: A field has the wrong type; see the class docstring.
            ValueError: A field is invalid; see the class docstring.
        """
        from isaacsim.viewports.manager.bindings._bindings import validate_frame

        _check_types(
            self,
            {
                "frame_id": "int",
                "time_ns": "int",
                "memory": "str",
                "source": "str",
                "generation": "int",
                "input_ordinal": "int?",
                "output_ordinal": "int?",
                "capture_id": "int?",
                "timeline": "str",
            },
        )
        for name, kind in (("camera", CameraSnapshot), ("depth", DepthAttachment)):
            value = getattr(self, name)
            if value is not None and not isinstance(value, kind):
                raise TypeError(f"{name} must be a {kind.__name__} or None, got {_type_name(value)}")
        transforms = tuple((str(path), tuple(float(value) for value in matrix)) for path, matrix in self.transforms)
        if any(len(matrix) != 16 for _, matrix in transforms):
            raise ValueError("Captured transforms must be finite 4 by 4 matrices")
        object.__setattr__(self, "transforms", transforms)
        if self.capture_id is None:
            object.__setattr__(self, "capture_id", self.frame_id)
        validate_frame(self)

    def metadata(self) -> dict[str, Any]:
        """Describe this capture without copying pixels or exporting GPU handles.

        Returns:
            JSON metadata; 64-bit identifiers and times use decimal strings so
            JavaScript does not silently round ordinals or nanosecond timestamps.
        """
        from isaacsim.viewports.manager.bindings._bindings import describe_frame

        return describe_frame(self)

    @classmethod
    def from_metadata(
        cls,
        pixels: DLPackStorage | None,
        metadata: dict[str, Any],
        *,
        owner: object = None,
        depth_pixels: DLPackStorage | None = None,
    ) -> ViewportFrame:
        """Restore metadata and optional depth carried atomically with an image.

        Args:
            pixels: Received image storage.
            metadata: Metadata returned by a producer frame.
            owner: Object retaining the transport storage.
            depth_pixels: Optional CPU depth storage delivered with this capture.

        Returns:
            A retained frame with the original producer identity and calibration.

        Raises:
            ValueError: A required key is missing or has the wrong type, an identity or timestamp is malformed or does
                not fit in 64 bits, the camera or depth metadata is unsupported, the depth metadata and storage are not
                supplied together, or the restored frame is invalid.
        """
        from isaacsim.viewports.manager.bindings._bindings import restore_frame

        return restore_frame(pixels, metadata, owner, depth_pixels)

    def read_pixels(self) -> numpy.ndarray:
        """Return a CPU array, explicitly synchronizing/copying device storage when necessary.

        Native consumers should use `pixels` directly when they support its memory domain.
        This convenience conversion never changes the retained source frame.

        Returns:
            Read-only CPU pixels retaining their backing storage, or an explicit device-to-host copy.

        Raises:
            RuntimeError: The frame has no pixel array.
        """
        from isaacsim.viewports.manager.bindings._bindings import read_pixels

        return read_pixels(self)


def to_rgba8(pixels: numpy.typing.ArrayLike) -> numpy.ndarray:
    """Convert a rendered color frame to 8-bit RGBA for encoding.

    8-bit frames pass through; floating-point frames are clamped to [0, 1] and quantized, which shows an HDR output
    tone-mapped by clipping. A frame without alpha gets an opaque one.

    Args:
        pixels: CPU ``(height, width, 3 or 4)`` pixels of dtype uint8 or floating point; other float widths, such as
            float16, are converted to float32 first.

    Returns:
        Read-only ``(height, width, 4)`` uint8 pixels.

    Raises:
        ValueError: The frame is not a color image.
    """
    import numpy as np
    from isaacsim.viewports.manager.bindings._bindings import to_rgba8 as convert

    pixels = np.asarray(pixels)
    if np.issubdtype(pixels.dtype, np.floating) and pixels.dtype not in (np.float32, np.float64):
        pixels = pixels.astype(np.float32)
    return convert(np.ascontiguousarray(pixels))
