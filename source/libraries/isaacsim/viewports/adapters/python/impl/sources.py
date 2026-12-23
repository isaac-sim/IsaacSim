# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Frame sources a ``Viewport`` shows: a RenderProduct or camera sensor read from a context, or a callback's frames."""

from __future__ import annotations

import math
import threading
from abc import ABC, abstractmethod
from collections.abc import Callable, Iterator, Sequence
from contextlib import contextmanager
from typing import TYPE_CHECKING, Any, Protocol, TypedDict

import numpy as np
from isaacsim.common.exceptions import StatusError
from isaacsim.common.frames import frame_metadata_attribute
from isaacsim.common.profiling import ovpc
from isaacsim.viewports.adapters.bindings._bindings import read_publication as _read_publication
from isaacsim.viewports.adapters.impl.renderers import ContextOutput, RendererOutput

if TYPE_CHECKING:
    # Annotate with the owning module's ViewportFrame; isaacsim.viewports re-exports the same name.
    import isaacsim.viewports.manager
    from isaacsim.client.prims import Xform
    from isaacsim.common.interfaces import IContext
    from isaacsim.viewports.adapters.impl.camera import CameraNavigation
    from isaacsim.viewports.adapters.impl.frame_fetch import _FrameFetch, _FrameRecord


#: RenderVar data types that clients display directly as color.
_COLOR_TYPES = frozenset({"color4f", "color4h", "color3f", "color3h", "color4b", "uchar4"})


class DemandCallback(Protocol):
    """Callable that receives a pane's demand when it shows, hides or resizes a viewport."""

    def __call__(self, *, visible: bool, width: int, height: int) -> None:
        """Receive the demand.

        Args:
            visible: Whether a pane shows the viewport.
            width: Requested width in pixels.
            height: Requested height in pixels.
        """


class RenderVarDescription(TypedDict):
    """One output of a RenderProduct, as ``RenderProductSource.describe_render_vars`` reports it."""

    #: RenderVar prim path.
    path: str
    #: Last component of the path.
    name: str
    #: The RenderVar's ``sourceName``, or an empty string when it is not authored.
    source_name: str
    #: Whether the source shows this output.
    active: bool
    #: Whether clients can display this output.
    selectable: bool
    #: Description of the color preview that ``preview_pixels`` applies, or None for color outputs.
    preview: str | None
    #: Why clients cannot display this output, or None.
    reason: str | None


class _RenderVarEntry(TypedDict):
    # What a source reads once about each output of its product.
    path: str
    name: str
    source_name: str
    source_type: str
    preview: str | None
    reason: str | None


def _read_text(context: IContext, path: str, name: str) -> str:
    # Optional string attributes of a RenderVar; an unauthored one reads as empty.
    try:
        values = context.read(path, name)
    except StatusError:
        return ""
    return str(values[0]) if len(values) else ""


def _describe_output(context: IContext, path: str) -> _RenderVarEntry:
    """Describe one RenderVar of a product: its names, and how a client can display it.

    Args:
        context: Simulation data context that holds the RenderVar.
        path: RenderVar prim path.

    Returns:
        Path, name, source name and type, display preview, and the reason it cannot be displayed, or None.
    """
    source_name = _read_text(context, path, "sourceName")
    source_type = _read_text(context, path, "sourceType") or "raw"
    data_type = _read_text(context, path, "dataType")
    preview = RendererOutput.describe_preview(source_name, source_type) if source_name else {}
    reason = None
    if not source_name:
        reason = "RenderVar has no sourceName"
    elif not preview and data_type not in _COLOR_TYPES and (data_type or source_name not in {"LdrColor", "HdrColor"}):
        reason = f"{data_type or 'Untyped ' + source_name} output has no color preview"
    return {
        "path": path,
        "name": path.rsplit("/", 1)[-1],
        "source_name": source_name,
        "source_type": source_type,
        "preview": preview.get("description"),
        "reason": reason,
    }


def _targets(context: IContext, product: str, name: str) -> list[str]:
    """Read the targets of a RenderProduct relationship.

    A stage answers structurally, also while authoring, when relationships are not yet data. Other contexts, such as
    views and stage-free remote contexts, publish relationships as rows alongside other attributes, and so does a
    stage that does not support structural reads (``NOT_SUPPORTED``). A product the stage lacks (``NOT_FOUND``) is also
    read as rows, since a stage-backed remote context can read a product that only its host has; when the rows fail
    too, the ``NOT_FOUND`` propagates. Any other structural error propagates. Views also author prims but do not read
    relationship targets, so a stage is required too.

    Args:
        context: Context that holds the product.
        product: RenderProduct prim path.
        name: Relationship name, such as ``camera`` or ``orderedVars``.

    Returns:
        The target paths, in relationship order.

    Raises:
        isaacsim.common.exceptions.StatusError: The structural read fails with another code than ``NOT_SUPPORTED`` or
            ``NOT_FOUND``; it fails with ``NOT_FOUND`` and the row read fails too (the ``NOT_FOUND`` is raised); or
            the relationship cannot be read as a row.
    """
    from isaacsim.common.exceptions import StatusCode
    from isaacsim.common.interfaces import IPrim, IStage

    if isinstance(context, IStage) and isinstance(context, IPrim):
        try:
            return list(context.get_prim_relationship_targets(product, name)[0])
        except StatusError as error:
            if error.code == StatusCode.NOT_FOUND:
                try:
                    return list(context.read(product, name)[0])
                except StatusError:
                    raise error from None
            if error.code != StatusCode.NOT_SUPPORTED:
                raise
    return list(context.read(product, name)[0])


class _Source(ABC):
    """Outputs handed to a viewport manager, and the viewport that owns this source.

    The public members that :class:`Viewport` and viewers use, ``context``, ``render_vars``, ``render_var``,
    ``describe_render_vars``, ``select_render_var``, ``preview_pixels`` and ``read_publication``, are declared here and
    defined by each subclass.

    :class:`Viewport` is the only caller of the private members: it claims the source with ``_claim`` and returns it
    with ``_release`` when it refuses its other arguments, reads ``_closed`` to report whether it is closed, and
    registers ``_connect`` with the viewport manager. Each subclass sets ``provider`` and ``_default_id``, the
    ``source_id`` of a viewport given none, and defines ``_open``, which runs without this source's lock, and
    ``_check_navigation``. A subclass may define ``_adopt``, which receives each new output under the lock. A subclass
    whose ``_check_navigation`` accepts navigation also defines ``_click_lens``, which reads the click lens, and
    ``_write_camera``, which writes camera poses.
    """

    #: Provider name the viewport manager reports for this source.
    provider: str

    def __init__(self) -> None:
        # Serializes connects, output switches and camera writes with close.
        self._lock = threading.RLock()
        # Counts context reads that run without the lock; close waits for them before the context is released.
        self._reads = 0
        self._reads_done = threading.Condition(self._lock)
        self._closed = False
        self._owned = False
        # Outputs handed to the manager, closed with this source so no read outlives what it reads.
        self._outputs: list[RendererOutput] = []

    def _claim(self) -> None:
        # A viewport closes its source, so a source shown by two viewports would close under the other.
        with self._lock:
            if self._closed:
                raise RuntimeError("Viewport source is closed")
            if self._owned:
                raise RuntimeError("Viewport source already belongs to a viewport")
            self._owned = True

    def _release(self) -> None:
        # A viewport that refused its other arguments returns the source to the caller.
        with self._lock:
            self._owned = False

    @abstractmethod
    def _open(self) -> RendererOutput:
        """Open a frame subscription without holding this source's lock."""

    @abstractmethod
    def _check_navigation(self, navigation: CameraNavigation) -> None:
        """Raise ValueError unless a viewport over this source can navigate ``navigation``."""

    def _adopt(self, output: RendererOutput) -> None:
        # Called under the lock when a new output joins the outputs that later switches reach.
        pass

    @property
    @abstractmethod
    def context(self) -> IContext | None:
        """Borrowed context this source reads, or None when it reads none or is closed."""

    @property
    @abstractmethod
    def render_vars(self) -> tuple[str, ...]:
        """Listed RenderVar paths; empty for a source with one unnamed output.

        Not every listed path can be shown: ``describe_render_vars()`` reports which are ``selectable``.
        """

    @property
    @abstractmethod
    def render_var(self) -> str | None:
        """RenderVar path this source shows, or None for a source with one unnamed output."""

    @abstractmethod
    def describe_render_vars(self) -> list[RenderVarDescription]:
        """Describe the outputs a client menu offers, without reading the context.

        Returns:
            One entry per output.
        """

    @abstractmethod
    def select_render_var(self, render_var: str) -> None:
        """Show another output.

        Args:
            render_var: One of ``render_vars``.
        """

    @abstractmethod
    def preview_pixels(self, frame: isaacsim.viewports.manager.ViewportFrame) -> Any:
        """Convert a frame of the shown output for display.

        Args:
            frame: Frame read from this source.

        Returns:
            Displayable pixels.
        """

    @abstractmethod
    def read_publication(self, *, context: IContext | None = None) -> tuple[int, int]:
        """Read the generation and capture ordinal of the newest frame without reading pixel storage.

        Args:
            context: Reader for this call; omit to read this source's own.

        Returns:
            Generation and capture ordinal, or two zeros before the first publication.
        """

    @contextmanager
    def _reading(self) -> Iterator[None]:
        # Context reads can wait for a simulation step whose participants write the camera under the lock, so they
        # run without it; close waits for them instead.
        with self._lock:
            if self._closed:
                raise RuntimeError("Viewport source is closed")
            self._reads += 1
        try:
            yield
        finally:
            with self._lock:
                self._reads -= 1
                self._reads_done.notify_all()

    def _connect(self) -> RendererOutput:
        """Open a frame subscription when a pane first shows the viewport; the viewport manager calls this.

        Returns:
            Output that this source closes when it closes.

        Raises:
            RuntimeError: The source is closed.
        """
        with self._reading():
            output = self._open()
            with self._lock:
                if not self._closed:
                    # The manager closes an output when its last pane closes and connects again later, so drop closed
                    # ones.
                    self._outputs = [kept for kept in self._outputs if not kept.closed]
                    self._outputs.append(output)
                    self._adopt(output)
                    return output
            # The source closed while the output opened, so its close did not see this output.
            output.close()
            raise RuntimeError("Viewport source is closed")

    def close(self) -> None:
        """Close the outputs given to the manager, waiting for running opens, publication reads, and frame reads."""
        with self._lock:
            if self._closed:
                return
            # After this, connect refuses new outputs, so the list below is complete once running opens finish.
            self._closed = True
            self._reads_done.wait_for(lambda: not self._reads)
            outputs, self._outputs = self._outputs, []
        # Each close waits for that output's running read, so none runs after this loop.
        for output in outputs:
            output.close()


class RenderProductSource(_Source):
    """Show a RenderProduct's outputs that a renderer publishes into a borrowed context.

    Frames are the viewport frames that a renderer participant or ``StageRenderer`` publishes, such as OVRTX or OpenGL,
    read from the context in the renderer's process. A sensor participant publishes sensor outputs instead; show those
    with :class:`SensorOutputSource`. A viewport over this source can navigate the product's camera and report click
    rays. The viewport closes it; close the viewport before releasing the context.

    Args:
        context: Scene/data context, with frame publication and camera-write capabilities.
        product: RenderProduct to display.
        render_var: Output to show first; defaults to the product's first RenderVar that clients can display. Pass it
            for data-only contexts without relationship inspection, which then can only show this output. An output
            that the product does not list is offered first, alongside the product's own outputs.

    Raises:
        ValueError: ``render_var`` cannot be displayed, or it is omitted for a product without an output that clients
            can display.
        isaacsim.common.exceptions.StatusError: The RenderVar or RenderProduct cannot be read from the context.
    """

    provider = "context"

    def __init__(self, context: IContext, product: str, *, render_var: str | None = None) -> None:
        super().__init__()
        # Read once, so listing and switching outputs never read the context from a client thread.
        self._render_vars, render_var = self._choose_output(context, product, render_var)
        self._context = context
        self._product = product
        self._render_var = render_var
        # The source identifier a viewport uses when it is given none.
        self._default_id = render_var
        self._metadata_attribute = frame_metadata_attribute(product)
        self._camera_xform: Xform | None = None
        # RenderVar each output opened with, keyed by output identity, until the output joins the switched outputs.
        self._opened: dict[int, str] = {}

    def _choose_output(
        self, context: IContext, product: str, render_var: str | None
    ) -> tuple[dict[str, _RenderVarEntry], str]:
        # The product's outputs, described, and the one to show first; a subclass that shows other outputs overrides.
        try:
            variables = _targets(context, product, "orderedVars")
        except StatusError:
            # A context that does not expose relationships still shows an explicit output.
            if render_var is None:
                raise
            variables = []
        if render_var is not None:
            # Fail on a missing output here, as the context reports it, rather than as an undisplayable one.
            ContextOutput(context, render_var, product).close()
            if render_var not in variables:
                variables.insert(0, render_var)
        render_vars = {path: _describe_output(context, path) for path in variables}
        if render_var is None:
            render_var = next((path for path, entry in render_vars.items() if entry["reason"] is None), None)
            if render_var is None:
                raise ValueError(f"{product} has no output that clients can display; specify render_var")
            ContextOutput(context, render_var, product).close()
        elif (reason := render_vars[render_var]["reason"]) is not None:
            raise ValueError(f"{render_var} cannot be displayed: {reason}")
        return render_vars, render_var

    def _open(self) -> RendererOutput:
        with self._lock:
            context, render_var = self._context, self._render_var
        output = ContextOutput(context, render_var, self._product)
        with self._lock:
            self._opened[id(output)] = render_var
        return output

    def _adopt(self, output: RendererOutput) -> None:
        # A switch while the output opened did not reach it. It has no running read yet, so this does not wait.
        if self._opened.pop(id(output), self._render_var) != self._render_var:
            output.select_render_var(self._render_var)

    @property
    def context(self) -> IContext | None:
        """Borrowed scene/data context this source reads, or None once closed."""
        return self._context

    @property
    def product(self) -> str:
        """RenderProduct path this source shows."""
        return self._product

    @property
    def render_vars(self) -> tuple[str, ...]:
        """RenderVar paths of the product, in its ``orderedVars`` order."""
        return tuple(self._render_vars)

    @property
    def render_var(self) -> str:
        """RenderVar path that this source shows."""
        with self._lock:
            return self._render_var

    def describe_render_vars(self) -> list[RenderVarDescription]:
        """Describe the product's outputs for a client menu, without reading the context.

        Returns:
            One entry per RenderVar with its ``path``, ``name``, ``source_name``, whether it is ``active`` and
            ``selectable``, its ``preview`` description, and the ``reason`` it cannot be displayed.
        """
        with self._lock:
            active = self._render_var
        return [
            {
                "path": entry["path"],
                "name": entry["name"],
                "source_name": entry["source_name"],
                "active": entry["path"] == active,
                "selectable": entry["reason"] is None,
                "preview": entry["preview"],
                "reason": entry["reason"],
            }
            for entry in self._render_vars.values()
        ]

    def select_render_var(self, render_var: str) -> None:
        """Show another output of the product; open subscriptions switch with the next frame they read.

        Args:
            render_var: One of ``render_vars``.

        Raises:
            RuntimeError: The source is closed.
            ValueError: ``render_var`` is not an output of the product, or clients cannot display it.
        """
        entry = self._render_vars.get(render_var)
        if entry is None:
            raise ValueError(f"{render_var} is not an output of {self._product}")
        if entry["reason"] is not None:
            raise ValueError(f"{render_var} cannot be displayed: {entry['reason']}")
        with self._lock:
            if self._closed:
                raise RuntimeError("Viewport source is closed")
            self._render_var = render_var
            # Each switch waits for that output's running read, so no later read uses the previous output.
            for output in self._outputs:
                output.select_render_var(render_var)

    def preview_pixels(self, frame: isaacsim.viewports.manager.ViewportFrame) -> Any:
        """Convert a frame of the shown output for display, such as depth to grayscale; color is unchanged.

        Args:
            frame: Frame read from this source.

        Returns:
            A float32 CPU array of shape (height, width, 3) for depth, distance and normal outputs, or the frame's own
            pixel storage for color outputs.

        Raises:
            ValueError: The frame does not have the shape of the shown output, such as a frame read before a switch.
        """
        with self._lock:
            entry = self._render_vars[self._render_var]
        if entry["preview"] is None:
            return frame.pixels
        return RendererOutput.preview_pixels(frame, entry["source_name"], entry["source_type"])

    def read_publication(self, *, context: IContext | None = None) -> tuple[int, int]:
        """Read the producer generation and capture ordinal without reading pixel storage.

        Args:
            context: Active simulation view for ordered participant reads; omit to read completed output.

        Returns:
            Producer generation and capture ordinal, or two zeros before the first publication.

        Raises:
            RuntimeError: The source is closed.
            StatusError: The context rejected the metadata read.
            TypeError: The context is not a native simulation reader.
            ValueError: Publication metadata is malformed.
        """
        with self._reading():
            with self._lock:
                reader = self._context if context is None else context
                render_var = self._render_var
            return _read_publication(reader, render_var, self._metadata_attribute)

    def _check_navigation(self, navigation: CameraNavigation) -> None:
        """Check that ``navigation`` moves the product's camera.

        Args:
            navigation: Camera a viewport navigates.

        Raises:
            ValueError: ``navigation.path`` is not the RenderProduct camera.
        """
        if _targets(self._context, self._product, "camera") != [navigation.path]:
            raise ValueError("CameraNavigation.path must match the RenderProduct camera")

    def _click_lens(self, camera_path: str) -> tuple[float, float]:
        """Return the horizontal half-angle tangent and image aspect used for click rays.

        Renderers conform the vertical aperture to the product aspect, so only the horizontal aperture is read.
        Lens and crop modes that this model cannot represent are rejected rather than producing rays that miss.

        Args:
            camera_path: Camera prim path.

        Returns:
            The tangent of the horizontal half-angle, and the image height divided by its width.

        Raises:
            StatusError: The resolution, horizontal aperture, or focal length cannot be read.
            ValueError: The camera is not perspective, has aperture offsets, the product crops its data window,
                or the resolution, aperture, or focal length is not finite and positive.
        """
        context, product = self._context, self._product

        def value(path: str, name: str, default: Any = None) -> Any:
            try:
                data = context.read(path, name)
            except StatusError:
                if default is None:
                    raise
                return default
            data = data.numpy() if hasattr(data, "numpy") else data
            return np.asarray(data).reshape(-1)

        if str(value(camera_path, "projection", ["perspective"])[0]) != "perspective":
            raise ValueError("on_click requires a perspective camera")
        if any(
            value(camera_path, name, [0.0])[0] != 0 for name in ("horizontalApertureOffset", "verticalApertureOffset")
        ):
            raise ValueError("on_click does not support camera aperture offsets")
        if not np.allclose(value(product, "dataWindowNDC", [0.0, 0.0, 1.0, 1.0]), (0, 0, 1, 1)):
            raise ValueError("on_click does not support a RenderProduct dataWindowNDC crop")
        width, height = (float(size) for size in value(product, "resolution"))
        aperture = float(value(camera_path, "horizontalAperture")[0])
        focal = float(value(camera_path, "focalLength")[0])
        if not all(math.isfinite(size) and size > 0 for size in (width, height, aperture, focal)):
            raise ValueError("on_click requires a finite positive resolution, horizontal aperture and focal length")
        return aperture / (2 * focal), height / width

    def _write_camera(self, camera_path: str, transform: Sequence[float], *, context: IContext | None = None) -> None:
        """Write a row-major world transform that the viewport already validated to the camera prim.

        Args:
            camera_path: Camera prim path.
            transform: Sixteen row-vector matrix components, including translation in the last row.
            context: Active simulation view for scheduled writes; omit for direct context authoring.

        Raises:
            RuntimeError: The source is closed.
            StatusError: The context rejected the camera pose.
        """
        matrix = np.asarray(transform, dtype=np.float64).reshape(4, 4)
        with self._lock:
            if self._closed:
                raise RuntimeError("Viewport source is closed")
            if context is not None:
                from isaacsim.viewports.authoring import parent_world_matrix

                local = matrix @ np.linalg.inv(parent_world_matrix(context, camera_path))
                context.write(camera_path, "omni:xform", local.reshape(1, 16))
                return
            # The symmetric quaternion eigenproblem is stable at 180 degrees. USD
            # matrices multiply row vectors; the antisymmetric terms reflect that.
            xx, xy, xz, yx, yy, yz, zx, zy, zz = matrix[:3, :3].ravel()
            eigenproblem = np.asarray(
                [
                    [xx - yy - zz, xy + yx, xz + zx, yz - zy],
                    [xy + yx, yy - xx - zz, yz + zy, zx - xz],
                    [xz + zx, yz + zy, zz - xx - yy, xy - yx],
                    [yz - zy, zx - xz, xy - yx, xx + yy + zz],
                ]
            )
            orientation = np.linalg.eigh(eigenproblem)[1][:, -1]
            if self._camera_xform is None:
                from isaacsim.client.prims import Xform

                self._camera_xform = Xform(self._context, camera_path)
            self._camera_xform.set_world_poses(positions=matrix[3:4, :3], orientations=orientation.reshape(1, 4))

    def close(self) -> None:
        """Close the outputs given to the manager, waiting for running opens and reads, then release the context."""
        super().close()
        with self._lock:
            self._camera_xform = None
            self._context = None
            # A connect refused by this close never adopts the output it opened.
            self._opened.clear()


class SensorOutputSource(RenderProductSource):
    """Show the color output that a camera sensor publishes, read through a borrowed context.

    A sensor participant publishes each frame of a camera sensor as sensor output attributes on the RenderVar, in the
    process that runs the simulation. This source reads them through ``context``, so the viewer can run in another
    process than the sensor: pass the ``RemoteContext`` of a process that joined the run, preferably a stage-free one.
    The renderer needs no viewer API. To follow navigation it must read the camera's ``omni:xform``, which a joined
    renderer declares in its ``sync`` inputs.

    Navigation, click rays and camera writes are those of :class:`RenderProductSource`. The first viewer control writes
    the navigation's initial pose to the camera that every reader of the product sees, so navigate a camera dedicated to
    the viewer. A source shows one output: a color output (``LdrColor`` or ``LdrColorSD``) that is a child of the
    product. Make another source and viewport to show another output. An invalid frame is not shown; a window keeps the
    last valid image until the next valid frame, also when the producer stops publishing.

    Args:
        context: Context that reads the simulation's data, such as a stage-free ``RemoteContext``, or a finalized
            context in the process that runs the simulation.
        product: RenderProduct of the camera sensor, with one ``camera`` target.
        render_var: Output to show; defaults to the product's first color output in ``orderedVars`` order.

    Raises:
        ValueError: The product does not have exactly one camera, ``render_var`` is not one of its outputs, or the
            output is not a color output that is a child of the product, or the product has no such output.
        isaacsim.common.exceptions.StatusError: The product's relationships cannot be read from the context.
    """

    def __init__(self, context: IContext, product: str, *, render_var: str | None = None) -> None:
        from isaacsim.viewports.adapters.impl.frame_fetch import _InlineFetch

        super().__init__(context, product, render_var=render_var)
        self._fetch: _FrameFetch = _InlineFetch(self._render_var)
        # Frame shown last, which only frame reads replace.
        self._frame: isaacsim.viewports.manager.ViewportFrame | None = None
        # Publication order: the newest frame identity of this generation, seen through this source's context, and a
        # count of those observations, which tells a lagging read from a producer that restarted lower.
        self._generation = 1
        self._newest: int | None = None
        self._observations = 0
        # A direct camera pose the host refused as a second write at one input, written again before the next read.
        self._deferred: tuple[str, Any] | None = None

    def _choose_output(
        self, context: IContext, product: str, render_var: str | None
    ) -> tuple[dict[str, _RenderVarEntry], str]:
        # The base choice previews any output and reads renderer frames, so this source shows only color children.
        cameras = _targets(context, product, "camera")
        if len(cameras) != 1:
            raise ValueError(f"{product} needs exactly one camera, has {len(cameras)}")
        # Only authored data is read, as a product has no frame before its sensor first publishes.
        render_vars = {
            path: self._describe_sensor_output(context, product, path)
            for path in _targets(context, product, "orderedVars")
        }
        if render_var is None:
            render_var = next((path for path, entry in render_vars.items() if entry["reason"] is None), None)
            if render_var is None:
                raise ValueError(f"{product} has no color sensor output that is a child of the product")
        elif render_var not in render_vars:
            raise ValueError(f"{render_var} is not an output of {product}")
        elif (reason := render_vars[render_var]["reason"]) is not None:
            raise ValueError(f"{render_var} cannot be displayed: {reason}")
        return render_vars, render_var

    @staticmethod
    def _describe_sensor_output(context: IContext, product: str, path: str) -> _RenderVarEntry:
        from isaacsim.viewports.adapters.impl.frame_fetch import COLOR_OUTPUTS

        entry = _describe_output(context, path)
        if path.rsplit("/", 1)[0] != product:
            reason = "not a child of the product"
        elif entry["source_name"] not in COLOR_OUTPUTS:
            reason = "not a color sensor output"
        else:
            reason = None
        return {**entry, "preview": None, "reason": reason}

    def _open(self) -> RendererOutput:
        # No demand: the sensor's resolution belongs to the product that other readers share, not to a pane.
        return RendererOutput(self._read_frame, demand=None, memory="cpu")

    def _adopt(self, output: RendererOutput) -> None:
        # One output per source, so nothing switches.
        pass

    def _observe(self, record: _FrameRecord, observations: int) -> int:
        # Under the lock: the only writer of the generation and the newest identity; returns the record's generation.
        # A sensor's frameId keeps rising across runs and producers that publish to one RenderVar, so it alone orders
        # publications. ``observations`` is the count when the read began: a lower identity is a new generation, a
        # restarted RenderVar, only if nothing newer was seen while the read ran; otherwise it is a read that lagged.
        if self._newest is None or record.frame_id > self._newest:
            self._newest = record.frame_id
            self._observations += 1
        elif record.frame_id < self._newest and observations == self._observations:
            self._generation += 1
            self._newest = record.frame_id
            self._observations += 1
        return self._generation

    def _published(self) -> tuple[int, int]:
        # Under the lock. Capture ordinals are the frame identity plus one, so a first frame of identity zero counts.
        return (0, 0) if self._newest is None else (self._generation, self._newest + 1)

    @ovpc.profile(
        name="SensorOutputSource._read_frame",
        category="isaacsim.viewports.adapters",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def _read_frame(self) -> isaacsim.viewports.manager.ViewportFrame | None:
        from isaacsim.common.exceptions import StatusCode
        from isaacsim.viewports.manager import ViewportFrame

        with self._lock:
            if self._closed:
                return None
            reader, fetch, cached, observations = self._context, self._fetch, self._frame, self._observations
        with self._reading():
            try:
                record = fetch.latest(reader)
                if record is None:
                    return None
                # The key leaves out the generation: a restarted RenderVar whose first frame repeats the shown identity
                # and capture end shows the shown pixels until its next frame.
                if cached is not None and (cached.frame_id, cached.time_ns) == (record.frame_id, record.end_ns):
                    return cached
                payload = fetch.payload(reader, record)
            except StatusError as error:
                # A state the host no longer retains is read again at the next frame.
                if error.code == StatusCode.OUT_OF_RANGE:
                    return cached
                raise
        if payload is None:
            return None
        record = payload.record
        with self._lock:
            generation = self._observe(record, observations)
            shown = self._frame
            # Pixels older than the frame shown, as a slower read of another pane can return, are not shown again.
            if shown is not None and (generation, record.frame_id) < (shown.generation, shown.frame_id):
                return shown
            frame = ViewportFrame(
                pixels=payload.pixels,
                frame_id=record.frame_id,
                time_ns=record.end_ns,
                memory=payload.memory,
                owner=payload.owner,
                generation=generation,
                capture_id=record.frame_id + 1,
            )
            if not self._closed:
                self._frame = frame
        return frame

    def describe_render_vars(self) -> list[RenderVarDescription]:
        """Describe the product's outputs; only the shown one is selectable.

        Returns:
            One entry per RenderVar, as :meth:`RenderProductSource.describe_render_vars` reports it, with every other
            output marked not selectable and the reason.
        """
        entries = super().describe_render_vars()
        for entry in entries:
            if not entry["active"] and entry["reason"] is None:
                entry["selectable"] = False
                entry["reason"] = "a SensorOutputSource shows one output"
        return entries

    def select_render_var(self, render_var: str) -> None:
        """Keep the shown output; a sensor output source shows one output.

        Args:
            render_var: The shown output, which is accepted and changes nothing.

        Raises:
            RuntimeError: The source is closed.
            ValueError: ``render_var`` is another output.
        """
        with self._lock:
            if self._closed:
                raise RuntimeError("Viewport source is closed")
            if render_var != self._render_var:
                raise ValueError(
                    f"A SensorOutputSource shows one output, {self._render_var}; make another source to show {render_var}"
                )

    def read_publication(self, *, context: IContext | None = None) -> tuple[int, int]:
        """Read the newest frame's generation and capture ordinal without reading its pixels.

        The capture ordinal is the sensor's frame identity plus one, so it is never zero for a published frame. The
        generation changes when this source's context sees the frame identity restart lower, as for a new RenderVar;
        a new run or producer on the same RenderVar continues the identity.

        Args:
            context: Reader for this call, such as an activation's simulation view; omit to read this source's context.

        Returns:
            Generation and capture ordinal of the newest valid frame seen through this source's context, or two zeros
            before the first. With ``context``, those of the frame that reader sees, which leave this source's own
            unchanged; when it sees none, this source's own. A frame whose schema is unsupported or whose attributes
            are malformed leaves them unchanged; reading its pixels raises.

        Raises:
            RuntimeError: The source is closed.
            isaacsim.common.exceptions.StatusError: The context rejected the read, or rejected the waiting camera pose
                for another reason than a second write at one input.
        """
        from isaacsim.common.exceptions import StatusCode

        with self._reading():
            with self._lock:
                reader, fetch, observations = (
                    (self._context if context is None else context),
                    self._fetch,
                    self._observations,
                )
                if context is None:
                    self._write_deferred()
            try:
                record = fetch.latest(reader)
            except StatusError as error:
                if error.code != StatusCode.OUT_OF_RANGE:
                    raise
                record = None
            except ValueError:
                # The pane's read reports the frame's error; the viewer's control keeps running for every pane.
                record = None
            with self._lock:
                if record is None:
                    return self._published()
                if context is not None:
                    # Another reader, such as an activation's view, can lag: it answers for itself and changes nothing.
                    return self._generation, record.frame_id + 1
                self._observe(record, observations)
                return self._published()

    def _write_deferred(self) -> None:
        # Under the lock, so the pose found waiting is the one written and no newer pose lands in between.
        if self._deferred is not None:
            camera_path, transform = self._deferred
            self._write_camera(camera_path, transform)

    def _write_camera(self, camera_path: str, transform: Sequence[float], *, context: IContext | None = None) -> None:
        """Write the camera pose; a direct write the host refuses as a second at one input is written again later.

        Args:
            camera_path: Camera prim path.
            transform: Sixteen row-vector matrix components, including translation in the last row.
            context: Active simulation view for scheduled writes; omit for direct context authoring.

        Raises:
            RuntimeError: The source is closed.
            StatusError: The context rejected the camera pose for another reason.
        """
        from isaacsim.common.exceptions import StatusCode

        if context is not None:
            with self._lock:
                super()._write_camera(camera_path, transform, context=context)
                # The activation's pose is newer than one still waiting for a direct write.
                self._deferred = None
            return
        with self._lock:
            # A newer pose replaces one still waiting.
            self._deferred = None
            try:
                super()._write_camera(camera_path, transform)
            except StatusError as error:
                if error.code != StatusCode.WRITE_CONFLICT:
                    raise
                self._deferred = (camera_path, np.array(transform, dtype=np.float64).reshape(4, 4))

    def close(self) -> None:
        """Close the outputs given to the manager, waiting for running reads, then release the context and frames."""
        try:
            super().close()
        finally:
            with self._lock:
                fetch, self._frame, self._deferred = self._fetch, None, None
            fetch.close()


class CallbackSource(_Source):
    """Show frames that an application callback returns, such as images from a renderer outside the context.

    A viewport over this source only displays frames: it cannot navigate a camera, report clicks or switch outputs.

    Args:
        read: Callable that returns the newest ``ViewportFrame``, or None when none is available. The viewport
            manager calls it from its own threads.
        demand: Callable that receives ``visible``, ``width`` and ``height`` keyword arguments when a pane shows or
            hides the viewport or resizes, or None.
        memory: Memory domain reported before the first frame: ``"cpu"`` or ``"cuda"``.

    Raises:
        TypeError: ``read`` is not callable, or ``demand`` is neither callable nor None.
        ValueError: ``memory`` is neither ``"cpu"`` nor ``"cuda"``.
    """

    provider = "callback"
    # A callback source has no natural identifier, so its viewport needs a source_id.
    _default_id = None

    def __init__(
        self,
        read: Callable[[], isaacsim.viewports.manager.ViewportFrame | None],
        *,
        demand: DemandCallback | None = None,
        memory: str = "cpu",
    ) -> None:
        if not callable(read):
            raise TypeError(f"CallbackSource read must be callable, got {type(read).__name__}")
        if demand is not None and not callable(demand):
            raise TypeError(f"CallbackSource demand must be callable or None, got {type(demand).__name__}")
        if memory not in ("cpu", "cuda"):
            raise ValueError(f"CallbackSource memory must be cpu or cuda, got {memory!r}")
        super().__init__()
        self._read = read
        self._demand = demand
        self._memory = memory
        self._publication = (0, 0)

    @property
    def context(self) -> None:
        """Always None; a callback source reads no context."""
        return None

    @property
    def render_vars(self) -> tuple[str, ...]:
        """Always empty; a callback source has one unnamed output."""
        return ()

    @property
    def render_var(self) -> None:
        """Always None; a callback source has one unnamed output."""
        return None

    def _read_frame(self) -> isaacsim.viewports.manager.ViewportFrame | None:
        frame = self._read()
        if frame is not None:
            # A ViewportFrame defaults its capture to its sequence; frames of other types may leave it unset.
            capture = frame.capture_id if frame.capture_id is not None else frame.frame_id
            with self._lock:
                self._publication = (frame.generation, capture)
        return frame

    def _open(self) -> RendererOutput:
        return RendererOutput(self._read_frame, demand=self._demand, memory=self._memory)

    def close(self) -> None:
        """Close the outputs given to the manager, waiting for running opens and reads, then release the callbacks."""
        super().close()
        with self._lock:
            self._read = self._demand = None

    def describe_render_vars(self) -> list[RenderVarDescription]:
        """Report no outputs to choose between.

        Returns:
            An empty list.
        """
        return []

    def select_render_var(self, render_var: str) -> None:
        """Refuse a switch: a callback source has one output.

        Args:
            render_var: Requested output.

        Raises:
            ValueError: Always.
        """
        raise ValueError(f"{render_var} is not an output of a callback source")

    def preview_pixels(self, frame: isaacsim.viewports.manager.ViewportFrame) -> Any:
        """Return a frame's pixels unchanged; the callback returns displayable images.

        Args:
            frame: Frame read from this source.

        Returns:
            The frame's pixels.
        """
        return frame.pixels

    def read_publication(self, *, context: IContext | None = None) -> tuple[int, int]:
        """Return the generation and capture of the newest frame the callback returned.

        Args:
            context: Ignored; a callback source reads no context.

        Returns:
            Generation and capture ordinal, defaulting to the frame sequence, or two zeros before the first frame.

        Raises:
            RuntimeError: The source is closed.
        """
        with self._lock:
            if self._closed:
                raise RuntimeError("Viewport source is closed")
            return self._publication

    def _check_navigation(self, navigation: CameraNavigation) -> None:
        """Refuse navigation: the viewer cannot move the camera that produces these frames.

        Args:
            navigation: Requested camera navigation.

        Raises:
            ValueError: Always.
        """
        raise ValueError("A CallbackSource has no camera to navigate")
