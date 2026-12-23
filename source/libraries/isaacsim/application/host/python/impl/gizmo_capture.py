# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Capture overlay calibration after physics and before the renderer's activation."""

from __future__ import annotations

import threading
from collections import OrderedDict
from dataclasses import replace
from typing import Any

import numpy as np
from isaacsim.common.exceptions import StatusError
from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc
from isaacsim.viewports.authoring import read_capture_value, world_matrix
from isaacsim.viewports.manager import CameraSnapshot

_LOGGER = Logger(__name__)


class GizmoCapture:
    """Bounded, world-local calibration history keyed by renderer activation time.

    The application attaches this reader after pose publication and before rendering,
    at the renderer's rate. A missing exact match disables overlays; latest camera
    state is never substituted. Each client contributes up to 128 selected transforms.

    Args:
        products: Render product paths available for calibration.
        bodies: Body paths with authoritative physics world matrices.
        meters_per_unit: Stage distance scale in meters.
        authoring: Optional session supplying group bounds and active-prim axes.
    """

    def __init__(self, products: list[str], bodies: set[str], meters_per_unit: float, authoring: Any = None) -> None:
        self.products = products
        self.bodies = bodies
        self.meters_per_unit = meters_per_unit
        self.authoring = authoring
        self._lock = threading.Lock()
        self._selections: dict[str, tuple[str, ...]] = {}
        self._disabled_products: set[str] = set()
        self._captures: OrderedDict[int, dict] = OrderedDict()
        self._errors: dict[str, dict[str, str]] = {}

    def select(self, paths: list[str], *, owner: str = "") -> None:
        """Select overlay targets without changing rendering production.

        Args:
            paths: Selected prim paths; empty or oversized selections disable the overlay.
            owner: Session identifier; each client retains its own target.

        Example:

            .. code-block:: python

                capture.select(["/World/Cube"])
                capture.select([])  # Clear the overlay selection.
        """
        with self._lock:
            if 0 < len(paths) <= 128:
                self._selections[owner] = tuple(paths)
            else:
                self._selections.pop(owner, None)

    def add_product(self, product: str) -> None:
        """Register a new viewport for calibration, initially inactive.

        Args:
            product: New render product path.
        """
        with self._lock:
            if product not in self.products:
                self.products.append(product)
            self._disabled_products.add(product)

    def remove_product(self, product: str) -> None:
        """Stop calibrating a viewport after its pane closes.

        Args:
            product: Retired render product path.
        """
        with self._lock:
            if product in self.products:
                self.products.remove(product)
            self._disabled_products.discard(product)

    def set_product_enabled(self, product: str, enabled: bool) -> None:
        """Match calibration work to renderer demand for a product.

        Args:
            product: Render product path.
            enabled: Whether the renderer will produce frames for this product.

        Example:

            .. code-block:: python

                capture.set_product_enabled("/Render/Viewport_0", False)
        """
        with self._lock:
            if enabled:
                self._disabled_products.discard(product)
            else:
                self._disabled_products.add(product)

    @ovpc.profile(
        name="GizmoCapture.capture", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX
    )
    def capture(self, view: Any) -> dict:
        """Capture calibration after physics and before rendering in the same activation cycle.

        Args:
            view: Active calibration participant simulation view.

        Returns:
            Errors grouped by selected paths and products; new failures are logged once.
            Healthy calibration is retained for frame attachment.

        Example:

            .. code-block:: python

                capture_worker.add_reader("calibration", capture.capture)
        """
        with self._lock:
            selections = tuple(self._selections.values())
            selected = tuple(dict.fromkeys(path for paths in self._selections.values() for path in paths))
            active_products = tuple(product for product in self.products if product not in self._disabled_products)
        if not active_products:
            selections, selected = (), ()
        # Calibration is activation-local: shared cameras/products reuse reads, never stale frames.
        values: dict[tuple[str, str], Any] = {}
        read_errors: dict[tuple[str, str], Exception] = {}
        worlds: dict[str, np.ndarray] = {}

        def read(path: str, name: str) -> Any:
            """Reuse a calibration value or its failure within this activation.

            A failed read is remembered, so a later read of the same ``path`` and ``name`` in this activation
            raises the same exception again.

            Args:
                path: Absolute prim path to read.
                name: Calibration attribute name.

            Returns:
                The calibration value read for ``path`` and ``name``.

            Raises:
                StatusError: If the prim or attribute cannot be read in this activation.
                RuntimeError: Propagated from ``read_capture_value`` if converting the value fails, for
                    example a failed array export or cast.
                ValueError: Propagated from ``read_capture_value`` if a conversion rejects the value.
                IndexError: If the value read has no element for the prim.
            """
            key = path, name
            if key in read_errors:
                raise read_errors[key]
            if key not in values:
                try:
                    values[key] = read_capture_value(view, path, name)
                except (StatusError, RuntimeError, ValueError, IndexError) as error:
                    read_errors[key] = error
                    raise
            return values[key]

        def read_matrix(path: str) -> np.ndarray:
            """Compute each selected or camera transform once per activation."""
            if path not in worlds:
                worlds[path] = world_matrix(view, path, self.bodies)
            return worlds[path]

        errors = {"paths": {}, "products": {}}
        matrices = {}
        for path in selected:
            try:
                matrices[path] = read_matrix(path).reshape(-1)
            except (StatusError, RuntimeError, ValueError, IndexError) as error:
                errors["paths"][path] = str(error)
        transforms = [(path, tuple(value)) for path, value in matrices.items()]
        if self.authoring is not None:
            for paths in dict.fromkeys(selections):
                if len(paths) < 2:
                    continue
                try:
                    frame = self.authoring.selection_frame(list(paths), matrices)
                    transforms.append((frame["pivot_key"], tuple(frame["matrix"])))
                except (KeyError, RuntimeError, ValueError, np.linalg.LinAlgError):
                    continue
        transforms = tuple(transforms)
        products = {}
        for product in active_products:
            try:
                camera_path = str(read(product, "camera")[0])
                camera_world = read_matrix(camera_path)
                width, height = map(int, read(product, "resolution"))
                # These backends currently conform the vertical aperture to the product
                # aspect. Do not fabricate calibration for unsupported lens/crop modes.
                if str(read(camera_path, "projection")) != "perspective":
                    continue
                focal = float(read(camera_path, "focalLength"))
                aperture = float(read(camera_path, "horizontalAperture"))
                if min(width, height, focal, aperture) <= 0:
                    continue
                offset = False
                for name in ("horizontalApertureOffset", "verticalApertureOffset"):
                    try:
                        offset |= abs(float(read(camera_path, name))) > 1e-8
                    except (StatusError, RuntimeError, ValueError, IndexError):
                        pass
                if offset:
                    continue
                try:
                    crop = np.asarray(read(product, "dataWindowNDC"))
                    if not np.allclose(crop, [0, 0, 1, 1]):
                        continue
                except (StatusError, RuntimeError, ValueError, IndexError):
                    pass
                near, far = map(float, read(camera_path, "clippingRange"))
                if not 0 < near < far:
                    continue
                projection = np.zeros((4, 4))
                projection[0, 0] = 2 * focal / aperture
                projection[1, 1] = projection[0, 0] * width / height
                projection[2, 2] = -(far + near) / (far - near)
                projection[2, 3] = -2 * far * near / (far - near)
                projection[3, 2] = -1
                camera = CameraSnapshot(
                    np.linalg.inv(camera_world).T,
                    projection,
                    width,
                    height,
                    self.meters_per_unit,
                )
                color_vars = set()
                for var in read(product, "orderedVars"):
                    if str(read(str(var), "sourceName")) == "LdrColor":
                        color_vars.add(str(var))
                products[product] = (camera, transforms, color_vars)
            except (StatusError, RuntimeError, ValueError, IndexError, np.linalg.LinAlgError) as error:
                errors["products"][product] = str(error)
        with self._lock:
            changed_errors = [
                (kind, path, message)
                for kind, rows in errors.items()
                for path, message in rows.items()
                if self._errors.get(kind, {}).get(path) != message
            ]
            self._errors = errors
            self._captures[int(view.current_time)] = products
            while len(self._captures) > 128:
                self._captures.popitem(last=False)
        for kind, path, message in changed_errors:
            _LOGGER.warning(f"Calibration unavailable for {kind} {path}: {message}")
        return {"errors": errors} if any(errors.values()) else {}

    def attach(self, frame: Any, product: str, render_var: str | None = None) -> Any:
        """Attach calibration matching the exact image activation time.

        Args:
            frame: Image frame, or None when no image is available.
            product: Render product path.
            render_var: Optional render-var path used to restrict overlays to RGB output.

        Returns:
            A frame with matching calibration, or None when frame is None. Unmatched captures have no overlay.

        Example:

            .. code-block:: python

                annotated = capture.attach(frame, "/Render/Product", "/Render/Color")
                print(annotated.camera is not None)  # True only when matching calibration was captured.
        """
        if frame is None:
            return None
        with self._lock:
            camera, transforms, color_vars = self._captures.get(frame.time_ns, {}).get(product, (None, (), set()))
        if render_var is not None and render_var not in color_vars:
            transforms = ()
        return replace(frame, camera=camera, transforms=transforms)

    def wrap(self, output: Any, product: str, render_var: str) -> Any:
        """Decorate renderer frames with calibration while retaining output controls.

        Args:
            output: Renderer output exposing read_frame and presentation controls.
            product: Render product path.
            render_var: Render-var path associated with this output.

        Returns:
            An output adapter whose frames carry matching calibration.

        Example:

            .. code-block:: python

                output = capture.wrap(renderer_output, "/Render/Product", "/Render/Color")
                frame = output.read_frame()
        """
        capture = self

        class CapturedOutput:
            def read_frame(self) -> Any:
                return capture.attach(output.read_frame(), product, render_var)

            def __getattr__(self, name: str) -> Any:
                return getattr(output, name)

        return CapturedOutput()
