# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Leased live poses, applied exclusively inside an orchestration activation.

The backend is independent of rendering. Commands are ordered, never coalesced,
and receipts belong to one world. A disconnected client loses its hold after the
lease expires. Live poses never author the scene's starting pose.
"""

from __future__ import annotations

from typing import Any, Protocol

import numpy as np
from isaacsim.viewports.authoring.bindings._bindings import LiveManipulation, pose_values

__all__ = ["ActivationView", "LiveManipulation", "PoseBackend", "pose_values"]


class ActivationView(Protocol):
    """Simulation view of a participant activation, as ``LiveManipulation`` reads it.

    ``isaacsim.common.interfaces.ISimulationView`` conforms. ``LiveManipulation`` passes the view unchanged to the
    pose backend, which may require more of it.
    """

    @property
    def current_time(self) -> int:
        """Simulation time of the activation, in nanoseconds; identifies the activation."""
        ...


class PoseBackend(Protocol):
    """Object pose capability invoked only by the manipulation participant's worker."""

    def capture(self, path: str) -> tuple[np.ndarray, np.ndarray, *tuple[Any, ...]]:
        """Return position[1,3], xyzw orientation[1,4], and optional adapter state for cancellation.

        Args:
            path: Object identifier.

        Returns:
            Position, orientation, and optional adapter state, such as velocities. ``restore`` receives the whole
            tuple back.
        """
        ...

    def hold(self, path: str, position: np.ndarray, orientation: np.ndarray, view: ActivationView) -> None:
        """Apply an object pose; a physics backend also clears velocity.

        Args:
            path: Object identifier.
            position: Position array with shape (1, 3). It is borrowed and rewritten for each hold; copy it to keep it,
                and do not change its shape.
            orientation: Quaternion array with shape (1, 4), in xyzw order, borrowed like ``position``.
            view: Active orchestration view passed to ``LiveManipulation.apply`` or ``tick``.
        """
        ...

    def restore(
        self, path: str, captured: tuple[np.ndarray, np.ndarray, *tuple[Any, ...]], view: ActivationView
    ) -> None:
        """Restore the captured pose and velocities on cancellation.

        Args:
            path: Object identifier.
            captured: Value that ``capture`` returned for the object.
            view: Active orchestration view passed to ``LiveManipulation.apply`` or ``tick``.
        """
        ...

    def flush(self, view: ActivationView) -> None:
        """Publish all pending paused poses with one write per attribute column.

        Args:
            view: Active orchestration view passed to ``LiveManipulation.apply`` or ``tick``.
        """
        ...
