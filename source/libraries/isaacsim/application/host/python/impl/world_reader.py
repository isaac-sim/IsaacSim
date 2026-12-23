# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The read-only view of a world that the host's World State, property metadata and pose readers take."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Protocol

if TYPE_CHECKING:
    from isaacsim.viewports.authoring import AuthoringSession

__all__ = ["PublishedReader", "TimestampedReader", "WorldReader"]


class PublishedReader(Protocol):
    """Read attribute values of prims, as a context, a simulation view or a world's published state reads them.

    ``paths`` and ``name`` are positional, because native contexts and simulation views name the attribute argument
    differently. A reader may also provide ``read_with_timestamps`` (see :class:`TimestampedReader`) or
    ``read_typed(paths, name, ...)``. In a clocked world (see :class:`WorldReader`),
    :class:`~isaacsim.application.host.WorldState` then reads at the requested time: it passes ``time=`` in nanoseconds
    to these methods and to ``read``, and uses their publication times and stored types. A reader with neither is read
    at its latest values, reported at the requested time.

    Example:

        .. code-block:: python

            sizes = world.published.read(["/World/Cube"], "size")
    """

    def read(self, paths: Any, name: str, /) -> Any:
        """Read one attribute of every prim.

        Args:
            paths: Absolute prim paths.
            name: Attribute name.

        Returns:
            One value per path.
        """
        ...


class TimestampedReader(PublishedReader, Protocol):
    """A :class:`PublishedReader` that also reports when each value was published, as a world's ``published`` does.

    Example:

        .. code-block:: python

            values, times = world.published.read_with_timestamps(["/World/Cube"], "size", time=world.current_time)
    """

    def read_with_timestamps(self, paths: Any, name: str, /, time: int | None = None) -> tuple[Any, list[int]]:
        """Read one attribute with the publication time of each prim's own value.

        Args:
            paths: Absolute prim paths.
            name: Attribute name.
            time: Simulation time in nanoseconds to read the state after, or None for the latest published state.

        Returns:
            The values and one publication time in nanoseconds per path.
        """
        ...


class WorldReader(Protocol):
    """What :class:`~isaacsim.application.host.WorldState`, :meth:`StageAccess.prim_metadata` and its helpers read.

    :class:`~isaacsim.application.host.World` satisfies it. An application that serves a context it borrows, such as
    the Viewer, passes its own object with these attributes.

    Example:

        .. code-block:: python

            with host.simulation.data_access() as world:
                metadata = StageAccess().prim_metadata(world, ["/World/Cube"])
    """

    @property
    def published(self) -> PublishedReader:
        """Values as the simulation published them; a borrowed context or view can serve as its own reader."""
        ...

    @property
    def local_context(self) -> Any:
        """Context whose stage answers structural reads (prim types, applied schemas) and interned text."""
        ...

    @property
    def authoring(self) -> AuthoringSession | None:
        """Edit layer that declares attribute types, or None when the stage cannot be edited."""
        ...

    @property
    def simulation(self) -> Any:
        """Lifecycle whose ``current_time`` is the clock; a source without one, such as a context, reads latest values."""
        ...

    @property
    def current_time(self) -> int:
        """Time in nanoseconds that reads are reported at."""
        ...
