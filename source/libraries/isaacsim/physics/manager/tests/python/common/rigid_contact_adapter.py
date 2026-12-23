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

"""Run the shared contact scenarios through ``RigidContact`` instead of an entity view.

The engine-neutral scenarios in :mod:`common.contacts` read contacts from the entity view that the scenario's
``sim.create_rigid_contact_view`` returns. :class:`RigidContactEntities` wraps the entity factory of a scenario so that
call returns a :class:`RigidContactViewAdapter` over a ``RigidContact``, which makes the same assertions hold for the
class that the contact sensor reads through, on every engine and device the scenarios run on. A ``RigidContact`` reads
through a physics context with the engine's default contact configuration, so the scenarios that need a record
capacity, contact filters or caller-owned output arrays read entity views directly.
"""

from __future__ import annotations

import contextlib
import re
from collections.abc import Iterator, Sequence
from types import SimpleNamespace

from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.physics import registration


class RigidContactViewAdapter:
    """Present a ``RigidContact`` through the entity-view calls that the contact scenarios make.

    The ``RigidContact`` is created on first use, over the explicit paths of the stage prims that match the pattern,
    because a physics context takes no patterns. It reads through the physics context, which serves one active engine,
    so each read makes the scenario's engine the only active one.

    Args:
        entities: The scenario's ``SimulationEntities``, which names the engine.
        stage: The scenario's USD stage, which the pattern is matched against.
        paths: Path pattern of the bodies to read, with ``*`` standing for one path segment.

    """

    def __init__(self, entities: object, stage: object, paths: str) -> None:
        self._entities = entities
        self._stage = stage
        self._paths = paths
        self._contact: object | None = None

    @property
    def contact(self) -> object:
        """The wrapped ``RigidContact``, created on first use.

        Raises:
            RuntimeError: If the pattern matches no body.

        """
        if self._contact is None:
            from isaacsim.client.prims.physics import RigidContact
            from isaacsim.context.physics import make_physics_context

            expression = re.compile("[^/]*".join(re.escape(part) for part in self._paths.split("*")))
            resolved = [
                str(prim.GetPath()) for prim in self._stage.Traverse() if expression.fullmatch(str(prim.GetPath()))
            ]
            if not resolved:
                raise RuntimeError(f"No body matches {self._paths!r}")
            self._contact = RigidContact(make_physics_context(), resolved)
        return self._contact

    @contextlib.contextmanager
    def _single_engine(self) -> Iterator[None]:
        """Make the scenario's engine the only active one while a read runs.

        Yields:
            Nothing.

        Raises:
            RuntimeError: If the engine name does not identify exactly one active simulation.

        """
        target = registration.get_active_simulation_id(self._entities.engine)
        if target == registration.k_invalid_simulation_id:
            raise RuntimeError(f"Inactive contact engine: {self._entities.engine}")

        # The manager detaches only active engines. Restore every engine that borrowed
        # the stage before the runner closes it, even when the contact read fails.
        with contextlib.ExitStack() as restore:
            for simulation in registration.get_simulation_ids():
                if simulation != target and registration.is_simulation_active(simulation):
                    registration.deactivate_simulation(simulation)
                    restore.callback(registration.activate_simulation, simulation)
            yield

    def _read_records(self) -> list[object]:
        """Read the raw contact records from the engine.

        Returns:
            Forces, points, normals, separations, counts, start indices and other-actor identifiers.

        """
        contact = self.contact
        with self._single_engine():
            data = contact.get_raw_contact_data()
        return [
            data.forces,
            data.points,
            data.normals,
            data.separations,
            data.counts,
            data.start_indices,
            data.other_actor_ids,
        ]

    def _read_forces(self) -> object:
        """Read the net contact forces from the engine.

        Returns:
            Net contact forces, one row per body.

        """
        contact = self.contact
        with self._single_engine():
            return contact.get_net_contact_forces()

    def get_data(self, name: str, indices: object = None, out: object = None) -> object:
        """Read the net contact forces.

        Args:
            name: Operation name; only ``net-contact-forces`` is available.
            indices: Must be ``None``.
            out: Must be ``None``.

        Returns:
            Net contact forces, one row per body.

        Raises:
            KeyError: If anything but a full read of ``net-contact-forces`` is requested.

        """
        if name != "net-contact-forces" or indices is not None or out is not None:
            raise KeyError(f"RigidContact reads only net-contact-forces in full, not {name!r}")
        return self._read_forces()

    def get_data_multi(self, name: str, indices: object = None, out: object = None) -> list[object]:
        """Read the raw contact records in the seven-buffer layout.

        Args:
            name: Operation name; only ``raw-contact-data`` is available.
            indices: Must be ``None``.
            out: Must be ``None``.

        Returns:
            Forces, points, normals, separations, counts, start indices and other-actor identifiers.

        Raises:
            KeyError: If anything but a full read of ``raw-contact-data`` is requested.

        """
        if name != "raw-contact-data" or indices is not None or out is not None:
            raise KeyError(f"RigidContact reads only raw-contact-data in full, not {name!r}")
        return self._read_records()

    def list_implementations(self, kind: object) -> list[str]:
        """List the operations this view reads.

        Args:
            kind: Implementation kind, ``ImplementationKind.Get`` or ``ImplementationKind.Set``.

        Returns:
            The two read operations for a get, and nothing for a set.

        """
        from isaacsim.physics.registration import ImplementationKind

        return ["net-contact-forces", "raw-contact-data"] if kind == ImplementationKind.Get else []

    def get_implementation_specification(self, name: str, kind: object) -> SimpleNamespace:
        """Report whether the engine supports an operation.

        ``RigidContact`` has no query for this, so the operation is read once: an engine that registers it but marks
        it unsupported answers with a ``NOT_SUPPORTED`` status, which the scenarios treat as a reason to skip, the way
        they do for an entity view. Any other failure propagates.

        Args:
            name: Operation name.
            kind: Implementation kind.

        Returns:
            A specification whose ``supports`` is false only when the engine reports the operation as unsupported.

        Raises:
            KeyError: If the operation is neither ``net-contact-forces`` nor ``raw-contact-data``.
            StatusError: If the read fails for any reason other than the operation being unsupported.

        """
        del kind
        try:
            if name == "net-contact-forces":
                self._read_forces()
            elif name == "raw-contact-data":
                self._read_records()
            else:
                raise KeyError(f"RigidContact reads only net-contact-forces and raw-contact-data, not {name!r}")
        except StatusError as error:
            if error.code != StatusCode.NOT_SUPPORTED:
                raise
            return SimpleNamespace(supports=False)
        return SimpleNamespace(supports=True)

    def get_metadata(self, name: str) -> int | None:
        """Get the number of contact sensors or filters.

        Args:
            name: Metadata name; ``num-sensors`` or ``num-filters``.

        Returns:
            Number of bodies the engine resolved, or zero filters. ``None`` for the number of bodies when the engine
            reports contacts as unsupported.

        Raises:
            KeyError: If the metadata name is unknown.
            StatusError: If the read fails for any reason other than the operation being unsupported.

        """
        if name == "num-sensors":
            try:
                return int(self._read_forces().shape[0])
            except StatusError as error:
                if error.code != StatusCode.NOT_SUPPORTED:
                    raise
                # The entity view of an engine that does not back contacts has no sensor count either, and the scenarios
                # leave such a view unchecked.
                return None
        if name == "num-filters":
            return 0
        raise KeyError(f"RigidContact has no metadata {name!r}")


class RigidContactEntities:
    """Entity factory of a scenario whose contact views are ``RigidContact`` objects.

    Every other call is forwarded to the wrapped factory.

    Args:
        entities: The scenario's ``SimulationEntities``.
        stage: The scenario's USD stage.

    """

    def __init__(self, entities: object, stage: object) -> None:
        self._entities = entities
        self._stage = stage

    def __getattr__(self, name: str) -> object:
        """Forward every other attribute to the wrapped entity factory.

        Args:
            name: Attribute name.

        Returns:
            The attribute of the wrapped factory.

        """
        return getattr(self._entities, name)

    def create_rigid_contact_view(
        self,
        paths: str | Sequence[str],
        filter_patterns: Sequence[str] | None = None,
        max_contact_data_count: int = 0,
    ) -> RigidContactViewAdapter:
        """Present a ``RigidContact`` over the bodies as a contact view.

        Args:
            paths: Sensor path pattern. ``RigidContact`` takes one.
            filter_patterns: Must be empty: a ``RigidContact`` reads unfiltered contacts.
            max_contact_data_count: Ignored: the engine creates the contact view with its default capacity.

        Returns:
            Adapter over a new ``RigidContact``.

        Raises:
            ValueError: If contact filters are requested.

        """
        del max_contact_data_count
        if filter_patterns:
            raise ValueError("RigidContact reads unfiltered contacts: read a filtered view through the entity view")
        if not isinstance(paths, str):
            (paths,) = paths
        return RigidContactViewAdapter(self._entities, self._stage, paths)


class RigidContactScenarioMixin:
    """Make a contact scenario create its contact views through ``RigidContact``.

    Put it first among the bases of a scenario class.
    """

    def on_start(self, sim: object) -> None:
        """Start the scenario with ``RigidContact`` views.

        Args:
            sim: Entity-view factory for the running simulation.

        """
        super().on_start(RigidContactEntities(sim, self.stage))
