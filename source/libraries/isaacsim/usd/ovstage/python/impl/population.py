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

"""Register OVStage population descriptions, such as a physics engine's, and apply them to stages."""

from __future__ import annotations

import ctypes
from collections.abc import Sequence
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    import ovstage


def _bindings() -> Any:
    from isaacsim.usd.ovstage.bindings import _bindings as native

    return native


def register_population(name: str, descs: ovstage.population.Desc | Sequence[ovstage.population.Desc]) -> None:
    """Register population descriptions under a name.

    Stages opened or imported later populate them in the same pass; :func:`apply_population` populates them into a
    stage imported before. Registering a name again replaces its descriptions. The registration keeps its own native
    copy of ``descs`` alive, so the caller may drop them.

    Args:
        name: Registration name, matched case-insensitively, such as the name of the physics engine that reads the
            data the descriptions select.
        descs: An ``ovstage.population.Desc`` or a sequence of them, which must not derive the same column twice.

    Raises:
        TypeError: If ``descs`` is not a ``Desc`` or a sequence of them.
        ValueError: If ``name`` is empty, ``descs`` is empty, or OVStage rejects the descriptions.

    """
    from ovstage import population

    # ovstage (0.4.0) has no public function that lowers descriptions to the C array its own entry points take, so this
    # uses the one they share; the keepalive owns everything the array points at.
    array, count, keepalive = population._build_descs(descs)
    if not count:
        raise ValueError("A population registration needs at least one description")
    _bindings()._register_population(name, ctypes.addressof(array), count, keepalive)


def register_bundled_schemas() -> None:
    """Register the USD schemas that isaacsim.usd.ovstage bundles with OVStage, once per process.

    OVStage takes USD schemas only before the first population of a process, and every stage function of this package
    registers them before it populates. Call this before populating a native ``ovstage.Stage`` that this package does
    not create, such as with ``ovstage.population.open_usd_with_desc()``, so that the package's own stages, such as an
    OVStage ``UsdContext``'s, can still use the schemas afterwards. A later call does nothing.

    Raises:
        RuntimeError: If the bundled schema resources cannot be located or registered.

    Example:

    .. code-block:: python

        >>> from isaacsim.usd.ovstage import register_bundled_schemas
        >>> register_bundled_schemas()
    """
    _bindings().register_bundled_schemas()


def unregister_population(name: str) -> bool:
    """Remove the population descriptions registered under a name.

    Stages they were applied to keep the data they populated.

    Args:
        name: Registration name, matched case-insensitively.

    Returns:
        True if a registration was removed; False if none had the name.

    """
    return _bindings().unregister_population(name)


def apply_population(stage_id: int, name: str, allow_repopulation: bool = True) -> bool:
    """Ensure a stage opened or imported from USD holds the descriptions registered under a name.

    Does nothing if the stage was created empty, or if the descriptions are already applied to it (as they are when
    registered before the stage was opened), unless an earlier attempt failed to make native edits again and
    ``allow_repopulation`` is True.
    Otherwise, with ``allow_repopulation``, rewrites from USD every attribute the descriptions select, and only those,
    at the stage's next write ordinal, which it seals. Values written directly into the stage since it was opened are
    reset for those attributes; applied schema sets edited natively are restored, and prims and attributes removed
    natively are removed again, best effort also when population fails. If that fails, the next call with
    ``allow_repopulation`` makes them again, also for descriptions already applied. The stage must not be authored
    natively while this runs. Afterwards, OVStage USD time and change updates of the stage follow only this
    population's descriptions.

    Args:
        stage_id: Stage identifier.
        name: Registration name, matched case-insensitively.
        allow_repopulation: False when the stage must already hold the descriptions, as for an engine that reads the
            stage as imported; such a call never writes to the stage.

    Returns:
        True if the stage was populated; False if it already held the descriptions or was created empty.

    Raises:
        ValueError: If the stage is not open, or nothing is registered under the name for a stage populated from USD.
        RuntimeError: If a running simulation has exclusive use of the stage, population fails, making native edits
            again fails, or population is needed and ``allow_repopulation`` is False.

    """
    return _bindings().apply_population(stage_id, name, allow_repopulation)


def get_applied_populations(stage_id: int) -> list[str]:
    """Return the registered populations applied to a stage.

    Args:
        stage_id: Stage identifier.

    Returns:
        The registration names in lowercase, in the order they were applied; empty if none is applied or the stage
        is not open.

    """
    return _bindings().get_applied_populations(stage_id)
