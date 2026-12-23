# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Lightweight PhysX schema identifiers and authored-data descriptors.

Schema identifiers support the PhysX APIs used by importer operations.
Attribute and relationship descriptors support reading PhysX-authored USD
without requiring the ``pxr.PhysxSchema`` typed API.

"""

from __future__ import annotations

import importlib
import os
from enum import Enum

from isaacsim.common.logging import Logger
from pxr import Plug, Sdf

_logger = Logger(__name__)


def _ensure_physx_schemas_registered() -> None:
    """Register minimal PhysX schema definitions if the full plugin is not available.

    This function is a no-op when the ``physxSchema`` plugin is already registered, or
    when importing the ``physx_usd_schemas`` package registers it. Otherwise the bundled
    codeless schema definitions are registered so that ``prim.ApplyAPI()`` / ``prim.HasAPI()``
    still work. A missing ``physx_usd_schemas`` package is not an error.

    Raises:
        ModuleNotFoundError: If ``physx_usd_schemas`` is installed but one of its own imports is missing.
    """
    registry = Plug.Registry()
    if registry.GetPluginWithName("physxSchema"):
        return  # Full plugin already loaded.

    # The standalone runtime ships the full schema package when it is available,
    # but importing this utility can precede the package's normal initialization.
    # Give the full package the first opportunity to register its plugin so the
    # fallback never claims the same schema types in that environment.
    try:
        importlib.import_module("physx_usd_schemas")
    except ModuleNotFoundError as exc:
        if exc.name != "physx_usd_schemas":
            raise

    if registry.GetPluginWithName("physxSchema"):
        return

    schemas_dir = os.path.join(os.path.dirname(__file__), "schemas")
    if not os.path.isdir(schemas_dir):
        _logger.warning(f"PhysX schema fallback directory not found: {schemas_dir}")
        return

    new_plugins = registry.RegisterPlugins(schemas_dir)
    if new_plugins:
        _logger.info(f"Registered PhysX schema fallback from {schemas_dir}")
    else:
        _logger.warning(f"Failed to register PhysX schema fallback from {schemas_dir}")


_ensure_physx_schemas_registered()

__all__ = [
    "PhysxSchema",
    "PhysxAttr",
    "PhysxMimicAttr",
    "PhysxMimicRel",
]


class PhysxSchema(str, Enum):
    """Schema identifiers for ``prim.ApplyAPI()`` and ``prim.HasAPI()``."""

    #: PhysX per-axis joint API (multi-apply with axis instance).
    JOINT_AXIS_API = "PhysxJointAxisAPI"
    #: PhysX articulation API (single-apply).
    ARTICULATION_API = "PhysxArticulationAPI"
    #: PhysX mimic joint API (multi-apply with axis instance).
    MIMIC_JOINT_API = "PhysxMimicJointAPI"
    #: Physics joint state API (multi-apply with drive instance).
    JOINT_STATE_API = "PhysicsJointStateAPI"


class PhysxAttr(Enum):
    """PhysX-authored attribute names and their USD value types.

    Access the USD attribute name via ``.name`` and the type via ``.type``.
    """

    #: Joint armature.
    JOINT_ARMATURE = ("physxJoint:armature", Sdf.ValueTypeNames.Float)
    #: Joint friction.
    JOINT_FRICTION = ("physxJoint:jointFriction", Sdf.ValueTypeNames.Float)
    #: Maximum joint velocity.
    JOINT_MAX_VELOCITY = ("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float)
    #: Articulation self-collision enabled.
    ARTICULATION_SELF_COLLISION = ("physxArticulation:enabledSelfCollisions", Sdf.ValueTypeNames.Bool)

    @property
    def name(self) -> str:
        """USD attribute name."""
        return self.value[0]

    @property
    def type(self) -> Sdf.ValueTypeName:
        """USD ``Sdf.ValueTypeNames`` type."""
        return self.value[1]


class PhysxMimicAttr(Enum):
    """Attribute name templates for PhysxMimicJointAPI (multi-apply).

    Use ``attr.format(axis)`` to get the full attribute name for a given axis token.
    Access the USD type via ``.type``.

    Example:

    .. code-block:: python

        attr_name = PhysxMimicAttr.GEARING.format("rotZ")
        # -> "physxMimicJoint:rotZ:gearing"
    """

    #: Mimic gearing multiplier.
    GEARING = ("physxMimicJoint:{}:gearing", Sdf.ValueTypeNames.Float)
    #: Mimic offset.
    OFFSET = ("physxMimicJoint:{}:offset", Sdf.ValueTypeNames.Float)
    #: Reference joint axis token.
    REFERENCE_JOINT_AXIS = ("physxMimicJoint:{}:referenceJointAxis", Sdf.ValueTypeNames.Token)

    @property
    def type(self) -> Sdf.ValueTypeName:
        """USD ``Sdf.ValueTypeNames`` type."""
        return self.value[1]

    def format(self, axis: str) -> str:
        """Return the full attribute name for a given axis token.

        Args:
            axis: Axis instance token (e.g. ``"rotX"``, ``"rotZ"``).

        Returns:
            Formatted PhysxMimicJointAPI attribute name for ``axis``.
        """
        return self.value[0].format(axis)


class PhysxMimicRel(Enum):
    """Relationship name templates for PhysxMimicJointAPI (multi-apply).

    Use ``rel.format(axis)`` to get the full relationship name for a given axis token.

    Example:

    .. code-block:: python

        rel_name = PhysxMimicRel.REFERENCE_JOINT.format("rotZ")
        # -> "physxMimicJoint:rotZ:referenceJoint"
    """

    #: Relationship to the reference joint.
    REFERENCE_JOINT = "physxMimicJoint:{}:referenceJoint"

    def format(self, axis: str) -> str:
        """Return the full relationship name for a given axis token.

        Args:
            axis: Axis instance token (e.g. ``"rotX"``, ``"rotZ"``).

        Returns:
            Formatted PhysxMimicJointAPI relationship name for ``axis``.
        """
        return self.value.format(axis)
