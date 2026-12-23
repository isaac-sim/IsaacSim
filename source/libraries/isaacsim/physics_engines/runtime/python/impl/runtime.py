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

"""Prepare the installed physics engine runtimes and their USD schemas for this process.

:func:`setup` delegates generic OVStage loading to ``isaacsim.usd.ovstage`` and loads ``ovphysx`` when the
PhysX engine distribution is installed, before an Isaac Sim binding is imported. It registers the Isaac robot schema,
which stage queries need to find ``IsaacRobotAPI``, and, when the Newton engine distribution is installed, OVNewton's
required USD schemas, before anything can populate the stage. This keeps OVStage's namespaced OpenUSD runtime private
and does not import or modify the process-wide ``pxr`` package.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

from isaacsim.common.system import (
    add_dll_directories,
    find_package_directory,
    get_shared_library_file_name,
    load_shared_library,
)

_OVPHYSX_LIBRARY_NAME = get_shared_library_file_name("ovphysx")

_done = False

_PHYSX_ENGINE = "isaacsim.physics_engines.physx"
_NEWTON_ENGINE = "isaacsim.physics_engines.newton"

#: Directory of the Isaac robot schema's generated USD resources, relative to the ``usd`` namespace package.
_ROBOT_SCHEMA_DIRECTORY = Path("schema", "isaac", "robot_schema")


def _is_installed(module: str) -> bool:
    """Report whether a module is installed without importing it, beyond its parent packages."""
    try:
        return importlib.util.find_spec(module) is not None
    except (ImportError, ValueError):
        return False


def _find_robot_schema_directory() -> Path:
    """Find the generated USD resources of the Isaac robot schema without importing its package.

    The ``usd.schema.isaac`` package imports ``pxr``, so the directory is found through the ``usd`` namespace
    package, which ``importlib`` resolves without running any package code.

    Returns:
        Directory that holds the robot schema's ``plugInfo.json`` and ``generatedSchema.usda``.

    Raises:
        ImportError: If the Isaac robot schema is not installed.
    """
    try:
        spec = importlib.util.find_spec("usd")
    except (ImportError, ValueError):
        spec = None
    locations = (spec.submodule_search_locations or []) if spec is not None else []
    for location in locations:
        directory = Path(location) / _ROBOT_SCHEMA_DIRECTORY
        # A source tree has the plugInfo.json but not the generated definitions, which OVStage needs.
        if (directory / "plugInfo.json").is_file() and (directory / "generatedSchema.usda").is_file():
            return directory
    raise ImportError("The Isaac robot schema (usd.schema.isaac.robot_schema) is not installed")


def _register_robot_schema() -> None:
    """Register the Isaac robot schema with OVStage.

    OVStage keeps only the applied schemas it has registered on prims that physics population reads, so the schema
    must be registered before the first population for ``IsaacRobotAPI`` to be found on robot prims.

    Raises:
        ImportError: If the Isaac robot schema is not installed.
    """
    from ovstage import population  # noqa: PLC0415

    population.register_usd_schemas([str(_find_robot_schema_directory())])


def setup() -> None:
    """Load the installed native runtimes and register their USD schemas.

    OVStage is always loaded, and the Isaac robot schema is always registered, so stage queries find
    ``IsaacRobotAPI`` on prims that also have physics schemas. OVNewton's schemas are registered only when the Newton
    engine distribution is installed, and the OvPhysX runtime is loaded only when the PhysX engine
    distribution is installed. All installed engines are prepared regardless of which engine the
    caller selects. Call this before stage population. Repeated calls are safe. Schema registration
    occurs before the OvPhysX runtime is loaded. This function does not import or modify ``pxr``.

    Raises:
        RuntimeError: If the OVStage runtime or the OvPhysX runtime of an installed PhysX engine cannot be
            located or loaded, or if storage credentials are misconfigured.
        ImportError: If the Isaac Sim USD adapter or the Isaac robot schema is unavailable, or the Newton engine is
            installed without its OVNewton runtime.

    Example:

    .. code-block:: python

        >>> from isaacsim.physics_engines.runtime import setup

        >>> setup()

    """
    global _done
    if _done:
        return

    ovphysx_root = find_package_directory("ovphysx") if _is_installed(_PHYSX_ENGINE) else None
    if sys.platform == "win32" and ovphysx_root is not None:
        add_dll_directories([ovphysx_root / "lib", ovphysx_root / "plugins"])

    # The USD adapter owns OVStage loading, its platform search paths, and storage setup.
    # Import it before any engine binding so all consumers share the dependency wheel's runtime.
    importlib.import_module("isaacsim.usd.ovstage")

    _register_robot_schema()

    # OVNewton owns the public list of schemas it consumes. Registration is
    # process-wide and must precede the first OVStage population or export.
    # The PhysX backend registers its own bundled schemas when it activates.
    if _is_installed(_NEWTON_ENGINE):
        from ovnewton import register_usd_schemas  # noqa: PLC0415

        register_usd_schemas()
    if ovphysx_root is not None:
        load_shared_library(ovphysx_root / "lib" / _OVPHYSX_LIBRARY_NAME)
    _done = True
