# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Codeless sensor publication schema and OpenUSD discovery path."""

from __future__ import annotations

import os
from pathlib import Path

#: Applied API schema name.
SENSOR_SCHEMA = "IsaacSensorPublicationAPI"
#: Attribute that selects sensor capture.
ENABLED_ATTRIBUTE = "isaac:sensor:enabled"
#: Attribute that names the host whose sensor participant serves the sensor.
HOST_ATTRIBUTE = "isaac:sensor:host"
#: Attribute that names the token of the sensor participant provider that serves the sensor, such as a renderer's ID.
PROVIDER_ATTRIBUTE = "isaac:sensor:provider"

__all__ = ["SENSOR_SCHEMA", "ENABLED_ATTRIBUTE", "HOST_ATTRIBUTE", "PROVIDER_ATTRIBUTE", "register_schema_paths"]


def register_schema_paths() -> None:
    """Add the publication schema path before importing standalone OpenUSD.

    Isaac Sim USD backends register bundled resources automatically.
    Call this function before importing ``pxr`` when using OpenUSD directly.
    Repeated calls add the path once.

    Example:

    .. code-block:: python

        from isaacsim.sensors.schema import SENSOR_SCHEMA, register_schema_paths

        register_schema_paths()
        from pxr import Usd

        stage = Usd.Stage.CreateInMemory()
        stage.DefinePrim("/Sensor").ApplyAPI(SENSOR_SCHEMA)
    """
    path = str((Path(__file__).parent.parent / "publication").resolve())
    key = "PXR_PLUGINPATH_NAME"
    paths = [item for item in os.environ.get(key, "").split(os.pathsep) if item]
    if path not in paths:
        os.environ[key] = os.pathsep.join([*paths, path])
