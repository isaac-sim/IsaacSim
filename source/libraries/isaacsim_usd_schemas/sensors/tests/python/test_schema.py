# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Validate the codeless sensor configuration schema in a fresh USD process."""

from __future__ import annotations

import os
import subprocess
import sys


def test_sensor_configuration_schema() -> None:
    """Apply the schema to an untyped prim and check its attribute types and defaults."""
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            """
from isaacsim.sensors.schema import SENSOR_SCHEMA, ENABLED_ATTRIBUTE, HOST_ATTRIBUTE, PROVIDER_ATTRIBUTE, register_schema_paths
register_schema_paths()
from pxr import Usd, Sdf, Plug, Tf
assert Plug.Registry().GetPluginWithName('IsaacSensorPublication')
assert not Tf.Type.FindByName('IsaacSensorPublicationSchemaAPI').isUnknown
stage = Usd.Stage.CreateInMemory()
prim = stage.DefinePrim('/Sensor')
assert prim.ApplyAPI(SENSOR_SCHEMA)
assert prim.GetAttribute(ENABLED_ATTRIBUTE).GetTypeName() == Sdf.ValueTypeNames.Bool
assert prim.GetAttribute(ENABLED_ATTRIBUTE).Get() is True
assert PROVIDER_ATTRIBUTE == 'isaac:sensor:provider'
assert prim.GetAttribute(PROVIDER_ATTRIBUTE).GetTypeName() == Sdf.ValueTypeNames.Token
assert prim.GetAttribute(HOST_ATTRIBUTE).GetTypeName() == Sdf.ValueTypeNames.UInt
assert prim.GetAttribute(HOST_ATTRIBUTE).Get() == 0
assert prim.GetAttribute(ENABLED_ATTRIBUTE).Set(False)
assert prim.GetAttribute(ENABLED_ATTRIBUTE).Get() is False
""",
        ],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_sensor_configuration_schema_documentation() -> None:
    """Check that the schema registry documents the API schema and each of its attributes."""
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            """
from isaacsim.sensors.schema import SENSOR_SCHEMA, ENABLED_ATTRIBUTE, HOST_ATTRIBUTE, PROVIDER_ATTRIBUTE, register_schema_paths
register_schema_paths()
from pxr import Usd
definition = Usd.SchemaRegistry().FindAppliedAPIPrimDefinition(SENSOR_SCHEMA)
assert definition is not None
# The registry keeps only the first sentence of a schema's doc, so that sentence carries the whole contract.
documentation = definition.GetDocumentation()
assert 'applies to any prim type' in documentation, documentation
assert 'does not start capture' in documentation, documentation
for name in (ENABLED_ATTRIBUTE, HOST_ATTRIBUTE, PROVIDER_ATTRIBUTE):
    assert definition.GetPropertyDefinition(name).GetDocumentation(), name + ' has no documentation'
""",
        ],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_register_schema_paths_adds_the_path_once(monkeypatch) -> None:
    """Check that repeated calls add the schema path once and keep the paths that were already set."""
    from isaacsim.sensors.schema import register_schema_paths

    existing = os.pathsep.join(["/opt/other/plugins", "/opt/more/plugins"])
    monkeypatch.setenv("PXR_PLUGINPATH_NAME", existing)

    register_schema_paths()
    once = os.environ["PXR_PLUGINPATH_NAME"]
    register_schema_paths()

    assert os.environ["PXR_PLUGINPATH_NAME"] == once
    paths = once.split(os.pathsep)
    assert paths[:2] == ["/opt/other/plugins", "/opt/more/plugins"]
    assert len(paths) == 3
    assert paths[2].endswith("publication")
