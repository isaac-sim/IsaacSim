# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Compose a simulation stage over a scene file, with the scene's own stage metadata on its root layer."""

import tempfile
from pathlib import Path

# The example composes an existing scene file; write one that follows the simulation stage convention.
workspace = tempfile.TemporaryDirectory()
scene = Path(workspace.name) / "warehouse.usda"
scene.write_text('#usda 1.0\n(upAxis = "Z"; metersPerUnit = 1; kilogramsPerUnit = 1)\ndef Xform "Warehouse" {}\n')

# [start-scene-root]
from isaacsim.context.usd import Backend, make_scene_root_layer, make_usd_context
from pxr import Sdf

layer = make_scene_root_layer(scene)
Sdf.PrimSpec(layer.pseudoRoot, "Robots", Sdf.SpecifierDef, "Xform")  # the prims to add over the scene
stage = make_usd_context(Backend.OVSTAGE)
stage.create_from_string(layer.ExportToString())
# [end-scene-root]

assert list(layer.subLayerPaths) == [scene.resolve().as_posix()]
assert stage.read("/", "usd-metadata:upAxis") == ["Z"]
assert {"/Warehouse", "/Robots"} <= set(stage.read("/", "usd-children")[0])
stage.close()
workspace.cleanup()
