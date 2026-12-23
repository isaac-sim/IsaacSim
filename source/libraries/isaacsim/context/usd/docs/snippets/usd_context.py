# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Author, read, and save a stage through a UsdContext, then use its generated attributes."""

import math
import os
import re
import tempfile
from pathlib import Path

# The example opens an existing scene file; write one in a temporary working directory.
original_cwd = Path.cwd()
workspace = tempfile.TemporaryDirectory()
os.chdir(workspace.name)
Path("scene.usda").write_text('#usda 1.0\n\ndef Xform "World"\n{\n}\n\ndef Xform "Existing"\n{\n}\n')

# [start-author]
from isaacsim.context.usd import Backend, StatusCode, StatusError, make_usd_context

stage = make_usd_context(Backend.OPENUSD)
stage.create("scene.usda")

paths = ["/World/A", "/World/B"]
stage.define_prim(paths, "Cube")
stage.create_prim_attribute(paths, "mass", "double")
stage.write(paths, "mass", [1.0, 2.0])
masses = stage.read(paths, "mass")  # warp.array

stage.set_parameter("stage", "meters-per-unit", 1.0)  # Simulation stages are in meters.
stage.save()  # Saves back to the source file.

try:
    stage.move_prim("/World/A", "/World/B")
except StatusError as error:
    assert error.code == StatusCode.ALREADY_EXISTS
# [end-author]

assert masses.numpy().ravel().tolist() == [1.0, 2.0]
saved = Path("scene.usda").read_text()
meters_per_unit = re.search(r"metersPerUnit = ([-+.0-9eE]+)", saved)
assert meters_per_unit and math.isclose(float(meters_per_unit[1]), 1.0, rel_tol=1e-6), saved
assert "custom double mass = 2" in saved
try:
    stage.move_prim("/World/A", "/World/B")
    raise AssertionError("moving onto an existing prim must fail")
except StatusError as error:
    assert error.code == StatusCode.ALREADY_EXISTS

# [start-generated]
from isaacsim.client.prims import Xform

root_prims = stage.read("/", "usd-children")[0]
stage.write(paths, "xform:op-order:reset", True)  # canonical order, required by pose writes
stage.write("/World/A", "xform:world:position", [[0.0, 0.0, 1.0]])
is_cube = stage.is_a(paths, "Cube")  # [True, True]

xforms = Xform(stage, paths)  # the stage is the client context
# [end-generated]

assert root_prims == ["/World", "/Existing"]  # create() loaded the existing file.
assert is_cube == [True, True]
assert xforms.get_world_poses()[0].numpy().tolist() == [[0.0, 0.0, 1.0], [0.0, 0.0, 0.0]]
stage.close()
os.chdir(original_cwd)
workspace.cleanup()
